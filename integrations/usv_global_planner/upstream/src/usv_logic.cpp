#include "usv_logic.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <new>
#include <queue>
#include <sstream>
#include <stdexcept>
#include <tuple>

#include <opencv2/imgproc.hpp>

namespace usv_planner {

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace
{
bool isCollisionFreeRasterPath(
    const cv::Mat& collision_map,
    const std::vector<cv::Point>& path)
{
    if (collision_map.empty() ||
        collision_map.type() != CV_8UC1 ||
        path.empty())
    {
        return false;
    }

    const auto is_traversable =
        [&collision_map](const cv::Point& point)
        {
            return
                point.x >= 0 &&
                point.y >= 0 &&
                point.x < collision_map.cols &&
                point.y < collision_map.rows &&
                collision_map.at<std::uint8_t>(
                    point.y,
                    point.x) == 0U;
        };

    if (!is_traversable(path.front()))
    {
        return false;
    }

    for (std::size_t index = 1;
         index < path.size();
         ++index)
    {
        const cv::Point& previous = path[index - 1];
        const cv::Point& current = path[index];

        if (!is_traversable(current))
        {
            return false;
        }

        const int dx = current.x - previous.x;
        const int dy = current.y - previous.y;

        if (std::abs(dx) > 1 || std::abs(dy) > 1)
        {
            return false;
        }

        // Match the cost-map planner's corner-cutting rule: a diagonal
        // raster step is valid only when both side-adjacent cells satisfy
        // the same traversability constraint.
        if (dx != 0 && dy != 0)
        {
            if (!is_traversable(
                    cv::Point(current.x, previous.y)) ||
                !is_traversable(
                    cv::Point(previous.x, current.y)))
            {
                return false;
            }
        }
    }

    return true;
}

double headingChangeDegrees(
    const cv::Point& previous,
    const cv::Point& current,
    const cv::Point& candidate)
{
    const cv::Point2d incoming(
        static_cast<double>(current.x - previous.x),
        static_cast<double>(current.y - previous.y));
    const cv::Point2d outgoing(
        static_cast<double>(candidate.x - current.x),
        static_cast<double>(candidate.y - current.y));

    const double incoming_length = std::hypot(incoming.x, incoming.y);
    const double outgoing_length = std::hypot(outgoing.x, outgoing.y);

    if (incoming_length == 0.0 || outgoing_length == 0.0)
    {
        return 0.0;
    }

    const double cosine = std::clamp(
        incoming.dot(outgoing) /
            (incoming_length * outgoing_length),
        -1.0,
        1.0);
    return std::acos(cosine) * 180.0 / M_PI;
}
}  // namespace


#ifdef NEX1_GLOBAL_CORE_ONLY
PathPlannerLogic::PathPlannerLogic() = default;
PathPlannerLogic::~PathPlannerLogic() = default;
#else
PathPlannerLogic::PathPlannerLogic()
    : obstacle_bnd_(7), Wx_(0.0), Wy_(0.0), ob_x_(0.0), ob_y_(0.0) {
    //=============================================================
    // 기본 파라미터 초기화
    //==============================================================
    mother_params_ = {75.0, 17.25};  // parameter
    usv_params_ = {12.0, 3.5};    // parameter
    pixel2meter_ = 3.0;   // parameter: 3m/pixel → 175x175 map, BFS max cost ~105 < 255
    //==============================================================
}

PathPlannerLogic::~PathPlannerLogic() {}

void PathPlannerLogic::setParams(double pixel2meter_scale) {
    pixel2meter_ = pixel2meter_scale;
}
#endif


// ============================================================================
// 32-bit CostMap
// ============================================================================

void CostMap::allocate(
    int new_width,
    int new_height,
    CostValue initial_value)
{
    if (new_width <= 0 || new_height <= 0)
    {
        throw std::invalid_argument(
            "CostMap width and height must be greater than zero");
    }

    const std::size_t w =
        static_cast<std::size_t>(new_width);

    const std::size_t h =
        static_cast<std::size_t>(new_height);

    if (w > std::numeric_limits<std::size_t>::max() / h)
    {
        throw std::overflow_error(
            "CostMap cell count overflows size_t");
    }

    const std::size_t total =
        w * h;

    width = new_width;
    height = new_height;

    try
    {
        values.assign(total, initial_value);
    }
    catch (const std::bad_alloc&)
    {
        width = 0;
        height = 0;
        values.clear();

        throw std::runtime_error(
            "Failed to allocate CostMap memory");
    }
}

void CostMap::clear(CostValue value)
{
    std::fill(
        values.begin(),
        values.end(),
        value);
}

bool CostMap::isInside(
    int row,
    int col) const noexcept
{
    return
        row >= 0 &&
        col >= 0 &&
        row < height &&
        col < width;
}

CostValue& CostMap::at(
    int row,
    int col)
{
    if (!isInside(row, col))
    {
        throw std::out_of_range(
            "CostMap index is outside map bounds");
    }

    return values[
        static_cast<std::size_t>(row)
            * static_cast<std::size_t>(width)
        + static_cast<std::size_t>(col)];
}

const CostValue& CostMap::at(
    int row,
    int col) const
{
    if (!isInside(row, col))
    {
        throw std::out_of_range(
            "CostMap index is outside map bounds");
    }

    return values[
        static_cast<std::size_t>(row)
            * static_cast<std::size_t>(width)
        + static_cast<std::size_t>(col)];
}

std::size_t CostMap::cellCount() const noexcept
{
    return values.size();
}

std::size_t CostMap::memoryBytes() const noexcept
{
    return values.size() * sizeof(CostValue);
}


// ============================================================================
// Global inflation-map planner
// ============================================================================

bool PathPlannerLogic::planOnInflationMap(
    const cv::Mat& inflation_map,
    const cv::Point& start,
    const cv::Point& goal,
    CostMap& out_cost_map,
    std::vector<cv::Point>& out_grid_path,
    const GridPlanOptions& options)
{
    out_grid_path.clear();
    last_raw_path_.clear();
    last_smoothed_waypoints_.clear();

    if (inflation_map.empty() ||
        inflation_map.type() != CV_8UC1)
    {
        return false;
    }

    if (options.orthogonal_cost == 0U ||
        options.diagonal_cost == 0U)
    {
        return false;
    }

    if (!std::isfinite(options.max_waypoint_turn_angle_deg) ||
        options.max_waypoint_turn_angle_deg < 45.0 ||
        options.max_waypoint_turn_angle_deg > 180.0)
    {
        return false;
    }

    if (!std::isfinite(options.smoothing_cost_tolerance) ||
        options.smoothing_cost_tolerance < 1.0)
    {
        return false;
    }

    const int width = inflation_map.cols;
    const int height = inflation_map.rows;

    const auto inside =
        [width, height](const cv::Point& p)
        {
            return
                p.x >= 0 &&
                p.y >= 0 &&
                p.x < width &&
                p.y < height;
        };

    if (!inside(start) || !inside(goal))
    {
        return false;
    }

    const std::uint8_t start_clearance =
        inflation_map.at<std::uint8_t>(
            start.y,
            start.x);

    const std::uint8_t goal_clearance =
        inflation_map.at<std::uint8_t>(
            goal.y,
            goal.x);

    if (start_clearance < options.min_traversable_value ||
        goal_clearance < options.min_traversable_value)
    {
        return false;
    }

    out_cost_map.allocate(
        width,
        height,
        CostMap::kUnvisited);

    // Mark hard-blocked cells once.
    for (int row = 0; row < height; ++row)
    {
        const std::uint8_t* src =
            inflation_map.ptr<std::uint8_t>(row);

        CostValue* dst =
            out_cost_map.values.data()
            + static_cast<std::size_t>(row)
                * static_cast<std::size_t>(width);

        for (int col = 0; col < width; ++col)
        {
            if (src[col] < options.min_traversable_value)
            {
                dst[col] = CostMap::kObstacle;
            }
        }
    }

    struct QueueNode
    {
        CostValue cost;
        int x;
        int y;
    };

    struct QueueCompare
    {
        bool operator()(
            const QueueNode& a,
            const QueueNode& b) const
        {
            return a.cost > b.cost;
        }
    };

    std::priority_queue<
        QueueNode,
        std::vector<QueueNode>,
        QueueCompare> open;

    out_cost_map.at(goal.y, goal.x) = 0U;
    open.push({0U, goal.x, goal.y});

    static constexpr int kDx8[8] =
        {-1, 1, 0, 0, -1, -1, 1, 1};

    static constexpr int kDy8[8] =
        {0, 0, -1, 1, -1, 1, -1, 1};

    const int neighbor_count =
        options.allow_diagonal ? 8 : 4;

    bool start_reached = false;

    // Goal-seeded Dijkstra / weighted wavefront.
    // We stop as soon as start is finalized. This avoids expanding the
    // complete large global map when it is unnecessary.
    while (!open.empty())
    {
        const QueueNode current =
            open.top();

        open.pop();

        const CostValue stored_cost =
            out_cost_map.at(
                current.y,
                current.x);

        if (current.cost != stored_cost)
        {
            continue;
        }

        if (current.x == start.x &&
            current.y == start.y)
        {
            start_reached = true;
            break;
        }

        for (int i = 0;
             i < neighbor_count;
             ++i)
        {
            const int nx =
                current.x + kDx8[i];

            const int ny =
                current.y + kDy8[i];

            if (nx < 0 || ny < 0 ||
                nx >= width || ny >= height)
            {
                continue;
            }

            const std::uint8_t clearance =
                inflation_map.at<std::uint8_t>(
                    ny,
                    nx);

            if (clearance <
                options.min_traversable_value)
            {
                continue;
            }

            const bool diagonal =
                (kDx8[i] != 0 &&
                 kDy8[i] != 0);

            // Prevent diagonal corner cutting between blocked cells.
            // For a diagonal transition both side-adjacent cardinal cells
            // must also be traversable.
            if (diagonal)
            {
                const std::uint8_t side_clearance_x =
                    inflation_map.at<std::uint8_t>(
                        current.y,
                        nx);

                const std::uint8_t side_clearance_y =
                    inflation_map.at<std::uint8_t>(
                        ny,
                        current.x);

                if (side_clearance_x <
                        options.min_traversable_value ||
                    side_clearance_y <
                        options.min_traversable_value)
                {
                    continue;
                }
            }

            const CostValue movement_cost =
                diagonal
                    ? options.diagonal_cost
                    : options.orthogonal_cost;

            const std::uint64_t proximity =
                static_cast<std::uint64_t>(
                    255U - clearance);

            const std::uint64_t penalty =
                proximity
                * static_cast<std::uint64_t>(
                    options.inflation_cost_weight);

            const std::uint64_t increment =
                static_cast<std::uint64_t>(
                    movement_cost)
                + penalty;

            const std::uint64_t candidate64 =
                static_cast<std::uint64_t>(
                    current.cost)
                + increment;

            if (candidate64 >
                static_cast<std::uint64_t>(
                    CostMap::kMaxValidCost))
            {
                continue;
            }

            const CostValue candidate =
                static_cast<CostValue>(
                    candidate64);

            CostValue& neighbor_cost =
                out_cost_map.at(ny, nx);

            if (neighbor_cost == CostMap::kObstacle)
            {
                continue;
            }

            if (neighbor_cost == CostMap::kUnvisited ||
                candidate < neighbor_cost)
            {
                neighbor_cost = candidate;

                open.push({
                    candidate,
                    nx,
                    ny});
            }
        }
    }

    if (!start_reached)
    {
        return false;
    }

    // ---------------------------------------------------------------------
    // Cost gradient descent: start -> goal
    // ---------------------------------------------------------------------
    std::vector<cv::Point> raw_path;
    raw_path.reserve(
        static_cast<std::size_t>(
            std::abs(start.x - goal.x)
            + std::abs(start.y - goal.y)
            + 1));

    cv::Point current = start;
    raw_path.push_back(current);

    const std::size_t max_path_steps =
        out_cost_map.cellCount();

    for (std::size_t step = 0;
         step < max_path_steps &&
         current != goal;
         ++step)
    {
        const CostValue current_cost =
            out_cost_map.at(
                current.y,
                current.x);

        CostValue best_cost =
            current_cost;

        cv::Point best_point =
            current;

        for (int i = 0;
             i < neighbor_count;
             ++i)
        {
            const int nx =
                current.x + kDx8[i];

            const int ny =
                current.y + kDy8[i];

            if (nx < 0 || ny < 0 ||
                nx >= width || ny >= height)
            {
                continue;
            }

            const bool diagonal =
                (kDx8[i] != 0 &&
                 kDy8[i] != 0);

            if (diagonal)
            {
                const std::uint8_t side_clearance_x =
                    inflation_map.at<std::uint8_t>(
                        current.y,
                        nx);

                const std::uint8_t side_clearance_y =
                    inflation_map.at<std::uint8_t>(
                        ny,
                        current.x);

                if (side_clearance_x <
                        options.min_traversable_value ||
                    side_clearance_y <
                        options.min_traversable_value)
                {
                    continue;
                }
            }

            const CostValue value =
                out_cost_map.at(
                    ny,
                    nx);

            if (value <= CostMap::kMaxValidCost &&
                value < best_cost)
            {
                best_cost = value;
                best_point = cv::Point(nx, ny);
            }
        }

        if (best_point == current)
        {
            return false;
        }

        current = best_point;
        raw_path.push_back(current);
    }

    if (raw_path.empty() ||
        raw_path.back() != goal)
    {
        return false;
    }

    last_raw_path_ = raw_path;

    if (!options.smooth_path ||
        raw_path.size() <= 2)
    {
        last_smoothed_waypoints_ =
            raw_path;

        out_grid_path =
            std::move(raw_path);

        return true;
    }

    // Preserve Dijkstra's clearance preference during waypoint reduction.
    // A line-of-sight shortcut must satisfy both the hard collision mask and
    // the same clearance-weighted transition cost used by the search.
    cv::Mat basic_collision_map;

    cv::compare(
        inflation_map,
        cv::Scalar(options.min_traversable_value),
        basic_collision_map,
        cv::CMP_LT);

    const auto transition_cost =
        [&inflation_map, &options](
            const cv::Point& from,
            const cv::Point& to) -> std::uint64_t
        {
            const bool diagonal =
                from.x != to.x && from.y != to.y;
            const std::uint64_t movement = diagonal
                ? static_cast<std::uint64_t>(options.diagonal_cost)
                : static_cast<std::uint64_t>(options.orthogonal_cost);
            const std::uint64_t proximity = static_cast<std::uint64_t>(
                255U - inflation_map.at<std::uint8_t>(to.y, to.x));
            return movement + proximity * static_cast<std::uint64_t>(
                options.inflation_cost_weight);
        };

    const auto range_cost =
        [&transition_cost](
            const std::vector<cv::Point>& path,
            std::size_t begin,
            std::size_t end) -> std::uint64_t
        {
            std::uint64_t total = 0U;
            for (std::size_t index = begin + 1U; index <= end; ++index)
            {
                const std::uint64_t edge = transition_cost(
                    path[index - 1U],
                    path[index]);
                if (total > std::numeric_limits<std::uint64_t>::max() - edge)
                {
                    return std::numeric_limits<std::uint64_t>::max();
                }
                total += edge;
            }
            return total;
        };

    std::vector<cv::Point> basic_waypoints;
    std::vector<cv::Point> dense_smooth_path;
    basic_waypoints.push_back(raw_path.front());
    dense_smooth_path.push_back(raw_path.front());

    std::size_t current_index = 0U;
    bool smoothing_succeeded = true;

    while (current_index + 1U < raw_path.size())
    {
        std::size_t accepted_index = current_index + 1U;

        for (std::size_t candidate = raw_path.size() - 1U;
             candidate > current_index;
             --candidate)
        {
            if (basic_waypoints.size() >= 2U &&
                headingChangeDegrees(
                    basic_waypoints[basic_waypoints.size() - 2U],
                    raw_path[current_index],
                    raw_path[candidate]) >
                    options.max_waypoint_turn_angle_deg)
            {
                continue;
            }

            if (candidate + 1U < raw_path.size() &&
                headingChangeDegrees(
                    raw_path[current_index],
                    raw_path[candidate],
                    raw_path[candidate + 1U]) >
                    options.max_waypoint_turn_angle_deg)
            {
                continue;
            }

            const std::vector<cv::Point> shortcut = bresenhamsLine(
                raw_path[current_index].x,
                raw_path[current_index].y,
                raw_path[candidate].x,
                raw_path[candidate].y);

            if (!isCollisionFreeRasterPath(
                    basic_collision_map,
                    shortcut))
            {
                continue;
            }

            const std::uint64_t raw_cost = range_cost(
                raw_path,
                current_index,
                candidate);
            const std::uint64_t shortcut_cost = range_cost(
                shortcut,
                0U,
                shortcut.size() - 1U);
            const long double allowed_cost =
                static_cast<long double>(raw_cost) *
                static_cast<long double>(options.smoothing_cost_tolerance);

            if (static_cast<long double>(shortcut_cost) <= allowed_cost)
            {
                accepted_index = candidate;
                break;
            }
        }

        const std::vector<cv::Point> segment = bresenhamsLine(
            raw_path[current_index].x,
            raw_path[current_index].y,
            raw_path[accepted_index].x,
            raw_path[accepted_index].y);

        if (!isCollisionFreeRasterPath(basic_collision_map, segment))
        {
            smoothing_succeeded = false;
            break;
        }

        dense_smooth_path.insert(
            dense_smooth_path.end(),
            segment.begin() + 1,
            segment.end());
        current_index = accepted_index;
        basic_waypoints.push_back(raw_path[current_index]);
    }

    // Defense in depth: validate the complete rasterized result, including
    // diagonal side cells. If a future smoother violates the safety contract,
    // retain the already validated raw path instead of returning an unsafe
    // shortcut or losing an otherwise valid route.
    if (!smoothing_succeeded ||
        dense_smooth_path.empty() ||
        dense_smooth_path.front() != start ||
        dense_smooth_path.back() != goal ||
        !isCollisionFreeRasterPath(
            basic_collision_map,
            dense_smooth_path))
    {
        last_smoothed_waypoints_ = raw_path;
        out_grid_path = std::move(raw_path);
        return true;
    }

    last_smoothed_waypoints_ =
        basic_waypoints;

    out_grid_path =
        std::move(dense_smooth_path);

    return
        !out_grid_path.empty() &&
        out_grid_path.front() == start &&
        out_grid_path.back() == goal;
}


cv::Mat PathPlannerLogic::createCostVisualization(
    const CostMap& cost_map) const
{
    if (cost_map.width <= 0 ||
        cost_map.height <= 0 ||
        cost_map.values.empty())
    {
        return cv::Mat();
    }

    CostValue max_cost = 0U;

    for (const CostValue value :
         cost_map.values)
    {
        if (value <= CostMap::kMaxValidCost)
        {
            max_cost =
                std::max(
                    max_cost,
                    value);
        }
    }

    cv::Mat image(
        cost_map.height,
        cost_map.width,
        CV_8UC1,
        cv::Scalar(0));

    if (max_cost == 0U)
    {
        return image;
    }

    for (int row = 0;
         row < cost_map.height;
         ++row)
    {
        std::uint8_t* dst =
            image.ptr<std::uint8_t>(row);

        const CostValue* src =
            cost_map.values.data()
            + static_cast<std::size_t>(row)
                * static_cast<std::size_t>(
                    cost_map.width);

        for (int col = 0;
             col < cost_map.width;
             ++col)
        {
            const CostValue value =
                src[col];

            if (value <= CostMap::kMaxValidCost)
            {
                const double ratio =
                    static_cast<double>(value)
                    / static_cast<double>(max_cost);

                dst[col] =
                    static_cast<std::uint8_t>(
                        1.0 +
                        254.0 * ratio);
            }
        }
    }

    return image;
}


cv::Mat PathPlannerLogic::createPathVisualization(
    const cv::Mat& inflation_map,
    const std::vector<cv::Point>& grid_path,
    const cv::Point& start,
    const cv::Point& goal) const
{
    if (inflation_map.empty() ||
        inflation_map.type() != CV_8UC1)
    {
        return cv::Mat();
    }

    cv::Mat output;

    cv::cvtColor(
        inflation_map,
        output,
        cv::COLOR_GRAY2BGR);

    // Raw Dijkstra / gradient-descent path: red.
    if (last_raw_path_.size() >= 2)
    {
        for (std::size_t i = 1;
             i < last_raw_path_.size();
             ++i)
        {
            cv::line(
                output,
                last_raw_path_[i - 1],
                last_raw_path_[i],
                cv::Scalar(0, 0, 255),
                1,
                cv::LINE_8);
        }
    }

    // Basic Bresenham-smoothed final path: gray.
    // This is deliberately drawn like the desired reference result.
    if (grid_path.size() >= 2)
    {
        for (std::size_t i = 1;
             i < grid_path.size();
             ++i)
        {
            cv::line(
                output,
                grid_path[i - 1],
                grid_path[i],
                cv::Scalar(128, 128, 128),
                2,
                cv::LINE_AA);
        }
    }

    // Sparse smoothing waypoints: yellow.
    for (const cv::Point& p :
         last_smoothed_waypoints_)
    {
        cv::circle(
            output,
            p,
            3,
            cv::Scalar(0, 255, 255),
            -1,
            cv::LINE_AA);
    }

    // START: green
    cv::circle(
        output,
        start,
        5,
        cv::Scalar(0, 255, 0),
        -1,
        cv::LINE_AA);

    // GOAL: blue
    cv::circle(
        output,
        goal,
        5,
        cv::Scalar(255, 0, 0),
        -1,
        cv::LINE_AA);

    return output;
}


const std::vector<cv::Point>&
PathPlannerLogic::lastRawPath() const noexcept
{
    return last_raw_path_;
}


const std::vector<cv::Point>&
PathPlannerLogic::lastSmoothedWaypoints() const noexcept
{
    return last_smoothed_waypoints_;
}


//=================================================================================================
//=================================================================================================
// 전역 좌표에서 위치가 들어 왔을 때 
//기준이 되는 mother 좌표계 상으로 usv의 위치를 변경하는 함수
//=================================================================================================
//=================================================================================================
#ifndef NEX1_GLOBAL_CORE_ONLY
State PathPlannerLogic::calculateRelativePose(const State& mother, const State& usv) {
    double dx = usv.x - mother.x;
    double dy = usv.y - mother.y;

    // 회전 행렬의 전치 (World -> Mother Local)
    double x_local = dx * std::cos(-mother.th) - dy * std::sin(-mother.th);
    double y_local = dx * std::sin(-mother.th) + dy * std::cos(-mother.th);
    double th_local = usv.th - mother.th;
// 각도 정규화 (-PI ~ PI)
    if (th_local > M_PI) th_local -= 2.0 * M_PI;
    if (th_local < -M_PI) th_local += 2.0 * M_PI;

    // -------------------------------------------------------
    // 2. 상대 속도 (Relative Velocity) 계산
    // -------------------------------------------------------
    // A. 모선의 전역 속도(World Velocity) 계산
    // (입력된 vx, vy가 각 선박의 Body Frame 기준이라고 가정)
    double v_mother_world_x = mother.vx * std::cos(mother.th) - mother.vy * std::sin(mother.th);
    double v_mother_world_y = mother.vx * std::sin(mother.th) + mother.vy * std::cos(mother.th);

    // B. USV의 전역 속도(World Velocity) 계산
    double v_usv_world_x = usv.vx * std::cos(usv.th) - usv.vy * std::sin(usv.th);
    double v_usv_world_y = usv.vx * std::sin(usv.th) + usv.vy * std::cos(usv.th);

    // C. 전역 좌표계 상에서의 속도 차이 (Closing Speed Vector)
    double diff_vx_world = v_usv_world_x - v_mother_world_x;
    double diff_vy_world = v_usv_world_y - v_mother_world_y;

    // D. 속도 차이를 모선 좌표계(Mother Frame)로 투영
    // 모선이 보기에 USV가 x, y축으로 얼마나 빠르게 멀어지거나 다가오는지
    double local_vx = diff_vx_world * std::cos(-mother.th) - diff_vy_world * std::sin(-mother.th);
    double local_vy = diff_vx_world * std::sin(-mother.th) + diff_vy_world * std::cos(-mother.th);

    // E. 상대 각속도
    double local_w = usv.w - mother.w;

    return {x_local, y_local, th_local, local_vx, local_vy, local_w};
}
#endif
//=================================================================================================
//=================================================================================================

//=================================================================================================
//=================================================================================================
//bresenhamsLine
//최단 경로 구할 때 사용하는 함수
//경로점을 현재 위치에서 출발해서 한 점씩 이어보면서, 이은 선이 장애물과 겹치지 않는 곳까지 확인함
//이 함수를 통해 wavefront로 생성되는 경로가 직각으로 생성되는 문제를 해결
//=================================================================================================
//=================================================================================================
std::vector<cv::Point> PathPlannerLogic::bresenhamsLine(int x0, int y0, int x1, int y1) {
    std::vector<cv::Point> points;
    int dx = std::abs(x1 - x0);
    int dy = std::abs(y1 - y0);
    int x = x0;
    int y = y0;
    int sx = (x0 > x1) ? -1 : 1;
    int sy = (y0 > y1) ? -1 : 1;

    if (dx > dy) {
        double err = dx / 2.0;
        while (x != x1) {
            points.push_back(cv::Point(x, y));
            err -= dy;
            if (err < 0) {
                y += sy;
                err += dx;
            }
            x += sx;
        }
    } else {
        double err = dy / 2.0;
        while (y != y1) {
            points.push_back(cv::Point(x, y));
            err -= dx;
            if (err < 0) {
                x += sx;
                err += dy;
            }
            y += sy;
        }
    }
    points.push_back(cv::Point(x, y)); // 마지막 점 추가
    return points;
}

bool PathPlannerLogic::basicBresenhamSmoothing(
    const cv::Mat& collision_map,
    const std::vector<cv::Point>& raw_path,
    std::vector<cv::Point>& out_waypoints,
    std::vector<cv::Point>& out_dense_path,
    double max_turn_angle_deg)
{
    out_waypoints.clear();
    out_dense_path.clear();

    if (collision_map.empty() ||
        collision_map.type() != CV_8UC1 ||
        raw_path.empty() ||
        !std::isfinite(max_turn_angle_deg) ||
        max_turn_angle_deg < 45.0 ||
        max_turn_angle_deg > 180.0)
    {
        return false;
    }

    // This is intentionally the same greedy structure as the first
    // usv_logic Bresenham smoothing implementation.
    out_waypoints.push_back(raw_path[0]);
    out_dense_path.push_back(raw_path[0]);

    std::size_t current_idx = 0;

    while (current_idx < raw_path.size() - 1)
    {
        std::size_t next_valid_idx =
            current_idx + 1;

        // Search backward from the goal-side end and select the farthest
        // raw-path point with a safe line of sight. A blocked nearer candidate
        // does not imply that every farther candidate is blocked because the
        // candidate rays have different headings around obstacle boundaries.
        for (std::size_t i = raw_path.size() - 1;
             i > current_idx;
             --i)
        {
            if (out_waypoints.size() >= 2U &&
                headingChangeDegrees(
                    out_waypoints[out_waypoints.size() - 2U],
                    raw_path[current_idx],
                    raw_path[i]) > max_turn_angle_deg)
            {
                continue;
            }

            // Preserve a feasible departure direction at the candidate. This
            // one-step look-ahead prevents a long shortcut from arriving at a
            // raw-path boundary point that would require an immediate sharp
            // reversal on the next iteration.
            if (i + 1U < raw_path.size() &&
                headingChangeDegrees(
                    raw_path[current_idx],
                    raw_path[i],
                    raw_path[i + 1U]) > max_turn_angle_deg)
            {
                continue;
            }

            const std::vector<cv::Point> line =
                bresenhamsLine(
                    raw_path[current_idx].x,
                    raw_path[current_idx].y,
                    raw_path[i].x,
                    raw_path[i].y);

            if (isCollisionFreeRasterPath(
                    collision_map,
                    line))
            {
                next_valid_idx = i;
                break;
            }
        }

        const std::vector<cv::Point> segment_points =
            bresenhamsLine(
                raw_path[current_idx].x,
                raw_path[current_idx].y,
                raw_path[next_valid_idx].x,
                raw_path[next_valid_idx].y);

        if (segment_points.size() > 1)
        {
            out_dense_path.insert(
                out_dense_path.end(),
                segment_points.begin() + 1,
                segment_points.end());
        }

        current_idx =
            next_valid_idx;

        out_waypoints.push_back(
            raw_path[current_idx]);
    }

    return
        !out_dense_path.empty() &&
        out_dense_path.front() == raw_path.front() &&
        out_dense_path.back() == raw_path.back() &&
        isCollisionFreeRasterPath(
            collision_map,
            out_dense_path);
}



//=================================================================================================
//                                       path planner 함수
// 가장 핵심이 되는 함수
//=================================================================================================
//=================================================================================================

#ifndef NEX1_GLOBAL_CORE_ONLY
bool PathPlannerLogic::planPath(const State& mother, 
                                const State& usv, 
                                const std::vector<Obstacle>& obstacles, 
                                const std::pair<double, double>& goal_local,
                                cv::Mat& output_img, 
                                std::vector<std::pair<double, double>>& out_global_path, 
                                std::vector<std::pair<int, int>>& out_grid_path) {
    
    // 1. 멤버 변수 최신화
    mother_ship_ = mother;
    usv_ = usv;

    // 2. 출력 벡터 초기화
    out_global_path.clear();
    out_grid_path.clear();

    // 3. 맵 크기 및 좌표 설정
    roi_length_meter_ = mother_params_.length * 7.0; //모선의 길이의 7배로 지도 생성. 지도가 작을 경우 지도 생성이 잘 안될 수 있어서 일단 크게, parameter
    int roi_length_pixel = std::round(roi_length_meter_ / pixel2meter_);
    map_size_ = roi_length_pixel;
    map_center_ = std::round(map_size_ / 2);

    // 목적지 좌표 변환 (Local Meter -> Pixel)
    int docking_enter_x_pixel = std::round(goal_local.first / pixel2meter_) + map_center_;
    int docking_enter_y_pixel = std::round(goal_local.second / pixel2meter_) + map_center_;

    // 4. 이미지 메모리 할당
    cv::Mat obstacle_image = cv::Mat::zeros(map_size_, map_size_, CV_8UC1);
    cv::Mat cost_image = cv::Mat::zeros(map_size_, map_size_, CV_8UC1);
    cv::Mat path_image = cv::Mat::zeros(map_size_, map_size_, CV_8UC1);
    output_img = cv::Mat::zeros(map_size_, map_size_, CV_8UC3);


    // 5. USV 현재 위치 (Global -> Local -> Pixel)
    State usv_rel = calculateRelativePose(mother, usv);
    int cur_x = std::round(usv_rel.x / pixel2meter_) + map_center_;
    int cur_y = std::round(usv_rel.y / pixel2meter_) + map_center_;

    // 6. 장애물 그리기 (모선) - 기존 로직 유지
    int ms_len_half_pix = std::round((mother_params_.length / 2.0) / pixel2meter_);
    int ms_wid_half_pix = std::round((mother_params_.width / 2.0) / pixel2meter_);
    
    cv::rectangle(obstacle_image, 
                  cv::Point(map_center_ - ms_len_half_pix, map_center_ - ms_wid_half_pix),
                  cv::Point(map_size_ - 1, map_center_ + ms_wid_half_pix), 
                  cv::Scalar(255), -1);

    // ==============================================================================
    // 외부 입력 장애물(Obstacles) 그리기
    // Global 좌표계의 장애물을 Mother Local 좌표계로 변환 후 Pixel로 투영
    // ==============================================================================
    for (const auto& obs : obstacles) {
        // 장애물의 로컬 좌표(장애물 중심 기준)에서 4개 코너 정의
        double half_l = obs.length / 2.0;
        double half_w = obs.width / 2.0;

        // 4개의 코너 점 (Top-Left, Bottom-Left, Bottom-Right, Top-Right 순서 등)
        // Global 회전(theta)을 고려해야 하므로 각 코너를 Global로 먼저 변환합니다.
        double corners_x[4] = { half_l, -half_l, -half_l,  half_l};
        double corners_y[4] = { half_w,  half_w, -half_w, -half_w};

        std::vector<cv::Point> poly_points;

        for (int k = 0; k < 4; k++) {
            // A. 장애물 중심 기준 회전 (Global Orientation)
            double gx_rel = corners_x[k] * std::cos(obs.theta) - corners_y[k] * std::sin(obs.theta);
            double gy_rel = corners_x[k] * std::sin(obs.theta) + corners_y[k] * std::cos(obs.theta);

            // B. Global 좌표계상 위치
            double gx = obs.x + gx_rel;
            double gy = obs.y + gy_rel;

            // C. Global -> Mother Local 좌표 변환
            double dx = gx - mother.x;
            double dy = gy - mother.y;

            // 모선의 헤딩(-mother.th)만큼 역회전
            double local_x = dx * std::cos(-mother.th) - dy * std::sin(-mother.th);
            double local_y = dx * std::sin(-mother.th) + dy * std::cos(-mother.th);

            // D. Local Meter -> Map Pixel 변환
            int px = std::round(local_x / pixel2meter_) + map_center_;
            int py = std::round(local_y / pixel2meter_) + map_center_;

            // std::cout<<"px="<<px<<" py="<<py<<std::endl;

            poly_points.push_back(cv::Point(px, py));
        }

        // 폴리곤 채우기 (회전된 사각형 그리기)
        // 맵 범위 밖으로 나가는 경우 OpenCV가 알아서 클리핑해줍니다.
        cv::fillConvexPoly(obstacle_image, poly_points, cv::Scalar(255));
    }
    // ==============================================================================

    // ==============================================================================
    // [수정됨] 7. Cost Inflation (Dynamic Adjustment)
    // 원본 Python 로직: USV가 현재 장애물 영역(Inflation 포함) 안에 있다면,
    // obstacle_bnd(확장 범위)를 줄여가며 재계산하여 탈출 경로를 확보함.
    // ==============================================================================
    
    // A. 원본(Raw) 장애물 맵 백업
    cv::Mat src_obstacle_image = obstacle_image.clone();
    obstacle_bnd_ = 7; // 매 계획 주기마다 초기화

    // B. 동적 조절 루프
    while (true) {
        // 1. 맵 초기화 (원본 상태로 복구)
        obstacle_image = src_obstacle_image.clone();

        // 2. Inflation 수행
        cv::Mat gray_obs = obstacle_image.clone();
        for (int step = 1; step < obstacle_bnd_; step++) {
            cv::Mat dilated;
            // 3x3 커널로 팽창
            cv::dilate(gray_obs, dilated, cv::Mat(), cv::Point(-1, -1), 1);

            // 엣지(새로 확장된 영역) 추출
            cv::Mat diff;
            cv::subtract(dilated, gray_obs, diff);

            // step이 0일 때 255, step이 obstacle_bnd_일 때 0이 되는 비례식
            uchar cost_val = (uchar)(255 * (obstacle_bnd_ + 1 - step) / obstacle_bnd_);

            for(int y=0; y<map_size_; y++){
                for(int x=0; x<map_size_; x++){
                    // 새로 확장된 영역(diff > 0)이고, 아직 빈 공간(obstacle == 0)인 경우
                    if(diff.at<uchar>(y, x) > 0 && obstacle_image.at<uchar>(y, x) == 0){
                        obstacle_image.at<uchar>(y, x) = cost_val;
                    }
                }
            }
            gray_obs = dilated.clone();
        }

        // 3. 현재 위치 검사 (USV가 안전한 곳에 있는지)
        // 맵 밖이면 체크 불가능하므로 루프 종료
        if (cur_x < 0 || cur_x >= map_size_ || cur_y < 0 || cur_y >= map_size_) break;

        // 현재 위치의 값이 0(안전)이면 통과 -> 루프 종료
        if (obstacle_image.at<uchar>(cur_y, cur_x) == 0) {
            break;
        }

        // 4. 안전하지 않다면 반경을 줄임
        obstacle_bnd_--;

        // 더 이상 줄일 수 없으면 포기하고 루프 종료 (경로 생성 실패로 이어질 가능성 높음)
        if (obstacle_bnd_ < 0) {
            // std::cout << "Failed to free USV from obstacle." << std::endl;
            break;
        }
    }
    // ==============================================================================

    // 8. Wavefront (BFS) - Cost Map 생성
    if (docking_enter_x_pixel < 0 || docking_enter_x_pixel >= map_size_ || 
        docking_enter_y_pixel < 0 || docking_enter_y_pixel >= map_size_) {
        // std::cout << "Goal is out of map" << std::endl;
        return false;
    }

    std::deque<cv::Point> q;
    q.push_back(cv::Point(docking_enter_x_pixel, docking_enter_y_pixel));
    cost_image.at<uchar>(docking_enter_y_pixel, docking_enter_x_pixel) = 1;

    int dx[] = {-1, 1, 0, 0};
    int dy[] = {0, 0, -1, 1};

    while (!q.empty()) {
        cv::Point cp = q.front();
        q.pop_front();
        int current_cost = cost_image.at<uchar>(cp.y, cp.x);

        for (int i = 0; i < 4; i++) {
            int nx = cp.x + dx[i];
            int ny = cp.y + dy[i];

            if (nx >= 0 && nx < map_size_ && ny >= 0 && ny < map_size_) {
                if (cost_image.at<uchar>(ny, nx) == 0 && obstacle_image.at<uchar>(ny, nx) == 0) {
                    int new_cost = current_cost + 1;
                    if(new_cost > 255) new_cost = 255;
                    cost_image.at<uchar>(ny, nx) = (uchar)new_cost;
                    q.push_back(cv::Point(nx, ny));
                }
            }
        }
    }

    // 9. Path Generation (Gradient Descent) - Raw Path 생성
    if (cur_x < 0 || cur_x >= map_size_ || cur_y < 0 || cur_y >= map_size_) return false;
    if (cost_image.at<uchar>(cur_y, cur_x) == 0) return false;

    std::vector<cv::Point> raw_path;
    int px = cur_x;
    int py = cur_y;
    raw_path.push_back(cv::Point(px, py));

    while (cost_image.at<uchar>(py, px) > 1) {
        // ... (Gradient Descent 로직 기존과 동일) ...
        int min_val = cost_image.at<uchar>(py, px);
        int next_x = px, next_y = py;

        for (int i = -1; i <= 1; i++) {
            for (int j = -1; j <= 1; j++) {
                if (i == 0 && j == 0) continue;
                int nx = px + j;
                int ny = py + i;
                if (nx >= 0 && nx < map_size_ && ny >= 0 && ny < map_size_) {
                    uchar node_cost = cost_image.at<uchar>(ny, nx);
                    if (obstacle_image.at<uchar>(ny, nx) == 0 && node_cost < min_val && node_cost > 0) {
                        min_val = node_cost;
                        next_x = nx;
                        next_y = ny;
                    }
                }
            }
        }
        if (next_x == px && next_y == py) break;
        px = next_x;
        py = next_y;
        raw_path.push_back(cv::Point(px, py));
        // path_image.at<uchar>(py, px) = 200; // raw path 시각화는 생략하거나 흐리게 표시
    }

    // =================================================================================
    // 10. Path Smoothing using Bresenham's Algorithm
    // =================================================================================
    std::vector<cv::Point> shortest_path;      // 웨이포인트 (Sparse: 점과 점 사이가 멈)
    std::vector<cv::Point> dense_smooth_path;  // 전체 경로 (Dense: 직선상의 모든 점 포함) [추가됨]
    
    if (raw_path.empty()) {
        return false;
    }

    // 시작점 추가
    shortest_path.push_back(raw_path[0]);
    dense_smooth_path.push_back(raw_path[0]); // [추가됨]

    size_t current_idx = 0;

    // Greedy Smoothing
    while (current_idx < raw_path.size() - 1) {
        size_t next_valid_idx = current_idx + 1;

        // 1. 현재 점에서 갈 수 있는 가장 먼 점(next_valid_idx) 탐색
        for (size_t i = current_idx + 1; i < raw_path.size(); i++) {
            // 두 점 사이를 잇는 직선 픽셀들 생성 (충돌 체크용)
            std::vector<cv::Point> line = bresenhamsLine(
                raw_path[current_idx].x, raw_path[current_idx].y,
                raw_path[i].x, raw_path[i].y
            );

            // 직선상에 장애물이 있는지 확인
            bool collision = false;
            for (const auto& pt : line) {
                if (pt.x < 0 || pt.x >= map_size_ || pt.y < 0 || pt.y >= map_size_) {
                    collision = true; break;
                }
                if (obstacle_image.at<uchar>(pt.y, pt.x) > 0) {
                    collision = true; break;
                }
            }

            if (!collision) {
                next_valid_idx = i; // 더 멀리 갈 수 있음 -> 갱신
            } else {
                break; // 막힘 -> 탐색 중단
            }
        }
        
        // 2. [추가됨] 확정된 구간(current -> next)의 모든 픽셀을 dense_smooth_path에 추가
        // 다시 bresenhamsLine을 호출하여 실제 이동 경로 픽셀을 얻음
        std::vector<cv::Point> segment_points = bresenhamsLine(
            raw_path[current_idx].x, raw_path[current_idx].y,
            raw_path[next_valid_idx].x, raw_path[next_valid_idx].y
        );

        // segment의 첫 점은 이미 dense_smooth_path의 끝 점과 같으므로 제외하고 추가 (중복 방지)
        if (segment_points.size() > 1) {
            dense_smooth_path.insert(dense_smooth_path.end(), segment_points.begin() + 1, segment_points.end());
        }

        // 3. 다음 인덱스로 이동 및 웨이포인트 저장
        current_idx = next_valid_idx;
        shortest_path.push_back(raw_path[current_idx]);
    }
    // =================================================================================

    //==================================================================================
    //==================================================================================
    // 
    // 11. 데이터 변환 및 결과 저장 
    // 결과 path 출력할 때 꺽이는 주요 경로점만 출력하거나, 전체 최단 경로를 출력하도록 하는 부분
    // 주요 경로점만 출력: shortest_path로 
    // 전체 경로를 출력: dense_smooth_path로
    //==================================================================================
    for (const auto& pt : dense_smooth_path) { // <- hear
        // (1) Grid Path
        out_grid_path.push_back({pt.x, pt.y});

        // (2) Global Path (Pixel -> Local -> Global)
        double dx_m = (pt.x - map_center_) * pixel2meter_;
        double dy_m = (pt.y - map_center_) * pixel2meter_;

        double gx = dx_m * std::cos(mother.th) - dy_m * std::sin(mother.th) + mother.x;
        double gy = dx_m * std::sin(mother.th) + dy_m * std::cos(mother.th) + mother.y;
        
        out_global_path.push_back({gx, gy});
    }

    // 12. 디버깅 이미지 병합
    std::vector<cv::Mat> channels;
    channels.push_back(cost_image);     // B
    channels.push_back(path_image);     // G (비워두거나 raw path 넣기)
    channels.push_back(obstacle_image); // R
    cv::merge(channels, output_img);

    // [수정] 최종 Smooth 경로를 초록색 선으로 그리기
    if (shortest_path.size() >= 2) {
        for (size_t i = 0; i < shortest_path.size() - 1; ++i) {
            cv::line(output_img, shortest_path[i], shortest_path[i+1], cv::Scalar(0, 0, 255), 1, cv::LINE_8);
        }
    }
    
    // 웨이포인트 점 찍기
    for(const auto& pt : shortest_path) {
        cv::circle(output_img, pt, 1, cv::Scalar(0, 255, 0), -1);
    }
    
    cv::circle(output_img, cv::Point(docking_enter_x_pixel, docking_enter_y_pixel), 1, cv::Scalar(255, 255, 0), -1);

    return true;
}


//====================================================================================================
//모션 제어 입력 생성하는 부분
//path planning 목적에 포함하지 않으나, 모의실험 시 간단한 움직임을 생성해서 이동 중 성능을 확인하기 위해 추가된 부분임
//실제 사용하지 않음
//추후 알고리즘 안정화 되면 삭제 필요
//====================================================================================================
Cmd PathPlannerLogic::computeControl(const std::vector<std::pair<double, double>>& path) {
    if (path.empty()) return {0.0, 0.0, 0.0};
    
    // Look-ahead distance 설정
    size_t forward_length = 1;
    std::pair<double, double> goal;
    if (path.size() > forward_length) goal = path[forward_length];
    else goal = path.back();

    // DOB Feedback Linearization Variables
    double ex = goal.first - usv_.x;
    double ey = goal.second - usv_.y;

    double diff_ex = goal.first - mother_ship_.x;
    double diff_ey = goal.second - mother_ship_.y;
    double psi = std::atan2(diff_ey, diff_ex);
    double dist_goal_mo = std::sqrt(diff_ex*diff_ex + diff_ey*diff_ey);

    double gx_dot = mother_ship_.vx * std::cos(mother_ship_.th) - dist_goal_mo * std::sin(mother_ship_.th + psi) * mother_ship_.w;
    double gy_dot = mother_ship_.vx * std::sin(mother_ship_.th) + dist_goal_mo * std::cos(mother_ship_.th + psi) * mother_ship_.w;

    double v_cur = usv_.vx; 
    double vx_global = usv_.vx * std::cos(usv_.th) - usv_.vy * std::sin(usv_.th);
    double vy_global = usv_.vx * std::sin(usv_.th) + usv_.vy * std::cos(usv_.th);

    // Disturbance Observer
    double Wx_pre = vx_global - v_cur * std::cos(usv_.th);
    double Wy_pre = vy_global - v_cur * std::sin(usv_.th);
    double alpha = 0.1;
    Wx_ += alpha * (Wx_pre - Wx_);
    Wy_ += alpha * (Wy_pre - Wy_);

    // Gains
    double kv = 2.4;
    double kw = 1.6;

    double X = gx_dot + kv * ex - Wx_;
    double Y = gy_dot + kv * ey - Wy_;

    double des_th = std::atan2(Y, X);
    double eth = des_th - usv_.th;

    // Angle Normalization
    if (eth > M_PI) eth -= 2.0 * M_PI;
    if (eth < -M_PI) eth += 2.0 * M_PI;

    double v_pre = X * std::cos(usv_.th) + Y * std::sin(usv_.th);
    double v_out = v_pre * std::cos(M_PI / 2.0 * std::tanh(eth));
    double w_out = kw * eth;

    // Saturation
    if (v_out > 1.0) v_out = 1.0;
    if (v_out < -1.0) v_out = -1.0;

    return {v_out, 0.0, w_out};
}
//====================================================================================================
//====================================================================================================



//====================================================================================================
// generateGuidingObstacles
// goal 위치를 채널 내부에 두는 ㄷ자형 유도용 가상 장애물 3개를 생성한다.
//
// 채널 구조 (모선 로컬 프레임, 개구부가 -x = 선미 방향):
//
//   +x (선수) →
//   [upper arm ←  front_length → goal(●) ← back_length →][back wall]
//                               goal(●)                              ← -x 방향으로 개방
//   [lower arm ===========================================================]
//
//   front_length : 개구부(-x쪽)에서 goal까지의 길이 → 클수록 goal이 채널 깊숙이 위치
//   back_length  : goal에서 뒷벽(+x쪽)까지의 길이
//====================================================================================================
std::vector<Obstacle> PathPlannerLogic::generateGuidingObstacles(
    const std::pair<double, double>& goal_local,
    const State& mother,
    double channel_width,
    double front_length,
    double back_length,
    int    obstacle_bnd)
{
    double gx = goal_local.first;
    double gy = goal_local.second;

    int    b              = std::max(obstacle_bnd, 1);
    double p              = pixel2meter_;
    double wall_thickness = p;                          // 1 픽셀 두께
    double inflation_m    = b * p;

    // y방향: 벽 내면이 inflation 후 channel_width/2 위치에 오도록 바깥으로 배치
    double channel_half_width = channel_width * 0.5 + inflation_m;

    // x방향: goal이 x방향 벽의 inflation 안으로 들어가지 않으려면
    //   front_length > inflation_m + wall_thickness (개구부 쪽 팔 끝 inflation)
    //   back_length  > inflation_m + wall_thickness (뒷벽 inflation)
    double min_depth = inflation_m + wall_thickness;
    front_length = std::max(front_length, min_depth);
    back_length  = std::max(back_length,  min_depth);

    // 전체 팔 길이 = 개구부 앞(front) + 목적지 뒤(back)
    double arm_length = front_length + back_length;

    // 팔 중심 x = gx - front_length + arm_length/2 = gx + (back_length - front_length)/2
    double arm_center_x = gx + (back_length - front_length) * 0.5;

    struct LocalRect { double lx, ly, length, width; };
    std::vector<LocalRect> parts = {
        // 뒷벽 (back wall): goal 기준 +x (bow) 쪽 끝
        { gx + back_length + wall_thickness * 0.5,
          gy,
          wall_thickness,
          2.0 * (channel_half_width + wall_thickness) },
        // 상단 팔 (upper arm): +y 쪽 가로 벽
        { arm_center_x,
          gy + channel_half_width + wall_thickness * 0.5,
          arm_length,
          wall_thickness },
        // 하단 팔 (lower arm): -y 쪽 가로 벽
        { arm_center_x,
          gy - channel_half_width - wall_thickness * 0.5,
          arm_length,
          wall_thickness },
    };

    // 모선 로컬 -> 글로벌 좌표 변환 후 Obstacle 구성
    std::vector<Obstacle> result;
    result.reserve(parts.size());

    double cos_th = std::cos(mother.th);
    double sin_th = std::sin(mother.th);

    for (const auto& p : parts) {
        Obstacle obs;
        obs.x     =  p.lx * cos_th - p.ly * sin_th + mother.x;
        obs.y     =  p.lx * sin_th + p.ly * cos_th + mother.y;
        obs.theta =  mother.th;   // 모선과 동일 방향으로 정렬
        obs.v     =  0.0;
        obs.w     =  0.0;
        obs.length = p.length;
        obs.width  = p.width;
        result.push_back(obs);
    }
    return result;
}
#endif
//====================================================================================================

} // namespace usv_planner
