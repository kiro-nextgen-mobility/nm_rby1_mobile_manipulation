#include "global_path_planner.hpp"

#include "usv_logic.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <iomanip>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace
{
using Clock = std::chrono::steady_clock;

double elapsedMilliseconds(
    const Clock::time_point& begin,
    const Clock::time_point& end) noexcept
{
    return std::chrono::duration<double, std::milli>(end - begin).count();
}

bool isInside(const cv::Point& point, const cv::Mat& map) noexcept
{
    return point.x >= 0 &&
           point.y >= 0 &&
           point.x < map.cols &&
           point.y < map.rows;
}

bool isTraversable(
    const cv::Mat& map,
    const cv::Point& point,
    std::uint8_t threshold) noexcept
{
    return isInside(point, map) &&
           map.at<std::uint8_t>(point.y, point.x) >= threshold;
}

bool isRasterSegmentTraversable(
    const cv::Mat& map,
    const cv::Point& start,
    const cv::Point& goal,
    std::uint8_t threshold)
{
    if (!isTraversable(map, start, threshold) ||
        !isTraversable(map, goal, threshold))
    {
        return false;
    }

    cv::LineIterator iterator(map, start, goal, 8);
    cv::Point previous = iterator.pos();

    for (int index = 0; index < iterator.count; ++index, ++iterator)
    {
        const cv::Point current = iterator.pos();
        if (!isTraversable(map, current, threshold))
        {
            return false;
        }

        const int dx = current.x - previous.x;
        const int dy = current.y - previous.y;
        if (dx != 0 && dy != 0)
        {
            if (!isTraversable(
                    map,
                    cv::Point(current.x, previous.y),
                    threshold) ||
                !isTraversable(
                    map,
                    cv::Point(previous.x, current.y),
                    threshold))
            {
                return false;
            }
        }

        previous = current;
    }

    return true;
}

std::optional<cv::Point> findNearestTraversableCell(
    const cv::Mat& map,
    const cv::Point& requested,
    std::uint8_t threshold,
    double maximum_distance_cells)
{
    const int radius = static_cast<int>(
        std::ceil(maximum_distance_cells));
    double best_distance_squared =
        std::numeric_limits<double>::infinity();
    cv::Point best;

    for (int row = std::max(0, requested.y - radius);
         row <= std::min(map.rows - 1, requested.y + radius);
         ++row)
    {
        for (int col = std::max(0, requested.x - radius);
             col <= std::min(map.cols - 1, requested.x + radius);
             ++col)
        {
            const cv::Point candidate(col, row);
            if (!isTraversable(map, candidate, threshold))
            {
                continue;
            }

            const double dx = static_cast<double>(col - requested.x);
            const double dy = static_cast<double>(row - requested.y);
            const double distance_squared = dx * dx + dy * dy;

            if (distance_squared <=
                    maximum_distance_cells * maximum_distance_cells &&
                distance_squared < best_distance_squared)
            {
                best_distance_squared = distance_squared;
                best = candidate;
            }
        }
    }

    if (!std::isfinite(best_distance_squared))
    {
        return std::nullopt;
    }
    return best;
}
}  // namespace

struct GlobalPathPlanner::Impl
{
    usv_planner::PathPlannerLogic path_logic;
    cv::Mat obstacle_clearance_m;
};

const char* toString(GlobalPlannerStatus status) noexcept
{
    switch (status)
    {
        case GlobalPlannerStatus::kSuccess:
            return "success";
        case GlobalPlannerStatus::kInvalidConfiguration:
            return "invalid_configuration";
        case GlobalPlannerStatus::kMapPreparationFailed:
            return "map_preparation_failed";
        case GlobalPlannerStatus::kMapNotReady:
            return "map_not_ready";
        case GlobalPlannerStatus::kStartOutsideMap:
            return "start_outside_map";
        case GlobalPlannerStatus::kGoalOutsideMap:
            return "goal_outside_map";
        case GlobalPlannerStatus::kStartNotTraversable:
            return "start_not_traversable";
        case GlobalPlannerStatus::kGoalNotTraversable:
            return "goal_not_traversable";
        case GlobalPlannerStatus::kStartRelocationFailed:
            return "start_relocation_failed";
        case GlobalPlannerStatus::kGoalRelocationFailed:
            return "goal_relocation_failed";
        case GlobalPlannerStatus::kNoPath:
            return "no_path";
        case GlobalPlannerStatus::kTurnRadiusInfeasible:
            return "turn_radius_infeasible";
        case GlobalPlannerStatus::kPlanningFailed:
            return "planning_failed";
    }

    return "unknown";
}

const char* toString(EndpointSafetyPolicy policy) noexcept
{
    switch (policy)
    {
        case EndpointSafetyPolicy::kReject:
            return "reject";
        case EndpointSafetyPolicy::kRelocateToNearestTraversable:
            return "relocate_to_nearest_traversable";
    }
    return "unknown";
}

GlobalPlannerConfig makeJinhaeRecommendedConfig()
{
    GlobalPlannerConfig config;
    // 16 m/cell
    config.resize_scale = 1.0 / 8.0; // 8 m/cell= 1.0 / 4.0
    config.inflation_radius_m = 100.0;
    config.minimum_clearance_m = 100.0;
    config.max_waypoint_turn_angle_deg = 60.0;
    config.endpoint_safety_policy = EndpointSafetyPolicy::kReject;
    return config;
}

GlobalPlannerConfig makeJinhaeClearanceCostConfig(
    double minimum_clearance_m)
{
    GlobalPlannerConfig config = makeJinhaeRecommendedConfig();
    config.minimum_clearance_m = minimum_clearance_m;
    return config;
}

bool MapPreparationResult::success() const noexcept
{
    return status == GlobalPlannerStatus::kSuccess;
}

bool GlobalPlanResult::success() const noexcept
{
    return status == GlobalPlannerStatus::kSuccess;
}

bool TurnFeasibilityMetrics::feasible() const noexcept
{
    return !enabled ||
           (geometric_infeasible_turn_count == 0U &&
            clearance_infeasible_turn_count == 0U);
}

bool GlobalCostMap::isInside(int row, int col) const noexcept
{
    return row >= 0 && col >= 0 && row < height && col < width;
}

const GlobalCostValue& GlobalCostMap::at(int row, int col) const
{
    if (!isInside(row, col))
    {
        throw std::out_of_range("GlobalCostMap index is outside the map");
    }

    return values.at(
        static_cast<std::size_t>(row) * static_cast<std::size_t>(width) +
        static_cast<std::size_t>(col));
}

std::size_t GlobalCostMap::cellCount() const noexcept
{
    return values.size();
}

std::size_t GlobalCostMap::memoryBytes() const noexcept
{
    return values.size() * sizeof(GlobalCostValue);
}

GlobalPathPlanner::GlobalPathPlanner(GlobalPlannerConfig config)
    : config_(std::move(config)),
      impl_(std::make_unique<Impl>())
{
}

GlobalPathPlanner::~GlobalPathPlanner() = default;

GlobalPathPlanner::GlobalPathPlanner(GlobalPathPlanner&&) noexcept = default;

GlobalPathPlanner& GlobalPathPlanner::operator=(
    GlobalPathPlanner&&) noexcept = default;

MapPreparationResult GlobalPathPlanner::loadMap(
    const std::filesystem::path& pgm_path,
    const std::filesystem::path& json_path)
{
    MapPreparationResult result;

    const std::string validation_error = validateConfig();
    if (!validation_error.empty())
    {
        result.status = GlobalPlannerStatus::kInvalidConfiguration;
        result.message = validation_error;
        return result;
    }

    try
    {
        const Clock::time_point load_begin = Clock::now();
        LoadedMap source = MapLoader::load(pgm_path, json_path);
        const Clock::time_point load_end = Clock::now();

        LoadedMap planning =
            MapLoader::resizeMap(source, config_.resize_scale);
        const Clock::time_point resize_end = Clock::now();

        LoadedMap inflation =
            MapLoader::inflateMap(planning, config_.inflation_radius_m);
        const Clock::time_point inflation_end = Clock::now();

        cv::Mat obstacle_mask;
        cv::compare(
            planning.occupancy,
            cv::Scalar(planning.info.pixel_legend.occupied),
            obstacle_mask,
            cv::CMP_EQ);

        cv::Mat distance_input;
        cv::bitwise_not(obstacle_mask, distance_input);

        cv::Mat obstacle_clearance_m;
        cv::distanceTransform(
            distance_input,
            obstacle_clearance_m,
            cv::DIST_L2,
            cv::DIST_MASK_PRECISE,
            CV_32F);

        obstacle_clearance_m *=
            static_cast<float>(planning.info.resolution_m);

        // Keep clearance preference and hard safety as separate concepts.
        // The grayscale inflation map supplies the soft distance cost. This
        // effective map blocks occupied/unknown cells and the explicit metric
        // clearance floor before the search engine sees the map.
        LoadedMap navigation = inflation;
        navigation.occupancy = inflation.occupancy.clone();

        cv::Mat free_mask;
        cv::compare(
            planning.occupancy,
            cv::Scalar(planning.info.pixel_legend.free),
            free_mask,
            cv::CMP_EQ);

        cv::Mat non_free_mask;
        cv::bitwise_not(free_mask, non_free_mask);
        navigation.occupancy.setTo(cv::Scalar(0), non_free_mask);

        if (config_.minimum_clearance_m > 0.0)
        {
            cv::Mat below_clearance_mask;
            cv::compare(
                obstacle_clearance_m,
                cv::Scalar(config_.minimum_clearance_m),
                below_clearance_mask,
                cv::CMP_LT);
            navigation.occupancy.setTo(
                cv::Scalar(0),
                below_clearance_mask);
        }

        result.load_time_ms = elapsedMilliseconds(load_begin, load_end);
        result.resize_time_ms = elapsedMilliseconds(load_end, resize_end);
        result.inflation_time_ms =
            elapsedMilliseconds(resize_end, inflation_end);

        result.source_width = source.occupancy.cols;
        result.source_height = source.occupancy.rows;
        result.planning_width = planning.occupancy.cols;
        result.planning_height = planning.occupancy.rows;
        result.planning_resolution_m = planning.info.resolution_m;

        // Commit only after every preparation stage succeeds.
        source_map_ = std::move(source);
        planning_map_ = std::move(planning);
        inflation_map_ = std::move(inflation);
        navigation_map_ = std::move(navigation);
        static_navigation_ = navigation_map_.occupancy.clone();
        impl_->obstacle_clearance_m = std::move(obstacle_clearance_m);
        map_ready_ = true;

        result.status = GlobalPlannerStatus::kSuccess;
        result.message = "map prepared";
    }
    catch (const std::exception& error)
    {
        result.status = GlobalPlannerStatus::kMapPreparationFailed;
        result.message = error.what();
    }

    return result;
}

GlobalPlanResult GlobalPathPlanner::plan(
    const GlobalPlanRequest& request)
{
    GlobalPlanResult result;
    result.requested_start = request.start;
    result.requested_goal = request.goal;
    result.start = request.start;
    result.goal = request.goal;

    const std::string validation_error = validateConfig();
    if (!validation_error.empty())
    {
        result.status = GlobalPlannerStatus::kInvalidConfiguration;
        result.message = validation_error;
        return result;
    }

    if (!map_ready_ || navigation_map_.occupancy.empty())
    {
        result.status = GlobalPlannerStatus::kMapNotReady;
        result.message = "loadMap() must succeed before plan()";
        return result;
    }

    if (!isInside(request.start, inflation_map_.occupancy))
    {
        result.status = GlobalPlannerStatus::kStartOutsideMap;
        result.message = "start grid cell is outside the planning map";
        return result;
    }

    if (!isInside(request.goal, inflation_map_.occupancy))
    {
        result.status = GlobalPlannerStatus::kGoalOutsideMap;
        result.message = "goal grid cell is outside the planning map";
        return result;
    }

    if (!isTraversable(
            navigation_map_.occupancy,
            result.start,
            1U))
    {
        if (config_.endpoint_safety_policy == EndpointSafetyPolicy::kReject)
        {
            result.status = GlobalPlannerStatus::kStartNotTraversable;
            result.message =
                "start grid cell is occupied, unknown, or below the minimum clearance";
            return result;
        }

        const double maximum_distance_cells =
            config_.max_endpoint_relocation_m /
            planning_map_.info.resolution_m;
        const std::optional<cv::Point> relocated =
            findNearestTraversableCell(
                navigation_map_.occupancy,
                result.start,
                1U,
                maximum_distance_cells);

        if (!relocated)
        {
            result.status = GlobalPlannerStatus::kStartRelocationFailed;
            result.message =
                "no traversable start cell was found within relocation limit";
            return result;
        }

        result.start = *relocated;
        result.start_relocated = true;
        result.start_relocation_m = std::hypot(
            static_cast<double>(result.start.x - request.start.x),
            static_cast<double>(result.start.y - request.start.y)) *
            planning_map_.info.resolution_m;
    }

    if (!isTraversable(
            navigation_map_.occupancy,
            result.goal,
            1U))
    {
        if (config_.endpoint_safety_policy == EndpointSafetyPolicy::kReject)
        {
            result.status = GlobalPlannerStatus::kGoalNotTraversable;
            result.message =
                "goal grid cell is occupied, unknown, or below the minimum clearance";
            return result;
        }

        const double maximum_distance_cells =
            config_.max_endpoint_relocation_m /
            planning_map_.info.resolution_m;
        const std::optional<cv::Point> relocated =
            findNearestTraversableCell(
                navigation_map_.occupancy,
                result.goal,
                1U,
                maximum_distance_cells);

        if (!relocated)
        {
            result.status = GlobalPlannerStatus::kGoalRelocationFailed;
            result.message =
                "no traversable goal cell was found within relocation limit";
            return result;
        }

        result.goal = *relocated;
        result.goal_relocated = true;
        result.goal_relocation_m = std::hypot(
            static_cast<double>(result.goal.x - request.goal.x),
            static_cast<double>(result.goal.y - request.goal.y)) *
            planning_map_.info.resolution_m;
    }

    try
    {
        usv_planner::GridPlanOptions options;
        options.orthogonal_cost = config_.orthogonal_cost;
        options.diagonal_cost = config_.diagonal_cost;
        options.inflation_cost_weight = config_.inflation_cost_weight;
        options.min_traversable_value = 1U;
        options.allow_diagonal = config_.allow_diagonal;
        options.smooth_path = config_.smooth_path && !request.skip_default_smoothing;
        options.smoothing_cost_tolerance =
            config_.smoothing_cost_tolerance;
        options.max_waypoint_turn_angle_deg =
            config_.max_waypoint_turn_angle_deg;

        const Clock::time_point planning_begin = Clock::now();

        usv_planner::CostMap engine_cost_map;

        const bool generated = impl_->path_logic.planOnInflationMap(
            navigation_map_.occupancy,
            result.start,
            result.goal,
            engine_cost_map,
            result.grid_path,
            options);

        const Clock::time_point planning_end = Clock::now();
        result.planning_time_ms =
            elapsedMilliseconds(planning_begin, planning_end);

        result.cost_map.width = engine_cost_map.width;
        result.cost_map.height = engine_cost_map.height;
        result.cost_map.values = std::move(engine_cost_map.values);

        if (!generated)
        {
            result.status = GlobalPlannerStatus::kNoPath;
            result.message = "no traversable path was found";
            return result;
        }

        result.raw_grid_path = impl_->path_logic.lastRawPath();
        result.waypoint_grid_path =
            impl_->path_logic.lastSmoothedWaypoints();

        result.waypoint_wgs84_path.reserve(
            result.waypoint_grid_path.size());

        for (const cv::Point& point : result.waypoint_grid_path)
        {
            result.waypoint_wgs84_path.push_back(
                MapLoader::cellToWgs84(
                    point.y,
                    point.x,
                    planning_map_.info));
        }

        result.wgs84_path.reserve(result.grid_path.size());
        for (const cv::Point& point : result.grid_path)
        {
            result.wgs84_path.push_back(
                MapLoader::cellToWgs84(
                    point.y,
                    point.x,
                    planning_map_.info));
        }

        result.raw_quality = evaluatePathQuality(result.raw_grid_path);
        result.waypoint_quality =
            evaluatePathQuality(result.waypoint_grid_path);
        result.dense_quality = evaluatePathQuality(result.grid_path);
        result.waypoint_turn_feasibility = evaluateTurnFeasibility(
            result.waypoint_grid_path,
            config_.min_turn_radius_m);

        result.path_length_m = result.dense_quality.length_m;

        for (const cv::Point& point : result.grid_path)
        {
            if (inflation_map_.occupancy.at<std::uint8_t>(
                    point.y,
                    point.x) < 255U)
            {
                result.traversed_soft_inflation = true;
                ++result.soft_inflation_point_count;
            }
        }

        result.start_cost = result.cost_map.at(
            result.start.y,
            result.start.x);

        if (config_.enforce_min_turn_radius &&
            !result.waypoint_turn_feasibility.feasible())
        {
            result.status = GlobalPlannerStatus::kTurnRadiusInfeasible;
            result.message =
                "path does not satisfy configured minimum turn radius";
            return result;
        }

        result.status = GlobalPlannerStatus::kSuccess;
        if (result.start_relocated || result.goal_relocated)
        {
            result.message = "path generated with endpoint relocation";
        }
        else
        {
            result.message = "path generated";
        }
    }
    catch (const std::exception& error)
    {
        result.status = GlobalPlannerStatus::kPlanningFailed;
        result.message = error.what();
    }

    return result;
}

bool GlobalPathPlanner::mapReady() const noexcept
{
    return map_ready_;
}

const GlobalPlannerConfig& GlobalPathPlanner::config() const noexcept
{
    return config_;
}

const LoadedMap& GlobalPathPlanner::sourceMap() const noexcept
{
    return source_map_;
}

const LoadedMap& GlobalPathPlanner::planningMap() const noexcept
{
    return planning_map_;
}

const LoadedMap& GlobalPathPlanner::inflationMap() const noexcept
{
    return inflation_map_;
}

const LoadedMap& GlobalPathPlanner::navigationMap() const noexcept
{
    return navigation_map_;
}

cv::Mat GlobalPathPlanner::createCostVisualization(
    const GlobalPlanResult& result) const
{
    const GlobalCostMap& cost_map = result.cost_map;

    if (cost_map.width <= 0 || cost_map.height <= 0 ||
        cost_map.values.empty())
    {
        return cv::Mat();
    }

    GlobalCostValue max_cost = 0U;
    for (const GlobalCostValue value : cost_map.values)
    {
        if (value <= GlobalCostMap::kMaxValidCost)
        {
            max_cost = std::max(max_cost, value);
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

    for (int row = 0; row < cost_map.height; ++row)
    {
        std::uint8_t* destination = image.ptr<std::uint8_t>(row);
        const GlobalCostValue* source =
            cost_map.values.data() +
            static_cast<std::size_t>(row) *
                static_cast<std::size_t>(cost_map.width);

        for (int col = 0; col < cost_map.width; ++col)
        {
            const GlobalCostValue value = source[col];
            if (value <= GlobalCostMap::kMaxValidCost)
            {
                const double ratio =
                    static_cast<double>(value) /
                    static_cast<double>(max_cost);

                destination[col] = static_cast<std::uint8_t>(
                    1.0 + 254.0 * ratio);
            }
        }
    }

    return image;
}

cv::Mat GlobalPathPlanner::createPathVisualization(
    const GlobalPlanResult& result) const
{
    if (!map_ready_)
    {
        return cv::Mat();
    }

    return impl_->path_logic.createPathVisualization(
        inflation_map_.occupancy,
        result.grid_path,
        result.start,
        result.goal);
}

PathQualityMetrics GlobalPathPlanner::evaluatePathQuality(
    const std::vector<cv::Point>& path,
    double turn_threshold_deg) const
{
    PathQualityMetrics metrics;
    metrics.point_count = path.size();
    metrics.segment_count = path.empty() ? 0U : path.size() - 1U;

    if (!map_ready_ || path.empty())
    {
        return metrics;
    }

    const double resolution_m = planning_map_.info.resolution_m;
    metrics.length_m = calculatePathLengthMeters(path, resolution_m);

    if (path.size() >= 2U)
    {
        const double direct_dx = static_cast<double>(
            path.back().x - path.front().x);
        const double direct_dy = static_cast<double>(
            path.back().y - path.front().y);

        metrics.direct_distance_m =
            std::hypot(direct_dx, direct_dy) * resolution_m;

        if (metrics.direct_distance_m > 0.0)
        {
            metrics.length_ratio =
                metrics.length_m / metrics.direct_distance_m;
        }
    }

    const double threshold_deg =
        std::isfinite(turn_threshold_deg) && turn_threshold_deg >= 0.0
            ? turn_threshold_deg
            : 1.0;

    constexpr double kRadiansToDegrees =
        180.0 / 3.14159265358979323846;

    bool has_previous_heading = false;
    double previous_heading_rad = 0.0;

    for (std::size_t index = 1U; index < path.size(); ++index)
    {
        const double dx = static_cast<double>(
            path[index].x - path[index - 1U].x);
        const double dy = static_cast<double>(
            path[index].y - path[index - 1U].y);

        if (dx == 0.0 && dy == 0.0)
        {
            continue;
        }

        const double heading_rad = std::atan2(dy, dx);

        if (has_previous_heading)
        {
            const double change_deg =
                std::abs(std::remainder(
                    heading_rad - previous_heading_rad,
                    2.0 * 3.14159265358979323846)) *
                kRadiansToDegrees;

            if (change_deg >= threshold_deg && change_deg > 0.0)
            {
                ++metrics.turn_count;
                metrics.total_heading_change_deg += change_deg;
                metrics.max_heading_change_deg = std::max(
                    metrics.max_heading_change_deg,
                    change_deg);
            }
        }

        previous_heading_rad = heading_rad;
        has_previous_heading = true;
    }

    if (impl_->obstacle_clearance_m.empty())
    {
        return metrics;
    }

    double minimum_clearance_m =
        std::numeric_limits<double>::infinity();

    const auto sample_clearance =
        [this, &minimum_clearance_m](const cv::Point& point)
        {
            if (!isInside(point, impl_->obstacle_clearance_m))
            {
                minimum_clearance_m = 0.0;
                return;
            }

            minimum_clearance_m = std::min(
                minimum_clearance_m,
                static_cast<double>(
                    impl_->obstacle_clearance_m.at<float>(
                        point.y,
                        point.x)));
        };

    if (path.size() == 1U)
    {
        sample_clearance(path.front());
    }
    else
    {
        for (std::size_t index = 1U; index < path.size(); ++index)
        {
            if (!isInside(path[index - 1U], planning_map_.occupancy) ||
                !isInside(path[index], planning_map_.occupancy))
            {
                minimum_clearance_m = 0.0;
                break;
            }

            cv::LineIterator iterator(
                planning_map_.occupancy,
                path[index - 1U],
                path[index],
                8);

            for (int sample = 0; sample < iterator.count;
                 ++sample, ++iterator)
            {
                sample_clearance(iterator.pos());
            }
        }
    }

    if (std::isfinite(minimum_clearance_m))
    {
        metrics.min_obstacle_clearance_m = minimum_clearance_m;
    }

    return metrics;
}

TurnFeasibilityMetrics GlobalPathPlanner::evaluateTurnFeasibility(
    const std::vector<cv::Point>& waypoint_path,
    double min_turn_radius_m) const
{
    if (!std::isfinite(min_turn_radius_m) || min_turn_radius_m < 0.0)
    {
        throw std::invalid_argument(
            "min_turn_radius_m must be finite and at least 0.0");
    }

    TurnFeasibilityMetrics metrics;
    metrics.enabled = min_turn_radius_m > 0.0;
    metrics.min_turn_radius_m = min_turn_radius_m;

    if (!metrics.enabled || !map_ready_ || waypoint_path.size() < 3U)
    {
        return metrics;
    }

    constexpr double kPi = 3.14159265358979323846;
    constexpr double kStraightToleranceRad = 1.0e-6;

    const double resolution_m = planning_map_.info.resolution_m;
    const double radius_cells = min_turn_radius_m / resolution_m;

    std::vector<double> tangent_distance_cells(
        waypoint_path.size(),
        0.0);
    std::vector<bool> geometric_infeasible(
        waypoint_path.size(),
        false);
    std::vector<bool> clearance_infeasible(
        waypoint_path.size(),
        false);

    for (std::size_t index = 1U;
         index + 1U < waypoint_path.size();
         ++index)
    {
        const cv::Point2d first(
            static_cast<double>(waypoint_path[index - 1U].x),
            static_cast<double>(waypoint_path[index - 1U].y));
        const cv::Point2d corner(
            static_cast<double>(waypoint_path[index].x),
            static_cast<double>(waypoint_path[index].y));
        const cv::Point2d last(
            static_cast<double>(waypoint_path[index + 1U].x),
            static_cast<double>(waypoint_path[index + 1U].y));

        const cv::Point2d incoming_vector = corner - first;
        const cv::Point2d outgoing_vector = last - corner;
        const double incoming_length = cv::norm(incoming_vector);
        const double outgoing_length = cv::norm(outgoing_vector);

        if (incoming_length == 0.0 || outgoing_length == 0.0)
        {
            geometric_infeasible[index] = true;
            ++metrics.evaluated_turn_count;
            continue;
        }

        const cv::Point2d incoming = incoming_vector / incoming_length;
        const cv::Point2d outgoing = outgoing_vector / outgoing_length;
        const double cosine = std::clamp(
            incoming.dot(outgoing),
            -1.0,
            1.0);
        const double turn_angle = std::acos(cosine);

        if (turn_angle <= kStraightToleranceRad)
        {
            continue;
        }

        ++metrics.evaluated_turn_count;

        if (turn_angle >= kPi - kStraightToleranceRad)
        {
            geometric_infeasible[index] = true;
            continue;
        }

        const double tangent_distance =
            radius_cells * std::tan(turn_angle / 2.0);
        tangent_distance_cells[index] = tangent_distance;

        if (!std::isfinite(tangent_distance) ||
            tangent_distance > incoming_length ||
            tangent_distance > outgoing_length)
        {
            geometric_infeasible[index] = true;
            continue;
        }

        const double cross =
            incoming.x * outgoing.y - incoming.y * outgoing.x;
        if (std::abs(cross) <= kStraightToleranceRad)
        {
            continue;
        }

        const double turn_sign = cross > 0.0 ? 1.0 : -1.0;
        const cv::Point2d tangent_start =
            corner - incoming * tangent_distance;
        const cv::Point2d tangent_end =
            corner + outgoing * tangent_distance;
        const cv::Point2d left_normal(-incoming.y, incoming.x);
        const cv::Point2d center =
            tangent_start + left_normal * (turn_sign * radius_cells);

        const double start_angle = std::atan2(
            tangent_start.y - center.y,
            tangent_start.x - center.x);
        double end_angle = std::atan2(
            tangent_end.y - center.y,
            tangent_end.x - center.x);

        if (turn_sign > 0.0)
        {
            while (end_angle < start_angle)
            {
                end_angle += 2.0 * kPi;
            }
        }
        else
        {
            while (end_angle > start_angle)
            {
                end_angle -= 2.0 * kPi;
            }
        }

        const double angle_span = end_angle - start_angle;
        const int sample_count = std::max(
            1,
            static_cast<int>(std::ceil(
                std::abs(angle_span) * radius_cells / 0.5)));

        cv::Point previous(
            cvRound(tangent_start.x),
            cvRound(tangent_start.y));

        for (int sample = 1; sample <= sample_count; ++sample)
        {
            const double ratio =
                static_cast<double>(sample) /
                static_cast<double>(sample_count);
            const double angle = start_angle + angle_span * ratio;
            const cv::Point current(
                cvRound(center.x + radius_cells * std::cos(angle)),
                cvRound(center.y + radius_cells * std::sin(angle)));

            if (current != previous &&
                !isRasterSegmentTraversable(
                    navigation_map_.occupancy,
                    previous,
                    current,
                    1U))
            {
                clearance_infeasible[index] = true;
                break;
            }
            previous = current;
        }
    }

    double minimum_margin_cells =
        std::numeric_limits<double>::infinity();

    for (std::size_t index = 0U;
         index + 1U < waypoint_path.size();
         ++index)
    {
        const double segment_length = cv::norm(
            waypoint_path[index + 1U] - waypoint_path[index]);
        const double margin = segment_length -
            tangent_distance_cells[index] -
            tangent_distance_cells[index + 1U];
        minimum_margin_cells = std::min(minimum_margin_cells, margin);

        if (margin < 0.0)
        {
            if (index > 0U)
            {
                geometric_infeasible[index] = true;
            }
            if (index + 1U < waypoint_path.size() - 1U)
            {
                geometric_infeasible[index + 1U] = true;
            }
        }
    }

    metrics.geometric_infeasible_turn_count =
        static_cast<std::size_t>(std::count(
            geometric_infeasible.begin(),
            geometric_infeasible.end(),
            true));
    metrics.clearance_infeasible_turn_count =
        static_cast<std::size_t>(std::count(
            clearance_infeasible.begin(),
            clearance_infeasible.end(),
            true));

    if (std::isfinite(minimum_margin_cells))
    {
        metrics.minimum_tangent_margin_m =
            minimum_margin_cells * resolution_m;
    }

    return metrics;
}

cv::Mat GlobalPathPlanner::createPathComparisonVisualization(
    const GlobalPlanResult& result) const
{
    if (!map_ready_ || planning_map_.occupancy.empty() || !result.success())
    {
        return cv::Mat();
    }

    cv::Mat background;
    cv::cvtColor(
        planning_map_.occupancy,
        background,
        cv::COLOR_GRAY2BGR);

    constexpr int kPanelMapWidth = 600;
    const int panel_map_height = std::max(
        1,
        static_cast<int>(std::lround(
            static_cast<double>(background.rows) *
            static_cast<double>(kPanelMapWidth) /
            static_cast<double>(background.cols))));

    cv::Mat display_background;
    cv::resize(
        background,
        display_background,
        cv::Size(kPanelMapWidth, panel_map_height),
        0.0,
        0.0,
        cv::INTER_NEAREST);

    const auto to_display_point =
        [&background, panel_map_height](const cv::Point& point)
        {
            const int x = std::clamp(
                static_cast<int>(std::lround(
                    (static_cast<double>(point.x) + 0.5) *
                    static_cast<double>(kPanelMapWidth) /
                    static_cast<double>(background.cols) - 0.5)),
                0,
                kPanelMapWidth - 1);

            const int y = std::clamp(
                static_cast<int>(std::lround(
                    (static_cast<double>(point.y) + 0.5) *
                    static_cast<double>(panel_map_height) /
                    static_cast<double>(background.rows) - 0.5)),
                0,
                panel_map_height - 1);

            return cv::Point(x, y);
        };

    const auto make_panel =
        [&display_background, &result, &to_display_point](
            const std::string& title,
            const std::vector<cv::Point>& path,
            const PathQualityMetrics& metrics,
            const cv::Scalar& path_color,
            bool draw_waypoint_markers)
        {
            cv::Mat map_panel = display_background.clone();

            for (std::size_t index = 1U; index < path.size(); ++index)
            {
                cv::line(
                    map_panel,
                    to_display_point(path[index - 1U]),
                    to_display_point(path[index]),
                    path_color,
                    2,
                    cv::LINE_AA);
            }

            if (draw_waypoint_markers)
            {
                for (const cv::Point& point : path)
                {
                    cv::circle(
                        map_panel,
                        to_display_point(point),
                        4,
                        cv::Scalar(20, 20, 20),
                        cv::FILLED,
                        cv::LINE_AA);
                    cv::circle(
                        map_panel,
                        to_display_point(point),
                        2,
                        path_color,
                        cv::FILLED,
                        cv::LINE_AA);
                }
            }

            cv::circle(
                map_panel,
                to_display_point(result.start),
                6,
                cv::Scalar(0, 180, 0),
                cv::FILLED,
                cv::LINE_AA);
            cv::circle(
                map_panel,
                to_display_point(result.goal),
                6,
                cv::Scalar(200, 0, 200),
                cv::FILLED,
                cv::LINE_AA);

            cv::Mat panel;
            cv::copyMakeBorder(
                map_panel,
                panel,
                96,
                2,
                2,
                2,
                cv::BORDER_CONSTANT,
                cv::Scalar(255, 255, 255));

            std::ostringstream geometry_text;
            geometry_text << "points=" << metrics.point_count
                          << "  turns=" << metrics.turn_count
                          << "  max-turn=" << std::fixed
                          << std::setprecision(1)
                          << metrics.max_heading_change_deg << " deg";

            std::ostringstream distance_text;
            distance_text << "length=" << std::fixed
                          << std::setprecision(2)
                          << metrics.length_m / 1000.0
                          << " km  min-clear="
                          << std::setprecision(0)
                          << metrics.min_obstacle_clearance_m << " m";

            cv::putText(
                panel,
                title,
                cv::Point(12, 27),
                cv::FONT_HERSHEY_SIMPLEX,
                0.65,
                path_color,
                2,
                cv::LINE_AA);
            cv::putText(
                panel,
                geometry_text.str(),
                cv::Point(12, 55),
                cv::FONT_HERSHEY_SIMPLEX,
                0.47,
                cv::Scalar(30, 30, 30),
                1,
                cv::LINE_AA);
            cv::putText(
                panel,
                distance_text.str(),
                cv::Point(12, 80),
                cv::FONT_HERSHEY_SIMPLEX,
                0.47,
                cv::Scalar(30, 30, 30),
                1,
                cv::LINE_AA);

            return panel;
        };

    const cv::Mat raw_panel = make_panel(
        "RAW GRID PATH",
        result.raw_grid_path,
        result.raw_quality,
        cv::Scalar(0, 0, 220),
        false);

    const cv::Mat dense_panel = make_panel(
        "DENSE COMPATIBILITY PATH",
        result.grid_path,
        result.dense_quality,
        cv::Scalar(180, 0, 180),
        false);

    const cv::Mat waypoint_panel = make_panel(
        "SPARSE WAYPOINT PATH",
        result.waypoint_grid_path,
        result.waypoint_quality,
        cv::Scalar(0, 110, 230),
        true);

    cv::Mat comparison;
    cv::hconcat(
        std::vector<cv::Mat>{raw_panel, dense_panel, waypoint_panel},
        comparison);

    return comparison;
}

std::string GlobalPathPlanner::validateConfig() const
{
    if (!std::isfinite(config_.resize_scale) ||
        config_.resize_scale <= 0.0)
    {
        return "resize_scale must be finite and greater than 0.0";
    }

    if (!std::isfinite(config_.inflation_radius_m) ||
        config_.inflation_radius_m < 0.0)
    {
        return "inflation_radius_m must be finite and at least 0.0";
    }

    if (!std::isfinite(config_.minimum_clearance_m) ||
        config_.minimum_clearance_m < 0.0)
    {
        return "minimum_clearance_m must be finite and at least 0.0";
    }

    if (config_.orthogonal_cost == 0U)
    {
        return "orthogonal_cost must be greater than zero";
    }

    if (config_.diagonal_cost == 0U)
    {
        return "diagonal_cost must be greater than zero";
    }

    if (!std::isfinite(config_.smoothing_cost_tolerance) ||
        config_.smoothing_cost_tolerance < 1.0)
    {
        return "smoothing_cost_tolerance must be finite and at least 1.0";
    }

    if (!std::isfinite(config_.max_waypoint_turn_angle_deg) ||
        config_.max_waypoint_turn_angle_deg < 45.0 ||
        config_.max_waypoint_turn_angle_deg > 180.0)
    {
        return "max_waypoint_turn_angle_deg must be in [45, 180]";
    }

    if (!std::isfinite(config_.max_endpoint_relocation_m) ||
        config_.max_endpoint_relocation_m < 0.0)
    {
        return "max_endpoint_relocation_m must be finite and at least 0.0";
    }

    if (config_.endpoint_safety_policy ==
            EndpointSafetyPolicy::kRelocateToNearestTraversable &&
        config_.max_endpoint_relocation_m <= 0.0)
    {
        return "max_endpoint_relocation_m must be greater than zero when "
               "endpoint relocation is enabled";
    }

    if (config_.endpoint_safety_policy != EndpointSafetyPolicy::kReject &&
        config_.endpoint_safety_policy !=
            EndpointSafetyPolicy::kRelocateToNearestTraversable)
    {
        return "endpoint_safety_policy is invalid";
    }

    if (!std::isfinite(config_.min_turn_radius_m) ||
        config_.min_turn_radius_m < 0.0)
    {
        return "min_turn_radius_m must be finite and at least 0.0";
    }

    if (config_.enforce_min_turn_radius && config_.min_turn_radius_m <= 0.0)
    {
        return "min_turn_radius_m must be greater than zero when turn-radius "
               "enforcement is enabled";
    }

    return std::string();
}

double GlobalPathPlanner::calculatePathLengthMeters(
    const std::vector<cv::Point>& path,
    double resolution_m) noexcept
{
    double length_cells = 0.0;

    for (std::size_t index = 1; index < path.size(); ++index)
    {
        const double dx = static_cast<double>(
            path[index].x - path[index - 1].x);

        const double dy = static_cast<double>(
            path[index].y - path[index - 1].y);

        length_cells += std::hypot(dx, dy);
    }

    return length_cells * resolution_m;
}

void GlobalPathPlanner::setNavigationOverlay(const cv::Mat& overlay)
{
    if (!map_ready_ || overlay.type() != CV_8UC1 || overlay.size() != static_navigation_.size())
        throw std::invalid_argument("Navigation overlay must match the prepared map");
    cv::min(static_navigation_, overlay, navigation_map_.occupancy);
}
