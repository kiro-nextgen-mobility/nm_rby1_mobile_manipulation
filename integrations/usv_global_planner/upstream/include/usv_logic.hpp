#ifndef USV_LOGIC_HPP
#define USV_LOGIC_HPP

#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include <opencv2/core.hpp>

#ifndef NEX1_GLOBAL_CORE_ONLY
#include <algorithm>
#include <cmath>
#include <deque>
#include <iostream>
#include <queue>
#include <stdexcept>

#include <opencv2/opencv.hpp>
#endif

namespace usv_planner {

#ifndef NEX1_GLOBAL_CORE_ONLY
struct Obstacle {
    double x;
    double y;
    double theta; // 각도 (rad)
    double v;
    double w;
    double length; // x축 방향 크기
    double width;  // y축 방향 크기
};

struct State {
    double x, y, th;
    double vx, vy, w;
};

struct Cmd {
    double vx, vy, w;
};

struct ShipParams {
    double length;
    double width;
};
#endif


// ============================================================================
// Global-map path planning data types
// ============================================================================

using CostValue = std::uint32_t;

struct CostMap
{
    // Real accumulated costs occupy 0 .. kMaxValidCost.
    static constexpr CostValue kUnvisited =
        std::numeric_limits<CostValue>::max();

    static constexpr CostValue kObstacle =
        std::numeric_limits<CostValue>::max() - 1U;

    static constexpr CostValue kMaxValidCost =
        std::numeric_limits<CostValue>::max() - 2U;

    int width = 0;
    int height = 0;

    // row-major contiguous memory:
    // index = row * width + col
    std::vector<CostValue> values;

    void allocate(
        int new_width,
        int new_height,
        CostValue initial_value = kUnvisited);

    void clear(
        CostValue value = kUnvisited);

    bool isInside(
        int row,
        int col) const noexcept;

    CostValue& at(
        int row,
        int col);

    const CostValue& at(
        int row,
        int col) const;

    std::size_t cellCount() const noexcept;
    std::size_t memoryBytes() const noexcept;
};

struct GridPlanOptions
{
    // 10 / 14 approximates orthogonal / diagonal Euclidean movement cost.
    CostValue orthogonal_cost = 10U;
    CostValue diagonal_cost = 14U;

    // Dijkstra proximity penalty:
    //   inflation_cost_weight * (255 - inflation_value)
    CostValue inflation_cost_weight = 1U;

    // Cost-map propagation traversability.
    // 1 means only exact black (0) is blocked.
    std::uint8_t min_traversable_value = 1U;

    bool allow_diagonal = true;

    // Apply threshold-aware Bresenham greedy smoothing.
    bool smooth_path = true;

    // Preserve the clearance preference learned by Dijkstra during
    // smoothing. 1.05 allows at most a 5% weighted-cost increase.
    double smoothing_cost_tolerance = 1.05;

    // Maximum heading change accepted at a sparse smoothing waypoint.
    // 180 preserves unrestricted legacy behavior; grid-path fallback turns
    // are at most 45 degrees when diagonal movement is enabled.
    double max_waypoint_turn_angle_deg = 180.0;
};

class PathPlannerLogic {
public:
    PathPlannerLogic();
    ~PathPlannerLogic();

#ifndef NEX1_GLOBAL_CORE_ONLY
    void setParams(double pixel2meter_scale);

    /**
     * @brief 경로 계획 및 맵 생성 함수
     * @param mother 모선 상태 (Global Frame)
     * @param usv USV 상태 (Global Frame)
     * @param goal_local 모선 기준 목적지 좌표 (x, y) [meter]
     * @param output_img [출력] 디버깅용 시각화 이미지
     * @param out_global_path [출력] 제어용 전역 경로 (meter)
     * @param out_grid_path [출력] 디버깅용 픽셀 경로 (grid index)
     * @return true(성공), false(실패)
     */
    bool planPath(const State& mother, 
                  const State& usv,
                  const std::vector<Obstacle>& obstacles, // [추가됨]
                  const std::pair<double, double>& goal_local,
                  cv::Mat& output_img, 
                  std::vector<std::pair<double, double>>& out_global_path, 
                  std::vector<std::pair<int, int>>& out_grid_path);
    
    /**
     * @brief 제어 명령 생성 (DOB Feedback Linearization)
     * @param path 추종할 전역 경로
     * @return 제어 명령 (vx, vy, w)
     */
    Cmd computeControl(const std::vector<std::pair<double, double>>& path);


    State calculateRelativePose(const State& mother, const State& usv);
#endif

    std::vector<cv::Point> bresenhamsLine(int x0, int y0, int x1, int y1);

    // Basic Bresenham greedy smoothing with final segment validation.
    //
    // collision_map convention:
    //   0   = traversable
    //   > 0 = collision / obstacle
    // Diagonal steps also require both side-adjacent cells to be traversable.
    bool basicBresenhamSmoothing(
        const cv::Mat& collision_map,
        const std::vector<cv::Point>& raw_path,
        std::vector<cv::Point>& out_waypoints,
        std::vector<cv::Point>& out_dense_path,
        double max_turn_angle_deg = 180.0);

    /**
     * @brief Existing inflation map으로 goal -> start 방향의 32-bit cost map을
     *        생성하고 start -> goal grid path를 추출한다.
     *
     * inflation_map convention:
     *   0      : obstacle
     *   1..254 : obstacle clearance gradient
     *   255    : free / outside inflation radius
     *
     * Cost propagation:
     *   Dijkstra / weighted wavefront, seeded at goal.
     *
     * @param inflation_map MapLoader::inflateMap() 결과 (CV_8UC1)
     * @param start         시작점. cv::Point(x=col, y=row)
     * @param goal          도착점. cv::Point(x=col, y=row)
     * @param out_cost_map  [출력] uint32_t cost memory
     * @param out_grid_path [출력] start -> goal grid path
     * @param options       이동 cost / inflation penalty / smoothing 설정
     */
    bool planOnInflationMap(
        const cv::Mat& inflation_map,
        const cv::Point& start,
        const cv::Point& goal,
        CostMap& out_cost_map,
        std::vector<cv::Point>& out_grid_path,
        const GridPlanOptions& options = GridPlanOptions());

    /**
     * @brief uint32 cost map을 디버깅 표시용 8-bit 이미지로 정규화한다.
     *        실제 cost memory는 변경하지 않는다.
     */
    cv::Mat createCostVisualization(
        const CostMap& cost_map) const;

    /**
     * @brief inflation map 위에 최종 path/start/goal을 표시한다.
     */
    cv::Mat createPathVisualization(
        const cv::Mat& inflation_map,
        const std::vector<cv::Point>& grid_path,
        const cv::Point& start,
        const cv::Point& goal) const;

    // Debug/verification accessors for the latest global plan.
    const std::vector<cv::Point>& lastRawPath() const noexcept;
    const std::vector<cv::Point>& lastSmoothedWaypoints() const noexcept;

#ifndef NEX1_GLOBAL_CORE_ONLY
    /**
     * @brief goal 위치를 채널 내부로 두는 C자형 가상 장애물 3개를 생성합니다.
     *        C의 개구부는 모선 선미 방향(-x)을 향합니다.
     *
     *   개구부(-x) ←  front_length  → goal(●) ←  back_length  → [뒷벽]
     *               [upper arm ==============================]
     *                               goal(●)
     *               [lower arm ==============================]
     *
     * @param goal_local    모선 로컬 프레임 기준 목적지 좌표 (m) — 채널 내부에 위치
     * @param mother        모선 현재 상태 (글로벌 프레임)
     * @param channel_width 채널 순 폭 (m) — inflation 후 확보할 통과 가능 너비
     * @param front_length  개구부에서 goal까지의 길이 (m) — 값이 클수록 goal이 깊숙이 위치
     * @param back_length   goal에서 뒷벽까지의 길이 (m)
     * @return 글로벌 프레임 기준 Obstacle 3개 벡터
     */
    std::vector<Obstacle> generateGuidingObstacles(
        const std::pair<double, double>& goal_local,
        const State& mother,
        double channel_width,
        double front_length,
        double back_length,
        int    obstacle_bnd);
#endif
    
    // Latest global-map planning debug paths.
    std::vector<cv::Point> last_raw_path_;
    std::vector<cv::Point> last_smoothed_waypoints_;

#ifndef NEX1_GLOBAL_CORE_ONLY
    // 기존 로컬 도킹·제어 구현에서만 사용하는 상태다.
    State mother_ship_;
    State usv_;
    ShipParams mother_params_;
    ShipParams usv_params_;

    double pixel2meter_;
    int    obstacle_bnd_;   // cost inflation 반경 (pixels). planPath()에서 매 주기 갱신됨

    // DOB 제어기용 상태
    double Wx_, Wy_;
    
    // 맵 파라미터
    int map_size_;
    int map_center_;
    double roi_length_meter_;
    double ob_x_, ob_y_;
#endif
};

} // namespace usv_planner

#endif // USV_LOGIC_HPP
