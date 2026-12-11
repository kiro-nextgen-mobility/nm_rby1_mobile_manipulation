#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "map_loader.hpp"

// ROS-independent public API for loading a global map and planning a path.
// OpenCV is the only framework type exposed at the grid-coordinate boundary.

enum class GlobalPlannerStatus
{
    kSuccess,
    kInvalidConfiguration,
    kMapPreparationFailed,
    kMapNotReady,
    kStartOutsideMap,
    kGoalOutsideMap,
    kStartNotTraversable,
    kGoalNotTraversable,
    kStartRelocationFailed,
    kGoalRelocationFailed,
    kNoPath,
    kTurnRadiusInfeasible,
    kPlanningFailed
};

const char* toString(GlobalPlannerStatus status) noexcept;

using GlobalCostValue = std::uint32_t;

enum class EndpointSafetyPolicy
{
    // Preserve the requested cell and report a traversability error.
    kReject,

    // Move an unsafe in-map endpoint to the nearest traversable cell within
    // max_endpoint_relocation_m. The result reports both cells and distance.
    kRelocateToNearestTraversable
};

const char* toString(EndpointSafetyPolicy policy) noexcept;

struct GlobalCostMap
{
    static constexpr GlobalCostValue kUnvisited =
        std::numeric_limits<GlobalCostValue>::max();

    static constexpr GlobalCostValue kObstacle =
        std::numeric_limits<GlobalCostValue>::max() - 1U;

    static constexpr GlobalCostValue kMaxValidCost =
        std::numeric_limits<GlobalCostValue>::max() - 2U;

    int width = 0;
    int height = 0;
    std::vector<GlobalCostValue> values;

    bool isInside(int row, int col) const noexcept;
    const GlobalCostValue& at(int row, int col) const;
    std::size_t cellCount() const noexcept;
    std::size_t memoryBytes() const noexcept;
};

struct GlobalPlannerConfig
{
    // Source-map scale applied before planning. 1/16 converts 2 m/cell to
    // 32 m/cell for the supplied 7500 x 7500 map.
    double resize_scale = 1.0 / 16.0;

    double inflation_radius_m = 100.0;

    // Cells closer than this distance to occupied land are always blocked.
    // Cells between minimum_clearance_m and inflation_radius_m remain
    // traversable, but receive a distance-dependent cost.
    double minimum_clearance_m = 100.0;

    GlobalCostValue orthogonal_cost = 10U;
    GlobalCostValue diagonal_cost = 14U;
    GlobalCostValue inflation_cost_weight = 1U;
    bool allow_diagonal = true;
    bool smooth_path = true;

    // A shortcut is accepted only when its clearance-weighted cost is no
    // greater than this multiple of the corresponding raw-path cost.
    double smoothing_cost_tolerance = 1.05;

    // Limits sparse waypoint heading changes during line-of-sight smoothing.
    // This is a candidate-selection target; final feasibility is reported
    // separately. Valid range is [45, 180] degrees.
    double max_waypoint_turn_angle_deg = 180.0;

    EndpointSafetyPolicy endpoint_safety_policy =
        EndpointSafetyPolicy::kReject;

    // Used only by kRelocateToNearestTraversable. Must be greater than zero
    // when relocation is selected.
    double max_endpoint_relocation_m = 250.0;

    // Zero disables the kinematic fillet check. A positive value evaluates
    // whether circular turns of this radius fit between waypoint segments and
    // remain inside the configured traversability band.
    double min_turn_radius_m = 0.0;
    bool enforce_min_turn_radius = false;
};

// Recommended starting configuration for the supplied Jinhae 2 m/cell map.
// Vehicle-specific turn radius and endpoint behavior remain explicit inputs.
GlobalPlannerConfig makeJinhaeRecommendedConfig();

// Creates the same Jinhae preset with an explicit absolute clearance floor.
// Values below 100 m enable cost-aware use of the outer inflation band; the
// supplied value must come from the vehicle/mission safety requirement.
GlobalPlannerConfig makeJinhaeClearanceCostConfig(
    double minimum_clearance_m);

struct MapPreparationResult
{
    GlobalPlannerStatus status = GlobalPlannerStatus::kMapPreparationFailed;
    std::string message;

    double load_time_ms = 0.0;
    double resize_time_ms = 0.0;
    double inflation_time_ms = 0.0;

    int source_width = 0;
    int source_height = 0;
    int planning_width = 0;
    int planning_height = 0;
    double planning_resolution_m = 0.0;

    bool success() const noexcept;
};

struct GlobalPlanRequest
{
    // cv::Point convention: x = column, y = row.
    cv::Point start;
    cv::Point goal;
    // Runtime world-coordinate postprocessing consumes the untouched raw path.
    // Default preserves every historical caller's native straightening.
    bool skip_default_smoothing = false;
};

struct PathQualityMetrics
{
    std::size_t point_count = 0U;
    std::size_t segment_count = 0U;
    std::size_t turn_count = 0U;

    double length_m = 0.0;
    double direct_distance_m = 0.0;
    double length_ratio = 0.0;

    double total_heading_change_deg = 0.0;
    double max_heading_change_deg = 0.0;

    // Minimum distance from the sampled path to an occupied grid-cell center.
    // This is a map/grid metric and does not include vessel hull dimensions.
    double min_obstacle_clearance_m = 0.0;
};

struct TurnFeasibilityMetrics
{
    bool enabled = false;
    double min_turn_radius_m = 0.0;
    std::size_t evaluated_turn_count = 0U;
    std::size_t geometric_infeasible_turn_count = 0U;
    std::size_t clearance_infeasible_turn_count = 0U;
    double minimum_tangent_margin_m = 0.0;

    bool feasible() const noexcept;
};

struct GlobalPlanResult
{
    GlobalPlannerStatus status = GlobalPlannerStatus::kPlanningFailed;
    std::string message;

    cv::Point start;
    cv::Point goal;

    cv::Point requested_start;
    cv::Point requested_goal;
    bool start_relocated = false;
    bool goal_relocated = false;
    double start_relocation_m = 0.0;
    double goal_relocation_m = 0.0;

    // Raw Dijkstra gradient-descent path before line-of-sight smoothing.
    std::vector<cv::Point> raw_grid_path;

    // Sparse line-of-sight points suitable for downstream guidance.
    std::vector<cv::Point> waypoint_grid_path;

    // Dense rasterized form of the final path. This preserves the output
    // behavior of the existing global planner.
    std::vector<cv::Point> grid_path;

    // Geographic equivalents of both public path representations.
    std::vector<GeoPoint> waypoint_wgs84_path;
    std::vector<GeoPoint> wgs84_path;
    // Optional authoritative continuous coordinates (meters from map center).
    // Integer grid paths remain available for raw-search diagnostics.
    std::vector<cv::Point2d> waypoint_world_path;
    std::string requested_postprocess_mode = "legacy";
    std::string postprocess_mode = "legacy";
    bool anchor_present = false;
    bool smoothing_map_cache_hit = false;

    GlobalCostMap cost_map;

    PathQualityMetrics raw_quality;
    PathQualityMetrics waypoint_quality;
    PathQualityMetrics dense_quality;
    TurnFeasibilityMetrics waypoint_turn_feasibility;

    double planning_time_ms = 0.0;
    // Optional runtime postprocessor diagnostics. Zero means unspecified.
    double requested_smoothing_resolution_m = 0.0;
    double smoothing_resolution_m = 0.0;
    double smoothing_time_ms = 0.0;
    double smoothing_prepare_ms = 0.0;
    double processing_time_ms = 0.0;
    double completion_interval_ms = 0.0;
    bool smoothing_fallback = false;
    std::string smoothing_note;
    double path_length_m = 0.0;
    GlobalCostValue start_cost = GlobalCostMap::kUnvisited;

    // True when the final dense path uses at least one cell inside the soft
    // inflation band (clearance < inflation_radius_m but >= the hard floor).
    bool traversed_soft_inflation = false;
    std::size_t soft_inflation_point_count = 0U;

    bool success() const noexcept;
};

class GlobalPathPlanner
{
public:
    explicit GlobalPathPlanner(
        GlobalPlannerConfig config = GlobalPlannerConfig());

    ~GlobalPathPlanner();

    GlobalPathPlanner(const GlobalPathPlanner&) = delete;
    GlobalPathPlanner& operator=(const GlobalPathPlanner&) = delete;

    GlobalPathPlanner(GlobalPathPlanner&&) noexcept;
    GlobalPathPlanner& operator=(GlobalPathPlanner&&) noexcept;

    // Loads, resizes, and inflates a map as one transactional preparation
    // operation. A failed reload does not discard a previously prepared map.
    MapPreparationResult loadMap(
        const std::filesystem::path& pgm_path,
        const std::filesystem::path& json_path);

    // Plans from start to goal on the prepared inflation map.
    GlobalPlanResult plan(const GlobalPlanRequest& request);

    // Input-map update only. Geometry and planner configuration remain unchanged.
    // Caller serializes this with plan(); 255 means no additional cost.
    void setNavigationOverlay(const cv::Mat& overlay);

    bool mapReady() const noexcept;
    const GlobalPlannerConfig& config() const noexcept;

    const LoadedMap& sourceMap() const noexcept;
    const LoadedMap& planningMap() const noexcept;
    const LoadedMap& inflationMap() const noexcept;

    // Effective planner input. Value 0 means occupied, unknown, or below the
    // configured minimum clearance. Values 1..254 are soft inflation costs;
    // 255 is outside the inflation radius.
    const LoadedMap& navigationMap() const noexcept;

    // ROS-independent OpenCV helpers for test and operator visualization.
    cv::Mat createCostVisualization(
        const GlobalPlanResult& result) const;

    cv::Mat createPathVisualization(
        const GlobalPlanResult& result) const;

    // Evaluates geometry and occupied-cell clearance for any grid polyline.
    // Heading changes smaller than turn_threshold_deg are not counted.
    PathQualityMetrics evaluatePathQuality(
        const std::vector<cv::Point>& path,
        double turn_threshold_deg = 1.0) const;

    // Checks whether circular fillets with min_turn_radius_m can fit at the
    // sparse waypoint turns without leaving the configured safe cells.
    TurnFeasibilityMetrics evaluateTurnFeasibility(
        const std::vector<cv::Point>& waypoint_path,
        double min_turn_radius_m) const;

    // Creates side-by-side panels for raw, dense, and sparse waypoint paths.
    cv::Mat createPathComparisonVisualization(
        const GlobalPlanResult& result) const;

private:
    std::string validateConfig() const;

    static double calculatePathLengthMeters(
        const std::vector<cv::Point>& path,
        double resolution_m) noexcept;

    GlobalPlannerConfig config_;
    bool map_ready_ = false;

    LoadedMap source_map_;
    LoadedMap planning_map_;
    LoadedMap inflation_map_;
    LoadedMap navigation_map_;
    cv::Mat static_navigation_;

    struct Impl;
    std::unique_ptr<Impl> impl_;
};
