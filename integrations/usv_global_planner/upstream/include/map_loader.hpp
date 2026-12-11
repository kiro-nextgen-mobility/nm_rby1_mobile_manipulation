#pragma once

#include <cstdint>
#include <filesystem>
#include <string>

#include <opencv2/core.hpp>

struct GeoPoint
{
    double lat = 0.0;
    double lon = 0.0;
};

struct MapCorners
{
    GeoPoint top_left;
    GeoPoint top_right;
    GeoPoint bottom_left;
    GeoPoint bottom_right;
};

struct PixelLegend
{
    std::uint8_t occupied = 0;
    std::uint8_t free = 255;
    std::uint8_t unknown = 127;
};

struct CellCounts
{
    std::uint64_t occupied = 0;
    std::uint64_t free = 0;
    std::uint64_t unknown = 0;
};

struct MapInfo
{
    std::string region_name;

    double resolution_m = 0.0;

    int width_cells = 0;
    int height_cells = 0;

    double width_m = 0.0;
    double height_m = 0.0;

    GeoPoint center_wgs84;
    MapCorners corners_wgs84;

    double meters_per_degree_lat = 0.0;
    double meters_per_degree_lon = 0.0;

    PixelLegend pixel_legend;
    CellCounts cell_counts;

    std::string grid_convention;
    std::string projection_note;
    std::string source;
};

struct LoadedMap
{
    // 8-bit, single-channel occupancy raster.
    // Raster order is kept exactly as stored in the PGM:
    // row 0 = north edge, col 0 = west edge.
    cv::Mat occupancy;

    // Metadata loaded from map.json.
    MapInfo info;
};

class MapLoader
{
public:
    // Loads an 8-bit PGM occupancy map and its JSON metadata into memory.
    //
    // Throws:
    //   std::runtime_error  - file I/O, JSON parsing, invalid metadata,
    //                         unsupported PGM type, or size mismatch.
    static LoadedMap load(
        const std::filesystem::path& pgm_path,
        const std::filesystem::path& json_path);

    // Resize an occupancy map while preserving obstacle information.
    //
    // Downsampling priority:
    //   OCCUPIED > UNKNOWN > FREE
    //
    // If any source cell represented by one destination cell is OCCUPIED,
    // the destination cell is also OCCUPIED.
    static LoadedMap resizeMap(
        const LoadedMap& source,
        double scale);

    // Builds a grayscale obstacle-inflation / clearance map.
    //
    // Input:
    //   planning_map       resized occupancy map used by the planner
    //   inflation_radius_m distance in meters over which the gradient rises
    //
    // Output value:
    //   0                  obstacle
    //   1..254             FREE-space clearance gradient
    //   255                FREE cell at inflation_radius_m or farther
    //
    // The gradient is written ONLY to cells that were FREE in planning_map.
    // OCCUPIED cells are always forced to 0.
    //
    // The gradient is based on Euclidean distance to the nearest OCCUPIED
    // cell using cv::distanceTransform().
    //
    // Important:
    //   The returned raster uses the full 0..255 range as a distance/clearance
    //   value. Therefore values such as 127 are gradient values and must not
    //   be interpreted as the occupancy UNKNOWN legend.
    //
    // resolution, dimensions and WGS84 coverage are unchanged.
    static LoadedMap inflateMap(
        const LoadedMap& planning_map,
        double inflation_radius_m);

    // Converts the center of a grid cell to WGS84 coordinates using the
    // local equirectangular approximation specified by map.json.
    //
    // Throws:
    //   std::out_of_range   - row/col is outside the map.
    //   std::runtime_error  - invalid coordinate conversion metadata.
    static GeoPoint cellToWgs84(
        int row,
        int col,
        const MapInfo& info);

    // Converts a WGS84 point to the nearest grid-cell center using the same
    // local equirectangular model as cellToWgs84().
    //
    // Returns:
    //   cv::Point(x=col, y=row)
    //
    // Throws:
    //   std::out_of_range   - the nearest cell is outside the map.
    //   std::runtime_error  - invalid coordinate conversion metadata/input.
    static cv::Point wgs84ToCell(
        const GeoPoint& point,
        const MapInfo& info);

    // Returns true when (row, col) lies inside the occupancy grid.
    static bool isInside(
        int row,
        int col,
        const MapInfo& info) noexcept;
};
