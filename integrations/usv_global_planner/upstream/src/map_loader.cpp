#include "map_loader.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <nlohmann/json.hpp>

namespace
{
using json = nlohmann::json;

std::runtime_error makeError(
    const std::string& message,
    const std::filesystem::path& path = {})
{
    if (path.empty())
    {
        return std::runtime_error(message);
    }

    return std::runtime_error(
        message + ": " + path.string());
}

void requireRegularFile(
    const std::filesystem::path& path,
    const char* description)
{
    std::error_code ec;

    const bool exists = std::filesystem::exists(path, ec);
    if (ec || !exists)
    {
        throw makeError(
            std::string(description) + " not found",
            path);
    }

    const bool is_regular =
        std::filesystem::is_regular_file(path, ec);

    if (ec || !is_regular)
    {
        throw makeError(
            std::string(description) + " is not a regular file",
            path);
    }
}

GeoPoint parseGeoPoint(const json& value)
{
    GeoPoint point;
    point.lat = value.at("lat").get<double>();
    point.lon = value.at("lon").get<double>();
    return point;
}

std::string toUpper(std::string text)
{
    std::transform(
        text.begin(),
        text.end(),
        text.begin(),
        [](unsigned char ch)
        {
            return static_cast<char>(std::toupper(ch));
        });

    return text;
}

std::uint8_t parseLegendValue(
    const json& legend,
    const std::string& semantic_name)
{
    if (!legend.is_object())
    {
        throw std::runtime_error(
            "pixel_value_legend must be a JSON object");
    }

    const std::string wanted = toUpper(semantic_name);

    for (auto it = legend.begin();
         it != legend.end();
         ++it)
    {
        if (!it.value().is_string())
        {
            continue;
        }

        const std::string description =
            toUpper(it.value().get<std::string>());

        if (description.find(wanted) == std::string::npos)
        {
            continue;
        }

        int pixel_value = -1;

        try
        {
            std::size_t parsed_chars = 0;
            pixel_value =
                std::stoi(it.key(), &parsed_chars, 10);

            if (parsed_chars != it.key().size())
            {
                throw std::invalid_argument(
                    "legend key contains non-numeric characters");
            }
        }
        catch (const std::exception&)
        {
            throw std::runtime_error(
                "Invalid pixel_value_legend key: " + it.key());
        }

        if (pixel_value < 0 || pixel_value > 255)
        {
            throw std::runtime_error(
                "pixel_value_legend value is outside [0, 255]: "
                + it.key());
        }

        return static_cast<std::uint8_t>(pixel_value);
    }

    throw std::runtime_error(
        "pixel_value_legend does not define "
        + semantic_name);
}

MapInfo parseMapInfo(const json& root)
{
    MapInfo info;

    info.region_name =
        root.at("region_name").get<std::string>();

    info.resolution_m =
        root.at("resolution_m").get<double>();

    info.width_cells =
        root.at("width_cells").get<int>();

    info.height_cells =
        root.at("height_cells").get<int>();

    info.width_m =
        root.at("width_m").get<double>();

    info.height_m =
        root.at("height_m").get<double>();

    info.center_wgs84 =
        parseGeoPoint(root.at("center_wgs84"));

    const auto& corners =
        root.at("corners_wgs84");

    info.corners_wgs84.top_left =
        parseGeoPoint(corners.at("top_left"));

    info.corners_wgs84.top_right =
        parseGeoPoint(corners.at("top_right"));

    info.corners_wgs84.bottom_left =
        parseGeoPoint(corners.at("bottom_left"));

    info.corners_wgs84.bottom_right =
        parseGeoPoint(corners.at("bottom_right"));

    info.grid_convention =
        root.at("grid_convention").get<std::string>();

    const auto& legend =
        root.at("pixel_value_legend");

    info.pixel_legend.occupied =
        parseLegendValue(legend, "OCCUPIED");

    info.pixel_legend.free =
        parseLegendValue(legend, "FREE");

    info.pixel_legend.unknown =
        parseLegendValue(legend, "UNKNOWN");

    if (root.contains("cell_counts"))
    {
        const auto& counts = root.at("cell_counts");

        info.cell_counts.occupied =
            counts.at("occupied").get<std::uint64_t>();

        info.cell_counts.free =
            counts.at("free").get<std::uint64_t>();

        info.cell_counts.unknown =
            counts.at("unknown").get<std::uint64_t>();
    }

    info.projection_note =
        root.at("projection_note").get<std::string>();

    const auto& meters_per_degree =
        root.at("meters_per_degree_at_center");

    info.meters_per_degree_lat =
        meters_per_degree.at("lat").get<double>();

    info.meters_per_degree_lon =
        meters_per_degree.at("lon").get<double>();

    info.source =
        root.at("source").get<std::string>();

    return info;
}

void validateMapInfo(const MapInfo& info)
{
    if (info.resolution_m <= 0.0)
    {
        throw std::runtime_error(
            "resolution_m must be greater than zero");
    }

    if (info.width_cells <= 0 ||
        info.height_cells <= 0)
    {
        throw std::runtime_error(
            "width_cells and height_cells must be greater than zero");
    }

    if (info.width_m <= 0.0 ||
        info.height_m <= 0.0)
    {
        throw std::runtime_error(
            "width_m and height_m must be greater than zero");
    }

    if (info.meters_per_degree_lat <= 0.0 ||
        info.meters_per_degree_lon <= 0.0)
    {
        throw std::runtime_error(
            "meters_per_degree_at_center values must be greater than zero");
    }

    if (info.pixel_legend.occupied == info.pixel_legend.free ||
        info.pixel_legend.occupied == info.pixel_legend.unknown ||
        info.pixel_legend.free == info.pixel_legend.unknown)
    {
        throw std::runtime_error(
            "OCCUPIED, FREE, and UNKNOWN pixel values must be distinct");
    }
}

json readJsonFile(
    const std::filesystem::path& json_path)
{
    std::ifstream input(json_path);

    if (!input.is_open())
    {
        throw makeError(
            "Failed to open map metadata JSON",
            json_path);
    }

    try
    {
        json root;
        input >> root;
        return root;
    }
    catch (const json::parse_error& e)
    {
        throw std::runtime_error(
            "Failed to parse map metadata JSON '"
            + json_path.string()
            + "': "
            + e.what());
    }
}


CellCounts countCells(
    const cv::Mat& map,
    const PixelLegend& legend)
{
    if (map.empty() || map.type() != CV_8UC1)
    {
        throw std::runtime_error(
            "Cell counting requires a CV_8UC1 occupancy map");
    }

    CellCounts counts;
    cv::Mat mask;

    cv::compare(map, cv::Scalar(legend.occupied), mask, cv::CMP_EQ);
    counts.occupied =
        static_cast<std::uint64_t>(cv::countNonZero(mask));

    cv::compare(map, cv::Scalar(legend.free), mask, cv::CMP_EQ);
    counts.free =
        static_cast<std::uint64_t>(cv::countNonZero(mask));

    cv::compare(map, cv::Scalar(legend.unknown), mask, cv::CMP_EQ);
    counts.unknown =
        static_cast<std::uint64_t>(cv::countNonZero(mask));

    return counts;
}

}  // namespace

LoadedMap MapLoader::load(
    const std::filesystem::path& pgm_path,
    const std::filesystem::path& json_path)
{
    requireRegularFile(pgm_path, "PGM map file");
    requireRegularFile(json_path, "Map metadata JSON file");

    MapInfo info;

    try
    {
        const json root = readJsonFile(json_path);
        info = parseMapInfo(root);
        validateMapInfo(info);
    }
    catch (const nlohmann::json::exception& e)
    {
        throw std::runtime_error(
            "Invalid map metadata in '"
            + json_path.string()
            + "': "
            + e.what());
    }

    // IMREAD_UNCHANGED is intentional:
    // do not silently convert a non-8-bit PGM into the expected format.
    cv::Mat occupancy =
        cv::imread(
            pgm_path.string(),
            cv::IMREAD_UNCHANGED);

    if (occupancy.empty())
    {
        throw makeError(
            "Failed to load PGM map",
            pgm_path);
    }

    if (occupancy.type() != CV_8UC1)
    {
        std::ostringstream message;
        message
            << "PGM map must be an 8-bit single-channel image "
            << "(CV_8UC1), but OpenCV type is "
            << occupancy.type();

        throw makeError(
            message.str(),
            pgm_path);
    }

    if (occupancy.cols != info.width_cells ||
        occupancy.rows != info.height_cells)
    {
        std::ostringstream message;
        message
            << "PGM dimensions do not match map metadata. "
            << "PGM="
            << occupancy.cols
            << "x"
            << occupancy.rows
            << ", metadata="
            << info.width_cells
            << "x"
            << info.height_cells;

        throw makeError(
            message.str(),
            pgm_path);
    }

    LoadedMap result;
    result.occupancy = std::move(occupancy);
    result.info = std::move(info);

    return result;
}


LoadedMap MapLoader::resizeMap(
    const LoadedMap& source,
    double scale)
{
    if (source.occupancy.empty())
    {
        throw std::runtime_error(
            "Cannot resize an empty occupancy map");
    }

    if (source.occupancy.type() != CV_8UC1)
    {
        throw std::runtime_error(
            "Map resize requires a CV_8UC1 occupancy map");
    }

    if (!std::isfinite(scale) || scale <= 0.0)
    {
        throw std::invalid_argument(
            "Map resize scale must be a finite value greater than 0.0");
    }

    const int target_width =
        std::max(
            1,
            static_cast<int>(
                std::lround(
                    static_cast<double>(source.occupancy.cols) * scale)));

    const int target_height =
        std::max(
            1,
            static_cast<int>(
                std::lround(
                    static_cast<double>(source.occupancy.rows) * scale)));

    LoadedMap result;
    result.info = source.info;

    if (target_width == source.occupancy.cols &&
        target_height == source.occupancy.rows)
    {
        result.occupancy = source.occupancy;
    }
    else if (target_width < source.occupancy.cols &&
             target_height < source.occupancy.rows)
    {
        // Conservative downsampling:
        // OCCUPIED > UNKNOWN > FREE.
        // A black obstacle in any source cell of the represented region
        // forces the resized destination cell to remain black.
        result.occupancy =
            cv::Mat(
                target_height,
                target_width,
                CV_8UC1,
                cv::Scalar(source.info.pixel_legend.free));

        const int source_width = source.occupancy.cols;
        const int source_height = source.occupancy.rows;

        for (int dst_row = 0; dst_row < target_height; ++dst_row)
        {
            const int src_row_begin =
                static_cast<int>(
                    (static_cast<std::int64_t>(dst_row) * source_height)
                    / target_height);

            const int src_row_end =
                static_cast<int>(
                    (static_cast<std::int64_t>(dst_row + 1) * source_height)
                    / target_height);

            std::uint8_t* dst_ptr =
                result.occupancy.ptr<std::uint8_t>(dst_row);

            for (int dst_col = 0; dst_col < target_width; ++dst_col)
            {
                const int src_col_begin =
                    static_cast<int>(
                        (static_cast<std::int64_t>(dst_col) * source_width)
                        / target_width);

                const int src_col_end =
                    static_cast<int>(
                        (static_cast<std::int64_t>(dst_col + 1) * source_width)
                        / target_width);

                bool has_occupied = false;
                bool has_unknown = false;

                for (int src_row = src_row_begin;
                     src_row < src_row_end && !has_occupied;
                     ++src_row)
                {
                    const std::uint8_t* src_ptr =
                        source.occupancy.ptr<std::uint8_t>(src_row);

                    for (int src_col = src_col_begin;
                         src_col < src_col_end;
                         ++src_col)
                    {
                        const std::uint8_t value = src_ptr[src_col];

                        if (value == source.info.pixel_legend.occupied)
                        {
                            has_occupied = true;
                            break;
                        }

                        if (value == source.info.pixel_legend.unknown)
                        {
                            has_unknown = true;
                        }
                    }
                }

                if (has_occupied)
                {
                    dst_ptr[dst_col] =
                        source.info.pixel_legend.occupied;
                }
                else if (has_unknown)
                {
                    dst_ptr[dst_col] =
                        source.info.pixel_legend.unknown;
                }
                else
                {
                    dst_ptr[dst_col] =
                        source.info.pixel_legend.free;
                }
            }
        }
    }
    else
    {
        cv::resize(
            source.occupancy,
            result.occupancy,
            cv::Size(target_width, target_height),
            0.0,
            0.0,
            cv::INTER_NEAREST);
    }

    result.info.width_cells = result.occupancy.cols;
    result.info.height_cells = result.occupancy.rows;

    // Physical coverage stays the same.
    result.info.resolution_m =
        source.info.resolution_m / scale;

    result.info.cell_counts =
        countCells(
            result.occupancy,
            result.info.pixel_legend);

    return result;
}


LoadedMap MapLoader::inflateMap(
    const LoadedMap& planning_map,
    double inflation_radius_m)
{
    if (planning_map.occupancy.empty())
    {
        throw std::runtime_error(
            "Cannot generate inflation map from an empty planning map");
    }

    if (planning_map.occupancy.type() != CV_8UC1)
    {
        throw std::runtime_error(
            "Inflation map generation requires a CV_8UC1 planning map");
    }

    if (!std::isfinite(inflation_radius_m) ||
        inflation_radius_m < 0.0)
    {
        throw std::invalid_argument(
            "inflation_radius_m must be a finite value >= 0.0");
    }

    if (planning_map.info.resolution_m <= 0.0)
    {
        throw std::runtime_error(
            "planning_map resolution_m must be greater than zero");
    }

    LoadedMap inflation_map;
    inflation_map.info = planning_map.info;

    const std::uint8_t occupied_value =
        planning_map.info.pixel_legend.occupied;

    const std::uint8_t free_value =
        planning_map.info.pixel_legend.free;

    const std::uint8_t unknown_value =
        planning_map.info.pixel_legend.unknown;

    // -----------------------------------------------------------------
    // 1. Build explicit categorical masks from planning_map.
    //
    // obstacle_mask : 255 only where planning_map == OCCUPIED
    // free_mask     : 255 only where planning_map == FREE
    // unknown_mask  : 255 only where planning_map == UNKNOWN
    //
    // This prevents the distance gradient from ever being written into
    // obstacle cells.
    // -----------------------------------------------------------------
    cv::Mat obstacle_mask;
    cv::Mat free_mask;
    cv::Mat unknown_mask;

    cv::compare(
        planning_map.occupancy,
        cv::Scalar(occupied_value),
        obstacle_mask,
        cv::CMP_EQ);

    cv::compare(
        planning_map.occupancy,
        cv::Scalar(free_value),
        free_mask,
        cv::CMP_EQ);

    cv::compare(
        planning_map.occupancy,
        cv::Scalar(unknown_value),
        unknown_mask,
        cv::CMP_EQ);

    // -----------------------------------------------------------------
    // 2. Initialize output explicitly.
    //
    // obstacle = 0
    // free     = 255 before gradient is applied
    // unknown  = 127 (preserved from the source occupancy map)
    // -----------------------------------------------------------------
    inflation_map.occupancy =
        cv::Mat(
            planning_map.occupancy.size(),
            CV_8UC1,
            cv::Scalar(255));

    inflation_map.occupancy.setTo(
        cv::Scalar(0),
        obstacle_mask);

    inflation_map.occupancy.setTo(
        cv::Scalar(unknown_value),
        unknown_mask);

    // No inflation requested:
    // obstacle remains black, FREE remains white.
    if (inflation_radius_m == 0.0)
    {
        inflation_map.info.cell_counts.occupied =
            static_cast<std::uint64_t>(
                cv::countNonZero(obstacle_mask));

        inflation_map.info.cell_counts.free =
            static_cast<std::uint64_t>(
                cv::countNonZero(free_mask));

        inflation_map.info.cell_counts.unknown =
            static_cast<std::uint64_t>(
                cv::countNonZero(unknown_mask));

        return inflation_map;
    }

    // -----------------------------------------------------------------
    // 3. distanceTransform input polarity.
    //
    // OpenCV distanceTransform():
    //   zero pixel     -> distance 0
    //   non-zero pixel -> distance to nearest zero pixel
    //
    // We therefore need:
    //   OCCUPIED -> 0
    //   everything else -> 255
    //
    // bitwise_not(obstacle_mask) gives exactly that.
    // -----------------------------------------------------------------
    cv::Mat distance_input;

    cv::bitwise_not(
        obstacle_mask,
        distance_input);

    cv::Mat distance_cells;

    cv::distanceTransform(
        distance_input,
        distance_cells,
        cv::DIST_L2,
        cv::DIST_MASK_PRECISE,
        CV_32F);

    const float radius_cells =
        static_cast<float>(
            inflation_radius_m /
            planning_map.info.resolution_m);

    if (!std::isfinite(radius_cells) ||
        radius_cells <= 0.0F)
    {
        throw std::runtime_error(
            "Calculated inflation radius in cells is invalid");
    }

    // -----------------------------------------------------------------
    // 4. Convert distance to grayscale gradient.
    //
    // distance = 0              ->   0
    // distance = radius / 2     -> ~128
    // distance >= radius        -> 255
    //
    // convertTo(CV_8U) uses saturating conversion, therefore values larger
    // than 255 are clamped to 255 automatically.
    // -----------------------------------------------------------------
    cv::Mat gradient_map;

    distance_cells.convertTo(
        gradient_map,
        CV_8UC1,
        255.0 / static_cast<double>(radius_cells),
        0.0);

    // Guarantee exact endpoint values.
    gradient_map.setTo(
        cv::Scalar(0),
        obstacle_mask);

    // -----------------------------------------------------------------
    // 5. IMPORTANT:
    // Copy the gradient ONLY into FREE cells.
    //
    // This is the key safety rule:
    //   - obstacles can never receive inflation gray values
    //   - unknown cells are not overwritten by the gradient
    // -----------------------------------------------------------------
    gradient_map.copyTo(
        inflation_map.occupancy,
        free_mask);

    // Enforce obstacle value again after all operations.
    inflation_map.occupancy.setTo(
        cv::Scalar(0),
        obstacle_mask);

    // Preserve unknown cells.
    inflation_map.occupancy.setTo(
        cv::Scalar(unknown_value),
        unknown_mask);

    // -----------------------------------------------------------------
    // 6. Store categorical source counts.
    //
    // Note: inflation_map uses 1..254 as clearance values, so those values
    // are NOT occupancy categories.
    // -----------------------------------------------------------------
    inflation_map.info.cell_counts.occupied =
        static_cast<std::uint64_t>(
            cv::countNonZero(obstacle_mask));

    inflation_map.info.cell_counts.free =
        static_cast<std::uint64_t>(
            cv::countNonZero(free_mask));

    inflation_map.info.cell_counts.unknown =
        static_cast<std::uint64_t>(
            cv::countNonZero(unknown_mask));

    return inflation_map;
}

GeoPoint MapLoader::cellToWgs84(
    int row,
    int col,
    const MapInfo& info)
{
    if (!isInside(row, col, info))
    {
        std::ostringstream message;
        message
            << "Grid cell is outside the map: row="
            << row
            << ", col="
            << col;

        throw std::out_of_range(message.str());
    }

    if (info.resolution_m <= 0.0 ||
        info.meters_per_degree_lat <= 0.0 ||
        info.meters_per_degree_lon <= 0.0)
    {
        throw std::runtime_error(
            "Invalid map metadata for cell-to-WGS84 conversion");
    }

    // Coordinates are computed at the center of the requested cell.
    //
    // map.json convention:
    //   row 0 = north edge
    //   col 0 = west edge
    //   top-left raster origin
    const double north_offset_m =
        (static_cast<double>(info.height_cells) / 2.0
         - 0.5
         - static_cast<double>(row))
        * info.resolution_m;

    const double east_offset_m =
        (static_cast<double>(col)
         - static_cast<double>(info.width_cells) / 2.0
         + 0.5)
        * info.resolution_m;

    GeoPoint result;

    result.lat =
        info.center_wgs84.lat
        + north_offset_m
              / info.meters_per_degree_lat;

    result.lon =
        info.center_wgs84.lon
        + east_offset_m
              / info.meters_per_degree_lon;

    return result;
}

cv::Point MapLoader::wgs84ToCell(
    const GeoPoint& point,
    const MapInfo& info)
{
    if (!std::isfinite(point.lat) || !std::isfinite(point.lon))
    {
        throw std::runtime_error(
            "WGS84 latitude/longitude must be finite");
    }

    if (info.resolution_m <= 0.0 ||
        info.meters_per_degree_lat <= 0.0 ||
        info.meters_per_degree_lon <= 0.0 ||
        info.width_cells <= 0 ||
        info.height_cells <= 0)
    {
        throw std::runtime_error(
            "Invalid map metadata for WGS84-to-cell conversion");
    }

    const double north_offset_m =
        (point.lat - info.center_wgs84.lat) *
        info.meters_per_degree_lat;

    const double east_offset_m =
        (point.lon - info.center_wgs84.lon) *
        info.meters_per_degree_lon;

    const double row_center =
        static_cast<double>(info.height_cells) / 2.0 - 0.5 -
        north_offset_m / info.resolution_m;

    const double col_center =
        east_offset_m / info.resolution_m +
        static_cast<double>(info.width_cells) / 2.0 - 0.5;

    if (!std::isfinite(row_center) || !std::isfinite(col_center))
    {
        throw std::runtime_error(
            "Calculated grid coordinate is not finite");
    }

    const int row = static_cast<int>(std::lround(row_center));
    const int col = static_cast<int>(std::lround(col_center));

    if (!isInside(row, col, info))
    {
        std::ostringstream message;
        message << "WGS84 point is outside the map: lat="
                << point.lat << ", lon=" << point.lon;
        throw std::out_of_range(message.str());
    }

    return cv::Point(col, row);
}

bool MapLoader::isInside(
    int row,
    int col,
    const MapInfo& info) noexcept
{
    return
        row >= 0 &&
        col >= 0 &&
        row < info.height_cells &&
        col < info.width_cells;
}
