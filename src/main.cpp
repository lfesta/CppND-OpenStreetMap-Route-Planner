#include <iostream>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <vector>
#include <io2d.h>
#include "osm_data.h"
#include "route_model.h"
#include "render.h"
#include "route_planner.h"

using namespace std::experimental;

namespace {

constexpr float kMinCoordinate = 0.0f;
constexpr float kMaxCoordinate = 100.0f;

void PrintUsage(std::ostream &output, const char *executable)
{
    output << "Usage: " << executable << " [-f filename.osm]" << std::endl;
}

bool CoordinatesInRange(float x, float y)
{
    return x >= kMinCoordinate && x <= kMaxCoordinate && y >= kMinCoordinate && y <= kMaxCoordinate;
}

bool ReadCoordinatePair(const std::string &label, float &x, float &y)
{
    while (true) {
        std::cout << "Enter " << label << " coordinates as \"x y\" in the range [0, 100]: " << std::endl;

        if (std::cin >> x >> y) {
            if (CoordinatesInRange(x, y)) {
                return true;
            }

            std::cout << "Coordinates must stay within [0, 100]." << std::endl;
        } else {
            if (std::cin.eof()) {
                return false;
            }

            std::cout << "Invalid input. Please enter two numeric values." << std::endl;
        }

        std::cin.clear();
        std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
    }
}

std::optional<std::string> ParseMapFilePath(int argc, const char **argv)
{
    if (argc == 1) {
        PrintUsage(std::cout, argv[0]);
        return std::string{"../map.osm"};
    }

    std::string osm_data_file;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg{argv[i]};
        if (arg == "-f") {
            if (i + 1 >= argc) {
                std::cerr << "Missing filename after -f." << std::endl;
                PrintUsage(std::cerr, argv[0]);
                return std::nullopt;
            }

            osm_data_file = argv[++i];
            continue;
        }

        std::cerr << "Unknown argument: " << arg << std::endl;
        PrintUsage(std::cerr, argv[0]);
        return std::nullopt;
    }

    if (osm_data_file.empty()) {
        osm_data_file = "../map.osm";
    }

    return osm_data_file;
}

}  // namespace

int main(int argc, const char **argv)
{
    const auto osm_data_file = ParseMapFilePath(argc, argv);
    if (!osm_data_file) {
        return 1;
    }

    std::cout << "Reading OpenStreetMap data from the following file: " << *osm_data_file << std::endl;
    auto osm_data = ReadBinaryFile(*osm_data_file);
    if (!osm_data) {
        std::cerr << "Failed to read map data from " << *osm_data_file << '.' << std::endl;
        return 1;
    }

    float start_x = 0.0f;
    float start_y = 0.0f;
    float end_x = 0.0f;
    float end_y = 0.0f;

    if (!ReadCoordinatePair("start", start_x, start_y) || !ReadCoordinatePair("end", end_x, end_y)) {
        std::cerr << "Failed to read route coordinates from standard input." << std::endl;
        return 1;
    }

    // Build Model.
    RouteModel model{*osm_data};

    // Create RoutePlanner object and perform A* search.
    RoutePlanner route_planner{model, start_x, start_y, end_x, end_y};
    route_planner.AStarSearch();

    std::cout << "Distance: " << route_planner.GetDistance() << " meters. \n";

    // Render results of search.
    Render render{model};

    auto display = io2d::output_surface{400, 400, io2d::format::argb32, io2d::scaling::none, io2d::refresh_style::fixed, 30};
    display.size_change_callback([](io2d::output_surface& surface){
        surface.dimensions(surface.display_dimensions());
    });
    display.draw_callback([&](io2d::output_surface& surface){
        render.Display(surface);
    });
    display.begin_show();
}
