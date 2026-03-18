# Route Planning Project

A C++ route planner that loads OpenStreetMap data, finds the closest road nodes for a start and end position, runs A* search, and renders the resulting path.

<img src="map.png" width="600" height="450" />

## Project Layout

- `src/model.*`: OpenStreetMap parsing and normalized map geometry.
- `src/route_model.*`: Route-specific node graph and nearest-node lookup.
- `src/route_planner.*`: A* search implementation and final path construction.
- `src/render.*`: Map and route rendering with `io2d`.
- `map.osm`: Sample map data used by the application and tests.

## Dependencies

- CMake 3.11 or newer
- A C++17 compiler such as `g++`
- A build tool such as `make` or `ninja`
- `io2d`, installed in a location that CMake can find with `find_package(io2d REQUIRED)`
- Git, if you want to track the project in a local repository

The third-party dependencies used by this project are already included under `thirdparty/`.

## Build

Use a fresh build directory. The checked-in `build/` contents are machine-specific CMake artifacts and should not be relied on for a local setup.

```bash
cmake -S . -B build
cmake --build build
```

If CMake cannot find `io2d`, set `CMAKE_PREFIX_PATH` or `io2d_DIR` so `find_package(io2d REQUIRED)` can resolve it.

## Run

From the repository root:

```bash
./build/OSM_A_star_search
```

To load a different `.osm` file:

```bash
./build/OSM_A_star_search -f path/to/your_map.osm
```

At runtime the program prompts for:

- start coordinates as `x y`
- end coordinates as `x y`

Coordinates are normalized to the range `[0, 100]`.

## Test

From the repository root:

```bash
./build/test
```

Or from inside the build directory:

```bash
./test
```

## Notes

- The route search operates on the road graph extracted from the OSM data.
- The sample map file is `map.osm`.
- Rendering requires a working `io2d` installation even if the route-planning logic itself compiles cleanly.
