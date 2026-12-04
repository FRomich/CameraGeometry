
# CameraGeometry

**CameraGeometry** is a cross-platform C++ library for camera geometry, pose estimation, and coordinate transformations between image and real-world coordinate systems.

The library provides tools for estimating camera position and orientation, reconstructing points on a known plane from image coordinates, and calculating geometric distances in 3D space.

## Features

- **Camera pose estimation** — calculate camera position and orientation using image points, camera intrinsics, and known metric distances.
- **Camera intrinsics** — support for focal lengths, principal point coordinates, and lens distortion coefficients.
- **Plane coordinate transformations** — convert image pixel coordinates into real-world coordinates on a defined plane.
- **Distance calculations** — calculate distances between points on a plane and distances along the plane normal.
- **3D geometry** — work with points, vectors, matrices, camera poses, and planes.
- **Cross-platform** — supports Windows, Linux, and macOS.
- **CMake integration** — provides an installable CMake package for integration into other projects.

## Technology

- C++20
- CMake 3.25+
- Eigen 5 (internal implementation)
- GoogleTest (unit testing)

Eigen is used internally and is not exposed through the public API.

## Supported Platforms

| Platform | Architecture | Compiler |
|---|---|---|
| Windows | x64 | MSVC |
| Linux | x64 | GCC |
| macOS | x64 / ARM64 | Clang |

## Installation

Download the appropriate prebuilt package from the [GitHub Releases](https://github.com/FRomich/CameraGeometry/releases) page.

Extract the archive into a directory accessible to your project.

The package includes:
- Compiled library binaries.
- Public header files.
- CMake package configuration files.

## Usage with CMake

Find the installed package:

```cmake
find_package(CameraGeometry CONFIG REQUIRED)
```

Link the library to your application:

```cmake
target_link_libraries(MyApplication
    PRIVATE
        CameraGeometry::CameraGeometry
)
```

CMake automatically provides the required public include directories.

On Windows, make sure `CameraGeometry.dll` is available next to the executable or in a directory included in `PATH`.

## Building from Source

### Requirements

- CMake 3.25 or newer.
- A C++20-compatible compiler.
- Git.

### Clone the repository

```bash
git clone https://github.com/FRomich/CameraGeometry.git
cd CameraGeometry
```

### Configure

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

### Build

```bash
cmake --build build --config Release --parallel
```

### Install

```bash
cmake --install build --prefix install
```

Eigen is obtained and configured automatically through CMake FetchContent.

## Testing

Configure the project with tests enabled:

```bash
cmake -S . -B build \
    -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_TESTING=ON
```

Build:

```bash
cmake --build build --config Release --parallel
```

Run tests:

```bash
ctest --test-dir build -C Release --output-on-failure
```

## Continuous Integration

GitHub Actions is used to build and test the library on supported platforms.

The CI workflow checks:
- Windows x64 builds.
- Linux x64 builds.
- macOS builds.
- Unit test execution.

Release packages are built automatically when a commit message contains the word `release`.

Each release includes prebuilt archives for the supported platforms.

## Project Structure

```text
CameraGeometry/
├── include/
│   └── CameraGeometry/
│       └── Public API headers
├── src/
│   └── Implementation files
├── tests/
│   └── Unit tests
├── CMakeLists.txt
└── .github/
    └── workflows/
```

## Design Principles

- Keep the public API independent of Eigen types.
- Hide implementation details inside the shared library.
- Provide a stable and reusable interface.
- Use standard C++ types in the public API.
- Support integration through standard CMake package mechanisms.

## License

See the [LICENSE](LICENSE) file for licensing information.

## Releases

Prebuilt packages are available on the [GitHub Releases](https://github.com/FRomich/CameraGeometry/releases) page.
