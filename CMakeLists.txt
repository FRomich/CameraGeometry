
cmake_minimum_required(VERSION 3.25)

project(CameraGeometry
    VERSION 1.0.0
    DESCRIPTION "Camera geometry and coordinate transformation library"
    LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)


include(FetchContent)

FetchContent_Declare(
    Eigen
    GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
    GIT_TAG        5.0.1
    GIT_SHALLOW    TRUE
)

FetchContent_MakeAvailable(Eigen)


add_library(CameraGeometry SHARED)

add_library(CameraGeometry::CameraGeometry
    ALIAS CameraGeometry
)

target_sources(CameraGeometry
    PRIVATE
        src/Version.cpp
        src/CameraIntrinsics.cpp
        src/CameraPose.cpp
        src/CameraPose.cpp
        src/Plane.cpp
        src/CoordinateTransformer.cpp
        src/PointConfiguration.h
        src/PointConfiguration.cpp
        src/CameraPoseEstimator.cpp
    PUBLIC
        FILE_SET HEADERS
        BASE_DIRS include
        FILES
            include/CameraGeometry/Version.h
            include/CameraGeometry/Export.h
            include/CameraGeometry/CameraIntrinsics.h
            include/CameraGeometry/Point2D.h
            include/CameraGeometry/Point3D.h
            include/CameraGeometry/Vector3D.h
            include/CameraGeometry/Matrix3x3.h
            include/CameraGeometry/CameraPose.h
            include/CameraGeometry/Plane.h
            include/CameraGeometry/CoordinateTransformer.h
            include/CameraGeometry/PoseCalculationInput.h
            include/CameraGeometry/CameraPoseEstimator.h
)

target_include_directories(CameraGeometry
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(CameraGeometry
    PRIVATE
        Eigen3::Eigen
)

target_compile_features(CameraGeometry
    PUBLIC
        cxx_std_20
)

target_compile_definitions(CameraGeometry
    PRIVATE
        CAMERAGEOMETRY_EXPORTS
        CAMERAGEOMETRY_VERSION="${PROJECT_VERSION}"
)

set_target_properties(CameraGeometry PROPERTIES
    VERSION ${PROJECT_VERSION}
    SOVERSION ${PROJECT_VERSION_MAJOR}
    DEBUG_POSTFIX d
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
)


include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

install(
    TARGETS CameraGeometry
    EXPORT CameraGeometryTargets
    FILE_SET HEADERS
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
)

install(
    EXPORT CameraGeometryTargets
    FILE CameraGeometryTargets.cmake
    NAMESPACE CameraGeometry::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/CameraGeometry
)

configure_package_config_file(
    cmake/CameraGeometryConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/CameraGeometryConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/CameraGeometry
)

write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/CameraGeometryConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)

install(
    FILES
        ${CMAKE_CURRENT_BINARY_DIR}/CameraGeometryConfig.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/CameraGeometryConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/CameraGeometry
)


include(CTest)

if(BUILD_TESTING)
    add_subdirectory(tests)
endif()