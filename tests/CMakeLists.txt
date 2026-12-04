include(FetchContent)

FetchContent_Declare(
    googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.16.0.zip
)

FetchContent_MakeAvailable(googletest)

add_executable(CameraGeometryTests
    test_version.cpp
    test_intrinsics.cpp
    test_plane.cpp
    test_camera_pose.cpp
    test_coordinate_transformer.cpp
    test_camera_pose_estimator.cpp
)

target_link_libraries(CameraGeometryTests
    PRIVATE
        CameraGeometry
        GTest::gtest_main
)

target_compile_features(CameraGeometryTests PRIVATE cxx_std_20)

include(GoogleTest)

gtest_discover_tests(CameraGeometryTests
    DISCOVERY_MODE PRE_TEST
)

if(WIN32)
    add_custom_command(TARGET CameraGeometryTests POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            $<TARGET_FILE:CameraGeometry>
            $<TARGET_FILE_DIR:CameraGeometryTests>
    )
endif()