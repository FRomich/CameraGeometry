#include <CameraGeometry/Version.h>

#include <gtest/gtest.h>

TEST(VersionTests, VersionIsNotEmpty)
{
    const auto v = CameraGeometry::version();

    EXPECT_FALSE(v.empty());
}