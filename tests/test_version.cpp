#include <CameraGeometry/Version.h>

#include <gtest/gtest.h>

TEST(VersionTests, VersionIsNotEmpty)
{
    const char* v = CameraGeometry::version();

    ASSERT_NE(v, nullptr);
    EXPECT_STRNE(v, "");
}

TEST(VersionTests, VersionHasExpectedValue)
{
    EXPECT_STREQ(CameraGeometry::version(), "1.0.0");
}