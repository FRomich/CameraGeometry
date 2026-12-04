
#include <CameraGeometry/Plane.h>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

using namespace CameraGeometry;

namespace
{
    constexpr double kTolerance = 1e-9;
}

// Default construction

TEST(PlaneTests, DefaultConstructorCreatesInvalidPlane)
{
    const Plane plane;

    EXPECT_FALSE(plane.isValid());
}

// Parameter initialization

TEST(PlaneTests, SetParametersWithValidValues)
{
    Plane plane;

    ASSERT_TRUE(plane.setParameters(
        Point3D{ 1.0, 2.0, 3.0 },
        Vector3D{ 0.0, 0.0, 1.0 }));

    EXPECT_TRUE(plane.isValid());

    EXPECT_NEAR(plane.point().x, 1.0, kTolerance);
    EXPECT_NEAR(plane.point().y, 2.0, kTolerance);
    EXPECT_NEAR(plane.point().z, 3.0, kTolerance);

    EXPECT_NEAR(plane.normal().x, 0.0, kTolerance);
    EXPECT_NEAR(plane.normal().y, 0.0, kTolerance);
    EXPECT_NEAR(plane.normal().z, 1.0, kTolerance);
}

TEST(PlaneTests, NormalIsNormalized)
{
    Plane plane;

    ASSERT_TRUE(plane.setParameters(
        Point3D{ 0.0, 0.0, 0.0 },
        Vector3D{ 0.0, 0.0, 5.0 }));

    EXPECT_TRUE(plane.isValid());

    EXPECT_NEAR(plane.normal().x, 0.0, kTolerance);
    EXPECT_NEAR(plane.normal().y, 0.0, kTolerance);
    EXPECT_NEAR(plane.normal().z, 1.0, kTolerance);
}

TEST(PlaneTests, NormalWithArbitraryDirectionIsNormalized)
{
    Plane plane;

    ASSERT_TRUE(plane.setParameters(
        Point3D{ 0.0, 0.0, 0.0 },
        Vector3D{ 3.0, 4.0, 0.0 }));

    EXPECT_TRUE(plane.isValid());

    EXPECT_NEAR(plane.normal().x, 0.6, kTolerance);
    EXPECT_NEAR(plane.normal().y, 0.8, kTolerance);
    EXPECT_NEAR(plane.normal().z, 0.0, kTolerance);
}

// Invalid parameters

TEST(PlaneTests, RejectZeroNormal)
{
    Plane plane;

    EXPECT_FALSE(plane.setParameters(
        Point3D{ 0.0, 0.0, 0.0 },
        Vector3D{ 0.0, 0.0, 0.0 }));

    EXPECT_FALSE(plane.isValid());
}

TEST(PlaneTests, RejectVerySmallNormal)
{
    Plane plane;

    EXPECT_FALSE(plane.setParameters(
        Point3D{ 0.0, 0.0, 0.0 },
        Vector3D{ 1e-13, 0.0, 0.0 }));

    EXPECT_FALSE(plane.isValid());
}

TEST(PlaneTests, RejectNonFinitePoint)
{
    Plane plane;

    const double nan = std::numeric_limits<double>::quiet_NaN();

    EXPECT_FALSE(plane.setParameters(
        Point3D{ nan, 0.0, 0.0 },
        Vector3D{ 0.0, 0.0, 1.0 }));

    EXPECT_FALSE(plane.isValid());
}

TEST(PlaneTests, RejectInfinitePoint)
{
    Plane plane;

    const double inf = std::numeric_limits<double>::infinity();

    EXPECT_FALSE(plane.setParameters(
        Point3D{ 0.0, inf, 0.0 },
        Vector3D{ 0.0, 0.0, 1.0 }));

    EXPECT_FALSE(plane.isValid());
}

TEST(PlaneTests, RejectNonFiniteNormal)
{
    Plane plane;

    const double nan = std::numeric_limits<double>::quiet_NaN();

    EXPECT_FALSE(plane.setParameters(
        Point3D{ 0.0, 0.0, 0.0 },
        Vector3D{ nan, 0.0, 1.0 }));

    EXPECT_FALSE(plane.isValid());
}

// Updating parameters

TEST(PlaneTests, SetParametersUpdatesPlane)
{
    Plane plane;

    ASSERT_TRUE(plane.setParameters(
        Point3D{ 0.0, 0.0, 0.0 },
        Vector3D{ 0.0, 0.0, 1.0 }));

    ASSERT_TRUE(plane.setParameters(
        Point3D{ 10.0, 20.0, 30.0 },
        Vector3D{ 0.0, 1.0, 0.0 }));

    EXPECT_TRUE(plane.isValid());

    EXPECT_NEAR(plane.point().x, 10.0, kTolerance);
    EXPECT_NEAR(plane.point().y, 20.0, kTolerance);
    EXPECT_NEAR(plane.point().z, 30.0, kTolerance);

    EXPECT_NEAR(plane.normal().x, 0.0, kTolerance);
    EXPECT_NEAR(plane.normal().y, 1.0, kTolerance);
    EXPECT_NEAR(plane.normal().z, 0.0, kTolerance);
}

TEST(PlaneTests, InvalidUpdatePreservesPreviousParameters)
{
    Plane plane;

    ASSERT_TRUE(plane.setParameters(
        Point3D{ 1.0, 2.0, 3.0 },
        Vector3D{ 0.0, 0.0, 1.0 }));

    EXPECT_FALSE(plane.setParameters(
        Point3D{ 10.0, 20.0, 30.0 },
        Vector3D{ 0.0, 0.0, 0.0 }));

    EXPECT_TRUE(plane.isValid());

    EXPECT_NEAR(plane.point().x, 1.0, kTolerance);
    EXPECT_NEAR(plane.point().y, 2.0, kTolerance);
    EXPECT_NEAR(plane.point().z, 3.0, kTolerance);

    EXPECT_NEAR(plane.normal().z, 1.0, kTolerance);
}
