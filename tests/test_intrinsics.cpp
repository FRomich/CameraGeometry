
#include <CameraGeometry/CameraIntrinsics.h>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

using namespace CameraGeometry;

namespace
{
    constexpr double kTolerance = 1e-9;

    CameraIntrinsics createDefaultIntrinsics()
    {
        CameraIntrinsics intrinsics;

        EXPECT_TRUE(CameraIntrinsics::create(
            intrinsics,
            1057.53223593,
            1057.05924908,
            960.96008,
            588.78281,
            -0.10498139,
            0.0483558,
            0.0,
            -0.00019102,
            0.00001405));

        return intrinsics;
    }
}

// Creation

TEST(CameraIntrinsicsTests, DefaultConstructorCreatesInvalidObject)
{
    const CameraIntrinsics intrinsics;

    EXPECT_FALSE(intrinsics.isValid());
}

TEST(CameraIntrinsicsTests, CreateWithValidParameters)
{
    const CameraIntrinsics intrinsics = createDefaultIntrinsics();

    EXPECT_TRUE(intrinsics.isValid());

    EXPECT_NEAR(intrinsics.fx(), 1057.53223593, kTolerance);
    EXPECT_NEAR(intrinsics.fy(), 1057.05924908, kTolerance);
    EXPECT_NEAR(intrinsics.cx(), 960.96008, kTolerance);
    EXPECT_NEAR(intrinsics.cy(), 588.78281, kTolerance);

    EXPECT_NEAR(intrinsics.k1(), -0.10498139, kTolerance);
    EXPECT_NEAR(intrinsics.k2(), 0.0483558, kTolerance);
    EXPECT_NEAR(intrinsics.k3(), 0.0, kTolerance);

    EXPECT_NEAR(intrinsics.p1(), -0.00019102, kTolerance);
    EXPECT_NEAR(intrinsics.p2(), 0.00001405, kTolerance);
}

TEST(CameraIntrinsicsTests, CreateWithDefaultDistortion)
{
    CameraIntrinsics intrinsics;

    ASSERT_TRUE(CameraIntrinsics::create(
        intrinsics,
        1000.0,
        1000.0,
        960.0,
        540.0));

    EXPECT_TRUE(intrinsics.isValid());

    EXPECT_DOUBLE_EQ(intrinsics.k1(), 0.0);
    EXPECT_DOUBLE_EQ(intrinsics.k2(), 0.0);
    EXPECT_DOUBLE_EQ(intrinsics.k3(), 0.0);
    EXPECT_DOUBLE_EQ(intrinsics.p1(), 0.0);
    EXPECT_DOUBLE_EQ(intrinsics.p2(), 0.0);
}

// Validation

TEST(CameraIntrinsicsTests, RejectZeroFocalLength)
{
    CameraIntrinsics intrinsics;

    EXPECT_FALSE(CameraIntrinsics::create(
        intrinsics,
        0.0,
        1000.0,
        960.0,
        540.0));

    EXPECT_FALSE(intrinsics.isValid());
}

TEST(CameraIntrinsicsTests, RejectNegativeFocalLength)
{
    CameraIntrinsics intrinsics;

    EXPECT_FALSE(CameraIntrinsics::create(
        intrinsics,
        1000.0,
        -1000.0,
        960.0,
        540.0));

    EXPECT_FALSE(intrinsics.isValid());
}

TEST(CameraIntrinsicsTests, RejectNonFiniteParameters)
{
    CameraIntrinsics intrinsics;

    const double nan = std::numeric_limits<double>::quiet_NaN();

    EXPECT_FALSE(CameraIntrinsics::create(
        intrinsics,
        1000.0,
        1000.0,
        nan,
        540.0));

    EXPECT_FALSE(intrinsics.isValid());
}

TEST(CameraIntrinsicsTests, RejectInfiniteParameters)
{
    CameraIntrinsics intrinsics;

    const double inf = std::numeric_limits<double>::infinity();

    EXPECT_FALSE(CameraIntrinsics::create(
        intrinsics,
        1000.0,
        inf,
        960.0,
        540.0));

    EXPECT_FALSE(intrinsics.isValid());
}

// Parameter update

TEST(CameraIntrinsicsTests, SetParametersUpdatesValues)
{
    CameraIntrinsics intrinsics = createDefaultIntrinsics();

    ASSERT_TRUE(intrinsics.setParameters(
        1200.0,
        1100.0,
        640.0,
        480.0));

    EXPECT_TRUE(intrinsics.isValid());

    EXPECT_DOUBLE_EQ(intrinsics.fx(), 1200.0);
    EXPECT_DOUBLE_EQ(intrinsics.fy(), 1100.0);
    EXPECT_DOUBLE_EQ(intrinsics.cx(), 640.0);
    EXPECT_DOUBLE_EQ(intrinsics.cy(), 480.0);

    EXPECT_DOUBLE_EQ(intrinsics.k1(), 0.0);
    EXPECT_DOUBLE_EQ(intrinsics.k2(), 0.0);
    EXPECT_DOUBLE_EQ(intrinsics.k3(), 0.0);
    EXPECT_DOUBLE_EQ(intrinsics.p1(), 0.0);
    EXPECT_DOUBLE_EQ(intrinsics.p2(), 0.0);
}

TEST(CameraIntrinsicsTests, SetParametersRejectsInvalidValues)
{
    CameraIntrinsics intrinsics = createDefaultIntrinsics();

    EXPECT_FALSE(intrinsics.setParameters(
        -100.0, 
        1000.0,
        960.0,
        540.0));

    EXPECT_TRUE(intrinsics.isValid());

    EXPECT_NEAR(intrinsics.fx(), 1057.53223593, kTolerance);
}

// Distortion

TEST(CameraIntrinsicsTests, DistortPointWithoutDistortion)
{
    CameraIntrinsics intrinsics;

    ASSERT_TRUE(CameraIntrinsics::create(
        intrinsics,
        1000.0,
        1000.0,
        960.0,
        540.0));

    const Point2D input{ 1200.0, 700.0 };
    Point2D output{};

    ASSERT_TRUE(intrinsics.distortPoint(input, output));

    EXPECT_NEAR(output.x, input.x, kTolerance);
    EXPECT_NEAR(output.y, input.y, kTolerance);
}

TEST(CameraIntrinsicsTests, DistortPrincipalPoint)
{
    CameraIntrinsics intrinsics = createDefaultIntrinsics();

    const Point2D input{
        intrinsics.cx(),
        intrinsics.cy()
    };

    Point2D output{};

    ASSERT_TRUE(intrinsics.distortPoint(input, output));

    EXPECT_NEAR(output.x, input.x, kTolerance);
    EXPECT_NEAR(output.y, input.y, kTolerance);
}

TEST(CameraIntrinsicsTests, DistortAndUndistortPoint)
{
    CameraIntrinsics intrinsics = createDefaultIntrinsics();

    const Point2D original{ 1307.0, 208.0 };

    Point2D distorted{};
    Point2D restored{};

    ASSERT_TRUE(intrinsics.distortPoint(original, distorted));
    ASSERT_TRUE(intrinsics.undistortPoint(distorted, restored));

    EXPECT_NEAR(restored.x, original.x, 1e-6);
    EXPECT_NEAR(restored.y, original.y, 1e-6);
}

TEST(CameraIntrinsicsTests, UndistortAndDistortPoint)
{
    CameraIntrinsics intrinsics = createDefaultIntrinsics();

    const Point2D original{ 1823.0, 1109.0 };

    Point2D undistorted{};
    Point2D restored{};

    ASSERT_TRUE(intrinsics.undistortPoint(original, undistorted));
    ASSERT_TRUE(intrinsics.distortPoint(undistorted, restored));

    EXPECT_NEAR(restored.x, original.x, 1e-6);
    EXPECT_NEAR(restored.y, original.y, 1e-6);
}

TEST(CameraIntrinsicsTests, DistortionFailsForInvalidIntrinsics)
{
    CameraIntrinsics intrinsics;

    const Point2D input{ 100.0, 200.0 };
    Point2D output{};

    EXPECT_FALSE(intrinsics.distortPoint(input, output));
    EXPECT_FALSE(intrinsics.undistortPoint(input, output));
}
