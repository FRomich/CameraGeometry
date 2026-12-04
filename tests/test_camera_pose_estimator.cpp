
#include <CameraGeometry/CameraPoseEstimator.h>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

using namespace CameraGeometry;

namespace
{
    constexpr double kTolerance = 1e-6;
    constexpr double rotTolerance = 1e-3;
    constexpr double distTolerance = 0.1;
    constexpr double kMaxReprojectionError = 1.0;

    CameraIntrinsics createIntrinsics()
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

    ImagePoints createImagePoints()
    {
        ImagePoints points{};

        points.rt = Point2D{ 1307.0, 205.0 };
        points.rb = Point2D{ 1833.0, 1103.0 };
        points.lt = Point2D{ 601.0, 208.0 };
        points.lb = Point2D{ 75.0, 956.0 };

        return points;
    }

    PointDistances createDistances()
    {
        PointDistances distances{};

        distances.rt_rb = 1444.0;
        distances.rt_lt = 1170.0;
        distances.rt_lb = 1802.0;
        distances.rb_lt = 1844.0;
        distances.rb_lb = 1174.0;
        distances.lt_lb = 1346.0;

        return distances;
    }
}

// Initialization

TEST(CameraPoseEstimatorTests, DefaultConstructorCreatesInvalidEstimator)
{
    const CameraPoseEstimator estimator;

    EXPECT_FALSE(estimator.isValid());
}

TEST(CameraPoseEstimatorTests, SetValidIntrinsics)
{
    CameraPoseEstimator estimator;

    ASSERT_TRUE(estimator.setIntrinsics(createIntrinsics()));

    EXPECT_TRUE(estimator.isValid());
}

TEST(CameraPoseEstimatorTests, RejectInvalidIntrinsics)
{
    CameraPoseEstimator estimator;

    const CameraIntrinsics intrinsics;

    EXPECT_FALSE(estimator.setIntrinsics(intrinsics));
    EXPECT_FALSE(estimator.isValid());
}

TEST(CameraPoseEstimatorTests, RejectCalculationBeforeInitialization)
{
    const CameraPoseEstimator estimator;

    CameraPose pose;
    double reprojectionError = 0.0;

    EXPECT_FALSE(estimator.calculate(
        createImagePoints(),
        createDistances(),
        pose,
        reprojectionError));
}

// Pose estimation

TEST(CameraPoseEstimatorTests, CalculatePoseWithValidInput)
{
    CameraPoseEstimator estimator;

    ASSERT_TRUE(estimator.setIntrinsics(createIntrinsics()));

    CameraPose pose;
    double reprojectionError = 0.0;

    ASSERT_TRUE(estimator.calculate(
        createImagePoints(),
        createDistances(),
        pose,
        reprojectionError));

    EXPECT_TRUE(pose.isValid());

    EXPECT_TRUE(std::isfinite(reprojectionError));
    EXPECT_GE(reprojectionError, 0.0);
    EXPECT_LT(reprojectionError, kMaxReprojectionError);
}

TEST(CameraPoseEstimatorTests, CalculatePoseProducesFiniteTranslation)
{
    CameraPoseEstimator estimator;

    ASSERT_TRUE(estimator.setIntrinsics(createIntrinsics()));

    CameraPose pose;
    double reprojectionError = 0.0;

    ASSERT_TRUE(estimator.calculate(
        createImagePoints(),
        createDistances(),
        pose,
        reprojectionError));
    
    EXPECT_NEAR(pose.translation().x, 599.826, distTolerance);
    EXPECT_NEAR(pose.translation().y, 1700.7, distTolerance);
    EXPECT_NEAR(pose.translation().z, 657.368, distTolerance);


    EXPECT_TRUE(std::isfinite(pose.translation().x));
    EXPECT_TRUE(std::isfinite(pose.translation().y));
    EXPECT_TRUE(std::isfinite(pose.translation().z));
}

TEST(CameraPoseEstimatorTests, CalculatePoseProducesFiniteRotation)
{
    CameraPoseEstimator estimator;

    ASSERT_TRUE(estimator.setIntrinsics(createIntrinsics()));

    CameraPose pose;
    double reprojectionError = 0.0;

    ASSERT_TRUE(estimator.calculate(
        createImagePoints(),
        createDistances(),
        pose,
        reprojectionError));

    const Matrix3x3& rotation = pose.rotation();

    double test[3][3] = {
        {0.999995,  -0.0013291, -0.00280054},
        { -0.0012193, 0.66196, -0.749538},
        { -0.00285006, - 0.749538, - 0.661956}
    };

    for (int row = 0; row < 3; ++row)
    {
        for (int column = 0; column < 3; ++column)
        {
            EXPECT_TRUE(std::isfinite(rotation.m[row][column]));
            EXPECT_NEAR(rotation.m[row][column], test[row][column], rotTolerance);
        }
    }
}

// Invalid image points

TEST(CameraPoseEstimatorTests, RejectNonFiniteImagePoint)
{
    CameraPoseEstimator estimator;

    ASSERT_TRUE(estimator.setIntrinsics(createIntrinsics()));

    ImagePoints points = createImagePoints();

    points.rt.x = std::numeric_limits<double>::quiet_NaN();

    CameraPose pose;
    double reprojectionError = 0.0;

    EXPECT_FALSE(estimator.calculate(
        points,
        createDistances(),
        pose,
        reprojectionError));
}

// Invalid distances

TEST(CameraPoseEstimatorTests, RejectZeroDistance)
{
    CameraPoseEstimator estimator;

    ASSERT_TRUE(estimator.setIntrinsics(createIntrinsics()));

    PointDistances distances = createDistances();

    distances.rt_rb = 0.0;

    CameraPose pose;
    double reprojectionError = 0.0;

    EXPECT_FALSE(estimator.calculate(
        createImagePoints(),
        distances,
        pose,
        reprojectionError));
}

TEST(CameraPoseEstimatorTests, RejectNegativeDistance)
{
    CameraPoseEstimator estimator;

    ASSERT_TRUE(estimator.setIntrinsics(createIntrinsics()));

    PointDistances distances = createDistances();

    distances.rt_lt = -100.0;

    CameraPose pose;
    double reprojectionError = 0.0;

    EXPECT_FALSE(estimator.calculate(
        createImagePoints(),
        distances,
        pose,
        reprojectionError));
}

TEST(CameraPoseEstimatorTests, RejectNonFiniteDistance)
{
    CameraPoseEstimator estimator;

    ASSERT_TRUE(estimator.setIntrinsics(createIntrinsics()));

    PointDistances distances = createDistances();

    distances.rb_lb = std::numeric_limits<double>::infinity();

    CameraPose pose;
    double reprojectionError = 0.0;

    EXPECT_FALSE(estimator.calculate(
        createImagePoints(),
        distances,
        pose,
        reprojectionError));
}

// Invalid geometry

TEST(CameraPoseEstimatorTests, RejectInconsistentDistances)
{
    CameraPoseEstimator estimator;

    ASSERT_TRUE(estimator.setIntrinsics(createIntrinsics()));

    PointDistances distances = createDistances();

    distances.rt_rb = 100.0;
    distances.rt_lt = 100.0;
    distances.rt_lb = 5000.0;

    CameraPose pose;
    double reprojectionError = 0.0;

    EXPECT_FALSE(estimator.calculate(
        createImagePoints(),
        distances,
        pose,
        reprojectionError));
}
