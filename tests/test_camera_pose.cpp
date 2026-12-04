
#include <CameraGeometry/CameraPose.h>

#include <gtest/gtest.h>

#include <limits>

using namespace CameraGeometry;

namespace
{
    constexpr double kTolerance = 1e-9;

    Matrix3x3 identityMatrix()
    {
        Matrix3x3 matrix{};

        matrix.m[0][0] = 1.0;
        matrix.m[1][1] = 1.0;
        matrix.m[2][2] = 1.0;

        return matrix;
    }

    Matrix3x3 rotationZ90()
    {
        Matrix3x3 matrix{};

        matrix.m[0][0] = 0.0;
        matrix.m[0][1] = -1.0;
        matrix.m[1][0] = 1.0;
        matrix.m[1][1] = 0.0;
        matrix.m[2][2] = 1.0;

        return matrix;
    }

    Matrix3x3 leftHandedMatrix()
    {
        Matrix3x3 matrix = identityMatrix();

        matrix.m[2][2] = -1.0;

        return matrix;
    }
}

// Default construction

TEST(CameraPoseTests, DefaultConstructorCreatesInvalidPose)
{
    const CameraPose pose;

    EXPECT_FALSE(pose.isValid());
}

// Valid parameters

TEST(CameraPoseTests, SetIdentityPose)
{
    CameraPose pose;

    const Point3D translation{ 1.0, 2.0, 3.0 };
    const Matrix3x3 rotation = identityMatrix();

    ASSERT_TRUE(pose.setParameters(translation, rotation));

    EXPECT_TRUE(pose.isValid());

    EXPECT_NEAR(pose.translation().x, 1.0, kTolerance);
    EXPECT_NEAR(pose.translation().y, 2.0, kTolerance);
    EXPECT_NEAR(pose.translation().z, 3.0, kTolerance);
}

TEST(CameraPoseTests, SetRotatedPose)
{
    CameraPose pose;

    const Point3D translation{ 10.0, 20.0, 30.0 };
    const Matrix3x3 rotation = rotationZ90();

    ASSERT_TRUE(pose.setParameters(translation, rotation));

    EXPECT_TRUE(pose.isValid());

    EXPECT_NEAR(pose.rotation().m[0][0], 0.0, kTolerance);
    EXPECT_NEAR(pose.rotation().m[0][1], -1.0, kTolerance);
    EXPECT_NEAR(pose.rotation().m[1][0], 1.0, kTolerance);
    EXPECT_NEAR(pose.rotation().m[1][1], 0.0, kTolerance);
    EXPECT_NEAR(pose.rotation().m[2][2], 1.0, kTolerance);
}

TEST(CameraPoseTests, AcceptLeftHandedCoordinateSystem)
{
    CameraPose pose;

    const Point3D translation{ 0.0, 0.0, 0.0 };
    const Matrix3x3 rotation = leftHandedMatrix();

    ASSERT_TRUE(pose.setParameters(translation, rotation));

    EXPECT_TRUE(pose.isValid());

    EXPECT_NEAR(pose.rotation().m[0][0], 1.0, kTolerance);
    EXPECT_NEAR(pose.rotation().m[1][1], 1.0, kTolerance);
    EXPECT_NEAR(pose.rotation().m[2][2], -1.0, kTolerance);
}

// Invalid rotation matrices

TEST(CameraPoseTests, RejectZeroMatrix)
{
    CameraPose pose;

    const Matrix3x3 rotation{};

    EXPECT_FALSE(pose.setParameters(
        Point3D{ 0.0, 0.0, 0.0 },
        rotation));

    EXPECT_FALSE(pose.isValid());
}

TEST(CameraPoseTests, RejectNonOrthogonalMatrix)
{
    CameraPose pose;

    Matrix3x3 rotation = identityMatrix();

    rotation.m[0][0] = 2.0;

    EXPECT_FALSE(pose.setParameters(
        Point3D{ 0.0, 0.0, 0.0 },
        rotation));

    EXPECT_FALSE(pose.isValid());
}

TEST(CameraPoseTests, RejectSingularMatrix)
{
    CameraPose pose;

    Matrix3x3 rotation = identityMatrix();

    rotation.m[2][2] = 0.0;

    EXPECT_FALSE(pose.setParameters(
        Point3D{ 0.0, 0.0, 0.0 },
        rotation));

    EXPECT_FALSE(pose.isValid());
}

TEST(CameraPoseTests, RejectMatrixWithNonFiniteValue)
{
    CameraPose pose;

    Matrix3x3 rotation = identityMatrix();

    rotation.m[0][0] = std::numeric_limits<double>::quiet_NaN();

    EXPECT_FALSE(pose.setParameters(
        Point3D{ 0.0, 0.0, 0.0 },
        rotation));

    EXPECT_FALSE(pose.isValid());
}

TEST(CameraPoseTests, RejectMatrixWithInfiniteValue)
{
    CameraPose pose;

    Matrix3x3 rotation = identityMatrix();

    rotation.m[1][1] = std::numeric_limits<double>::infinity();

    EXPECT_FALSE(pose.setParameters(
        Point3D{ 0.0, 0.0, 0.0 },
        rotation));

    EXPECT_FALSE(pose.isValid());
}

// Invalid translation

TEST(CameraPoseTests, RejectTranslationWithNaN)
{
    CameraPose pose;

    const double nan = std::numeric_limits<double>::quiet_NaN();

    EXPECT_FALSE(pose.setParameters(
        Point3D{ nan, 0.0, 0.0 },
        identityMatrix()));

    EXPECT_FALSE(pose.isValid());
}

TEST(CameraPoseTests, RejectTranslationWithInfinity)
{
    CameraPose pose;

    const double inf = std::numeric_limits<double>::infinity();

    EXPECT_FALSE(pose.setParameters(
        Point3D{ 0.0, inf, 0.0 },
        identityMatrix()));

    EXPECT_FALSE(pose.isValid());
}

// Updating parameters

TEST(CameraPoseTests, UpdatePose)
{
    CameraPose pose;

    ASSERT_TRUE(pose.setParameters(
        Point3D{ 1.0, 2.0, 3.0 },
        identityMatrix()));

    ASSERT_TRUE(pose.setParameters(
        Point3D{ 10.0, 20.0, 30.0 },
        rotationZ90()));

    EXPECT_TRUE(pose.isValid());

    EXPECT_NEAR(pose.translation().x, 10.0, kTolerance);
    EXPECT_NEAR(pose.translation().y, 20.0, kTolerance);
    EXPECT_NEAR(pose.translation().z, 30.0, kTolerance);
}

TEST(CameraPoseTests, InvalidUpdatePreservesPreviousParameters)
{
    CameraPose pose;

    ASSERT_TRUE(pose.setParameters(
        Point3D{ 1.0, 2.0, 3.0 },
        identityMatrix()));

    Matrix3x3 invalidRotation{};

    EXPECT_FALSE(pose.setParameters(
        Point3D{ 10.0, 20.0, 30.0 },
        invalidRotation));

    EXPECT_TRUE(pose.isValid());

    EXPECT_NEAR(pose.translation().x, 1.0, kTolerance);
    EXPECT_NEAR(pose.translation().y, 2.0, kTolerance);
    EXPECT_NEAR(pose.translation().z, 3.0, kTolerance);

    EXPECT_NEAR(pose.rotation().m[0][0], 1.0, kTolerance);
    EXPECT_NEAR(pose.rotation().m[1][1], 1.0, kTolerance);
    EXPECT_NEAR(pose.rotation().m[2][2], 1.0, kTolerance);
}
