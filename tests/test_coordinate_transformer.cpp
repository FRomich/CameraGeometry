
#include <CameraGeometry/CoordinateTransformer.h>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

using namespace CameraGeometry;

namespace
{
    constexpr double kTolerance = 1e-8;

    Matrix3x3 identityMatrix()
    {
        Matrix3x3 matrix{};

        matrix.m[0][0] = 1.0;
        matrix.m[1][1] = 1.0;
        matrix.m[2][2] = 1.0;

        return matrix;
    }

    CameraIntrinsics createIntrinsics()
    {
        CameraIntrinsics intrinsics;

        EXPECT_TRUE(CameraIntrinsics::create(
            intrinsics,
            1000.0,
            1000.0,
            500.0,
            400.0));

        return intrinsics;
    }

    CameraPose createPose(
        const Point3D& translation = Point3D{ 0.0, 0.0, 0.0 })
    {
        CameraPose pose;

        EXPECT_TRUE(pose.setParameters(
            translation,
            identityMatrix()));

        return pose;
    }

    Plane createPlane(
        const Point3D& point = Point3D{ 0.0, 0.0, 10.0 },
        const Vector3D& normal = Vector3D{ 0.0, 0.0, 1.0 })
    {
        Plane plane;

        EXPECT_TRUE(plane.setParameters(point, normal));

        return plane;
    }

    CoordinateTransformer createTransformer(
        const Point3D& translation = Point3D{ 0.0, 0.0, 0.0 })
    {
        CoordinateTransformer transformer;

        EXPECT_TRUE(transformer.setParameters(
            createIntrinsics(),
            createPose(translation)));

        return transformer;
    }
}

// Initialization

TEST(CoordinateTransformerTests, DefaultConstructorCreatesInvalidObject)
{
    const CoordinateTransformer transformer;

    EXPECT_FALSE(transformer.isValid());
}

TEST(CoordinateTransformerTests, SetValidParameters)
{
    CoordinateTransformer transformer;

    ASSERT_TRUE(transformer.setParameters(
        createIntrinsics(),
        createPose()));

    EXPECT_TRUE(transformer.isValid());
}

TEST(CoordinateTransformerTests, RejectInvalidIntrinsics)
{
    CoordinateTransformer transformer;

    const CameraIntrinsics intrinsics;
    const CameraPose pose = createPose();

    EXPECT_FALSE(transformer.setParameters(intrinsics, pose));
    EXPECT_FALSE(transformer.isValid());
}

TEST(CoordinateTransformerTests, RejectInvalidPose)
{
    CoordinateTransformer transformer;

    const CameraIntrinsics intrinsics = createIntrinsics();
    const CameraPose pose;

    EXPECT_FALSE(transformer.setParameters(intrinsics, pose));
    EXPECT_FALSE(transformer.isValid());
}

// Camera <-> World

TEST(CoordinateTransformerTests, CameraToWorldWithIdentityPose)
{
    const CoordinateTransformer transformer = createTransformer();

    const Point3D cameraPoint{ 1.0, 2.0, 3.0 };
    Point3D worldPoint{};

    ASSERT_TRUE(transformer.cameraToWorld(cameraPoint, worldPoint));

    EXPECT_NEAR(worldPoint.x, 1.0, kTolerance);
    EXPECT_NEAR(worldPoint.y, 2.0, kTolerance);
    EXPECT_NEAR(worldPoint.z, 3.0, kTolerance);
}

TEST(CoordinateTransformerTests, CameraToWorldWithTranslation)
{
    const CoordinateTransformer transformer =
        createTransformer(Point3D{ 10.0, 20.0, 30.0 });

    const Point3D cameraPoint{ 1.0, 2.0, 3.0 };
    Point3D worldPoint{};

    ASSERT_TRUE(transformer.cameraToWorld(cameraPoint, worldPoint));

    EXPECT_NEAR(worldPoint.x, 11.0, kTolerance);
    EXPECT_NEAR(worldPoint.y, 22.0, kTolerance);
    EXPECT_NEAR(worldPoint.z, 33.0, kTolerance);
}

TEST(CoordinateTransformerTests, WorldToCameraWithTranslation)
{
    const CoordinateTransformer transformer =
        createTransformer(Point3D{ 10.0, 20.0, 30.0 });

    const Point3D worldPoint{ 11.0, 22.0, 33.0 };
    Point3D cameraPoint{};

    ASSERT_TRUE(transformer.worldToCamera(worldPoint, cameraPoint));

    EXPECT_NEAR(cameraPoint.x, 1.0, kTolerance);
    EXPECT_NEAR(cameraPoint.y, 2.0, kTolerance);
    EXPECT_NEAR(cameraPoint.z, 3.0, kTolerance);
}

TEST(CoordinateTransformerTests, CameraWorldRoundTrip)
{
    const CoordinateTransformer transformer =
        createTransformer(Point3D{ 100.0, 200.0, 300.0 });

    const Point3D original{ 15.0, 25.0, 35.0 };

    Point3D worldPoint{};
    Point3D restored{};

    ASSERT_TRUE(transformer.cameraToWorld(original, worldPoint));
    ASSERT_TRUE(transformer.worldToCamera(worldPoint, restored));

    EXPECT_NEAR(restored.x, original.x, kTolerance);
    EXPECT_NEAR(restored.y, original.y, kTolerance);
    EXPECT_NEAR(restored.z, original.z, kTolerance);
}

// World -> Pixel

TEST(CoordinateTransformerTests, WorldToPixelAtPrincipalPoint)
{
    const CoordinateTransformer transformer = createTransformer();

    const Point3D worldPoint{ 0.0, 0.0, 10.0 };
    Point2D pixel{};

    ASSERT_TRUE(transformer.worldToPixel(worldPoint, pixel));

    EXPECT_NEAR(pixel.x, 500.0, kTolerance);
    EXPECT_NEAR(pixel.y, 400.0, kTolerance);
}

TEST(CoordinateTransformerTests, WorldToPixelWithHorizontalOffset)
{
    const CoordinateTransformer transformer = createTransformer();

    const Point3D worldPoint{ 1.0, 0.0, 10.0 };
    Point2D pixel{};

    ASSERT_TRUE(transformer.worldToPixel(worldPoint, pixel));

    EXPECT_NEAR(pixel.x, 600.0, kTolerance);
    EXPECT_NEAR(pixel.y, 400.0, kTolerance);
}

TEST(CoordinateTransformerTests, WorldToPixelWithVerticalOffset)
{
    const CoordinateTransformer transformer = createTransformer();

    const Point3D worldPoint{ 0.0, 1.0, 10.0 };
    Point2D pixel{};

    ASSERT_TRUE(transformer.worldToPixel(worldPoint, pixel));

    EXPECT_NEAR(pixel.x, 500.0, kTolerance);
    EXPECT_NEAR(pixel.y, 500.0, kTolerance);
}

TEST(CoordinateTransformerTests, WorldToPixelRejectsPointBehindCamera)
{
    const CoordinateTransformer transformer = createTransformer();

    const Point3D worldPoint{ 0.0, 0.0, -10.0 };
    Point2D pixel{};

    EXPECT_FALSE(transformer.worldToPixel(worldPoint, pixel));
}

// Pixel -> Plane

TEST(CoordinateTransformerTests, PixelToPlaneAtPrincipalPoint)
{
    const CoordinateTransformer transformer = createTransformer();
    const Plane plane = createPlane();

    const Point2D pixel{ 500.0, 400.0 };
    Point3D worldPoint{};

    ASSERT_TRUE(transformer.pixelToPlane(pixel, plane, worldPoint));

    EXPECT_NEAR(worldPoint.x, 0.0, kTolerance);
    EXPECT_NEAR(worldPoint.y, 0.0, kTolerance);
    EXPECT_NEAR(worldPoint.z, 10.0, kTolerance);
}

TEST(CoordinateTransformerTests, PixelToPlaneWithHorizontalOffset)
{
    const CoordinateTransformer transformer = createTransformer();
    const Plane plane = createPlane();

    const Point2D pixel{ 600.0, 400.0 };
    Point3D worldPoint{};

    ASSERT_TRUE(transformer.pixelToPlane(pixel, plane, worldPoint));

    EXPECT_NEAR(worldPoint.x, 1.0, kTolerance);
    EXPECT_NEAR(worldPoint.y, 0.0, kTolerance);
    EXPECT_NEAR(worldPoint.z, 10.0, kTolerance);
}

TEST(CoordinateTransformerTests, PixelToPlaneWithVerticalOffset)
{
    const CoordinateTransformer transformer = createTransformer();
    const Plane plane = createPlane();

    const Point2D pixel{ 500.0, 500.0 };
    Point3D worldPoint{};

    ASSERT_TRUE(transformer.pixelToPlane(pixel, plane, worldPoint));

    EXPECT_NEAR(worldPoint.x, 0.0, kTolerance);
    EXPECT_NEAR(worldPoint.y, 1.0, kTolerance);
    EXPECT_NEAR(worldPoint.z, 10.0, kTolerance);
}

TEST(CoordinateTransformerTests, PixelToPlaneRejectsParallelRay)
{
    const CoordinateTransformer transformer = createTransformer();

    const Plane plane = createPlane(
        Point3D{ 10.0, 0.0, 0.0 },
        Vector3D{ 1.0, 0.0, 0.0 });

    const Point2D pixel{ 500.0, 400.0 };
    Point3D worldPoint{};

    EXPECT_FALSE(transformer.pixelToPlane(pixel, plane, worldPoint));
}

TEST(CoordinateTransformerTests, PixelToPlaneRejectsInvalidPlane)
{
    const CoordinateTransformer transformer = createTransformer();

    const Plane plane;

    const Point2D pixel{ 500.0, 400.0 };
    Point3D worldPoint{};

    EXPECT_FALSE(transformer.pixelToPlane(pixel, plane, worldPoint));
}

// Distance to plane

TEST(CoordinateTransformerTests, DistanceToPlane)
{
    const CoordinateTransformer transformer = createTransformer();
    const Plane plane = createPlane();

    const Point3D point{ 0.0, 0.0, 13.0 };
    double distance = 0.0;

    ASSERT_TRUE(transformer.distanceToPlane(point, plane, distance));

    EXPECT_NEAR(distance, 3.0, kTolerance);
}

TEST(CoordinateTransformerTests, DistanceToPlaneIsSigned)
{
    const CoordinateTransformer transformer = createTransformer();
    const Plane plane = createPlane();

    const Point3D point{ 0.0, 0.0, 7.0 };
    double distance = 0.0;

    ASSERT_TRUE(transformer.distanceToPlane(point, plane, distance));

    EXPECT_NEAR(distance, -3.0, kTolerance);
}

// Projection onto plane

TEST(CoordinateTransformerTests, ProjectToPlane)
{
    const CoordinateTransformer transformer = createTransformer();
    const Plane plane = createPlane();

    const Point3D point{ 2.0, 3.0, 15.0 };
    Point3D projection{};

    ASSERT_TRUE(transformer.projectToPlane(point, plane, projection));

    EXPECT_NEAR(projection.x, 2.0, kTolerance);
    EXPECT_NEAR(projection.y, 3.0, kTolerance);
    EXPECT_NEAR(projection.z, 10.0, kTolerance);
}

// Distance on plane

TEST(CoordinateTransformerTests, DistanceOnPlane)
{
    const CoordinateTransformer transformer = createTransformer();
    const Plane plane = createPlane();

    const Point3D first{ 0.0, 0.0, 15.0 };
    const Point3D second{ 3.0, 4.0, 20.0 };

    double distance = 0.0;

    ASSERT_TRUE(transformer.distanceOnPlane(
        first,
        second,
        plane,
        distance));

    EXPECT_NEAR(distance, 5.0, kTolerance);
}

TEST(CoordinateTransformerTests, DistanceOnPlaneFromPixels)
{
    const CoordinateTransformer transformer = createTransformer();
    const Plane plane = createPlane();

    const Point2D first{ 500.0, 400.0 };
    const Point2D second{ 600.0, 400.0 };

    double distance = 0.0;

    ASSERT_TRUE(transformer.distanceOnPlane(
        first,
        second,
        plane,
        distance));

    EXPECT_NEAR(distance, 1.0, kTolerance);
}

TEST(CoordinateTransformerTests, DistanceOnPlaneFromPixelsWithBothOffsets)
{
    const CoordinateTransformer transformer = createTransformer();
    const Plane plane = createPlane();

    const Point2D first{ 500.0, 400.0 };
    const Point2D second{ 800.0, 800.0 };

    double distance = 0.0;

    ASSERT_TRUE(transformer.distanceOnPlane(
        first,
        second,
        plane,
        distance));

    EXPECT_NEAR(distance, 5.0, kTolerance);
}

// Invalid transformer

TEST(CoordinateTransformerTests, OperationsFailForInvalidTransformer)
{
    const CoordinateTransformer transformer;

    Point3D worldPoint{};
    Point3D cameraPoint{};
    Point2D pixel{};

    double distance = 0.0;

    const Point3D point{ 1.0, 2.0, 3.0 };
    const Point2D imagePoint{ 500.0, 400.0 };
    const Plane plane = createPlane();

    EXPECT_FALSE(transformer.cameraToWorld(point, worldPoint));
    EXPECT_FALSE(transformer.worldToCamera(point, cameraPoint));
    EXPECT_FALSE(transformer.worldToPixel(point, pixel));

    EXPECT_FALSE(transformer.pixelToPlane(imagePoint, plane, worldPoint));

    EXPECT_FALSE(transformer.distanceToPlane(point, plane, distance));
    EXPECT_FALSE(transformer.projectToPlane(point, plane, worldPoint));

    EXPECT_FALSE(transformer.distanceOnPlane(
        point, point, plane, distance));

    EXPECT_FALSE(transformer.distanceOnPlane(
        imagePoint, imagePoint, plane, distance));
}
