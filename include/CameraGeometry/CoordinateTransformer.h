#pragma once

#include "Export.h"
#include "CameraIntrinsics.h"
#include "CameraPose.h"
#include "Plane.h"

namespace CameraGeometry
{

/// <summary>
/// Transforms coordinates between camera, world and image spaces.
///
/// Camera coordinates use the X-right, Y-down, Z-forward convention.
/// In the world frame used by CameraPoseEstimator, the origin is lt,
/// +X points from lt to rt, +Y points from lt to lb, and +Z is opposite
/// to the normal given by X cross Y (a left-handed coordinate system).
/// Camera pose transforms camera coordinates into world coordinates:
///
/// P_world = R * P_camera + t
/// </summary>
class CAMERAGEOMETRY_API CoordinateTransformer
{
public:

    CoordinateTransformer() = default;

    /// <summary>
    /// Sets camera intrinsics and pose.
    /// </summary>
    /// <param name="intrinsics">Camera intrinsic parameters.</param>
    /// <param name="pose">Camera pose in world coordinates.</param>
    /// <returns>True if parameters are valid.</returns>
    [[nodiscard]]
    bool setParameters(
        const CameraIntrinsics& intrinsics,
        const CameraPose& pose) noexcept;

    /// <summary>
    /// Checks whether the transformer is initialized.
    /// </summary>
    [[nodiscard]]
    bool isValid() const noexcept;

    /// <summary>
    /// Transforms a point from camera coordinates to world coordinates.
    /// </summary>
    /// <returns>True if transformation succeeds.</returns>
    [[nodiscard]]
    bool cameraToWorld(
        const Point3D& cameraPoint,
        Point3D& worldPoint) const noexcept;

    /// <summary>
    /// Transforms a point from world coordinates to camera coordinates.
    /// </summary>
    /// <returns>True if transformation succeeds.</returns>
    [[nodiscard]]
    bool worldToCamera(
        const Point3D& worldPoint,
        Point3D& cameraPoint) const noexcept;

    /// <summary>
    /// Projects a world point onto the image.
    /// </summary>
    /// <returns>True if projection succeeds.</returns>
    [[nodiscard]]
    bool worldToPixel(
        const Point3D& worldPoint,
        Point2D& pixel) const noexcept;

    /// <summary>
    /// Intersects a pixel ray with a world plane.
    /// </summary>
    /// <param name="pixel">Image point in pixel coordinates.</param>
    /// <param name="plane">Target plane in world coordinates.</param>
    /// <param name="worldPoint">Intersection point in world coordinates.</param>
    /// <returns>True if a valid intersection exists.</returns>
    [[nodiscard]]
    bool pixelToPlane(
        const Point2D& pixel,
        const Plane& plane,
        Point3D& worldPoint) const noexcept;

    /// <summary>
/// Calculates signed distance from a point to a plane.
/// </summary>
/// <param name="point">Point in world coordinates.</param>
/// <param name="plane">Reference plane.</param>
/// <param name="distance">Signed distance along the plane normal.</param>
/// <returns>True if calculation succeeds.</returns>
    [[nodiscard]]
    bool distanceToPlane(
        const Point3D& point,
        const Plane& plane,
        double& distance) const noexcept;

    /// <summary>
    /// Projects a point onto a plane along its normal.
    /// </summary>
    /// <returns>True if projection succeeds.</returns>
    [[nodiscard]]
    bool projectToPlane(
        const Point3D& point,
        const Plane& plane,
        Point3D& projection) const noexcept;

    /// <summary>
    /// Calculates distance between two points projected onto a plane.
    /// </summary>
    /// <returns>True if calculation succeeds.</returns>
    [[nodiscard]]
    bool distanceOnPlane(
        const Point3D& first,
        const Point3D& second,
        const Plane& plane,
        double& distance) const noexcept;

    /// <summary>
    /// Calculates the distance between two image points on a plane.
    /// </summary>
    /// <param name="first">First image point in pixels.</param>
    /// <param name="second">Second image point in pixels.</param>
    /// <param name="plane">Target plane in world coordinates.</param>
    /// <param name="distance">Calculated distance in world units.</param>
    /// <returns>True if the distance was calculated successfully.</returns>
    bool distanceOnPlane(
        const Point2D& first,
        const Point2D& second,
        const Plane& plane,
        double& distance) const noexcept;

private:

    CameraIntrinsics m_intrinsics;
    CameraPose m_pose;

    bool m_valid = false;
};

}