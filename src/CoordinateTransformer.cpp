#include <CameraGeometry/CoordinateTransformer.h>

#include <Eigen/Core>

#include <cmath>

namespace CameraGeometry
{

    namespace
    {

        constexpr double Epsilon = 1e-12;

        bool isFinite(const Point3D& point) noexcept
        {
            return std::isfinite(point.x) &&
                std::isfinite(point.y) &&
                std::isfinite(point.z);
        }

        Eigen::Matrix3d toEigen(const Matrix3x3& matrix)
        {
            Eigen::Matrix3d result;

            for (int row = 0; row < 3; ++row)
            {
                for (int col = 0; col < 3; ++col)
                    result(row, col) = matrix.m[row][col];
            }

            return result;
        }

    }

    bool CoordinateTransformer::setParameters(
        const CameraIntrinsics& intrinsics,
        const CameraPose& pose) noexcept
    {
        if (!intrinsics.isValid() || !pose.isValid())
            return false;

        m_intrinsics = intrinsics;
        m_pose = pose;
        m_valid = true;

        return true;
    }

    bool CoordinateTransformer::isValid() const noexcept
    {
        return m_valid &&
            m_intrinsics.isValid() &&
            m_pose.isValid();
    }

    bool CoordinateTransformer::cameraToWorld(
        const Point3D& cameraPoint,
        Point3D& worldPoint) const noexcept
    {
        if (!isValid() || !isFinite(cameraPoint))
            return false;

        const Eigen::Matrix3d rotation =
            toEigen(m_pose.rotation());

        const Eigen::Vector3d point(
            cameraPoint.x,
            cameraPoint.y,
            cameraPoint.z);

        const Eigen::Vector3d translation(
            m_pose.translation().x,
            m_pose.translation().y,
            m_pose.translation().z);

        const Eigen::Vector3d result =
            rotation * point + translation;

        if (!result.allFinite())
            return false;

        worldPoint = { result.x(), result.y(), result.z() };

        return true;
    }

    bool CoordinateTransformer::worldToCamera(
        const Point3D& worldPoint,
        Point3D& cameraPoint) const noexcept
    {
        if (!isValid() || !isFinite(worldPoint))
            return false;

        const Eigen::Matrix3d rotation =
            toEigen(m_pose.rotation());

        const Eigen::Vector3d point(
            worldPoint.x,
            worldPoint.y,
            worldPoint.z);

        const Eigen::Vector3d translation(
            m_pose.translation().x,
            m_pose.translation().y,
            m_pose.translation().z);

        const Eigen::Vector3d result =
            rotation.transpose() * (point - translation);

        if (!result.allFinite())
            return false;

        cameraPoint = { result.x(), result.y(), result.z() };

        return true;
    }

    bool CoordinateTransformer::worldToPixel(
        const Point3D& worldPoint,
        Point2D& pixel) const noexcept
    {
        Point3D cameraPoint;

        if (!worldToCamera(worldPoint, cameraPoint))
            return false;

        if (cameraPoint.z <= Epsilon)
            return false;

        Point2D undistorted
        {
            m_intrinsics.fx() * cameraPoint.x / cameraPoint.z
                + m_intrinsics.cx(),

            m_intrinsics.fy() * cameraPoint.y / cameraPoint.z
                + m_intrinsics.cy()
        };

        Point2D result;

        if (!m_intrinsics.distortPoint(undistorted, result))
            return false;

        pixel = result;

        return true;
    }

    bool CoordinateTransformer::pixelToPlane(
        const Point2D& pixel,
        const Plane& plane,
        Point3D& worldPoint) const noexcept
    {
        if (!isValid() || !plane.isValid())
            return false;

        // Remove lens distortion.
        Point2D undistorted;

        if (!m_intrinsics.undistortPoint(pixel, undistorted))
            return false;

        // Construct a ray in camera coordinates.
        const Eigen::Vector3d directionCamera(
            (undistorted.x - m_intrinsics.cx()) / m_intrinsics.fx(),
            (undistorted.y - m_intrinsics.cy()) / m_intrinsics.fy(),
            1.0);

        const Eigen::Matrix3d rotation =
            toEigen(m_pose.rotation());

        // Transform ray direction into world coordinates.
        const Eigen::Vector3d directionWorld =
            rotation * directionCamera;

        // Camera position is the ray origin.
        const Eigen::Vector3d origin(
            m_pose.translation().x,
            m_pose.translation().y,
            m_pose.translation().z);

        const Eigen::Vector3d planePoint(
            plane.point().x,
            plane.point().y,
            plane.point().z);

        const Eigen::Vector3d normal(
            plane.normal().x,
            plane.normal().y,
            plane.normal().z);

        const double denominator = normal.dot(directionWorld);

        // Ray is parallel to the plane.
        if (std::abs(denominator) < Epsilon)
            return false;

        const double t =
            normal.dot(planePoint - origin) / denominator;

        // Intersection must be in front of the camera.
        if (!std::isfinite(t) || t <= 0.0)
            return false;

        const Eigen::Vector3d result =
            origin + t * directionWorld;

        if (!result.allFinite())
            return false;

        worldPoint = { result.x(), result.y(), result.z() };

        return true;
    }

    bool CoordinateTransformer::distanceToPlane(
        const Point3D& point,
        const Plane& plane,
        double& distance) const noexcept
    {
        if (!isValid() || !plane.isValid() || !isFinite(point))
            return false;

        const Eigen::Vector3d p(point.x, point.y, point.z);

        const Eigen::Vector3d origin(
            plane.point().x,
            plane.point().y,
            plane.point().z);

        const Eigen::Vector3d normal(
            plane.normal().x,
            plane.normal().y,
            plane.normal().z);

        const double result = normal.dot(p - origin);

        if (!std::isfinite(result))
            return false;

        distance = result;
        return true;
    }

    bool CoordinateTransformer::projectToPlane(
        const Point3D& point,
        const Plane& plane,
        Point3D& projection) const noexcept
    {
        double distance = 0.0;

        if (!distanceToPlane(point, plane, distance))
            return false;

        const Eigen::Vector3d p(point.x, point.y, point.z);

        const Eigen::Vector3d normal(
            plane.normal().x,
            plane.normal().y,
            plane.normal().z);

        const Eigen::Vector3d result = p - distance * normal;

        if (!result.allFinite())
            return false;

        projection = { result.x(), result.y(), result.z() };
        return true;
    }

    bool CoordinateTransformer::distanceOnPlane(
        const Point3D& first,
        const Point3D& second,
        const Plane& plane,
        double& distance) const noexcept
    {
        Point3D firstProjection;
        Point3D secondProjection;

        if (!projectToPlane(first, plane, firstProjection) ||
            !projectToPlane(second, plane, secondProjection))
        {
            return false;
        }

        const Eigen::Vector3d a(
            firstProjection.x,
            firstProjection.y,
            firstProjection.z);

        const Eigen::Vector3d b(
            secondProjection.x,
            secondProjection.y,
            secondProjection.z);

        const double result = (b - a).norm();

        if (!std::isfinite(result))
            return false;

        distance = result;
        return true;
    }

    bool CoordinateTransformer::distanceOnPlane(
        const Point2D& first,
        const Point2D& second,
        const Plane& plane,
        double& distance) const noexcept
    {
        Point3D worldFirst;
        Point3D worldSecond;

        if (!pixelToPlane(first, plane, worldFirst))
            return false;

        if (!pixelToPlane(second, plane, worldSecond))
            return false;

        const double dx = worldSecond.x - worldFirst.x;
        const double dy = worldSecond.y - worldFirst.y;
        const double dz = worldSecond.z - worldFirst.z;

        const double result = std::sqrt(dx * dx + dy * dy + dz * dz);

        if (!std::isfinite(result))
            return false;

        distance = result;
        return true;
    }

}