#include <CameraGeometry/Plane.h>

#include <Eigen/Core>

#include <cmath>

namespace CameraGeometry
{

namespace
{

bool isFinite(const Point3D& point) noexcept
{
    return std::isfinite(point.x) &&
           std::isfinite(point.y) &&
           std::isfinite(point.z);
}

bool isFinite(const Vector3D& vector) noexcept
{
    return std::isfinite(vector.x) &&
           std::isfinite(vector.y) &&
           std::isfinite(vector.z);
}

}

bool Plane::setParameters(
    const Point3D& point,
    const Vector3D& normal) noexcept
{
    if (!isFinite(point) || !isFinite(normal))
        return false;

    Eigen::Vector3d n(normal.x, normal.y, normal.z);

    const double length = n.norm();

    if (!std::isfinite(length) || length <= 1e-12)
        return false;

    n.normalize();

    m_point = point;
    m_normal = { n.x(), n.y(), n.z() };
    m_valid = true;

    return true;
}

bool Plane::isValid() const noexcept
{
    if (!m_valid || !isFinite(m_point) || !isFinite(m_normal))
        return false;

    const double length =
        std::sqrt(
            m_normal.x * m_normal.x +
            m_normal.y * m_normal.y +
            m_normal.z * m_normal.z);

    return std::isfinite(length) &&
           std::abs(length - 1.0) <= 1e-6;
}

}