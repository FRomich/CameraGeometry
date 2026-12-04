#pragma once

#include "Export.h"
#include "Point3D.h"
#include "Vector3D.h"

namespace CameraGeometry
{

/// <summary>
/// Plane defined by a point and a normal vector in world coordinates.
/// The normal vector is normalized internally.
/// </summary>
class CAMERAGEOMETRY_API Plane
{
public:

    Plane() = default;

    /// <summary>
    /// Sets plane position and normal.
    /// </summary>
    /// <param name="point">Point on the plane.</param>
    /// <param name="normal">Plane normal vector.</param>
    /// <returns>True if parameters are valid.</returns>
    [[nodiscard]]
    bool setParameters(
        const Point3D& point,
        const Vector3D& normal) noexcept;

    /// <summary>
    /// Checks whether the plane is valid.
    /// </summary>
    [[nodiscard]]
    bool isValid() const noexcept;

    [[nodiscard]]
    const Point3D& point() const noexcept { return m_point; }

    [[nodiscard]]
    const Vector3D& normal() const noexcept { return m_normal; }

private:

    Point3D m_point;
    Vector3D m_normal;
    bool m_valid = false;
};

}