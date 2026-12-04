#pragma once

#include "Export.h"
#include "Point3D.h"
#include "Matrix3x3.h"

namespace CameraGeometry
{

    /// <summary>
    /// Camera pose defined by translation and an orthogonal camera-to-world transform.
    /// The pose transforms points from camera coordinates
    /// to world coordinates:
    /// P_world = R * P_camera + t
    /// Translation represents the camera position in world coordinates.
    /// The transform may have determinant -1 when the world frame is left-handed.
    /// </summary>
class CAMERAGEOMETRY_API CameraPose
{
public:

    CameraPose() = default;

    /// <summary>
    /// Sets camera translation and rotation.
    /// </summary>
    /// <param name="translation">Translation vector (3x1).</param>
    /// <param name="rotation">Rotation matrix (3x3).</param>
    /// <returns>True if parameters are valid.</returns>
    [[nodiscard]]
    bool setParameters(
        const Point3D& translation,
        const Matrix3x3& rotation) noexcept;

    /// <summary>
    /// Checks whether the pose is valid.
    /// </summary>
    [[nodiscard]]
    bool isValid() const noexcept;

    [[nodiscard]]
    const Point3D& translation() const noexcept { return m_translation; }

    [[nodiscard]]
    const Matrix3x3& rotation() const noexcept { return m_rotation; }

private:

    Point3D m_translation;
    Matrix3x3 m_rotation;
    bool m_valid = false;
};

}