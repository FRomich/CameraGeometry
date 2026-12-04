#include <CameraGeometry/CameraPose.h>

#include <Eigen/Core>
#include <Eigen/LU>

#include <cmath>

namespace CameraGeometry
{

    namespace
    {

        constexpr double RotationTolerance = 1e-6;

        bool isFinite(const Point3D& point) noexcept
        {
            return std::isfinite(point.x) &&
                std::isfinite(point.y) &&
                std::isfinite(point.z);
        }

        bool isValidTransform(const Matrix3x3& rotation) noexcept
        {
            Eigen::Matrix3d matrix;

            for (int row = 0; row < 3; ++row)
            {
                for (int col = 0; col < 3; ++col)
                {
                    matrix(row, col) = rotation.m[row][col];
                }
            }

            if (!matrix.allFinite())
                return false;

            const Eigen::Matrix3d identity = Eigen::Matrix3d::Identity();

            if ((matrix.transpose() * matrix - identity).norm() > RotationTolerance)
                return false;

            if (std::abs(std::abs(matrix.determinant()) - 1.0) > RotationTolerance)
                return false;

            return true;
        }

    }

    bool CameraPose::setParameters(
        const Point3D& translation,
        const Matrix3x3& rotation) noexcept
    {
        if (!isFinite(translation) || !isValidTransform(rotation))
            return false;

        m_translation = translation;
        m_rotation = rotation;
        m_valid = true;

        return true;
    }

    bool CameraPose::isValid() const noexcept
    {
        return m_valid &&
            isFinite(m_translation) &&
            isValidTransform(m_rotation);
    }

}