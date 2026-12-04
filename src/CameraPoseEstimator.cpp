#include <CameraGeometry/CameraPoseEstimator.h>

#include "PointConfiguration.h"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/LU>
#include <Eigen/SVD>
#include <Eigen/Cholesky>

#include <algorithm>
#include <array>
#include <cmath>

namespace CameraGeometry
{

    namespace
    {

        constexpr double Epsilon = 1e-12;
        constexpr double InitialLambda = 1e-3;
        constexpr int MaxIterations = 100;
        constexpr double ConvergenceTolerance = 1e-9;

        using Vector6d = Eigen::Matrix<double, 6, 1>;
        using Vector8d = Eigen::Matrix<double, 8, 1>;
        using Matrix8d = Eigen::Matrix<double, 8, 8>;

        struct PoseParameters
        {
            Eigen::Vector3d rotation;
            Eigen::Vector3d translation;
        };

        bool isFinite(const Point2D& point) noexcept
        {
            return std::isfinite(point.x) &&
                std::isfinite(point.y);
        }

        bool makeImagePoints(
            const ImagePoints& source,
            std::array<Point2D, 4>& result) noexcept
        {
            result = { source.rt, source.rb, source.lt, source.lb };

            for (const auto& point : result)
            {
                if (!isFinite(point))
                    return false;
            }

            return true;
        }

        Eigen::Matrix3d rotationMatrix(
            const Eigen::Vector3d& rotation)
        {
            const double angle = rotation.norm();

            if (angle < Epsilon)
                return Eigen::Matrix3d::Identity();

            return Eigen::AngleAxisd(
                angle, rotation / angle).toRotationMatrix();
        }

        bool projectPoint(
            const Eigen::Vector3d& worldPoint,
            const PoseParameters& pose,
            const CameraIntrinsics& intrinsics,
            Eigen::Vector2d& pixel)
        {
            const Eigen::Matrix3d rotation =
                rotationMatrix(pose.rotation);

            const Eigen::Vector3d cameraPoint =
                rotation * worldPoint + pose.translation;

            if (!cameraPoint.allFinite() ||
                cameraPoint.z() <= Epsilon)
            {
                return false;
            }

            const Point2D undistorted
            {
                intrinsics.fx() * cameraPoint.x() / cameraPoint.z()
                    + intrinsics.cx(),

                intrinsics.fy() * cameraPoint.y() / cameraPoint.z()
                    + intrinsics.cy()
            };

            Point2D distorted;

            if (!intrinsics.distortPoint(undistorted, distorted))
                return false;

            pixel = Eigen::Vector2d(distorted.x, distorted.y);

            return pixel.allFinite();
        }

        bool calculateResidual(
            const std::array<Eigen::Vector3d, 4>& worldPoints,
            const std::array<Point2D, 4>& imagePoints,
            const CameraIntrinsics& intrinsics,
            const PoseParameters& pose,
            Vector8d& residual)
        {
            for (int i = 0; i < 4; ++i)
            {
                Eigen::Vector2d projected;

                if (!projectPoint(
                    worldPoints[i], pose, intrinsics, projected))
                {
                    return false;
                }

                residual.segment<2>(i * 2) =
                    projected - Eigen::Vector2d(
                        imagePoints[i].x,
                        imagePoints[i].y);
            }

            return residual.allFinite();
        }

        bool initializePose(
            const std::array<Eigen::Vector3d, 4>& worldPoints,
            const std::array<Point2D, 4>& imagePoints,
            const CameraIntrinsics& intrinsics,
            PoseParameters& pose)
        {
            // Undistort image points and convert to normalized coordinates.
            std::array<Eigen::Vector2d, 4> normalized;

            for (int i = 0; i < 4; ++i)
            {
                Point2D undistorted;

                if (!intrinsics.undistortPoint(
                    imagePoints[i], undistorted))
                {
                    return false;
                }

                normalized[i] = Eigen::Vector2d(
                    (undistorted.x - intrinsics.cx()) / intrinsics.fx(),
                    (undistorted.y - intrinsics.cy()) / intrinsics.fy());
            }

            // Solve homography with h33 = 1.
            Matrix8d matrix;
            Vector8d values;

            matrix.setZero();

            for (int i = 0; i < 4; ++i)
            {
                const double x = worldPoints[i].x();
                const double y = worldPoints[i].y();

                const double u = normalized[i].x();
                const double v = normalized[i].y();

                matrix.row(i * 2) <<
                    x, y, 1.0, 0.0, 0.0, 0.0,
                    -u * x, -u * y;

                values[i * 2] = u;

                matrix.row(i * 2 + 1) <<
                    0.0, 0.0, 0.0, x, y, 1.0,
                    -v * x, -v * y;

                values[i * 2 + 1] = v;
            }

            Eigen::FullPivLU<Matrix8d> solver(matrix);

            if (!solver.isInvertible())
                return false;

            const Vector8d h = solver.solve(values);

            if (!h.allFinite())
                return false;

            Eigen::Matrix3d homography;

            homography <<
                h[0], h[1], h[2],
                h[3], h[4], h[5],
                h[6], h[7], 1.0;

            Eigen::Vector3d r1 = homography.col(0);
            Eigen::Vector3d r2 = homography.col(1);
            Eigen::Vector3d t = homography.col(2);

            const double scale =
                2.0 / (r1.norm() + r2.norm());

            r1 *= scale;
            r2 *= scale;
            t *= scale;

            if (t.z() < 0.0)
            {
                r1 = -r1;
                r2 = -r2;
                t = -t;
            }

            Eigen::Matrix3d approximateRotation;

            approximateRotation.col(0) = r1;
            approximateRotation.col(1) = r2;
            approximateRotation.col(2) = r1.cross(r2);

            // Project approximate rotation onto SO(3).
            Eigen::JacobiSVD<Eigen::Matrix3d> svd(
                approximateRotation,
                Eigen::ComputeFullU | Eigen::ComputeFullV);

            Eigen::Matrix3d u = svd.matrixU();
            const Eigen::Matrix3d v = svd.matrixV();

            Eigen::Matrix3d correction =
                Eigen::Matrix3d::Identity();

            correction(2, 2) =
                (u * v.transpose()).determinant();

            const Eigen::Matrix3d rotation =
                u * correction * v.transpose();

            if (!rotation.allFinite() || !t.allFinite())
                return false;

            pose.rotation =
                Eigen::AngleAxisd(rotation).angle() *
                Eigen::AngleAxisd(rotation).axis();

            pose.translation = t;

            return true;
        }

        bool optimizePose(
            const std::array<Eigen::Vector3d, 4>& worldPoints,
            const std::array<Point2D, 4>& imagePoints,
            const CameraIntrinsics& intrinsics,
            PoseParameters& pose)
        {
            Vector8d residual;

            if (!calculateResidual(
                worldPoints, imagePoints,
                intrinsics, pose, residual))
            {
                return false;
            }

            double cost = residual.squaredNorm();
            double lambda = InitialLambda;

            for (int iteration = 0;
                iteration < MaxIterations;
                ++iteration)
            {
                Eigen::Matrix<double, 8, 6> jacobian;

                constexpr double Step = 1e-6;

                // Numerical Jacobian.
                for (int column = 0; column < 6; ++column)
                {
                    PoseParameters shifted = pose;

                    if (column < 3)
                        shifted.rotation[column] += Step;
                    else
                        shifted.translation[column - 3] += Step;

                    Vector8d shiftedResidual;

                    if (!calculateResidual(
                        worldPoints, imagePoints,
                        intrinsics, shifted, shiftedResidual))
                    {
                        return false;
                    }

                    jacobian.col(column) =
                        (shiftedResidual - residual) / Step;
                }

                const Eigen::Matrix<double, 6, 6> hessian =
                    jacobian.transpose() * jacobian;

                const Vector6d gradient =
                    jacobian.transpose() * residual;

                Eigen::Matrix<double, 6, 6> damped = hessian;

                for (int i = 0; i < 6; ++i)
                    damped(i, i) += lambda *
                    std::max(hessian(i, i), 1e-9);

                Eigen::LDLT<Eigen::Matrix<double, 6, 6>> solver(damped);

                if (solver.info() != Eigen::Success)
                    return false;

                const Vector6d delta = solver.solve(-gradient);

                if (!delta.allFinite())
                    return false;

                PoseParameters candidate = pose;

                candidate.rotation += delta.head<3>();
                candidate.translation += delta.tail<3>();

                Vector8d candidateResidual;

                if (!calculateResidual(
                    worldPoints, imagePoints,
                    intrinsics, candidate, candidateResidual))
                {
                    lambda *= 10.0;
                    continue;
                }

                const double candidateCost =
                    candidateResidual.squaredNorm();

                if (candidateCost < cost)
                {
                    pose = candidate;
                    residual = candidateResidual;
                    cost = candidateCost;

                    lambda = std::max(lambda * 0.3, 1e-12);

                    if (delta.norm() < ConvergenceTolerance)
                        break;
                }
                else
                {
                    lambda *= 10.0;

                    if (lambda > 1e12)
                        break;
                }
            }

            return std::isfinite(cost);
        }

    }
    bool CameraPoseEstimator::setIntrinsics(
        const CameraIntrinsics& intrinsics) noexcept
    {
        if (!intrinsics.isValid())
            return false;

        m_intrinsics = intrinsics;
        m_valid = true;

        return true;
    }

    bool CameraPoseEstimator::isValid() const noexcept
    {
        return m_valid && m_intrinsics.isValid();
    }

    bool CameraPoseEstimator::calculate(
        const ImagePoints& imagePoints,
        const PointDistances& distances,
        CameraPose& result,
        double& reprojectionError) const noexcept
    {
        if (!isValid())
            return false;

        std::array<Point2D, 4> pixels;

        if (!makeImagePoints(imagePoints, pixels))
            return false;

        const double distanceValues[6]
        {
            distances.rt_rb,
            distances.rt_lt,
            distances.rt_lb,
            distances.rb_lt,
            distances.rb_lb,
            distances.lt_lb
        };

        Internal::PointConfiguration configuration;
        double geometryError = 0.0;

        if (!Internal::reconstructPoints(
            distanceValues,
            configuration,
            geometryError))
        {
            return false;
        }

        const std::array<Eigen::Vector3d, 4> worldPoints
        {
            configuration.rt,
            configuration.rb,
            configuration.lt,
            configuration.lb
        };

        PoseParameters pose;

        if (!initializePose(
            worldPoints, pixels, m_intrinsics, pose))
        {
            return false;
        }

        if (!optimizePose(
            worldPoints, pixels, m_intrinsics, pose))
        {
            return false;
        }

        // Verify that all points are in front of the camera.
        const Eigen::Matrix3d rotationCW =
            rotationMatrix(pose.rotation);

        for (const auto& point : worldPoints)
        {
            const Eigen::Vector3d cameraPoint =
                rotationCW * point + pose.translation;

            if (!cameraPoint.allFinite() ||
                cameraPoint.z() <= Epsilon)
            {
                return false;
            }
        }

        // Convert camera-to-world pose to CameraPose convention.
        const Eigen::Matrix3d rotationWC =
            rotationCW.transpose();

        const Eigen::Vector3d translationWC =
            -rotationWC * pose.translation;

        Matrix3x3 rotation;
        for (int row = 0; row < 3; ++row)
        {
            for (int col = 0; col < 3; ++col)
                rotation.m[row][col] = row == 2
                    ? -rotationWC(row, col)
                    : rotationWC(row, col);
        }

        // Reflect the internal right-handed solution into the left-handed
        // world frame (z is opposite to x cross y).
        const Point3D translation
        {
            translationWC.x(),
            translationWC.y(),
            -translationWC.z()
        };

        CameraPose calculatedPose;

        if (!calculatedPose.setParameters(translation, rotation))
            return false;

        Vector8d residual;

        if (!calculateResidual(
            worldPoints, pixels,
            m_intrinsics, pose, residual))
        {
            return false;
        }

        const double calculatedError =
            std::sqrt(residual.squaredNorm() / 4.0);

        if (!std::isfinite(calculatedError))
            return false;

        result = calculatedPose;
        reprojectionError = calculatedError;

        return true;
    }
}