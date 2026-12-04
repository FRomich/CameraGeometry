#include <CameraGeometry/CameraIntrinsics.h>

#include <Eigen/Core>

#include <cmath>

namespace CameraGeometry
{

    namespace
    {

        constexpr int MaxIterations = 30;
        constexpr double Epsilon = 1e-12;

        bool isFinite(const Point2D& point) noexcept
        {
            return std::isfinite(point.x) &&
                std::isfinite(point.y);
        }

        bool isValidParameters(
            double fx,
            double fy,
            double cx,
            double cy,
            double k1,
            double k2,
            double k3,
            double p1,
            double p2) noexcept
        {
            return std::isfinite(fx) &&
                std::isfinite(fy) &&
                std::isfinite(cx) &&
                std::isfinite(cy) &&
                std::isfinite(k1) &&
                std::isfinite(k2) &&
                std::isfinite(k3) &&
                std::isfinite(p1) &&
                std::isfinite(p2) &&
                fx > 0.0 &&
                fy > 0.0;
        }


    }

    bool CameraIntrinsics::create(
        CameraIntrinsics& result,
        double fx,
        double fy,
        double cx,
        double cy,
        double k1,
        double k2,
        double k3,
        double p1,
        double p2) noexcept
    {
        CameraIntrinsics temporary;

        if (!temporary.setParameters(
            fx, fy, cx, cy,
            k1, k2, k3, p1, p2))
        {
            return false;
        }

        result = temporary;

        return true;
    }

    bool CameraIntrinsics::setParameters(
        double fx,
        double fy,
        double cx,
        double cy,
        double k1,
        double k2,
        double k3,
        double p1,
        double p2) noexcept
    {
        if (!isValidParameters(
            fx, fy, cx, cy,
            k1, k2, k3, p1, p2))
        {
            return false;
        }

        m_fx = fx;
        m_fy = fy;

        m_cx = cx;
        m_cy = cy;

        m_k1 = k1;
        m_k2 = k2;
        m_k3 = k3;

        m_p1 = p1;
        m_p2 = p2;

        return true;
    }

    bool CameraIntrinsics::isValid() const noexcept
    {
        return std::isfinite(m_fx) &&
            std::isfinite(m_fy) &&
            std::isfinite(m_cx) &&
            std::isfinite(m_cy) &&
            std::isfinite(m_k1) &&
            std::isfinite(m_k2) &&
            std::isfinite(m_k3) &&
            std::isfinite(m_p1) &&
            std::isfinite(m_p2) &&
            m_fx > 0.0 &&
            m_fy > 0.0;
    }

    bool CameraIntrinsics::distortPoint(
        const Point2D& undistorted,
        Point2D& distorted) const noexcept
    {
        if (!isValid() || !isFinite(undistorted))
            return false;

        const Eigen::Vector2d point(
            (undistorted.x - m_cx) / m_fx,
            (undistorted.y - m_cy) / m_fy
        );

        const double x = point.x();
        const double y = point.y();

        const double r2 = point.squaredNorm();
        const double r4 = r2 * r2;
        const double r6 = r4 * r2;

        const double radial =
            1.0 + m_k1 * r2 + m_k2 * r4 + m_k3 * r6;

        Eigen::Vector2d result;

        result.x() =
            x * radial +
            2.0 * m_p1 * x * y +
            m_p2 * (r2 + 2.0 * x * x);

        result.y() =
            y * radial +
            m_p1 * (r2 + 2.0 * y * y) +
            2.0 * m_p2 * x * y;

        const Eigen::Vector2d pixel(
            m_fx * result.x() + m_cx,
            m_fy * result.y() + m_cy
        );

        if (!pixel.allFinite())
            return false;

        distorted = { pixel.x(), pixel.y() };

        return true;
    }

    bool CameraIntrinsics::undistortPoint(
        const Point2D& distorted,
        Point2D& undistorted) const noexcept
    {
        if (!isValid() || !isFinite(distorted))
            return false;

        const Eigen::Vector2d target(
            (distorted.x - m_cx) / m_fx,
            (distorted.y - m_cy) / m_fy
        );

        Eigen::Vector2d point = target;

        bool converged = false;

        for (int i = 0; i < MaxIterations; ++i)
        {
            const double x = point.x();
            const double y = point.y();

            const double r2 = point.squaredNorm();
            const double r4 = r2 * r2;
            const double r6 = r4 * r2;

            const double radial =
                1.0 + m_k1 * r2 + m_k2 * r4 + m_k3 * r6;

            if (!std::isfinite(radial) ||
                std::abs(radial) < Epsilon)
            {
                return false;
            }

            const Eigen::Vector2d delta(
                2.0 * m_p1 * x * y +
                m_p2 * (r2 + 2.0 * x * x),

                m_p1 * (r2 + 2.0 * y * y) +
                2.0 * m_p2 * x * y
            );

            const Eigen::Vector2d next =
                (target - delta) / radial;

            if (!next.allFinite())
                return false;

            const double error = (next - point).norm();

            point = next;

            if (error < Epsilon)
            {
                converged = true;
                break;
            }
        }

        if (!converged)
            return false;

        const Eigen::Vector2d pixel(
            m_fx * point.x() + m_cx,
            m_fy * point.y() + m_cy
        );

        if (!pixel.allFinite())
            return false;

        undistorted = { pixel.x(), pixel.y() };

        return true;
    }

}