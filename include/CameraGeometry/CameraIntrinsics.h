#pragma once

#include "Export.h"
#include "Point2D.h"

namespace CameraGeometry
{

    /// <summary>
    /// Camera intrinsic parameters and lens distortion coefficients.
    /// </summary>
    class CAMERAGEOMETRY_API CameraIntrinsics
    {
    public:
        CameraIntrinsics() = default;

        /// <summary>
        /// Creates camera intrinsics with the specified parameters.
        /// </summary>
        /// <param name="result">Output object.</param>
        /// <param name="fx">Horizontal focal length in pixels.</param>
        /// <param name="fy">Vertical focal length in pixels.</param>
        /// <param name="cx">Principal point X coordinate.</param>
        /// <param name="cy">Principal point Y coordinate.</param>
        /// <param name="k1">First radial distortion coefficient.</param>
        /// <param name="k2">Second radial distortion coefficient.</param>
        /// <param name="k3">Third radial distortion coefficient.</param>
        /// <param name="p1">First tangential distortion coefficient.</param>
        /// <param name="p2">Second tangential distortion coefficient.</param>
        /// <returns>True if creation succeeds.</returns>
        [[nodiscard]]
        static bool create(
            CameraIntrinsics& result,
            double fx,
            double fy,
            double cx,
            double cy,
            double k1 = 0.0,
            double k2 = 0.0,
            double k3 = 0.0,
            double p1 = 0.0,
            double p2 = 0.0) noexcept;

        /// <summary>
        /// Checks whether all parameters are valid.
        /// </summary>
        [[nodiscard]]
        bool isValid() const noexcept;

        /// <summary>
        /// Updates camera intrinsic parameters.
        /// </summary>
        [[nodiscard]]
        bool setParameters(
            double fx,
            double fy,
            double cx,
            double cy,
            double k1 = 0.0,
            double k2 = 0.0,
            double k3 = 0.0,
            double p1 = 0.0,
            double p2 = 0.0) noexcept;

        [[nodiscard]] double fx() const noexcept { return m_fx; }
        [[nodiscard]] double fy() const noexcept { return m_fy; }
        [[nodiscard]] double cx() const noexcept { return m_cx; }
        [[nodiscard]] double cy() const noexcept { return m_cy; }

        [[nodiscard]] double k1() const noexcept { return m_k1; }
        [[nodiscard]] double k2() const noexcept { return m_k2; }
        [[nodiscard]] double k3() const noexcept { return m_k3; }

        [[nodiscard]] double p1() const noexcept { return m_p1; }
        [[nodiscard]] double p2() const noexcept { return m_p2; }

        /// <summary>
        /// Applies lens distortion to an undistorted image point.
        /// </summary>
        [[nodiscard]]
        bool distortPoint(
            const Point2D& undistorted,
            Point2D& distorted) const noexcept;

        /// <summary>
        /// Removes lens distortion from an image point.
        /// </summary>
        [[nodiscard]]
        bool undistortPoint(
            const Point2D& distorted,
            Point2D& undistorted) const noexcept;

    private:

        double m_fx = 0.0;
        double m_fy = 0.0;

        double m_cx = 0.0;
        double m_cy = 0.0;

        double m_k1 = 0.0;
        double m_k2 = 0.0;
        double m_k3 = 0.0;

        double m_p1 = 0.0;
        double m_p2 = 0.0;
    };

}