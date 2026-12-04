#pragma once

#include "Export.h"
#include "CameraIntrinsics.h"
#include "CameraPose.h"
#include "PoseCalculationInput.h"

namespace CameraGeometry
{

    /// <summary>
    /// Estimates camera pose from four coplanar points and their distances.
    /// The world frame has its origin at lt, +X toward rt, +Y toward lb,
    /// and +Z opposite to X cross Y.
    /// </summary>
    class CAMERAGEOMETRY_API CameraPoseEstimator
    {
    public:

        CameraPoseEstimator() = default;

        /// <summary>
        /// Initializes the estimator with camera intrinsics.
        /// </summary>
        [[nodiscard]]
        bool setIntrinsics(
            const CameraIntrinsics& intrinsics) noexcept;

        /// <summary>
        /// Estimates camera pose from four image points and six distances.
        /// </summary>
        /// <param name="imagePoints">Four image points in pixels.</param>
        /// <param name="distances">Pairwise distances in millimeters.</param>
        /// <param name="result">Estimated camera pose.</param>
        /// <param name="reprojectionError">RMS reprojection error in pixels.</param>
        /// <returns>True if pose estimation succeeds.</returns>
        [[nodiscard]]
        bool calculate(
            const ImagePoints& imagePoints,
            const PointDistances& distances,
            CameraPose& result,
            double& reprojectionError) const noexcept;

        [[nodiscard]]
        bool isValid() const noexcept;

    private:

        CameraIntrinsics m_intrinsics;
        bool m_valid = false;
    };

}