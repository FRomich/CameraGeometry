#pragma once

#include <Eigen/Core>

namespace CameraGeometry::Internal
{

struct PointConfiguration
{
    Eigen::Vector3d rt;
    Eigen::Vector3d rb;
    Eigen::Vector3d lt;
    Eigen::Vector3d lb;
};

bool reconstructPoints(
    const double distances[6],
    PointConfiguration& result,
    double& rmsError) noexcept;

}