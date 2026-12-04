#include "PointConfiguration.h"

#include <Eigen/Cholesky>

#include <algorithm>
#include <array>
#include <cmath>

namespace CameraGeometry::Internal
{

namespace
{

constexpr int MaxIterations = 100;

constexpr double Epsilon = 1e-12;
constexpr double ConvergenceTolerance = 1e-9;
constexpr double MaxDistanceError = 5.0;

struct Pair
{
    int first;
    int second;
    double distance;
};

constexpr std::array<Pair, 6> Pairs
{{
    { 0, 1, 0.0 },
    { 0, 2, 0.0 },
    { 0, 3, 0.0 },
    { 1, 2, 0.0 },
    { 1, 3, 0.0 },
    { 2, 3, 0.0 }
}};

}

bool reconstructPoints(
    const double distances[6],
    PointConfiguration& result,
    double& rmsError) noexcept
{
    if (!distances)
        return false;

    for (int i = 0; i < 6; ++i)
    {
        if (!std::isfinite(distances[i]) ||
            distances[i] <= 0.0)
        {
            return false;
        }
    }

    const double rt_rb = distances[0];
    const double rt_lt = distances[1];
    const double rt_lb = distances[2];
    const double rb_lt = distances[3];
    const double lt_lb = distances[5];

    if (rt_lt <= Epsilon)
        return false;

    // The origin is lt and the X axis points from lt to rt.
    const double rt_x = rt_lt;

    // Initialize rb and lb on the positive side of the X axis.
    const double rb_x =
        (rb_lt * rb_lt + rt_x * rt_x -
         rt_rb * rt_rb) / (2.0 * rt_x);

    const double rb_y_squared =
        rb_lt * rb_lt - rb_x * rb_x;

    if (rb_y_squared <= Epsilon)
        return false;

    const double rb_y = std::sqrt(rb_y_squared);

    const double lb_x =
        (lt_lb * lt_lb + rt_x * rt_x -
         rt_lb * rt_lb) / (2.0 * rt_x);

    const double lb_y_squared =
        lt_lb * lt_lb - lb_x * lb_x;

    if (lb_y_squared <= Epsilon)
        return false;

    const double lb_y = std::sqrt(lb_y_squared);

    // Variables: rb.x, rb.y, lb.x, lb.y.
    Eigen::Vector4d parameters(
        rb_x, rb_y, lb_x, lb_y);

    const std::array<double, 6> target
    {
        distances[0],
        distances[1],
        distances[2],
        distances[3],
        distances[4],
        distances[5]
    };

    for (int iteration = 0;
         iteration < MaxIterations;
         ++iteration)
    {
        const Eigen::Vector3d points[4]
        {
            Eigen::Vector3d(rt_x, 0.0, 0.0),
            Eigen::Vector3d(parameters[0], parameters[1], 0.0),
            Eigen::Vector3d::Zero(),
            Eigen::Vector3d(parameters[2], parameters[3], 0.0)
        };

        Eigen::Matrix<double, 6, 4> jacobian;
        Eigen::Matrix<double, 6, 1> residual;

        jacobian.setZero();

        bool valid = true;

        for (int i = 0; i < 6; ++i)
        {
            const int first = Pairs[i].first;
            const int second = Pairs[i].second;

            const Eigen::Vector2d difference =
                points[first].head<2>() -
                points[second].head<2>();

            const double length = difference.norm();

            if (!std::isfinite(length) || length <= Epsilon)
            {
                valid = false;
                break;
            }

            residual[i] = length - target[i];

            if (first == 1 || first == 3)
            {
                const int offset = first == 1 ? 0 : 2;

                jacobian(i, offset) =
                    difference.x() / length;

                jacobian(i, offset + 1) =
                    difference.y() / length;
            }

            if (second == 1 || second == 3)
            {
                const int offset = second == 1 ? 0 : 2;

                jacobian(i, offset) =
                    -difference.x() / length;

                jacobian(i, offset + 1) =
                    -difference.y() / length;
            }
        }

        if (!valid || !residual.allFinite())
            return false;

        const Eigen::Matrix4d normalMatrix =
            jacobian.transpose() * jacobian;

        const Eigen::Vector4d gradient =
            jacobian.transpose() * residual;

        Eigen::LDLT<Eigen::Matrix4d> solver(normalMatrix);

        if (solver.info() != Eigen::Success)
            return false;

        const Eigen::Vector4d delta = solver.solve(-gradient);

        if (!delta.allFinite())
            return false;

        parameters += delta;

        if (!parameters.allFinite())
            return false;

        if (delta.norm() < ConvergenceTolerance)
            break;
    }

    const Eigen::Vector3d points[4]
    {
        Eigen::Vector3d(rt_x, 0.0, 0.0),
        Eigen::Vector3d(parameters[0], parameters[1], 0.0),
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d(parameters[2], parameters[3], 0.0)
    };

    if (parameters[1] <= Epsilon || parameters[3] <= Epsilon)
        return false;

    double sumSquaredError = 0.0;
    double maxError = 0.0;

    for (int i = 0; i < 6; ++i)
    {
        const double calculated =
            (points[Pairs[i].first] -
             points[Pairs[i].second]).norm();

        const double error = calculated - target[i];

        sumSquaredError += error * error;
        maxError = std::max(maxError, std::abs(error));
    }

    const double calculatedRms =
        std::sqrt(sumSquaredError / 6.0);

    if (!std::isfinite(calculatedRms) ||
        maxError > MaxDistanceError)
    {
        return false;
    }

    result.rt = points[0];
    result.rb = points[1];
    result.lt = points[2];
    result.lb = points[3];

    rmsError = calculatedRms;

    return true;
}

}