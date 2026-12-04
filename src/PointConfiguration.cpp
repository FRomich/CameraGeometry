#include "PointConfiguration.h"

#include <Eigen/Cholesky>

#include <algorithm>
#include <array>
#include <cmath>

//temp
#include <iostream>
#include <iomanip>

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
    const double rb_lb = distances[4];

    if (rt_rb <= Epsilon)
        return false;

    // Initial coordinates of lt.
    const double lt_x =
        (rt_lt * rt_lt + rt_rb * rt_rb -
         rb_lt * rb_lt) / (2.0 * rt_rb);

    double lt_y_squared =
        rt_lt * rt_lt - lt_x * lt_x;

    if (lt_y_squared <= Epsilon)
        return false;

    const double lt_y = std::sqrt(lt_y_squared);

    // Initial coordinates of lb.
    const double lb_x =
        (rt_lb * rt_lb + rt_rb * rt_rb -
         rb_lb * rb_lb) / (2.0 * rt_rb);

    double lb_y_squared =
        rt_lb * rt_lb - lb_x * lb_x;

    if (lb_y_squared <= Epsilon)
        return false;

    const double lb_y = std::sqrt(lb_y_squared);

    // Variables: lt.x, lt.y, lb.x, lb.y.
    Eigen::Vector4d parameters(
        lt_x, lt_y, lb_x, lb_y);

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
            Eigen::Vector3d::Zero(),
            Eigen::Vector3d(rt_rb, 0.0, 0.0),
            Eigen::Vector3d(parameters[0], parameters[1], 0.0),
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

            if (first >= 2)
            {
                const int offset = (first - 2) * 2;

                jacobian(i, offset) =
                    difference.x() / length;

                jacobian(i, offset + 1) =
                    difference.y() / length;
            }

            if (second >= 2)
            {
                const int offset = (second - 2) * 2;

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
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d(rt_rb, 0.0, 0.0),
        Eigen::Vector3d(parameters[0], parameters[1], 0.0),
        Eigen::Vector3d(parameters[2], parameters[3], 0.0)
    };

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

    //temp
    std::cout << std::fixed << std::setprecision(6);

    std::cout << "\nPoint configuration errors:\n";

    for (int i = 0; i < 6; ++i)
    {
        const int first = Pairs[i].first;
        const int second = Pairs[i].second;

        const double calculated =
            (points[first] - points[second]).norm();

        const double error = calculated - target[i];

        std::cout
            << "Pair " << i
            << ": target = " << target[i]
            << ", calculated = " << calculated
            << ", error = " << error
            << " mm\n";
    }

    std::cout << "RMS error: " << calculatedRms << " mm\n";
    std::cout << "Max error: " << maxError << " mm\n";

    //temp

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