#pragma once

#include "Point2D.h"

namespace CameraGeometry
{

/// <summary>
/// Four image points: right-top, right-bottom,
/// left-top and left-bottom.
/// </summary>
struct ImagePoints
{
    Point2D rt;
    Point2D rb;
    Point2D lt;
    Point2D lb;
};

/// <summary>
/// Pairwise distances between four points in millimeters.
/// rt_rb
/// rt_lt
/// rt_lb
/// rb_lt
/// rb_lb
/// lt_lb
/// </summary>
struct PointDistances
{
    double rt_rb = 0.0;
    double rt_lt = 0.0;
    double rt_lb = 0.0;
    double rb_lt = 0.0;
    double rb_lb = 0.0;
    double lt_lb = 0.0;
};

}