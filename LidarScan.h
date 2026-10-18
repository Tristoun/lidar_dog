#pragma once
#include <QVector>

// One lidar sweep, in the ROBOT frame (angle 0 = robot forward, CCW positive).
struct LidarScan {
    double angleMin = 0.0;     // rad, angle of ranges[0]
    double angleInc = 0.0;     // rad between consecutive samples
    double rangeMin = 0.02;    // m, readings below are ignored
    double rangeMax = 12.0;    // m, readings above are ignored
    QVector<float> ranges;     // m, 0 / NaN / out of limits = invalid
};
