#pragma once
#include <QVector>
#include <QPointF>

// One UDP obstacles frame (base_link coordinates from Jetson).
struct ObstacleSnapshot {
    QVector<QPointF> points;   // (x,y) in base_link
    bool frontBlocked = false;
    double frontClearance = 0.0;
    double frontXMin = 0.25;
    double frontXMax = 1.50;
    double frontYHalf = 0.30;
    double gridRes = 0.20;
};
