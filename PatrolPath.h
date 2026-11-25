#pragma once
#include <QPointF>
#include <QPolygonF>
#include <QString>
#include <QVector>

#include "Pose2D.h"

// Coverage path inside a simple polygon, in the style of a QGC survey:
// parallel transects clipped to the zone, joined boustrophedon-style.
struct PatrolParams {
    double spacing = 1.2;   // metres between adjacent transects
    double angleRad = 0.0;  // direction of the transects (0 = along +X)
    double margin = 0.35;   // metres kept between the path and the polygon edge
    bool loop = true;       // append the first pose so the patrol closes
};

// Empty when the zone has fewer than 4 corners or no transect fits.
// The first pose is the end closest to startHint.
QVector<Pose2D> makePatrolPath(const QPolygonF &zone, const PatrolParams &params,
                               const QPointF &startHint, QString *reason = nullptr);
