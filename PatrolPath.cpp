#include "PatrolPath.h"

#include <algorithm>
#include <cmath>

namespace {

QPointF rotateAround(const QPointF &p, const QPointF &c, double ang)
{
    const double dx = p.x() - c.x();
    const double dy = p.y() - c.y();
    const double ca = std::cos(ang);
    const double sa = std::sin(ang);
    return QPointF(c.x() + dx * ca - dy * sa, c.y() + dx * sa + dy * ca);
}

// Intersections of the horizontal line Y = y with the polygon edges.
// A vertex is counted on only one edge, so a simple polygon yields pairs.
QVector<double> intersectionsAtY(const QPolygonF &poly, double y)
{
    QVector<double> xs;
    const int n = poly.size();
    for (int i = 0; i < n; ++i) {
        const QPointF a = poly[i];
        const QPointF b = poly[(i + 1) % n];
        if ((a.y() > y) == (b.y() > y)) continue;
        const double dy = b.y() - a.y();
        if (std::abs(dy) < 1e-12) continue;
        const double t = (y - a.y()) / dy;
        xs.append(a.x() + t * (b.x() - a.x()));
    }
    std::sort(xs.begin(), xs.end());
    return xs;
}

QVector<QPointF> transects(const QPolygonF &poly, double spacing, double margin)
{
    QVector<QPointF> pts;
    if (poly.size() < 3 || spacing < 0.05) return pts;

    const QRectF bb = poly.boundingRect();
    const double yMin = bb.top() + margin;
    const double yMax = bb.bottom() - margin;
    if (yMax < yMin) return pts;

    QVector<double> ys;
    const double span = yMax - yMin;
    if (span < spacing) {
        ys.append((yMin + yMax) * 0.5);
    } else {
        const int n = std::max(1, static_cast<int>(std::floor(span / spacing)) + 1);
        const double used = (n - 1) * spacing;
        double y = yMin + (span - used) * 0.5;
        for (int i = 0; i < n; ++i, y += spacing) ys.append(y);
    }

    bool flip = false;
    for (double y : ys) {
        const QVector<double> xs = intersectionsAtY(poly, y);
        bool any = false;
        for (int i = 0; i + 1 < xs.size(); i += 2) {
            const double x0 = xs[i] + margin;
            const double x1 = xs[i + 1] - margin;
            if (x1 - x0 < 0.15) continue;
            if (!flip) {
                pts.append(QPointF(x0, y));
                pts.append(QPointF(x1, y));
            } else {
                pts.append(QPointF(x1, y));
                pts.append(QPointF(x0, y));
            }
            any = true;
        }
        if (any) flip = !flip;
    }
    return pts;
}

double dist2(const QPointF &a, const QPointF &b)
{
    const double dx = a.x() - b.x();
    const double dy = a.y() - b.y();
    return dx * dx + dy * dy;
}

} // namespace

QVector<Pose2D> makePatrolPath(const QPolygonF &zone, const PatrolParams &params,
                               const QPointF &startHint, QString *reason)
{
    auto fail = [&](const QString &msg) {
        if (reason) *reason = msg;
        return QVector<Pose2D>{};
    };

    if (zone.size() < 4)
        return fail(QStringLiteral("En attente des 4 coins."));

    const QPointF center = (zone[0] + zone[1] + zone[2] + zone[3]) / 4.0;
    QPolygonF rotated;
    rotated.reserve(zone.size());
    for (const QPointF &p : zone)
        rotated << rotateAround(p, center, -params.angleRad);

    QVector<QPointF> pts = transects(rotated, std::max(0.05, params.spacing), std::max(0.0, params.margin));
    if (pts.size() < 2)
        return fail(QStringLiteral("Zone trop petite pour cet espacement."));

    for (QPointF &p : pts)
        p = rotateAround(p, center, params.angleRad);

    QVector<QPointF> cleaned;
    cleaned.reserve(pts.size());
    for (const QPointF &p : pts) {
        if (cleaned.isEmpty() || dist2(cleaned.last(), p) > 1e-6)
            cleaned.append(p);
    }
    if (cleaned.size() < 2)
        return fail(QStringLiteral("Zone trop petite pour cet espacement."));

    if (dist2(cleaned.back(), startHint) + 1e-9 < dist2(cleaned.front(), startHint))
        std::reverse(cleaned.begin(), cleaned.end());

    if (params.loop && dist2(cleaned.front(), cleaned.back()) > 0.05 * 0.05)
        cleaned.append(cleaned.front());

    QVector<Pose2D> out;
    out.reserve(cleaned.size());
    for (int i = 0; i < cleaned.size(); ++i) {
        Pose2D pose;
        pose.x = cleaned[i].x();
        pose.y = cleaned[i].y();
        if (i + 1 < cleaned.size()) {
            pose.theta = std::atan2(cleaned[i + 1].y() - cleaned[i].y(),
                                    cleaned[i + 1].x() - cleaned[i].x());
        } else if (!out.isEmpty()) {
            pose.theta = out.back().theta;
        }
        out.append(pose);
    }
    if (reason) reason->clear();
    return out;
}
