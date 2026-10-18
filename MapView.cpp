#include "MapView.h"

#include <QLineF>
#include <QMouseEvent>
#include <QPainter>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>

static constexpr int kMaxTrail = 20000;

MapView::MapView(QWidget *parent) : QWidget(parent)
{
    setMinimumSize(400, 300);
    setCursor(Qt::OpenHandCursor);
}

void MapView::setMap(const OccupancyMap &map)
{
    m_map = map;
    m_needsFit = true;
    update();
}

void MapView::setRobotPose(const Pose2D &pose)
{
    m_pose = pose;
    const QPointF p(pose.x, pose.y);
    if (m_trail.isEmpty() || QLineF(m_trail.last(), p).length() > 0.01) {
        m_trail << p;
        if (m_trail.size() > kMaxTrail)
            m_trail.remove(0, m_trail.size() - kMaxTrail);
    }
    if (m_follow) m_center = p;
    update();
}

void MapView::addScan(const LidarScan &s)
{
    QPolygonF pts;
    pts.reserve(s.ranges.size());
    for (int i = 0; i < s.ranges.size(); ++i) {
        const double r = s.ranges[i];
        if (!std::isfinite(r) || r < s.rangeMin || r > s.rangeMax) continue;
        const double a = m_pose.theta + s.angleMin + i * s.angleInc;
        pts << QPointF(m_pose.x + r * std::cos(a), m_pose.y + r * std::sin(a));
    }
    m_scans.push_back(pts);
    while (static_cast<int>(m_scans.size()) > m_scanHistory) m_scans.pop_front();
    update();
}

void MapView::setScanHistory(int n)
{
    m_scanHistory = std::max(1, n);
    while (static_cast<int>(m_scans.size()) > m_scanHistory) m_scans.pop_front();
    update();
}

void MapView::setFollow(bool on)
{
    m_follow = on;
    if (on) m_center = QPointF(m_pose.x, m_pose.y);
    update();
}

void MapView::fitToMap()
{
    const QRectF r = m_map.isValid() ? m_map.worldRect() : QRectF(-5, -5, 10, 10);
    m_zoom = std::min(width() / r.width(), height() / r.height()) * 0.95;
    m_center = r.center();
    update();
}

QTransform MapView::worldToScreen() const
{
    // Applied to a point in reverse order: shift by -center, scale (flip Y), shift to widget centre.
    QTransform t;
    t.translate(width() / 2.0, height() / 2.0);
    t.scale(m_zoom, -m_zoom);
    t.translate(-m_center.x(), -m_center.y());
    return t;
}

QPointF MapView::screenToWorld(const QPointF &p) const
{
    return worldToScreen().inverted().map(p);
}

void MapView::paintEvent(QPaintEvent *)
{
    if (m_needsFit) { m_needsFit = false; fitToMap(); }

    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), QColor(38, 38, 42));
    p.setTransform(worldToScreen());

    // --- map ---------------------------------------------------------------
    if (m_map.isValid()) {
        const double res = m_map.resolution();
        p.save();
        p.translate(m_map.origin().x(), m_map.origin().y() + m_map.image().height() * res);
        p.scale(res, -res);                       // undo the Y flip: image row 0 = top
        p.setRenderHint(QPainter::SmoothPixmapTransform, m_map.image().format() != QImage::Format_Grayscale8);
        p.drawImage(QPointF(0, 0), m_map.image());
        p.restore();
    }

    // --- trail -------------------------------------------------------------
    if (m_showTrail && m_trail.size() > 1) {
        QPen pen(QColor(80, 200, 255, 200), 2);
        pen.setCosmetic(true);
        p.setPen(pen);
        p.drawPolyline(m_trail);
    }

    // --- lidar points (older scans fade) ----------------------------------------
    const int n = static_cast<int>(m_scans.size());
    for (int i = 0; i < n; ++i) {
        const int alpha = (n == 1) ? 255 : 50 + 205 * (i + 1) / n;
        QPen pen(QColor(255, 50, 50, alpha), 4);
        pen.setCosmetic(true);
        pen.setCapStyle(Qt::RoundCap);
        p.setPen(pen);
        p.drawPoints(m_scans[i]);
    }

    // --- robot ---------------------------------------------------------------
    {
        const double r = std::max(m_robotRadius, 9.0 / m_zoom);   // never smaller than ~9 px
        p.save();
        p.translate(m_pose.x, m_pose.y);
        p.rotate(m_pose.theta * 180.0 / kPi);     // CCW in the Y-up world frame
        QPolygonF tri;
        tri << QPointF(r, 0) << QPointF(-0.7 * r, 0.6 * r) << QPointF(-0.7 * r, -0.6 * r);
        QPen pen(Qt::white, 1.5);
        pen.setCosmetic(true);
        p.setPen(pen);
        p.setBrush(QColor(60, 220, 100));
        p.drawPolygon(tri);
        p.restore();
    }

    // --- HUD -------------------------------------------------------------------
    p.resetTransform();
    p.setPen(Qt::white);
    p.drawText(10, 20,
               QStringLiteral("x=%1 m   y=%2 m   yaw=%3 deg   zoom=%4 px/m%5")
                   .arg(m_pose.x, 0, 'f', 2)
                   .arg(m_pose.y, 0, 'f', 2)
                   .arg(m_pose.theta * 180.0 / kPi, 0, 'f', 1)
                   .arg(m_zoom, 0, 'f', 0)
                   .arg(m_map.isValid() ? QString() : QStringLiteral("   (no map loaded)")));
}

void MapView::wheelEvent(QWheelEvent *e)
{
    const double steps = e->angleDelta().y() / 120.0;
    if (steps == 0.0) return;
    const QPointF pos = e->position();
    const QPointF before = screenToWorld(pos);
    m_zoom = std::clamp(m_zoom * std::pow(1.15, steps), 1.0, 3000.0);
    if (!m_follow) m_center += before - screenToWorld(pos);   // keep point under cursor fixed
    update();
}

void MapView::mousePressEvent(QMouseEvent *e)
{
    if (e->button() == Qt::LeftButton) {
        m_dragging = true;
        m_lastMouse = e->position();
        setCursor(Qt::ClosedHandCursor);
    }
}

void MapView::mouseMoveEvent(QMouseEvent *e)
{
    if (!m_dragging) return;
    const QPointF d = e->position() - m_lastMouse;
    m_lastMouse = e->position();
    if (d.isNull()) return;
    if (m_follow) {
        m_follow = false;
        emit followChanged(false);
    }
    m_center -= QPointF(d.x() / m_zoom, -d.y() / m_zoom);
    update();
}

void MapView::mouseReleaseEvent(QMouseEvent *)
{
    m_dragging = false;
    setCursor(Qt::OpenHandCursor);
}

void MapView::mouseDoubleClickEvent(QMouseEvent *)
{
    fitToMap();
}
