#pragma once
#include <QPolygonF>
#include <QWidget>
#include <deque>

#include "LidarScan.h"
#include "OccupancyMap.h"
#include "Pose2D.h"

// Draws (bottom to top): occupancy grid, robot trail, lidar points, robot.
// Mouse: drag = pan, wheel = zoom, double-click = fit map.
class MapView : public QWidget {
    Q_OBJECT
public:
    explicit MapView(QWidget *parent = nullptr);

    void setMap(const OccupancyMap &map);
    void setRobotPose(const Pose2D &pose);
    void addScan(const LidarScan &scan);   // placed using the CURRENT pose

    void setFollow(bool on);
    bool follow() const { return m_follow; }
    void setShowTrail(bool on) { m_showTrail = on; update(); }
    void setScanHistory(int n);
    void clearTrail() { m_trail.clear(); update(); }
    void clearScans() { m_scans.clear(); update(); }
    void fitToMap();

signals:
    void followChanged(bool on);   // emitted when the user pans and follow gets switched off

protected:
    void paintEvent(QPaintEvent *) override;
    void wheelEvent(QWheelEvent *e) override;
    void mousePressEvent(QMouseEvent *e) override;
    void mouseMoveEvent(QMouseEvent *e) override;
    void mouseReleaseEvent(QMouseEvent *e) override;
    void mouseDoubleClickEvent(QMouseEvent *e) override;

private:
    QTransform worldToScreen() const;
    QPointF screenToWorld(const QPointF &p) const;

    OccupancyMap m_map;
    Pose2D m_pose;
    QPolygonF m_trail;
    std::deque<QPolygonF> m_scans;   // world-space points, oldest first
    int m_scanHistory = 1;

    QPointF m_center{0.0, 0.0};      // world point at the widget centre
    double m_zoom = 50.0;            // pixels per metre
    bool m_needsFit = false;
    bool m_follow = false;
    bool m_showTrail = true;
    bool m_dragging = false;
    QPointF m_lastMouse;
    double m_robotRadius = 0.20;     // metres, drawing only
};
