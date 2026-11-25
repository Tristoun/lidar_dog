#pragma once
#include <QPolygonF>
#include <QWidget>
#include <deque>

#include "GeoTiles.h"
#include "LidarScan.h"
#include "OccupancyMap.h"
#include "Pose2D.h"

// Draws (bottom to top): grid, occupancy map, patrol zone, patrol path,
// trail, lidar, robot, zone handles.
// Navigate: drag = pan, wheel = zoom, double-click = fit.
// EditZone: click = drop a corner (4 max), drag a numbered corner to move it,
//           right-drag = pan.
class MapView : public QWidget {
    Q_OBJECT
public:
    enum class Tool { Navigate, EditZone };

    explicit MapView(QWidget *parent = nullptr);

    void setMap(const OccupancyMap &map);
    // Local frame origin on Earth. x = east metres, y = north metres.
    void setGeoOrigin(double latitudeDeg, double longitudeDeg);
    void setRobotPose(const Pose2D &pose);
    void addScan(const LidarScan &scan);   // placed using the CURRENT pose

    void setFollow(bool on);
    bool follow() const { return m_follow; }
    void setShowTrail(bool on) { m_showTrail = on; update(); }
    void setScanHistory(int n);
    void clearTrail() { m_trail.clear(); update(); }
    void clearScans() { m_scans.clear(); update(); }
    void fitToMap();

    void setTool(Tool tool);
    Tool tool() const { return m_tool; }

    void setZone(const QPolygonF &zone);
    QPolygonF zone() const { return m_zone; }
    void clearZone();

    void setPatrolPath(const QVector<Pose2D> &path);

signals:
    void followChanged(bool on);          // user panned, follow switched off
    void zoneChanged(const QPolygonF &zone);

protected:
    void paintEvent(QPaintEvent *) override;
    void wheelEvent(QWheelEvent *e) override;
    void mousePressEvent(QMouseEvent *e) override;
    void mouseMoveEvent(QMouseEvent *e) override;
    void mouseReleaseEvent(QMouseEvent *e) override;
    void mouseDoubleClickEvent(QMouseEvent *e) override;
    void leaveEvent(QEvent *e) override;

private:
    void commitZoneClick();
    int vertexAt(const QPointF &screen) const;
    void applyCursor(const QPointF &screen);
    QTransform worldToScreen() const;
    QPointF screenToWorld(const QPointF &p) const;

    void drawGeo(QPainter &p);
    void drawGrid(QPainter &p) const;
    void drawZoneAndPath(QPainter &p) const;
    void drawRobot(QPainter &p) const;
    void drawHandlesAndHud(QPainter &p) const;

    OccupancyMap m_map;
    QImage m_mapRgb;       // opaque copy, safe to draw under a transform
    QImage m_mapOverlay;   // free cells transparent, so the satellite shows through
    GeoTiles *m_geo = nullptr;
    Pose2D m_pose;
    QPolygonF m_trail;
    std::deque<QPolygonF> m_scans;   // world-space points, oldest first
    int m_scanHistory = 1;

    Tool m_tool = Tool::Navigate;
    QPolygonF m_zone;
    QVector<Pose2D> m_patrol;
    int m_dragVertex = -1;
    int m_hoverVertex = -1;
    bool m_pressPan = false;
    QTimer *m_clickTimer = nullptr;
    QPointF m_pendingWorld;
    bool m_hasPendingClick = false;
    QPointF m_pressPos;
    bool m_cursorValid = false;
    QPointF m_cursorWorld;

    QPointF m_center{0.0, 0.0};      // world point at the widget centre
    double m_zoom = 4.0;             // pixels per metre (~250 m across the view)
    bool m_needsFit = false;
    bool m_follow = false;
    bool m_showTrail = true;
    bool m_dragging = false;
    QPointF m_lastMouse;
};
