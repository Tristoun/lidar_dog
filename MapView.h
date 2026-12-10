#pragma once
#include <QPolygonF>
#include <QWidget>
#include <deque>

#include "CollectionSnapshot.h"
#include "DetectionSnapshot.h"
#include "GeoTiles.h"
#include "LidarScan.h"
#include "ObstacleSnapshot.h"
#include "OccupancyMap.h"
#include "Pose2D.h"

// Draws (bottom to top): optional satellite/occupancy, grid, obstacles,
// patrol zone, path, trail, robot, handles.
// Navigate: drag = pan, wheel = zoom, double-click = fit.
// EditZone: click = drop a corner (4 max), drag a numbered corner to move it,
//           right-drag = pan.
class MapView : public QWidget {
    Q_OBJECT
public:
    enum class Tool { Navigate, EditZone };

    explicit MapView(QWidget *parent = nullptr);

    void setMap(const OccupancyMap &map);
    void clearMap();
    // Local frame origin on Earth. x = east metres, y = north metres.
    void setGeoOrigin(double latitudeDeg, double longitudeDeg);
    void setRobotPose(const Pose2D &pose);
    void addScan(const LidarScan &scan);   // placed using the CURRENT pose
    void setObstacles(const ObstacleSnapshot &snap);  // base_link → world via pose
    void setDetections(const DetectionSnapshot &snap);  // base_link → world via pose
    void clearDetections();
    void addCollection(const CollectionMark &mark);  // odom/world metres
    void clearCollections();
    QVector<CollectionMark> collections() const { return m_collections; }

    void setFollow(bool on);
    bool follow() const { return m_follow; }
    void setShowTrail(bool on) { m_showTrail = on; update(); }
    void setShowMap(bool on);              // satellite + occupancy (default off)
    bool showMap() const { return m_showMap; }
    void setScanHistory(int n);
    void clearTrail() { m_trail.clear(); update(); }
    void clearScans() { m_scans.clear(); update(); }
    void clearObstacles();
    void fitToMap();

    void setTool(Tool tool);
    Tool tool() const { return m_tool; }

    void setZone(const QPolygonF &zone);
    QPolygonF zone() const { return m_zone; }
    void clearZone();

    void setPatrolPath(const QVector<Pose2D> &path);
    int obstacleCount() const { return m_obstacles.size(); }
    int detectionCount() const { return m_detections.size(); }
    QString detectionSummary() const { return m_detectionSummary; }
    int collectionCount() const { return m_collections.size(); }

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
    void drawObstacles(QPainter &p) const;
    void drawDetections(QPainter &p) const;
    void drawCollections(QPainter &p) const;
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
    QVector<QPointF> m_obstacles;    // world frame
    double m_obstGrid = 0.20;
    struct DetWorld {
        QPointF world;
        DetectionMark mark;  // mark.bx/by stay base_link
    };
    QVector<DetWorld> m_detections;
    QString m_detectionSummary;
    QVector<CollectionMark> m_collections;  // already in world/odom
    void refreshDetectionWorld();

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
    double m_zoom = 20.0;            // pixels per metre (local obstacle view)
    bool m_needsFit = false;
    bool m_follow = false;
    bool m_showTrail = true;
    bool m_showMap = false;          // satellite / occupancy — off by default
    bool m_dragging = false;
    QPointF m_lastMouse;
};
