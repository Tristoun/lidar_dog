#include "MapView.h"

#include <QApplication>
#include <QEvent>
#include <QFont>
#include <QFontMetrics>
#include <QLineF>
#include <QMouseEvent>
#include <QPainter>
#include <QStringList>
#include <QTimer>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>

static constexpr int kMaxTrail = 20000;

MapView::MapView(QWidget *parent) : QWidget(parent)
{
    setMinimumSize(400, 300);
    setMouseTracking(true);
    setFocusPolicy(Qt::StrongFocus);
    setCursor(Qt::OpenHandCursor);

    m_clickTimer = new QTimer(this);
    m_clickTimer->setSingleShot(true);
    connect(m_clickTimer, &QTimer::timeout, this, &MapView::commitZoneClick);

    m_geo = new GeoTiles(this);
    connect(m_geo, &GeoTiles::changed, this, qOverload<>(&MapView::update));
}

void MapView::setMap(const OccupancyMap &map)
{
    m_map = map;
    m_mapRgb = QImage();
    m_mapOverlay = QImage();
    if (map.isValid()) {
        const QImage &src = map.image();
        m_mapRgb = src.convertToFormat(QImage::Format_RGB32);
        if (src.format() == QImage::Format_Grayscale8) {
            m_mapOverlay = QImage(src.size(), QImage::Format_ARGB32);
            for (int y = 0; y < src.height(); ++y) {
                const uchar *s = src.constScanLine(y);
                auto *d = reinterpret_cast<QRgb *>(m_mapOverlay.scanLine(y));
                for (int x = 0; x < src.width(); ++x) {
                    const int g = s[x];
                    if (g >= 220) d[x] = qRgba(0, 0, 0, 0);
                    else if (g >= 140) d[x] = qRgba(90, 90, 90, 70);
                    else d[x] = qRgba(15, 15, 15, 230);
                }
            }
        }
    }
    m_needsFit = true;
    update();
}

void MapView::clearMap()
{
    m_map = OccupancyMap();
    m_mapRgb = QImage();
    m_mapOverlay = QImage();
    update();
}

void MapView::setShowMap(bool on)
{
    m_showMap = on;
    update();
}

void MapView::setGeoOrigin(double latitudeDeg, double longitudeDeg)
{
    m_geo->setOrigin(latitudeDeg, longitudeDeg);
}

void MapView::setObstacles(const ObstacleSnapshot &snap)
{
    const double c = std::cos(m_pose.theta);
    const double s = std::sin(m_pose.theta);
    auto toWorld = [&](double bx, double by) {
        return QPointF(m_pose.x + c * bx - s * by, m_pose.y + s * bx + c * by);
    };

    m_obstacles.clear();
    m_obstacles.reserve(snap.points.size());
    for (const QPointF &p : snap.points)
        m_obstacles.append(toWorld(p.x(), p.y()));

    m_obstGrid = snap.gridRes > 1e-3 ? snap.gridRes : 0.20;
    update();
}

void MapView::clearObstacles()
{
    m_obstacles.clear();
    update();
}

void MapView::setDetections(const DetectionSnapshot &snap)
{
    m_detections.clear();
    m_detections.reserve(snap.tracks.size());
    QStringList parts;
    for (const DetectionMark &m : snap.tracks) {
        DetWorld d;
        d.mark = m;
        m_detections.append(d);
        const QString state = m.confirmed
            ? (m.visible ? QStringLiteral("OK") : QStringLiteral("MEM"))
            : QStringLiteral("…%1s").arg(m.streakSec, 0, 'f', 1);
        parts << QStringLiteral("id%1 %2 %3 (%4, %5)")
                     .arg(m.trackId)
                     .arg(m.label.isEmpty() ? QStringLiteral("?") : m.label)
                     .arg(state)
                     .arg(m.bx, 0, 'f', 2)
                     .arg(m.by, 0, 'f', 2);
    }
    m_detectionSummary = parts.isEmpty()
        ? QStringLiteral("aucune détection")
        : parts.join(QStringLiteral("  ·  "));
    refreshDetectionWorld();
    update();
}

void MapView::clearDetections()
{
    m_detections.clear();
    m_detectionSummary = QStringLiteral("aucune détection");
    update();
}

void MapView::addCollection(const CollectionMark &mark)
{
    m_collections.append(mark);
    update();
}

void MapView::clearCollections()
{
    m_collections.clear();
    update();
}

void MapView::refreshDetectionWorld()
{
    const double c = std::cos(m_pose.theta);
    const double s = std::sin(m_pose.theta);
    for (DetWorld &d : m_detections) {
        const double bx = d.mark.bx;
        const double by = d.mark.by;
        d.world = QPointF(m_pose.x + c * bx - s * by, m_pose.y + s * bx + c * by);
    }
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
    refreshDetectionWorld();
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

void MapView::setTool(Tool tool)
{
    m_tool = tool;
    m_dragVertex = -1;
    m_clickTimer->stop();
    m_hasPendingClick = false;
    setCursor(tool == Tool::EditZone ? Qt::CrossCursor : Qt::OpenHandCursor);
    update();
}

void MapView::setZone(const QPolygonF &zone)
{
    m_zone = zone;
    emit zoneChanged(m_zone);
    update();
}

void MapView::clearZone()
{
    if (m_zone.isEmpty()) return;
    m_zone.clear();
    m_dragVertex = -1;
    emit zoneChanged(m_zone);
    update();
}

void MapView::setPatrolPath(const QVector<Pose2D> &path)
{
    m_patrol = path;
    update();
}

void MapView::fitToMap()
{
    QRectF r;
    if (m_showMap && m_map.isValid())
        r = m_map.worldRect();
    if (!m_zone.isEmpty())
        r = r.isValid() ? r.united(m_zone.boundingRect()) : m_zone.boundingRect();
    if (!m_obstacles.isEmpty()) {
        QRectF o(m_obstacles.first(), QSizeF(0, 0));
        for (const QPointF &p : m_obstacles)
            o = o.united(QRectF(p, QSizeF(0, 0)));
        r = r.isValid() ? r.united(o) : o;
    }
    if (!r.isValid())
        r = QRectF(m_pose.x - 4.0, m_pose.y - 4.0, 8.0, 8.0);
    else
        r = r.united(QRectF(m_pose.x - 1.0, m_pose.y - 1.0, 2.0, 2.0));
    r.adjust(-0.8, -0.8, 0.8, 0.8);
    if (r.width() < 0.5) r.setWidth(0.5);
    if (r.height() < 0.5) r.setHeight(0.5);
    m_zoom = std::min(width() / r.width(), height() / r.height()) * 0.92;
    m_center = r.center();
    update();
}

void MapView::drawObstacles(QPainter &p) const
{
    const double r = std::max(0.08, m_obstGrid * 0.45);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(255, 140, 30, 210));
    for (const QPointF &pt : m_obstacles)
        p.drawEllipse(pt, r, r);
}

void MapView::drawDetections(QPainter &p) const
{
    for (const DetWorld &d : m_detections) {
        QColor fill;
        if (d.mark.confirmed && d.mark.visible)
            fill = QColor(40, 220, 90, 230);
        else if (d.mark.confirmed)
            fill = QColor(255, 150, 40, 200);
        else
            fill = QColor(60, 140, 255, 200);

        const double r = d.mark.confirmed ? 0.14 : 0.11;
        p.setPen(QPen(QColor(255, 255, 255, 220), 0.025));
        p.setBrush(fill);
        p.drawEllipse(d.world, r, r);
    }
}

void MapView::drawCollections(QPainter &p) const
{
    for (const CollectionMark &c : m_collections) {
        const QPointF pt(c.x, c.y);
        p.setPen(QPen(QColor(255, 255, 255, 230), 0.03));
        p.setBrush(QColor(180, 40, 220, 220));
        p.drawEllipse(pt, 0.16, 0.16);
        // small cross
        p.setPen(QPen(Qt::white, 0.04));
        p.drawLine(pt + QPointF(-0.1, 0), pt + QPointF(0.1, 0));
        p.drawLine(pt + QPointF(0, -0.1), pt + QPointF(0, 0.1));
    }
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

int MapView::vertexAt(const QPointF &screen) const
{
    const QTransform xf = worldToScreen();
    int found = -1;
    double best = 14.0;
    for (int i = 0; i < m_zone.size(); ++i) {
        const double d = QLineF(screen, xf.map(m_zone[i])).length();
        if (d <= best) {
            best = d;
            found = i;
        }
    }
    return found;
}

void MapView::applyCursor(const QPointF &screen)
{
    if (m_dragging || m_dragVertex >= 0) return;
    if (m_tool == Tool::EditZone && vertexAt(screen) >= 0)
        setCursor(Qt::SizeAllCursor);
    else if (m_tool == Tool::EditZone)
        setCursor(Qt::CrossCursor);
    else
        setCursor(Qt::OpenHandCursor);
}

void MapView::commitZoneClick()
{
    if (!m_hasPendingClick || m_zone.size() >= 4) {
        m_hasPendingClick = false;
        return;
    }
    m_hasPendingClick = false;
    m_zone << m_pendingWorld;
    emit zoneChanged(m_zone);
    update();
}

void MapView::drawGeo(QPainter &p)
{
    if (!m_showMap)
        return;
    const QRectF world = QRectF(screenToWorld(QPointF(0, 0)),
                                screenToWorld(QPointF(width(), height()))).normalized();
    m_geo->request(world, m_zoom);
    p.setRenderHint(QPainter::SmoothPixmapTransform, true);
    const QVector<GeoTiles::Placed> tiles = m_geo->ready(world, m_zoom);
    for (const GeoTiles::Placed &tile : tiles) {
        const double w = tile.east - tile.west;
        const double h = tile.north - tile.south;
        if (w <= 1e-3 || h <= 1e-3 || tile.image.isNull()) continue;
        p.save();
        p.translate(tile.west, tile.north);
        p.scale(w / tile.image.width(), -(h / tile.image.height()));
        p.drawImage(QPointF(0, 0), tile.image);
        p.restore();
    }
}

void MapView::drawGrid(QPainter &p) const
{
    const QPointF a = screenToWorld(QPointF(0, 0));
    const QPointF b = screenToWorld(QPointF(width(), height()));
    const double xmin = std::min(a.x(), b.x());
    const double xmax = std::max(a.x(), b.x());
    const double ymin = std::min(a.y(), b.y());
    const double ymax = std::max(a.y(), b.y());

    double step = 1.0;
    while (step * m_zoom < 28.0) step *= 2.0;
    while (step > 0.25 && step * m_zoom > 110.0) step *= 0.5;

    const bool overMap = m_showMap && m_geo->hasImagery();
    QPen minor(QColor(255, 255, 255, overMap ? 40 : 28), 1.0);
    minor.setCosmetic(true);
    QPen major(QColor(overMap ? 255 : 255, overMap ? 255 : 255, overMap ? 255 : 255, overMap ? 90 : 58), 1.0);
    major.setCosmetic(true);
    QPen axis(QColor(120, 180, 220, overMap ? 140 : 110), 1.2);
    axis.setCosmetic(true);
    p.setBrush(Qt::NoBrush);

    const double x0 = std::floor(xmin / step) * step;
    const double y0 = std::floor(ymin / step) * step;
    for (double x = x0; x <= xmax + step * 0.25; x += step) {
        if (std::abs(x) < step * 0.01) p.setPen(axis);
        else p.setPen((std::lround(x / step) % 5 == 0) ? major : minor);
        p.drawLine(QPointF(x, ymin), QPointF(x, ymax));
    }
    for (double y = y0; y <= ymax + step * 0.25; y += step) {
        if (std::abs(y) < step * 0.01) p.setPen(axis);
        else p.setPen((std::lround(y / step) % 5 == 0) ? major : minor);
        p.drawLine(QPointF(xmin, y), QPointF(xmax, y));
    }
}

void MapView::drawZoneAndPath(QPainter &p) const
{
    if (m_zone.size() >= 2) {
        QPen edge(QColor(255, 78, 48), 2.5);
        edge.setCosmetic(true);
        edge.setJoinStyle(Qt::RoundJoin);
        p.setPen(edge);
        p.setBrush(m_zone.size() >= 3 ? QColor(255, 70, 48, 48) : Qt::NoBrush);
        if (m_zone.size() >= 3) p.drawPolygon(m_zone);
        else p.drawPolyline(m_zone);
    }

    if (m_patrol.size() >= 2) {
        QPolygonF line;
        line.reserve(m_patrol.size());
        for (const Pose2D &pose : m_patrol)
            line << QPointF(pose.x, pose.y);

        QPen link(QColor(20, 10, 20, 160), 3.0, Qt::DashLine);
        link.setCosmetic(true);
        p.setPen(link);
        p.setBrush(Qt::NoBrush);
        p.drawLine(QPointF(m_pose.x, m_pose.y), QPointF(m_patrol.front().x, m_patrol.front().y));
        link.setColor(QColor(255, 120, 210, 210));
        link.setWidthF(1.4);
        p.setPen(link);
        p.drawLine(QPointF(m_pose.x, m_pose.y), QPointF(m_patrol.front().x, m_patrol.front().y));

        QPen under(QColor(40, 8, 28, 200), 5.5);
        under.setCosmetic(true);
        under.setCapStyle(Qt::RoundCap);
        under.setJoinStyle(Qt::RoundJoin);
        p.setPen(under);
        p.drawPolyline(line);

        QPen path(QColor(255, 45, 190), 3.0);
        path.setCosmetic(true);
        path.setCapStyle(Qt::RoundCap);
        path.setJoinStyle(Qt::RoundJoin);
        p.setPen(path);
        p.drawPolyline(line);
    }
}

void MapView::drawRobot(QPainter &p) const
{
    constexpr double length = 0.70;
    constexpr double width = 0.31;
    double scale = 1.0;
    if (length * m_zoom < 22.0)
        scale = 22.0 / (length * m_zoom);

    p.save();
    p.translate(m_pose.x, m_pose.y);
    p.rotate(m_pose.theta * 180.0 / kPi);
    p.scale(scale, scale);

    p.setPen(Qt::NoPen);
    p.setBrush(QColor(0, 0, 0, 80));
    p.drawEllipse(QPointF(0.03, -0.03), length * 0.42, width * 0.72);

    QPen pen(Qt::white, 1.6);
    pen.setCosmetic(true);
    p.setPen(pen);
    p.setBrush(QColor(48, 210, 125));
    p.drawRoundedRect(QRectF(-length * 0.32, -width * 0.5, length * 0.64, width), 0.08, 0.08);

    p.setBrush(QColor(20, 110, 65));
    const double lx = length * 0.18;
    const double ly = width * 0.62;
    for (double sx : {-1.0, 1.0}) {
        for (double sy : {-1.0, 1.0})
            p.drawEllipse(QPointF(sx * lx, sy * ly * 0.55), 0.055, 0.04);
    }

    p.setBrush(QColor(245, 250, 246));
    p.drawEllipse(QPointF(length * 0.40, 0.0), width * 0.30, width * 0.30);
    p.restore();
}

void MapView::drawHandlesAndHud(QPainter &p) const
{
    const QTransform xf = worldToScreen();

    if (m_patrol.size() >= 2) {
        p.setPen(Qt::NoPen);
        for (int i = 0; i < m_patrol.size(); ++i) {
            const QPointF s = xf.map(QPointF(m_patrol[i].x, m_patrol[i].y));
            if (i == 0) {
                p.setPen(QPen(Qt::white, 1.5));
                p.setBrush(QColor(60, 220, 110));
                p.drawEllipse(s, 7.0, 7.0);
                p.setPen(Qt::NoPen);
            } else {
                const QPointF prev = xf.map(QPointF(m_patrol[i - 1].x, m_patrol[i - 1].y));
                if (QLineF(prev, s).length() < 10.0) continue;
                p.setBrush(QColor(255, 45, 190));
                p.drawEllipse(s, 3.4, 3.4);
            }
        }

        p.setBrush(QColor(255, 45, 190));
        for (int i = 1; i < m_patrol.size(); ++i) {
            const QPointF a = xf.map(QPointF(m_patrol[i - 1].x, m_patrol[i - 1].y));
            const QPointF b = xf.map(QPointF(m_patrol[i].x, m_patrol[i].y));
            const QPointF v = b - a;
            const double len = std::hypot(v.x(), v.y());
            if (len < 36.0) continue;
            const QPointF u = v / len;
            const QPointF n(-u.y(), u.x());
            const QPointF mid = (a + b) * 0.5;
            QPolygonF tri;
            tri << mid + u * 8.0 << mid - u * 6.0 + n * 5.0 << mid - u * 6.0 - n * 5.0;
            p.drawPolygon(tri);
        }
    }

    QFont num = p.font();
    num.setBold(true);
    num.setPixelSize(12);
    p.setFont(num);
    for (int i = 0; i < m_zone.size(); ++i) {
        const QPointF s = xf.map(m_zone[i]);
        const bool hot = (i == m_hoverVertex || i == m_dragVertex);
        const double r = hot ? 13.0 : 11.0;
        p.setPen(QPen(Qt::white, hot ? 2.4 : 1.6));
        p.setBrush(QColor(255, 106, 42));
        p.drawEllipse(s, r, r);
        p.setPen(Qt::white);
        p.drawText(QRectF(s.x() - r, s.y() - r, r * 2.0, r * 2.0), Qt::AlignCenter,
                   QString::number(i + 1));
    }

    const QPointF dog = xf.map(QPointF(m_pose.x, m_pose.y));
    QFont label = p.font();
    label.setBold(true);
    label.setPixelSize(12);
    p.setFont(label);
    const QString name = QStringLiteral("GO2");
    const QFontMetrics fm(label);
    const QRect text = fm.boundingRect(name);
    const qreal chipW = text.width() + 12;
    const qreal chipH = text.height() + 6;
    const QRectF chip(dog.x() - chipW * 0.2, dog.y() - chipH - 22, chipW, chipH);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(8, 28, 18, 230));
    p.drawRoundedRect(chip, 4, 4);
    p.setPen(QColor(230, 255, 236));
    p.drawText(chip, Qt::AlignCenter, name);

    // Detection labels (screen space)
    QFont detFont = p.font();
    detFont.setBold(true);
    detFont.setPixelSize(11);
    p.setFont(detFont);
    const QFontMetrics dfm(detFont);
    for (const DetWorld &d : m_detections) {
        const QPointF s = xf.map(d.world);
        const QString state = d.mark.confirmed
            ? (d.mark.visible ? QStringLiteral("OK") : QStringLiteral("MEM"))
            : QStringLiteral("…%1s").arg(d.mark.streakSec, 0, 'f', 1);
        const QString txt = QStringLiteral("%1 #%2 %3")
                                .arg(d.mark.label.isEmpty() ? QStringLiteral("?") : d.mark.label)
                                .arg(d.mark.trackId)
                                .arg(state);
        const QRect br = dfm.boundingRect(txt);
        const QRectF box(s.x() + 10, s.y() - br.height() - 8, br.width() + 10, br.height() + 6);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(8, 16, 28, 220));
        p.drawRoundedRect(box, 4, 4);
        p.setPen(QColor(200, 230, 255));
        p.drawText(box, Qt::AlignCenter, txt);
    }
    for (const CollectionMark &c : m_collections) {
        const QPointF s = xf.map(QPointF(c.x, c.y));
        const QString txt = QStringLiteral("✓ %1").arg(
            c.label.isEmpty() ? QStringLiteral("?") : c.label);
        const QRect br = dfm.boundingRect(txt);
        const QRectF box(s.x() + 10, s.y() - br.height() - 8, br.width() + 10, br.height() + 6);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(40, 10, 50, 230));
        p.drawRoundedRect(box, 4, 4);
        p.setPen(QColor(240, 180, 255));
        p.drawText(box, Qt::AlignCenter, txt);
    }

    p.setPen(Qt::white);
    QFont hud = p.font();
    hud.setBold(false);
    hud.setPixelSize(13);
    p.setFont(hud);
    const QString cursor = m_cursorValid
        ? QStringLiteral("   curseur %1, %2")
              .arg(m_cursorWorld.x(), 0, 'f', 2)
              .arg(m_cursorWorld.y(), 0, 'f', 2)
        : QString();
    p.drawText(12, 22,
               QStringLiteral("chien  x=%1 m   y=%2 m   cap=%3°   zoom=%4 px/m%5%6")
                   .arg(m_pose.x, 0, 'f', 2)
                   .arg(m_pose.y, 0, 'f', 2)
                   .arg(m_pose.theta * 180.0 / kPi, 0, 'f', 1)
                   .arg(m_zoom, 0, 'f', 0)
                   .arg(m_showMap && !(m_map.isValid() || m_geo->hasImagery())
                            ? QStringLiteral("   (%1)").arg(m_geo->status())
                            : QString())
                   .arg(cursor));

    p.setPen(Qt::NoPen);
    p.setBrush(QColor(8, 12, 16, 170));
    p.drawRoundedRect(QRectF(8, height() - 40, 720, 26), 4, 4);
    const int ly = height() - 22;
    p.setPen(QColor(255, 96, 64));
    p.drawText(16, ly, QStringLiteral("zone"));
    p.setPen(QColor(255, 70, 200));
    p.drawText(70, ly, QStringLiteral("patrouille"));
    p.setPen(QColor(255, 150, 40));
    p.drawText(168, ly, QStringLiteral("obstacles"));
    p.setPen(QColor(60, 160, 255));
    p.drawText(268, ly, QStringLiteral("détection"));
    p.setPen(QColor(200, 80, 240));
    p.drawText(360, ly, QStringLiteral("collecté"));
    p.setPen(QColor(80, 230, 140));
    p.drawText(450, ly, QStringLiteral("chien"));
    p.setPen(QColor(210, 218, 226));
    const QString mode = (m_tool == Tool::EditZone)
        ? QStringLiteral("outil zone  ·  %1/4 coins").arg(m_zone.size())
        : QStringLiteral("outil navigation");
    p.drawText(510, ly, mode);
    if (m_showMap && m_geo->hasImagery()) {
        p.setPen(QColor(230, 230, 230, 200));
        const QString credit = m_geo->status();
        p.drawText(width() - 70, height() - 22, credit);
    }
}

void MapView::paintEvent(QPaintEvent *)
{
    if (m_needsFit && width() > 1 && height() > 1) {
        m_needsFit = false;
        fitToMap();
    }

    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), QColor(28, 34, 38));
    p.setTransform(worldToScreen());

    if (m_showMap) {
        drawGeo(p);
    }
    drawGrid(p);

    if (m_showMap && m_map.isValid()) {
        const QImage &img = (m_geo->hasImagery() && !m_mapOverlay.isNull()) ? m_mapOverlay
                            : (!m_mapRgb.isNull() ? m_mapRgb : m_map.image());
        const double res = m_map.resolution();
        p.save();
        p.translate(m_map.origin().x(), m_map.origin().y() + img.height() * res);
        p.scale(res, -res);                       // undo the Y flip: image row 0 = top
        p.setRenderHint(QPainter::SmoothPixmapTransform, true);
        p.drawImage(QPointF(0, 0), img);
        p.restore();
    }

    drawObstacles(p);
    drawDetections(p);
    drawCollections(p);
    drawZoneAndPath(p);

    if (m_showTrail && m_trail.size() > 1) {
        QPen pen(QColor(80, 200, 255, 180), 2);
        pen.setCosmetic(true);
        p.setPen(pen);
        p.setBrush(Qt::NoBrush);
        p.drawPolyline(m_trail);
    }

    const int n = static_cast<int>(m_scans.size());
    for (int i = 0; i < n; ++i) {
        const int alpha = (n == 1) ? 255 : 50 + 205 * (i + 1) / n;
        QPen pen(QColor(255, 50, 50, alpha), 4);
        pen.setCosmetic(true);
        pen.setCapStyle(Qt::RoundCap);
        p.setPen(pen);
        p.drawPoints(m_scans[i]);
    }

    drawRobot(p);

    p.resetTransform();
    drawHandlesAndHud(p);
}

void MapView::wheelEvent(QWheelEvent *e)
{
    const double steps = e->angleDelta().y() / 120.0;
    if (steps == 0.0) return;
    const QPointF pos = e->position();
    const QPointF before = screenToWorld(pos);
    m_zoom = std::clamp(m_zoom * std::pow(1.15, steps), 1.0, 3000.0);
    if (!m_follow) m_center += before - screenToWorld(pos);
    update();
}

void MapView::mousePressEvent(QMouseEvent *e)
{
    m_clickTimer->stop();
    m_hasPendingClick = false;
    m_pressPan = false;
    m_pressPos = e->position();
    m_lastMouse = e->position();

    if (e->button() == Qt::LeftButton && m_tool == Tool::EditZone) {
        const int hit = vertexAt(e->position());
        if (hit >= 0) {
            m_dragVertex = hit;
            m_dragging = false;
            setCursor(Qt::SizeAllCursor);
            return;
        }
    }

    if (e->button() == Qt::LeftButton || e->button() == Qt::MiddleButton || e->button() == Qt::RightButton) {
        m_dragging = true;
        if (e->button() != Qt::LeftButton)
            m_pressPan = true;
        if (e->button() != Qt::LeftButton || m_tool == Tool::Navigate)
            setCursor(Qt::ClosedHandCursor);
    }
}

void MapView::mouseMoveEvent(QMouseEvent *e)
{
    m_cursorWorld = screenToWorld(e->position());
    m_cursorValid = true;
    m_hoverVertex = (m_tool == Tool::EditZone) ? vertexAt(e->position()) : -1;

    if (m_dragVertex >= 0) {
        m_zone[m_dragVertex] = m_cursorWorld;
        emit zoneChanged(m_zone);
        update();
        return;
    }

    if (!m_dragging) {
        applyCursor(e->position());
        update();
        return;
    }

    if (!m_pressPan && QLineF(e->position(), m_pressPos).length() > 5.0)
        m_pressPan = true;
    if (!m_pressPan)
        return;

    const QPointF d = e->position() - m_lastMouse;
    m_lastMouse = e->position();
    if (d.isNull()) return;
    if (m_follow) {
        m_follow = false;
        emit followChanged(false);
    }
    m_center -= QPointF(d.x() / m_zoom, -d.y() / m_zoom);
    setCursor(Qt::ClosedHandCursor);
    update();
}

void MapView::mouseReleaseEvent(QMouseEvent *e)
{
    const bool wasVertex = m_dragVertex >= 0;
    const bool panned = m_pressPan;
    m_dragVertex = -1;
    m_dragging = false;
    m_pressPan = false;

    if (wasVertex) {
        emit zoneChanged(m_zone);
        applyCursor(e->position());
        update();
        return;
    }

    if (e->button() == Qt::LeftButton && m_tool == Tool::EditZone && !panned && m_zone.size() < 4) {
        m_pendingWorld = screenToWorld(e->position());
        m_hasPendingClick = true;
        m_clickTimer->start(QApplication::doubleClickInterval());
    }
    applyCursor(e->position());
}

void MapView::mouseDoubleClickEvent(QMouseEvent *)
{
    m_clickTimer->stop();
    m_hasPendingClick = false;
    if (m_tool == Tool::EditZone) return;
    fitToMap();
}

void MapView::leaveEvent(QEvent *)
{
    m_cursorValid = false;
    m_hoverVertex = -1;
    update();
}
