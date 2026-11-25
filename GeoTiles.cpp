#include "GeoTiles.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QStandardPaths>
#include <QUrl>
#include <QtMath>

#include <algorithm>
#include <cmath>

namespace {
constexpr double kEarth = 6378137.0;
constexpr int kMaxTiles = 48;
}

GeoTiles::GeoTiles(QObject *parent) : QObject(parent)
{
    m_net = new QNetworkAccessManager(this);
    connect(m_net, &QNetworkAccessManager::finished, this, &GeoTiles::onReply);
    m_cacheDir = QStandardPaths::writableLocation(QStandardPaths::CacheLocation) + QStringLiteral("/esri");
}

void GeoTiles::setOrigin(double latitudeDeg, double longitudeDeg)
{
    m_lat = std::clamp(latitudeDeg, -85.0, 85.0);
    m_lon = std::clamp(longitudeDeg, -180.0, 180.0);
    emit changed();
}

QString GeoTiles::status() const
{
    if (hasImagery()) return QStringLiteral("© Esri");
    if (!m_error.isEmpty()) return m_error;
    return QStringLiteral("chargement de la carte…");
}

QPointF GeoTiles::toWorld(double latDeg, double lonDeg) const
{
    const double lat0 = qDegreesToRadians(m_lat);
    const double x = qDegreesToRadians(lonDeg - m_lon) * kEarth * std::cos(lat0);
    const double y = qDegreesToRadians(latDeg - m_lat) * kEarth;
    return QPointF(x, y);
}

void GeoTiles::toLatLon(const QPointF &world, double &latDeg, double &lonDeg) const
{
    const double lat0 = qDegreesToRadians(m_lat);
    const double cosLat = std::max(0.01, std::cos(lat0));
    latDeg = m_lat + qRadiansToDegrees(world.y() / kEarth);
    lonDeg = m_lon + qRadiansToDegrees(world.x() / (kEarth * cosLat));
}

void GeoTiles::tileLatLon(int z, int x, int y,
                          double &north, double &west, double &south, double &east)
{
    const double n = std::ldexp(1.0, z);
    west = x / n * 360.0 - 180.0;
    east = (x + 1.0) / n * 360.0 - 180.0;
    auto latOf = [n](int row) {
        const double t = M_PI * (1.0 - 2.0 * row / n);
        return qRadiansToDegrees(std::atan(std::sinh(t)));
    };
    north = latOf(y);
    south = latOf(y + 1);
}

int GeoTiles::zoomFor(double pixelsPerMetre) const
{
    const double metresPerPixel = 1.0 / std::max(pixelsPerMetre, 1e-3);
    const double cosLat = std::max(0.2, std::cos(qDegreesToRadians(m_lat)));
    const double circumference = 2.0 * M_PI * kEarth * cosLat;
    const double z = std::log2(circumference / (256.0 * metresPerPixel));
    return std::clamp(static_cast<int>(std::lround(z)), 3, 19);
}

void GeoTiles::fetch(int z, int x, int y)
{
    const int n = 1 << z;
    if (y < 0 || y >= n) return;
    x %= n;
    if (x < 0) x += n;

    const QString key = QStringLiteral("%1/%2/%3").arg(z).arg(x).arg(y);
    if (m_images.contains(key) || m_inflight.contains(key) || m_bad.contains(key)) return;

    const QString path = m_cacheDir + QLatin1Char('/') + key + QStringLiteral(".jpg");
    if (QFileInfo::exists(path)) {
        QImage img(path);
        if (!img.isNull()) {
            m_images.insert(key, img);
            return;
        }
    }

    if (m_inflight.size() >= 8) return;
    // Esri World Imagery: /tile/{z}/{y}/{x}
    const QUrl url(QStringLiteral(
        "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/%1/%2/%3")
                       .arg(z).arg(y).arg(x));
    QNetworkRequest req(url);
    req.setHeader(QNetworkRequest::UserAgentHeader,
                  QStringLiteral("go2-patrol/1.0 (educational ground station)"));
    req.setTransferTimeout(8000);
    req.setAttribute(QNetworkRequest::CacheLoadControlAttribute, QNetworkRequest::PreferCache);
    QNetworkReply *reply = m_net->get(req);
    reply->setProperty("tileKey", key);
    reply->setProperty("tilePath", path);
    m_inflight.insert(key);
}

void GeoTiles::onReply(QNetworkReply *reply)
{
    const QString key = reply->property("tileKey").toString();
    const QString path = reply->property("tilePath").toString();
    m_inflight.remove(key);

    const QByteArray data = reply->readAll();
    QImage img;
    if (reply->error() == QNetworkReply::NoError)
        img = QImage::fromData(data);
    reply->deleteLater();

    if (img.isNull()) {
        m_bad.insert(key);
        if (m_images.isEmpty())
            m_error = QStringLiteral("carte indisponible");
        emit changed();
        return;
    }

    m_error.clear();
    m_images.insert(key, img);
    ++m_loaded;
    QDir().mkpath(QFileInfo(path).absolutePath());
    img.save(path, "JPEG", 80);
    if (m_images.size() > 240) {
        // Drop the cache; the next paint refills from disk.
        QHash<QString, QImage> keep;
        keep.insert(key, img);
        m_images.swap(keep);
    }
    emit changed();
}

void GeoTiles::request(const QRectF &world, double pixelsPerMetre)
{
    if (world.width() <= 0 || world.height() <= 0) return;
    const int z = zoomFor(pixelsPerMetre);
    const int n = 1 << z;

    // QRectF::top() is the smaller y, which is south in this frame.
    double latN = 0, lonE = 0, latS = 0, lonW = 0;
    toLatLon(QPointF(world.left(), world.top()), latS, lonW);
    toLatLon(QPointF(world.right(), world.bottom()), latN, lonE);

    const double north = std::max(latN, latS);
    const double south = std::min(latN, latS);
    const double west = std::min(lonW, lonE);
    const double east = std::max(lonW, lonE);

    auto xOf = [n](double lon) {
        return static_cast<int>(std::floor((lon + 180.0) / 360.0 * n));
    };
    auto yOf = [n](double lat) {
        const double s = std::sin(qDegreesToRadians(std::clamp(lat, -85.0, 85.0)));
        const double y = (0.5 - std::log((1.0 + s) / (1.0 - s)) / (4.0 * M_PI)) * n;
        return static_cast<int>(std::floor(y));
    };

    int x0 = xOf(west);
    int x1 = xOf(east);
    int y0 = yOf(north);
    int y1 = yOf(south);
    if (x1 < x0) std::swap(x1, x0);
    if (y1 < y0) std::swap(y1, y0);
    x0 = std::clamp(x0, 0, n - 1);
    x1 = std::clamp(x1, 0, n - 1);
    y0 = std::clamp(y0, 0, n - 1);
    y1 = std::clamp(y1, 0, n - 1);
    if ((x1 - x0 + 1) * (y1 - y0 + 1) > kMaxTiles) return;

    for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x)
            fetch(z, x, y);
}

QVector<GeoTiles::Placed> GeoTiles::ready(const QRectF &world, double pixelsPerMetre) const
{
    QVector<Placed> out;
    if (world.width() <= 0 || world.height() <= 0) return out;
    const int z = zoomFor(pixelsPerMetre);
    const int n = 1 << z;

    double latA = 0, lonA = 0, latB = 0, lonB = 0;
    toLatLon(QPointF(world.left(), world.top()), latA, lonA);
    toLatLon(QPointF(world.right(), world.bottom()), latB, lonB);
    const double north = std::max(latA, latB);
    const double south = std::min(latA, latB);
    const double west = std::min(lonA, lonB);
    const double east = std::max(lonA, lonB);

    auto xOf = [n](double lon) {
        return static_cast<int>(std::floor((lon + 180.0) / 360.0 * n));
    };
    auto yOf = [n](double lat) {
        const double s = std::sin(qDegreesToRadians(std::clamp(lat, -85.0, 85.0)));
        const double y = (0.5 - std::log((1.0 + s) / (1.0 - s)) / (4.0 * M_PI)) * n;
        return static_cast<int>(std::floor(y));
    };
    int x0 = std::clamp(xOf(west), 0, n - 1);
    int x1 = std::clamp(xOf(east), 0, n - 1);
    int y0 = std::clamp(yOf(north), 0, n - 1);
    int y1 = std::clamp(yOf(south), 0, n - 1);
    if (x1 < x0) std::swap(x1, x0);
    if (y1 < y0) std::swap(y1, y0);

    for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
            const QString key = QStringLiteral("%1/%2/%3").arg(z).arg(x).arg(y);
            const auto it = m_images.constFind(key);
            if (it == m_images.cend()) continue;
            double tNorth = 0, tWest = 0, tSouth = 0, tEast = 0;
            tileLatLon(z, x, y, tNorth, tWest, tSouth, tEast);
            const QPointF nw = toWorld(tNorth, tWest);
            const QPointF se = toWorld(tSouth, tEast);
            Placed tile;
            tile.west = nw.x();
            tile.north = nw.y();
            tile.east = se.x();
            tile.south = se.y();
            tile.image = it.value();
            out.append(tile);
        }
    }
    return out;
}
