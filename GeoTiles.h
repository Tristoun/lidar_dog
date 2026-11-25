#pragma once
#include <QHash>
#include <QImage>
#include <QObject>
#include <QRectF>
#include <QSet>
#include <QVector>

class QNetworkAccessManager;
class QNetworkReply;

// Esri World Imagery in a local frame: x = east (m), y = north (m)
// from a latitude / longitude origin.
class GeoTiles : public QObject {
    Q_OBJECT
public:
    static constexpr double kDefaultLat = 48.8566;
    static constexpr double kDefaultLon = 2.3522;

    explicit GeoTiles(QObject *parent = nullptr);

    void setOrigin(double latitudeDeg, double longitudeDeg);
    double latitude() const { return m_lat; }
    double longitude() const { return m_lon; }

    // One downloaded tile, placed in the local metre frame.
    // north/west is the top-left of the image.
    struct Placed {
        double west = 0;
        double north = 0;
        double east = 0;
        double south = 0;
        QImage image;
    };

    // Safe to call from a paint event. Disk hits are filled before it returns.
    void request(const QRectF &worldMetres, double pixelsPerMetre);
    QVector<Placed> ready(const QRectF &worldMetres, double pixelsPerMetre) const;

    bool hasImagery() const { return !m_images.isEmpty(); }
    QString status() const;

signals:
    void changed();

private:
    void fetch(int z, int x, int y);
    void onReply(QNetworkReply *reply);
    QPointF toWorld(double latDeg, double lonDeg) const;
    void toLatLon(const QPointF &world, double &latDeg, double &lonDeg) const;
    int zoomFor(double pixelsPerMetre) const;
    static void tileLatLon(int z, int x, int y,
                           double &north, double &west, double &south, double &east);

    double m_lat = kDefaultLat;
    double m_lon = kDefaultLon;
    QNetworkAccessManager *m_net = nullptr;
    QHash<QString, QImage> m_images;
    QSet<QString> m_inflight;
    QSet<QString> m_bad;
    QString m_cacheDir;
    QString m_error;
    int m_loaded = 0;
};
