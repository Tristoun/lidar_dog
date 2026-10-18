#pragma once
#include <QImage>
#include <QPointF>
#include <QRectF>
#include <QString>

// ROS-style occupancy grid: a .yaml file pointing to a .pgm (or .png) image.
// Image row 0 is the TOP of the map (max Y). `origin` is the world position
// of the bottom-left pixel.
class OccupancyMap {
public:
    bool load(const QString &yamlPath, QString *error = nullptr);

    bool isValid() const { return !m_image.isNull(); }
    const QImage &image() const { return m_image; }
    double resolution() const { return m_resolution; }   // metres / pixel
    QPointF origin() const { return m_origin; }          // world coords of bottom-left corner
    QRectF worldRect() const;                            // extent in metres
    const QString &yamlPath() const { return m_yamlPath; }

private:
    static bool readPgm(const QString &path, QImage &out, QString *error);

    QImage m_image;                 // 8-bit grayscale, ready to display (white = free, black = occupied)
    double m_resolution = 0.05;
    QPointF m_origin{0.0, 0.0};
    QString m_yamlPath;
};
