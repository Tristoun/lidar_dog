#include "OccupancyMap.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QStringList>
#include <cctype>

static QString stripQuotes(QString s)
{
    s = s.trimmed();
    if (s.size() >= 2 &&
        ((s.startsWith('"') && s.endsWith('"')) || (s.startsWith('\'') && s.endsWith('\''))))
        s = s.mid(1, s.size() - 2);
    return s;
}

QRectF OccupancyMap::worldRect() const
{
    return QRectF(m_origin.x(), m_origin.y(),
                  m_image.width() * m_resolution, m_image.height() * m_resolution);
}

bool OccupancyMap::load(const QString &yamlPath, QString *error)
{
    auto fail = [&](const QString &msg) {
        if (error) *error = msg;
        return false;
    };

    QFile f(yamlPath);
    if (!f.open(QIODevice::ReadOnly | QIODevice::Text))
        return fail(QStringLiteral("Cannot open %1").arg(yamlPath));

    QString imageName;
    double res = 0.05;
    QPointF org(0.0, 0.0);
    bool negate = false;

    while (!f.atEnd()) {
        QString line = QString::fromUtf8(f.readLine());
        const int hash = line.indexOf('#');
        if (hash >= 0) line.truncate(hash);
        const int colon = line.indexOf(':');
        if (colon < 0) continue;

        const QString key = line.left(colon).trimmed();
        const QString val = line.mid(colon + 1).trimmed();

        if (key == "image") {
            imageName = stripQuotes(val);
        } else if (key == "resolution") {
            res = val.toDouble();
        } else if (key == "origin") {
            QString v = val;
            v.remove('[');
            v.remove(']');
            const QStringList parts = v.split(',', Qt::SkipEmptyParts);
            if (parts.size() >= 2)
                org = QPointF(parts[0].toDouble(), parts[1].toDouble());
            // origin yaw (parts[2]) is ignored: almost always 0 for map_server maps
        } else if (key == "negate") {
            negate = (val.toInt() != 0) || val.toLower() == "true";
        }
    }
    f.close();

    if (imageName.isEmpty()) return fail("YAML has no 'image:' entry");
    if (res <= 0.0)          return fail("YAML 'resolution' must be > 0");

    const QString imgPath = QFileInfo(imageName).isAbsolute()
        ? imageName
        : QFileInfo(yamlPath).absoluteDir().filePath(imageName);

    QImage img;
    if (QFileInfo(imgPath).suffix().toLower() == "pgm") {
        QString err;
        if (!readPgm(imgPath, img, &err)) return fail(err);
    } else {
        if (!img.load(imgPath)) return fail(QStringLiteral("Cannot load image %1").arg(imgPath));
        img = img.convertToFormat(QImage::Format_RGB32);   // keep colour (satellite / photo maps)
    }

    // negate=1 means white = occupied; invert so that we always show black = occupied.
    if (negate) img.invertPixels();

    m_image = img;
    m_resolution = res;
    m_origin = org;
    m_yamlPath = yamlPath;
    return true;
}

bool OccupancyMap::readPgm(const QString &path, QImage &out, QString *error)
{
    auto fail = [&](const QString &msg) {
        if (error) *error = msg;
        return false;
    };

    QFile f(path);
    if (!f.open(QIODevice::ReadOnly))
        return fail(QStringLiteral("Cannot open %1").arg(path));
    const QByteArray data = f.readAll();

    int pos = 0;
    auto skipWsAndComments = [&]() {
        while (pos < data.size()) {
            const char c = data[pos];
            if (c == '#') {
                while (pos < data.size() && data[pos] != '\n') ++pos;
            } else if (std::isspace(static_cast<unsigned char>(c))) {
                ++pos;
            } else {
                break;
            }
        }
    };
    auto readToken = [&]() -> QByteArray {
        skipWsAndComments();
        const int start = pos;
        while (pos < data.size() && !std::isspace(static_cast<unsigned char>(data[pos]))) ++pos;
        return data.mid(start, pos - start);
    };

    const QByteArray magic = readToken();
    const int w = readToken().toInt();
    const int h = readToken().toInt();
    const int maxv = readToken().toInt();

    if (magic != "P5" && magic != "P2")
        return fail("Unsupported PGM format (need P5 or P2)");
    if (w <= 0 || h <= 0 || maxv <= 0 || maxv > 65535)
        return fail("Invalid PGM header");

    QImage img(w, h, QImage::Format_Grayscale8);

    if (magic == "P5") {
        ++pos; // exactly one whitespace char after maxval
        const int bytesPer = (maxv > 255) ? 2 : 1;
        if (data.size() - pos < w * h * bytesPer)
            return fail("PGM file is truncated");
        for (int y = 0; y < h; ++y) {
            uchar *line = img.scanLine(y);
            for (int x = 0; x < w; ++x) {
                int v;
                if (bytesPer == 1) {
                    v = static_cast<uchar>(data[pos++]);
                } else {
                    const int hi = static_cast<uchar>(data[pos++]);
                    const int lo = static_cast<uchar>(data[pos++]);
                    v = (hi << 8) | lo;
                }
                line[x] = static_cast<uchar>(v * 255 / maxv);
            }
        }
    } else { // P2 (ASCII)
        for (int y = 0; y < h; ++y) {
            uchar *line = img.scanLine(y);
            for (int x = 0; x < w; ++x)
                line[x] = static_cast<uchar>(readToken().toInt() * 255 / maxv);
        }
    }

    out = img;
    return true;
}
