#include "RobotLink.h"
#include "Pose2D.h"

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

RobotLink::RobotLink(QObject *parent) : QObject(parent)
{
    connect(&m_socket, &QUdpSocket::readyRead, this, &RobotLink::onReadyRead);
    connect(&m_obstSocket, &QUdpSocket::readyRead, this, &RobotLink::onObstaclesReadyRead);
}

bool RobotLink::start(quint16 port, QString *error)
{
    stop();
    m_scanCount = m_odomCount = m_badCount = 0;
    if (!m_socket.bind(QHostAddress::AnyIPv4, port)) {
        if (error) *error = m_socket.errorString();
        return false;
    }
    m_socket.setSocketOption(QAbstractSocket::ReceiveBufferSizeSocketOption, 1 << 20);
    return true;
}

void RobotLink::stop()
{
    m_socket.close();
}

bool RobotLink::startObstacles(quint16 port, QString *error)
{
    stopObstacles();
    m_obstacleCount = 0;
    if (!m_obstSocket.bind(QHostAddress::AnyIPv4, port)) {
        if (error) *error = m_obstSocket.errorString();
        return false;
    }
    m_obstSocket.setSocketOption(QAbstractSocket::ReceiveBufferSizeSocketOption, 1 << 20);
    return true;
}

void RobotLink::stopObstacles()
{
    m_obstSocket.close();
}

void RobotLink::onReadyRead()
{
    while (m_socket.hasPendingDatagrams()) {
        QByteArray buf;
        buf.resize(int(m_socket.pendingDatagramSize()));
        m_socket.readDatagram(buf.data(), buf.size());
        handleDatagram(buf);
    }
}

void RobotLink::onObstaclesReadyRead()
{
    while (m_obstSocket.hasPendingDatagrams()) {
        QByteArray buf;
        buf.resize(int(m_obstSocket.pendingDatagramSize()));
        m_obstSocket.readDatagram(buf.data(), buf.size());
        handleObstaclesDatagram(buf);
    }
}

void RobotLink::handleObstaclesDatagram(const QByteArray &data)
{
    QJsonParseError pe;
    const QJsonDocument doc = QJsonDocument::fromJson(data, &pe);
    if (pe.error != QJsonParseError::NoError || !doc.isObject()) {
        ++m_badCount;
        return;
    }
    const QJsonObject o = doc.object();
    if (o.value("type").toString() != QLatin1String("obstacles")) {
        ++m_badCount;
        return;
    }

    ObstacleSnapshot snap;
    snap.frontBlocked = o.value("front_blocked").toBool(false);
    snap.frontClearance = o.value("front_clearance").toDouble(0.0);
    snap.frontXMin = o.value("front_x_min").toDouble(0.25);
    snap.frontXMax = o.value("front_x_max").toDouble(1.50);
    snap.frontYHalf = o.value("front_y_half").toDouble(0.30);
    snap.gridRes = o.value("grid_res").toDouble(0.20);
    const QJsonArray arr = o.value("obstacles").toArray();
    snap.points.reserve(arr.size());
    for (const QJsonValue &v : arr) {
        const QJsonObject p = v.toObject();
        snap.points.append(QPointF(p.value("x").toDouble(0.0), p.value("y").toDouble(0.0)));
    }
    ++m_obstacleCount;
    emit obstaclesReceived(snap);
}

void RobotLink::handleDatagram(const QByteArray &data)
{
    QJsonParseError pe;
    const QJsonDocument doc = QJsonDocument::fromJson(data, &pe);
    if (pe.error != QJsonParseError::NoError || !doc.isObject()) {
        ++m_badCount;
        return;
    }

    const QJsonObject o = doc.object();
    const QString type = o.value("type").toString();

    if (type == "scan") {
        const QJsonArray arr = o.value("ranges").toArray();
        if (arr.isEmpty()) { ++m_badCount; return; }

        LidarScan s;
        s.angleMin = o.value("angle_min").toDouble(0.0);
        s.rangeMin = o.value("range_min").toDouble(0.02);
        s.rangeMax = o.value("range_max").toDouble(12.0);
        s.ranges.reserve(arr.size());
        for (const QJsonValue &v : arr)
            s.ranges.append(static_cast<float>(v.toDouble(0.0)));

        if (o.contains("angle_inc"))
            s.angleInc = o.value("angle_inc").toDouble();
        else if (o.contains("angle_max") && arr.size() > 1)
            s.angleInc = (o.value("angle_max").toDouble() - s.angleMin) / (arr.size() - 1);
        else
            s.angleInc = 2.0 * kPi / arr.size();   // assume a full 360 degree sweep

        ++m_scanCount;
        emit scanReceived(s);
    } else if (type == "odom") {
        ++m_odomCount;
        emit odometryReceived(o.value("dx").toDouble(0.0),
                              o.value("dy").toDouble(0.0),
                              o.value("dtheta").toDouble(0.0));
    } else if (type == "odom_pose") {
        ++m_odomCount;
        emit odomPoseReceived(o.value("x").toDouble(0.0),
                              o.value("y").toDouble(0.0),
                              o.value("theta").toDouble(0.0));
    } else if (type == "reset") {
        emit poseReset(o.value("x").toDouble(0.0),
                       o.value("y").toDouble(0.0),
                       o.value("theta").toDouble(0.0));
    } else if (type == "cmd_vel") {
        ++m_cmdVelCount;
        emit cmdVelReceived(o.value("vx").toDouble(0.0),
                            o.value("vy").toDouble(0.0),
                            o.value("vz").toDouble(0.0));
    } else {
        ++m_badCount;
    }
}
