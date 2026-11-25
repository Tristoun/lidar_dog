#pragma once
#include <QObject>
#include <QUdpSocket>
#include "LidarScan.h"

// Receives UDP datagrams (one JSON object each) from the robot.
//
//  {"type":"scan","angle_min":0.0,"angle_inc":0.01745,"range_min":0.05,"range_max":8.0,
//   "ranges":[1.2, 1.3, 0, ...]}                       // metres, robot frame
//  {"type":"odom","dx":0.02,"dy":0.0,"dtheta":0.01}     // motion since last odom, robot frame
//  {"type":"odom_pose","x":0.1,"y":0.0,"theta":0.05}    // pose relative to first odom sample
//  {"type":"reset","x":1.5,"y":1.5,"theta":0.0}         // set absolute pose (map frame)
class RobotLink : public QObject {
    Q_OBJECT
public:
    explicit RobotLink(QObject *parent = nullptr);

    bool start(quint16 port, QString *error = nullptr);
    void stop();
    bool isListening() const { return m_socket.state() == QAbstractSocket::BoundState; }
    quint16 port() const { return m_socket.localPort(); }

    quint64 scanCount() const { return m_scanCount; }
    quint64 odomCount() const { return m_odomCount; }
    quint64 badCount() const { return m_badCount; }

signals:
    void scanReceived(const LidarScan &scan);
    void odometryReceived(double dx, double dy, double dtheta);
    void odomPoseReceived(double x, double y, double theta);  // relative to first sample
    void poseReset(double x, double y, double theta);

private slots:
    void onReadyRead();

private:
    void handleDatagram(const QByteArray &data);

    QUdpSocket m_socket;
    quint64 m_scanCount = 0;
    quint64 m_odomCount = 0;
    quint64 m_badCount = 0;
};
