#pragma once
#include <QObject>
#include <QUdpSocket>
#include "LidarScan.h"
#include "ObstacleSnapshot.h"

// Receives UDP datagrams (one JSON object each) from the robot.
//
// Port 5005 (start):
//  {"type":"scan", ...}
//  {"type":"odom","dx":..,"dy":..,"dtheta":..}
//  {"type":"odom_pose","x":..,"y":..,"theta":..}
//  {"type":"reset","x":..,"y":..,"theta":..}
//  {"type":"cmd_vel","vx":..,"vy":..,"vz":..}
//
// Port 5012 (startObstacles) — Jetson go2_obstacles:
//  {"type":"obstacles","obstacles":[{"x":..,"y":..},...], "front_blocked":bool, ...}
class RobotLink : public QObject {
    Q_OBJECT
public:
    explicit RobotLink(QObject *parent = nullptr);

    bool start(quint16 port, QString *error = nullptr);
    void stop();
    bool isListening() const { return m_socket.state() == QAbstractSocket::BoundState; }
    quint16 port() const { return m_socket.localPort(); }

    bool startObstacles(quint16 port, QString *error = nullptr);
    void stopObstacles();
    bool isListeningObstacles() const {
        return m_obstSocket.state() == QAbstractSocket::BoundState;
    }
    quint16 obstaclesPort() const { return m_obstSocket.localPort(); }

    quint64 scanCount() const { return m_scanCount; }
    quint64 odomCount() const { return m_odomCount; }
    quint64 obstacleCount() const { return m_obstacleCount; }
    quint64 cmdVelCount() const { return m_cmdVelCount; }
    quint64 badCount() const { return m_badCount; }

signals:
    void scanReceived(const LidarScan &scan);
    void odometryReceived(double dx, double dy, double dtheta);
    void odomPoseReceived(double x, double y, double theta);  // relative to first sample
    void poseReset(double x, double y, double theta);
    void cmdVelReceived(double vx, double vy, double vz);
    void obstaclesReceived(const ObstacleSnapshot &snap);

private slots:
    void onReadyRead();
    void onObstaclesReadyRead();

private:
    void handleDatagram(const QByteArray &data);
    void handleObstaclesDatagram(const QByteArray &data);

    QUdpSocket m_socket;
    QUdpSocket m_obstSocket;
    quint64 m_scanCount = 0;
    quint64 m_odomCount = 0;
    quint64 m_obstacleCount = 0;
    quint64 m_cmdVelCount = 0;
    quint64 m_badCount = 0;
};
