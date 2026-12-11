#pragma once
#include <QObject>
#include <QString>
#include <QUdpSocket>
#include <QVector>
#include <memory>

#include "Pose2D.h"

// Sends the patrol path as JSON over UDP to the Go2 (cross-distro safe).
// Optionally also publishes nav_msgs/Path on Jazzy for local tools.
// UDP payload:
//   {"type":"path","frame_id":"map","seq":1,"poses":[{"x":..,"y":..,"theta":..}, ...]}
class PathPublisher : public QObject {
    Q_OBJECT
public:
    explicit PathPublisher(QObject *parent = nullptr);
    ~PathPublisher() override;

    // UDP send always available; ROS Path is optional.
    bool ready() const { return true; }
    QString status() const;
    bool rosReady() const;

    bool publish(const QVector<Pose2D> &poses, const QString &frameId,
                 const QString &rosTopic, const QString &robotHost, quint16 udpPort,
                 QString *error = nullptr);

    /** UDP type=estop → path (StandDown+figé) + teleop :5015 + pick :5010 (reset bras). */
    bool sendEstop(const QString &robotHost, quint16 pathUdpPort,
                   QString *error = nullptr);

    /** Keepalive PC→robot (watchdog link-loss côté Jetson). */
    bool sendHeartbeat(const QString &robotHost, quint16 pathUdpPort,
                       QString *error = nullptr);

private:
    struct Impl;
    std::unique_ptr<Impl> m;
    QUdpSocket m_udp;
    QString m_status;
    int m_seq = 0;
};
