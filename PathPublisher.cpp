#include "PathPublisher.h"

#include <QHostAddress>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QRegularExpression>

// Qt's slots/signals/emit macros clash with ROS / Fast DDS headers.
#undef slots
#undef signals
#undef emit

#include <cmath>
#include <mutex>
#include <thread>
#include <utility>

#ifdef LIDAR_DOG_HAS_ROS2
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#endif

struct PathPublisher::Impl {
#ifdef LIDAR_DOG_HAS_ROS2
    rclcpp::Node::SharedPtr node;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pathPub;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> exec;
    std::thread spin;
    std::mutex mutex;
    QString pathTopic;
#endif
};

PathPublisher::PathPublisher(QObject *parent) : QObject(parent), m(std::make_unique<Impl>())
{
#ifdef LIDAR_DOG_HAS_ROS2
    if (!rclcpp::ok()) {
        m_status = QStringLiteral("UDP prêt · ROS 2 non démarré (path local désactivé).");
        return;
    }
    try {
        m->node = std::make_shared<rclcpp::Node>("go2_patrol_panel");
        m->exec = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
        m->exec->add_node(m->node);
        m->spin = std::thread([this] { m->exec->spin(); });
        m_status = QStringLiteral("UDP prêt · ROS Path local OK.");
    } catch (const std::exception &e) {
        m->node.reset();
        m_status = QStringLiteral("UDP prêt · ROS indisponible : %1")
                       .arg(QString::fromUtf8(e.what()));
    }
#else
    m_status = QStringLiteral("UDP prêt · compilé sans ROS 2.");
#endif
}

PathPublisher::~PathPublisher()
{
#ifdef LIDAR_DOG_HAS_ROS2
    if (m && m->exec) m->exec->cancel();
    if (m && m->spin.joinable()) m->spin.join();
#endif
}

QString PathPublisher::status() const
{
    return m_status;
}

bool PathPublisher::rosReady() const
{
#ifdef LIDAR_DOG_HAS_ROS2
    return m && m->node != nullptr;
#else
    return false;
#endif
}

bool PathPublisher::publish(const QVector<Pose2D> &poses, const QString &frameId,
                            const QString &topicIn, const QString &robotHost,
                            quint16 udpPort, QString *error)
{
    auto fail = [&](const QString &msg) {
        if (error) *error = msg;
        m_status = msg;
        return false;
    };

    if (poses.size() < 2)
        return fail(QStringLiteral("Le chemin doit contenir au moins 2 poses."));

    const QString frame = frameId.trimmed();
    if (frame.isEmpty())
        return fail(QStringLiteral("Le frame id est vide."));

    const QString host = robotHost.trimmed();
    if (host.isEmpty())
        return fail(QStringLiteral("Adresse du robot vide."));
    if (udpPort == 0)
        return fail(QStringLiteral("Port UDP path invalide."));

    QJsonArray jposes;
    for (const Pose2D &pose : poses) {
        QJsonObject jp;
        jp.insert(QStringLiteral("x"), pose.x);
        jp.insert(QStringLiteral("y"), pose.y);
        jp.insert(QStringLiteral("theta"), pose.theta);
        jposes.append(jp);
    }

    QJsonObject root;
    root.insert(QStringLiteral("type"), QStringLiteral("path"));
    root.insert(QStringLiteral("frame_id"), frame);
    root.insert(QStringLiteral("seq"), ++m_seq);
    root.insert(QStringLiteral("poses"), jposes);
    const QByteArray payload = QJsonDocument(root).toJson(QJsonDocument::Compact);

    const QHostAddress addr(host);
    if (addr.isNull())
        return fail(QStringLiteral("IP robot invalide : %1").arg(host));

    const qint64 n = m_udp.writeDatagram(payload, addr, udpPort);
    if (n < 0)
        return fail(QStringLiteral("UDP échoué : %1").arg(m_udp.errorString()));
    if (n != payload.size())
        return fail(QStringLiteral("UDP tronqué (%1 / %2 octets).").arg(n).arg(payload.size()));

#ifdef LIDAR_DOG_HAS_ROS2
    // Optional local Path for Jazzy tools only — not used by the Go2.
    if (m->node) {
        QString topic = topicIn.trimmed();
        if (!topic.startsWith('/')) topic.prepend('/');
        static const QRegularExpression topicRe(QStringLiteral("^(/[A-Za-z_][A-Za-z0-9_]*)+$"));
        if (topicRe.match(topic).hasMatch()) {
            try {
                std::lock_guard<std::mutex> lock(m->mutex);
                auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
                if (!m->pathPub || m->pathTopic != topic) {
                    m->pathPub = m->node->create_publisher<nav_msgs::msg::Path>(
                        topic.toStdString(), qos);
                    m->pathTopic = topic;
                }
                nav_msgs::msg::Path path;
                path.header.stamp = m->node->now();
                path.header.frame_id = frame.toStdString();
                for (const Pose2D &pose : poses) {
                    geometry_msgs::msg::PoseStamped ps;
                    ps.header = path.header;
                    ps.pose.position.x = pose.x;
                    ps.pose.position.y = pose.y;
                    ps.pose.orientation.z = std::sin(pose.theta * 0.5);
                    ps.pose.orientation.w = std::cos(pose.theta * 0.5);
                    path.poses.push_back(std::move(ps));
                }
                m->pathPub->publish(path);
            } catch (const std::exception &e) {
                m_status = QStringLiteral("UDP OK · ROS Path échoué : %1")
                               .arg(QString::fromUtf8(e.what()));
                return true;
            }
        }
    }
#else
    Q_UNUSED(topicIn);
#endif

    m_status = QStringLiteral("UDP → %1:%2 · %3 poses · seq %4")
                   .arg(host)
                   .arg(udpPort)
                   .arg(poses.size())
                   .arg(m_seq);
    return true;
}

bool PathPublisher::sendEstop(const QString &robotHost, quint16 pathUdpPort,
                              QString *error)
{
    auto fail = [&](const QString &msg) {
        if (error) *error = msg;
        m_status = msg;
        return false;
    };

    const QString host = robotHost.trimmed();
    if (host.isEmpty())
        return fail(QStringLiteral("Adresse du robot vide."));
    if (pathUdpPort == 0)
        return fail(QStringLiteral("Port UDP path invalide."));

    QJsonObject root;
    root.insert(QStringLiteral("type"), QStringLiteral("estop"));
    const QByteArray payload = QJsonDocument(root).toJson(QJsonDocument::Compact);

    const QHostAddress addr(host);
    if (addr.isNull())
        return fail(QStringLiteral("IP robot invalide : %1").arg(host));

    const qint64 n = m_udp.writeDatagram(payload, addr, pathUdpPort);
    if (n < 0)
        return fail(QStringLiteral("UDP estop échoué : %1").arg(m_udp.errorString()));

    // Also zero teleop port (5015) so manual override stops immediately.
    QJsonObject teleop;
    teleop.insert(QStringLiteral("type"), QStringLiteral("teleop"));
    teleop.insert(QStringLiteral("vx"), 0.0);
    teleop.insert(QStringLiteral("vy"), 0.0);
    teleop.insert(QStringLiteral("vz"), 0.0);
    const QByteArray teleopPayload =
        QJsonDocument(teleop).toJson(QJsonDocument::Compact);
    m_udp.writeDatagram(teleopPayload, addr, 5015);

    // Pick port :5010 → cancel + reset bras HOME
    m_udp.writeDatagram(payload, addr, 5010);

    m_status = QStringLiteral("ESTOP → %1:%2 (+ teleop :5015, pick :5010)")
                   .arg(host)
                   .arg(pathUdpPort);
    return true;
}

bool PathPublisher::sendHeartbeat(const QString &robotHost, quint16 pathUdpPort,
                                  QString *error)
{
    auto fail = [&](const QString &msg) {
        if (error)
            *error = msg;
        return false;
    };
    const QString host = robotHost.trimmed();
    if (host.isEmpty() || pathUdpPort == 0)
        return fail(QStringLiteral("heartbeat: host/port invalide"));
    const QHostAddress addr(host);
    if (addr.isNull())
        return fail(QStringLiteral("heartbeat: IP invalide"));

    QJsonObject root;
    root.insert(QStringLiteral("type"), QStringLiteral("heartbeat"));
    const QByteArray payload = QJsonDocument(root).toJson(QJsonDocument::Compact);
    if (m_udp.writeDatagram(payload, addr, pathUdpPort) < 0)
        return fail(m_udp.errorString());
    return true;
}
