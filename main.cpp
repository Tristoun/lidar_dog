#ifdef LIDAR_DOG_HAS_ROS2
#include <exception>
#include <rclcpp/rclcpp.hpp>
#endif

#include <QApplication>
#include <QCommandLineParser>
#include <QDebug>

#include "MainWindow.h"

static void ensureRosEnv()
{
    // Qt Creator does not source ~/.bashrc. This process alone joins the Go2
    // stack on domain 0; leave the shell at 10 for other projects.
    if (qEnvironmentVariableIsEmpty("AMENT_PREFIX_PATH"))
        qputenv("AMENT_PREFIX_PATH", "/opt/ros/jazzy");
    if (qEnvironmentVariableIsEmpty("ROS_DISTRO"))
        qputenv("ROS_DISTRO", "jazzy");
    if (qEnvironmentVariableIsEmpty("RMW_IMPLEMENTATION"))
        qputenv("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp");
    // Always pin this app to the robot domain (overrides a shell DOMAIN=10).
    qputenv("ROS_DOMAIN_ID", "0");
    if (qEnvironmentVariableIsEmpty("CYCLONEDDS_URI"))
        qputenv("CYCLONEDDS_URI",
                "file:///home/tristan/pfe_ws/scripts/cyclonedds_wifi_host.xml");

    qInfo("ROS env: RMW=%s DOMAIN=%s CYCLONEDDS_URI=%s",
          qgetenv("RMW_IMPLEMENTATION").constData(),
          qgetenv("ROS_DOMAIN_ID").constData(),
          qgetenv("CYCLONEDDS_URI").constData());
}

int main(int argc, char *argv[])
{
    QApplication app(argc, argv);
    QApplication::setApplicationName("go2_patrol");
    ensureRosEnv();

#ifdef LIDAR_DOG_HAS_ROS2
    try {
        rclcpp::init(0, nullptr);
    } catch (const std::exception &e) {
        qWarning("rclcpp::init a échoué : %s", e.what());
    }
#endif

    QCommandLineParser parser;
    parser.setApplicationDescription("Go2 patrol panel over an occupancy-grid map");
    parser.addHelpOption();
    QCommandLineOption mapOpt({"m", "map"}, "ROS map YAML file to load.", "file");
    QCommandLineOption portOpt({"p", "port"}, "UDP port to listen on.", "port", "5005");
    parser.addOption(mapOpt);
    parser.addOption(portOpt);
    parser.process(app);

    MainWindow w;
    w.resize(1400, 860);
    w.show();

    if (parser.isSet(mapOpt))
        w.loadMap(parser.value(mapOpt));
    w.startListening(static_cast<quint16>(parser.value(portOpt).toUInt()));
    // 5012 = go2_perception ; Qt listens on 5013 (Jetson dual-sends)
    w.startObstaclesListening(5013);

    const int rc = app.exec();
#ifdef LIDAR_DOG_HAS_ROS2
    if (rclcpp::ok()) rclcpp::shutdown();
#endif
    return rc;
}
