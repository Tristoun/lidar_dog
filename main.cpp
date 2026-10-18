#include <QApplication>
#include <QCommandLineParser>

#include "MainWindow.h"

int main(int argc, char *argv[])
{
    QApplication app(argc, argv);
    QApplication::setApplicationName("lidar_viewer");

    QCommandLineParser parser;
    parser.setApplicationDescription("Lidar + odometry viewer over an occupancy-grid map");
    parser.addHelpOption();
    QCommandLineOption mapOpt({"m", "map"}, "ROS map YAML file to load.", "file");
    QCommandLineOption portOpt({"p", "port"}, "UDP port to listen on.", "port", "5005");
    parser.addOption(mapOpt);
    parser.addOption(portOpt);
    parser.process(app);

    MainWindow w;
    w.resize(1200, 800);
    w.show();

    if (parser.isSet(mapOpt))
        w.loadMap(parser.value(mapOpt));
    w.startListening(static_cast<quint16>(parser.value(portOpt).toUInt()));

    return app.exec();
}
