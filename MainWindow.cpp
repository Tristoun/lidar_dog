#include "MainWindow.h"

#include <QAction>
#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QLabel>
#include <QMessageBox>
#include <QSpinBox>
#include <QStatusBar>
#include <QTimer>
#include <QToolBar>

MainWindow::MainWindow(QWidget *parent) : QMainWindow(parent)
{
    setWindowTitle("Lidar Map Viewer");
    m_view = new MapView(this);
    setCentralWidget(m_view);

    // ---- toolbar 1: view -----------------------------------------------------
    QToolBar *tb = addToolBar("View");
    tb->setMovable(false);

    QAction *aLoad = tb->addAction("Load map...");
    connect(aLoad, &QAction::triggered, this, &MainWindow::onLoadMapClicked);

    QAction *aFit = tb->addAction("Fit view");
    connect(aFit, &QAction::triggered, m_view, &MapView::fitToMap);

    m_followCheck = new QCheckBox("Follow robot");
    tb->addWidget(m_followCheck);
    connect(m_followCheck, &QCheckBox::toggled, m_view, &MapView::setFollow);
    connect(m_view, &MapView::followChanged, m_followCheck, &QCheckBox::setChecked);

    auto *trailCheck = new QCheckBox("Trail");
    trailCheck->setChecked(true);
    tb->addWidget(trailCheck);
    connect(trailCheck, &QCheckBox::toggled, m_view, &MapView::setShowTrail);

    QAction *aClear = tb->addAction("Clear trail");
    connect(aClear, &QAction::triggered, m_view, [this] { m_view->clearTrail(); m_view->clearScans(); });

    tb->addSeparator();
    tb->addWidget(new QLabel(" Scans kept: "));
    auto *histSpin = new QSpinBox;
    histSpin->setRange(1, 50);
    histSpin->setValue(1);
    tb->addWidget(histSpin);
    connect(histSpin, qOverload<int>(&QSpinBox::valueChanged), m_view, &MapView::setScanHistory);

    // ---- toolbar 2: network + pose ---------------------------------------------
    addToolBarBreak();
    QToolBar *tb2 = addToolBar("Link");
    tb2->setMovable(false);

    tb2->addWidget(new QLabel("UDP port: "));
    m_portSpin = new QSpinBox;
    m_portSpin->setRange(1024, 65535);
    m_portSpin->setValue(5005);
    tb2->addWidget(m_portSpin);

    m_listenAction = tb2->addAction("Start listening");
    m_listenAction->setCheckable(true);
    connect(m_listenAction, &QAction::toggled, this, &MainWindow::onListenToggled);

    tb2->addSeparator();
    tb2->addWidget(new QLabel(" Set pose  x: "));
    m_poseX = new QDoubleSpinBox;  m_poseX->setRange(-1000, 1000);  m_poseX->setDecimals(2);
    tb2->addWidget(m_poseX);
    tb2->addWidget(new QLabel(" y: "));
    m_poseY = new QDoubleSpinBox;  m_poseY->setRange(-1000, 1000);  m_poseY->setDecimals(2);
    tb2->addWidget(m_poseY);
    tb2->addWidget(new QLabel(" yaw(deg): "));
    m_poseYaw = new QDoubleSpinBox; m_poseYaw->setRange(-360, 360); m_poseYaw->setDecimals(1);
    tb2->addWidget(m_poseYaw);
    QAction *aSet = tb2->addAction("Apply");
    connect(aSet, &QAction::triggered, this, &MainWindow::applyManualPose);

    // ---- status bar ---------------------------------------------------------
    m_statusLabel = new QLabel;
    statusBar()->addWidget(m_statusLabel, 1);
    m_statusTimer = new QTimer(this);
    connect(m_statusTimer, &QTimer::timeout, this, &MainWindow::updateStatus);
    m_statusTimer->start(250);

    // ---- robot link ---------------------------------------------------------------
    connect(&m_link, &RobotLink::scanReceived, this, &MainWindow::onScan);
    connect(&m_link, &RobotLink::odometryReceived, this, &MainWindow::onOdometry);
    connect(&m_link, &RobotLink::poseReset, this, &MainWindow::onPoseReset);

    m_view->setRobotPose(m_pose);
    updateStatus();
}

bool MainWindow::loadMap(const QString &yamlPath)
{
    OccupancyMap map;
    QString err;
    if (!map.load(yamlPath, &err)) {
        QMessageBox::warning(this, "Map error", err);
        return false;
    }
    m_view->setMap(map);
    setWindowTitle(QStringLiteral("Lidar Map Viewer - %1").arg(yamlPath));
    return true;
}

void MainWindow::startListening(quint16 port)
{
    m_portSpin->setValue(port);
    m_listenAction->setChecked(true);
}

void MainWindow::onLoadMapClicked()
{
    const QString path = QFileDialog::getOpenFileName(
        this, "Open map (ROS .yaml)", QString(), "Map YAML (*.yaml *.yml)");
    if (!path.isEmpty()) loadMap(path);
}

void MainWindow::onScan(const LidarScan &scan)
{
    m_view->addScan(scan);
}

void MainWindow::onOdometry(double dx, double dy, double dtheta)
{
    m_pose.integrate(dx, dy, dtheta);
    m_view->setRobotPose(m_pose);
}

void MainWindow::onPoseReset(double x, double y, double theta)
{
    m_pose = Pose2D{x, y, Pose2D::normalize(theta)};
    m_view->clearTrail();
    m_view->clearScans();
    m_view->setRobotPose(m_pose);
}

void MainWindow::applyManualPose()
{
    onPoseReset(m_poseX->value(), m_poseY->value(), m_poseYaw->value() * kPi / 180.0);
}

void MainWindow::onListenToggled(bool on)
{
    if (on) {
        QString err;
        if (!m_link.start(static_cast<quint16>(m_portSpin->value()), &err)) {
            QMessageBox::warning(this, "Network error", QStringLiteral("Cannot bind UDP port: %1").arg(err));
            m_listenAction->setChecked(false);
            return;
        }
        m_listenAction->setText("Stop listening");
    } else {
        m_link.stop();
        m_listenAction->setText("Start listening");
    }
    updateStatus();
}

void MainWindow::updateStatus()
{
    const QString net = m_link.isListening()
        ? QStringLiteral("Listening on UDP :%1").arg(m_link.port())
        : QStringLiteral("Not listening");
    m_statusLabel->setText(
        QStringLiteral("%1  |  scans: %2  odom: %3  bad packets: %4  |  pose x=%5 y=%6 yaw=%7 deg")
            .arg(net)
            .arg(m_link.scanCount())
            .arg(m_link.odomCount())
            .arg(m_link.badCount())
            .arg(m_pose.x, 0, 'f', 2)
            .arg(m_pose.y, 0, 'f', 2)
            .arg(m_pose.theta * 180.0 / kPi, 0, 'f', 1));
}
