#include "MainWindow.h"

#include "GeoTiles.h"

#include <QAction>
#include <QButtonGroup>
#include <QCheckBox>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QStatusBar>
#include <QTime>
#include <QTimer>
#include <QToolBar>
#include <QVBoxLayout>

#include <cmath>

namespace {

QDoubleSpinBox *metreSpin(double min, double max, double step, double value, int decimals)
{
    auto *s = new QDoubleSpinBox;
    s->setRange(min, max);
    s->setSingleStep(step);
    s->setDecimals(decimals);
    s->setValue(value);
    s->setSuffix(QStringLiteral(" m"));
    return s;
}

} // namespace

MainWindow::MainWindow(QWidget *parent) : QMainWindow(parent)
{
    setWindowTitle("Go2 Patrol");
    m_view = new MapView(this);
    setCentralWidget(m_view);
    m_view->setShowMap(false);

    QToolBar *tb = addToolBar("View");
    tb->setMovable(false);

    m_mapCheck = new QCheckBox(QStringLiteral("Carte"));
    m_mapCheck->setChecked(false);
    m_mapCheck->setToolTip(QStringLiteral(
        "Fond satellite + occupancy (.yaml). Off = vue locale obstacles."));
    tb->addWidget(m_mapCheck);
    connect(m_mapCheck, &QCheckBox::toggled, this, &MainWindow::onShowMapToggled);

    m_loadMapAction = tb->addAction(QStringLiteral("Load map..."));
    connect(m_loadMapAction, &QAction::triggered, this, &MainWindow::onLoadMapClicked);

    QAction *aFit = tb->addAction(QStringLiteral("Fit view"));
    connect(aFit, &QAction::triggered, m_view, &MapView::fitToMap);

    m_followCheck = new QCheckBox(QStringLiteral("Follow"));
    tb->addWidget(m_followCheck);
    connect(m_followCheck, &QCheckBox::toggled, m_view, &MapView::setFollow);
    connect(m_view, &MapView::followChanged, m_followCheck, &QCheckBox::setChecked);

    auto *trailCheck = new QCheckBox(QStringLiteral("Trail"));
    trailCheck->setChecked(true);
    tb->addWidget(trailCheck);
    connect(trailCheck, &QCheckBox::toggled, m_view, &MapView::setShowTrail);

    QAction *aClear = tb->addAction(QStringLiteral("Clear trail"));
    connect(aClear, &QAction::triggered, m_view, [this] {
        m_view->clearTrail();
        m_view->clearScans();
    });

    addToolBarBreak();
    QToolBar *tb2 = addToolBar("Link");
    tb2->setMovable(false);

    tb2->addWidget(new QLabel(QStringLiteral(" UDP odom: ")));
    m_portSpin = new QSpinBox;
    m_portSpin->setRange(1024, 65535);
    m_portSpin->setValue(5005);
    tb2->addWidget(m_portSpin);

    m_listenAction = tb2->addAction(QStringLiteral("Start listening"));
    m_listenAction->setCheckable(true);
    connect(m_listenAction, &QAction::toggled, this, &MainWindow::onListenToggled);

    buildPatrolDock();
    setMapUiEnabled(false);

    m_statusLabel = new QLabel;
    statusBar()->addWidget(m_statusLabel, 1);
    m_statusTimer = new QTimer(this);
    connect(m_statusTimer, &QTimer::timeout, this, &MainWindow::updateStatus);
    m_statusTimer->start(250);

    connect(&m_link, &RobotLink::scanReceived, this, &MainWindow::onScan);
    connect(&m_link, &RobotLink::odometryReceived, this, &MainWindow::onOdometry);
    connect(&m_link, &RobotLink::odomPoseReceived, this, &MainWindow::onOdomPose);
    connect(&m_link, &RobotLink::poseReset, this, &MainWindow::onPoseReset);
    connect(&m_link, &RobotLink::obstaclesReceived, this, &MainWindow::onObstacles);
    connect(m_view, &MapView::zoneChanged, this, &MainWindow::onZoneChanged);

    m_view->setRobotPose(m_pose);
    syncPoseWidgets();
    rebuildPatrol();
    m_rosLabel->setText(m_ros.status());
    updateStatus();
}

void MainWindow::buildPatrolDock()
{
    auto *dock = new QDockWidget(QStringLiteral("Patrouille"), this);
    dock->setObjectName("patrolDock");
    dock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
    dock->setFeatures(QDockWidget::DockWidgetMovable | QDockWidget::DockWidgetFloatable);
    dock->setMinimumWidth(292);

    auto *scroll = new QScrollArea;
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);

    auto *panel = new QWidget;
    panel->setObjectName("patrolBody");
    auto *lay = new QVBoxLayout(panel);
    lay->setContentsMargins(12, 8, 12, 8);
    lay->setSpacing(6);

    auto *poseBox = new QGroupBox(QStringLiteral("Position du chien"));
    auto *poseLay = new QVBoxLayout(poseBox);
    auto *poseHint = new QLabel(QStringLiteral(
        "Origine locale. Obstacles = base_link transformé ici. "
        "Avec Carte : x = est, y = nord."));
    poseHint->setObjectName("hintLabel");
    poseHint->setWordWrap(true);
    poseLay->addWidget(poseHint);

    m_lat = new QDoubleSpinBox;
    m_lat->setRange(-85.0, 85.0);
    m_lat->setDecimals(6);
    m_lat->setSingleStep(0.0001);
    m_lat->setValue(GeoTiles::kDefaultLat);
    m_lon = new QDoubleSpinBox;
    m_lon->setRange(-180.0, 180.0);
    m_lon->setDecimals(6);
    m_lon->setSingleStep(0.0001);
    m_lon->setValue(GeoTiles::kDefaultLon);

    m_poseX = metreSpin(-1000, 1000, 0.1, 0, 2);
    m_poseY = metreSpin(-1000, 1000, 0.1, 0, 2);
    m_poseYaw = new QDoubleSpinBox;
    m_poseYaw->setRange(-360, 360);
    m_poseYaw->setDecimals(1);
    m_poseYaw->setSuffix(QStringLiteral(" °"));

    auto *form = new QFormLayout;
    form->setLabelAlignment(Qt::AlignLeft);

    m_latLonRow = new QWidget;
    auto *llLay = new QFormLayout(m_latLonRow);
    llLay->setContentsMargins(0, 0, 0, 0);
    llLay->addRow(QStringLiteral("latitude"), m_lat);
    llLay->addRow(QStringLiteral("longitude"), m_lon);
    form->addRow(m_latLonRow);

    form->addRow(QStringLiteral("x"), m_poseX);
    form->addRow(QStringLiteral("y"), m_poseY);
    form->addRow(QStringLiteral("cap"), m_poseYaw);
    poseLay->addLayout(form);

    auto *apply = new QPushButton(QStringLiteral("Placer le chien"));
    poseLay->addWidget(apply);
    connect(apply, &QPushButton::clicked, this, &MainWindow::applyManualPose);
    lay->addWidget(poseBox);

    m_zoneGroup = new QGroupBox(QStringLiteral("Zone de patrouille  (0/4)"));
    auto *zoneLay = new QVBoxLayout(m_zoneGroup);

    auto *navBtn = new QPushButton(QStringLiteral("Naviguer"));
    navBtn->setCheckable(true);
    navBtn->setChecked(true);
    auto *zoneBtn = new QPushButton(QStringLiteral("Poser la zone"));
    zoneBtn->setCheckable(true);
    m_toolGroup = new QButtonGroup(this);
    m_toolGroup->setExclusive(true);
    m_toolGroup->addButton(navBtn, static_cast<int>(MapView::Tool::Navigate));
    m_toolGroup->addButton(zoneBtn, static_cast<int>(MapView::Tool::EditZone));
    connect(m_toolGroup, &QButtonGroup::idClicked, this, &MainWindow::onToolChanged);

    auto *toolRow = new QHBoxLayout;
    toolRow->addWidget(navBtn);
    toolRow->addWidget(zoneBtn);
    zoneLay->addLayout(toolRow);

    auto *hint = new QLabel(QStringLiteral(
        "Clic : un coin. Glisser un numéro. Clic droit : déplacer la vue."));
    hint->setObjectName("hintLabel");
    hint->setWordWrap(true);
    zoneLay->addWidget(hint);

    m_pointsLabel = new QLabel;
    m_pointsLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
    zoneLay->addWidget(m_pointsLabel);

    auto *clearBtn = new QPushButton(QStringLiteral("Effacer la zone"));
    connect(clearBtn, &QPushButton::clicked, m_view, &MapView::clearZone);
    zoneLay->addWidget(clearBtn);
    lay->addWidget(m_zoneGroup);

    lay->addStretch(1);
    scroll->setWidget(panel);

    m_spacing = metreSpin(0.3, 20.0, 0.1, 1.2, 2);
    m_margin = metreSpin(0.0, 5.0, 0.05, 0.35, 2);
    m_angle = new QDoubleSpinBox;
    m_angle->setRange(-180.0, 180.0);
    m_angle->setSingleStep(5.0);
    m_angle->setDecimals(1);
    m_angle->setValue(0.0);
    m_angle->setSuffix(QStringLiteral(" °"));
    m_loopCheck = new QCheckBox(QStringLiteral("Boucler"));
    m_loopCheck->setChecked(true);

    auto *footer = new QWidget;
    footer->setObjectName("patrolFooter");
    auto *rosLay = new QVBoxLayout(footer);
    rosLay->setContentsMargins(12, 8, 12, 10);
    rosLay->setSpacing(6);

    auto *grid = new QGridLayout;
    grid->setHorizontalSpacing(8);
    grid->setVerticalSpacing(4);
    grid->addWidget(new QLabel(QStringLiteral("espacement")), 0, 0);
    grid->addWidget(m_spacing, 0, 1);
    grid->addWidget(new QLabel(QStringLiteral("marge")), 0, 2);
    grid->addWidget(m_margin, 0, 3);
    grid->addWidget(new QLabel(QStringLiteral("angle")), 1, 0);
    grid->addWidget(m_angle, 1, 1);
    grid->addWidget(m_loopCheck, 1, 2, 1, 2);
    grid->setColumnStretch(1, 1);
    grid->setColumnStretch(3, 1);
    rosLay->addLayout(grid);

    m_pathLabel = new QLabel;
    m_pathLabel->setWordWrap(true);
    rosLay->addWidget(m_pathLabel);

    m_robotHostEdit = new QLineEdit(QStringLiteral("192.168.23.251"));
    m_pathPortSpin = new QSpinBox;
    m_pathPortSpin->setRange(1, 65535);
    m_pathPortSpin->setValue(5006);
    auto *rosForm = new QFormLayout;
    rosForm->addRow(QStringLiteral("robot IP"), m_robotHostEdit);
    rosForm->addRow(QStringLiteral("UDP path"), m_pathPortSpin);
    rosLay->addLayout(rosForm);

    m_sendBtn = new QPushButton(QStringLiteral("Envoyer le chemin"));
    m_sendBtn->setObjectName("sendButton");
    m_sendBtn->setToolTip(QStringLiteral(
        "Envoie le path en JSON UDP au Go2 (port 5006)."));
    connect(m_sendBtn, &QPushButton::clicked, this, &MainWindow::onSendPath);
    rosLay->addWidget(m_sendBtn);

    m_rosLabel = new QLabel;
    m_rosLabel->setWordWrap(true);
    rosLay->addWidget(m_rosLabel);

    auto *outer = new QWidget;
    outer->setObjectName("patrolPanel");
    auto *outerLay = new QVBoxLayout(outer);
    outerLay->setContentsMargins(0, 0, 0, 0);
    outerLay->setSpacing(0);
    outerLay->addWidget(scroll, 1);
    outerLay->addWidget(footer);
    dock->setWidget(outer);
    addDockWidget(Qt::RightDockWidgetArea, dock);

    const QString style = QStringLiteral(
        "QDockWidget#patrolDock { color: #f2f5f8; }"
        "QDockWidget#patrolDock::title { background: #141a20; padding: 8px; font-weight: 600; }"
        "QScrollArea { border: none; background: #1b2129; }"
        "QWidget#patrolPanel, QWidget#patrolBody, QWidget#patrolFooter { background: #1b2129; }"
        "QWidget#patrolFooter { border-top: 1px solid #343d4a; }"
        "QDockWidget#patrolDock QLabel { color: #e7edf4; }"
        "QDockWidget#patrolDock QLabel#hintLabel { color: #93a0b0; font-size: 11px; }"
        "QDockWidget#patrolDock QGroupBox {"
        "  color: #ffb15e; font-weight: 600; border: 1px solid #343d4a;"
        "  border-radius: 6px; margin-top: 10px; padding: 8px 8px 8px 8px; }"
        "QDockWidget#patrolDock QGroupBox::title {"
        "  subcontrol-origin: margin; subcontrol-position: top left; left: 10px; padding: 0 4px; }"
        "QDockWidget#patrolDock QDoubleSpinBox, QDockWidget#patrolDock QLineEdit {"
        "  background: #12171e; color: #f4f7fb; border: 1px solid #3d4858;"
        "  border-radius: 4px; padding: 3px 6px; min-height: 22px; }"
        "QDockWidget#patrolDock QPushButton {"
        "  background: #2a3340; color: #f4f7fb; border: 1px solid #465266;"
        "  border-radius: 4px; padding: 6px 10px; }"
        "QDockWidget#patrolDock QPushButton:hover { background: #364356; }"
        "QDockWidget#patrolDock QPushButton:checked { background: #1d6b45; border-color: #3ddc97; }"
        "QDockWidget#patrolDock QPushButton#sendButton {"
        "  background: #e07a1f; border-color: #ffb15e; color: white; font-weight: 700; padding: 8px; }"
        "QDockWidget#patrolDock QPushButton#sendButton:disabled {"
        "  background: #5c4634; color: #c8b8a8; border-color: #5c4634; }"
        "QDockWidget#patrolDock QCheckBox { color: #e7edf4; }");
    dock->setStyleSheet(style);

    auto applyOrigin = [this](double) { m_view->setGeoOrigin(m_lat->value(), m_lon->value()); };
    connect(m_lat, qOverload<double>(&QDoubleSpinBox::valueChanged), this, applyOrigin);
    connect(m_lon, qOverload<double>(&QDoubleSpinBox::valueChanged), this, applyOrigin);
    m_view->setGeoOrigin(m_lat->value(), m_lon->value());

    connect(m_spacing, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this](double) { rebuildPatrol(); });
    connect(m_margin, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this](double) { rebuildPatrol(); });
    connect(m_angle, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this](double) { rebuildPatrol(); });
    connect(m_loopCheck, &QCheckBox::toggled, this, [this](bool) { rebuildPatrol(); });

    refreshZoneLabel();
}

void MainWindow::setMapUiEnabled(bool on)
{
    m_loadMapAction->setEnabled(on);
    m_loadMapAction->setVisible(on);
    m_latLonRow->setVisible(on);
}

void MainWindow::onShowMapToggled(bool on)
{
    m_view->setShowMap(on);
    setMapUiEnabled(on);
    if (!on)
        m_view->clearMap();
    updateStatus();
}

bool MainWindow::loadMap(const QString &yamlPath)
{
    if (!m_mapCheck->isChecked())
        m_mapCheck->setChecked(true);

    OccupancyMap map;
    QString err;
    if (!map.load(yamlPath, &err)) {
        QMessageBox::warning(this, "Map error", err);
        return false;
    }
    m_view->setMap(map);
    setWindowTitle(QStringLiteral("Go2 Patrol — %1").arg(yamlPath));
    if (!m_poseUserSet) {
        const QPointF c = map.worldRect().center();
        m_pose = Pose2D{c.x(), c.y(), 0.0};
        m_view->clearTrail();
        m_view->clearScans();
        m_view->setRobotPose(m_pose);
        syncPoseWidgets();
        rebuildPatrol();
    }
    return true;
}

void MainWindow::startListening(quint16 port)
{
    m_portSpin->setValue(port);
    m_listenAction->setChecked(true);
}

void MainWindow::startObstaclesListening(quint16 port)
{
    QString err;
    if (!m_link.startObstacles(port, &err)) {
        statusBar()->showMessage(
            QStringLiteral("Obstacles UDP :%1 indisponible — %2").arg(port).arg(err), 8000);
        return;
    }
    updateStatus();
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
    if (m_odomAnchored)
        return;
    m_poseUserSet = true;
    m_pose.integrate(dx, dy, dtheta);
    m_view->setRobotPose(m_pose);
    syncPoseWidgets();
}

void MainWindow::onOdomPose(double x, double y, double theta)
{
    if (!m_odomAnchored) {
        m_odomAnchor = m_pose;
        m_odomAnchored = true;
    }
    const double c = std::cos(m_odomAnchor.theta);
    const double s = std::sin(m_odomAnchor.theta);
    m_poseUserSet = true;
    m_pose.x = m_odomAnchor.x + c * x - s * y;
    m_pose.y = m_odomAnchor.y + s * x + c * y;
    m_pose.theta = Pose2D::normalize(m_odomAnchor.theta + theta);
    m_view->setRobotPose(m_pose);
    syncPoseWidgets();
}

void MainWindow::onPoseReset(double x, double y, double theta)
{
    m_poseUserSet = true;
    m_odomAnchored = false;
    m_pose = Pose2D{x, y, Pose2D::normalize(theta)};
    m_view->clearTrail();
    m_view->clearScans();
    m_view->setRobotPose(m_pose);
    syncPoseWidgets();
    rebuildPatrol();
}

void MainWindow::onObstacles(const ObstacleSnapshot &snap)
{
    m_view->setObstacles(snap);
}

void MainWindow::applyManualPose()
{
    m_odomAnchored = false;
    onPoseReset(m_poseX->value(), m_poseY->value(), m_poseYaw->value() * kPi / 180.0);
}

void MainWindow::syncPoseWidgets()
{
    const QSignalBlocker bx(m_poseX);
    const QSignalBlocker by(m_poseY);
    const QSignalBlocker bt(m_poseYaw);
    m_poseX->setValue(m_pose.x);
    m_poseY->setValue(m_pose.y);
    m_poseYaw->setValue(m_pose.theta * 180.0 / kPi);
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
        m_listenAction->setText(QStringLiteral("Stop listening"));
    } else {
        m_link.stop();
        m_listenAction->setText(QStringLiteral("Start listening"));
    }
    updateStatus();
}

void MainWindow::onToolChanged(int id)
{
    m_view->setTool(static_cast<MapView::Tool>(id));
}

void MainWindow::onZoneChanged(const QPolygonF &)
{
    refreshZoneLabel();
    rebuildPatrol();
}

void MainWindow::refreshZoneLabel()
{
    const QPolygonF zone = m_view->zone();
    m_zoneGroup->setTitle(QStringLiteral("Zone de patrouille  (%1/4)").arg(zone.size()));
    QStringList lines;
    for (int i = 0; i < 4; ++i) {
        if (i < zone.size()) {
            lines << QStringLiteral("%1    %2 m ,  %3 m")
                         .arg(i + 1)
                         .arg(zone[i].x(), 0, 'f', 2)
                         .arg(zone[i].y(), 0, 'f', 2);
        } else {
            lines << QStringLiteral("%1    —").arg(i + 1);
        }
    }
    m_pointsLabel->setText(lines.join('\n'));
}

void MainWindow::rebuildPatrol()
{
    PatrolParams params;
    params.spacing = m_spacing->value();
    params.margin = m_margin->value();
    params.angleRad = m_angle->value() * kPi / 180.0;
    params.loop = m_loopCheck->isChecked();

    QString reason;
    m_patrol = makePatrolPath(m_view->zone(), params, QPointF(m_pose.x, m_pose.y), &reason);
    m_view->setPatrolPath(m_patrol);

    if (m_patrol.size() < 2) {
        m_pathLabel->setText(reason.isEmpty()
                                 ? QStringLiteral("Pose 4 coins pour tracer la patrouille.")
                                 : reason);
    } else {
        double len = 0.0;
        for (int i = 1; i < m_patrol.size(); ++i) {
            len += std::hypot(m_patrol[i].x - m_patrol[i - 1].x,
                              m_patrol[i].y - m_patrol[i - 1].y);
        }
        m_pathLabel->setText(QStringLiteral("%1 poses   ·   %2 m")
                                 .arg(m_patrol.size())
                                 .arg(len, 0, 'f', 1));
    }
    m_sendBtn->setEnabled(m_patrol.size() >= 2);
}

void MainWindow::onSendPath()
{
    QVector<Pose2D> relative;
    relative.reserve(m_patrol.size());
    const double c = std::cos(m_pose.theta);
    const double s = std::sin(m_pose.theta);
    for (const Pose2D &w : m_patrol) {
        const double dx = w.x - m_pose.x;
        const double dy = w.y - m_pose.y;
        Pose2D r;
        r.x = c * dx + s * dy;
        r.y = -s * dx + c * dy;
        r.theta = Pose2D::normalize(w.theta - m_pose.theta);
        relative.push_back(r);
    }

    m_odomAnchored = false;

    QString err;
    if (!m_ros.publish(relative, QStringLiteral("robot_start"),
                       QStringLiteral("/go2/patrol_path"),
                       m_robotHostEdit->text(),
                       static_cast<quint16>(m_pathPortSpin->value()), &err)) {
        m_rosLabel->setText(err);
        QMessageBox::warning(this, QStringLiteral("Envoi path"), err);
        return;
    }
    m_rosLabel->setText(QStringLiteral("%1   ·   relatif chien   ·   %2")
                            .arg(m_ros.status())
                            .arg(QTime::currentTime().toString("HH:mm:ss")));
}

void MainWindow::updateStatus()
{
    const QString net = m_link.isListening()
        ? QStringLiteral("odom :%1").arg(m_link.port())
        : QStringLiteral("odom off");
    const QString obst = m_link.isListeningObstacles()
        ? QStringLiteral("obst :%1 (%2)")
              .arg(m_link.obstaclesPort())
              .arg(m_view->obstacleCount())
        : QStringLiteral("obst off");
    m_statusLabel->setText(
        QStringLiteral("%1  |  %2  |  odom pkts: %3  |  carte: %4  |  x=%5 y=%6 yaw=%7°")
            .arg(net)
            .arg(obst)
            .arg(m_link.odomCount())
            .arg(m_mapCheck->isChecked() ? QStringLiteral("on") : QStringLiteral("off"))
            .arg(m_pose.x, 0, 'f', 2)
            .arg(m_pose.y, 0, 'f', 2)
            .arg(m_pose.theta * 180.0 / kPi, 0, 'f', 1));
}
