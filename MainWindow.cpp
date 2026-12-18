#include "MainWindow.h"

#include "GeoTiles.h"

#include <QAbstractItemView>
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
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QCoreApplication>
#include <QDesktopServices>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QMessageBox>
#include <QProcess>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QStatusBar>
#include <QTabWidget>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QTextStream>
#include <QTime>
#include <QTimer>
#include <QToolBar>
#include <QUrl>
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

    tb2->addSeparator();
    tb2->addWidget(new QLabel(QStringLiteral("  État : ")));
    m_robotStateBadge = new QLabel(QStringLiteral(" Disconnected "));
    m_robotStateBadge->setObjectName("robotStateBadge");
    m_robotStateBadge->setMinimumWidth(130);
    m_robotStateBadge->setAlignment(Qt::AlignCenter);
    m_robotStateBadge->setStyleSheet(QStringLiteral(
        "QLabel#robotStateBadge {"
        "  color: #fff; background: #6b7280; border-radius: 6px;"
        "  padding: 4px 12px; font-weight: 700; font-size: 13px;"
        "}"));
    tb2->addWidget(m_robotStateBadge);

    tb2->addSeparator();
    m_estopBtn = new QPushButton(QStringLiteral("ARRÊT D'URGENCE"));
    m_estopBtn->setObjectName("estopButton");
    m_estopBtn->setToolTip(QStringLiteral(
        "Arrêt d'urgence : stop + chien couché (StandDown) + reset bras, figé. "
        "Aussi auto si perte de lien PC."));
    m_estopBtn->setStyleSheet(QStringLiteral(
        "QPushButton#estopButton {"
        "  background: #dc2626; color: #fff; font-weight: 800;"
        "  padding: 6px 14px; border: none; border-radius: 6px;"
        "}"
        "QPushButton#estopButton:pressed { background: #991b1b; }"));
    tb2->addWidget(m_estopBtn);
    connect(m_estopBtn, &QPushButton::clicked, this, &MainWindow::onEmergencyStop);

    // <lidar_dog>/collections.csv (next to ros2_ws), for GUI + pick_trigger
    {
        QString repo = QDir(QCoreApplication::applicationDirPath())
                           .absoluteFilePath(QStringLiteral("../.."));
        if (!QFileInfo::exists(QDir(repo).filePath(QStringLiteral("ros2_ws"))))
            repo = QDir::homePath() + QStringLiteral("/Documents/ECE/lidar_dog");
        m_collectionsCsv = QDir(repo).filePath(QStringLiteral("collections.csv"));
    }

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
    connect(&m_link, &RobotLink::tracksReceived, this, &MainWindow::onTracks);
    connect(&m_link, &RobotLink::robotStateReceived, this, &MainWindow::onRobotState);
    connect(&m_link, &RobotLink::collectionReceived, this, &MainWindow::onCollection);
    connect(&m_link, &RobotLink::linkActivity, this, &MainWindow::onLinkActivity);
    connect(m_view, &MapView::zoneChanged, this, &MainWindow::onZoneChanged);

    m_view->setRobotPose(m_pose);
    syncPoseWidgets();
    rebuildPatrol();
    m_rosLabel->setText(m_ros.status());
    reloadCollectionsTable();
    updateStatus();
}

void MainWindow::buildPatrolDock()
{
    auto *dock = new QDockWidget(QStringLiteral("Patrouille"), this);
    dock->setObjectName("patrolDock");
    dock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
    dock->setFeatures(QDockWidget::DockWidgetMovable | QDockWidget::DockWidgetFloatable);
    dock->setMinimumWidth(340);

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

    auto *detBox = new QGroupBox(QStringLiteral("Détection caméra"));
    auto *detLay = new QVBoxLayout(detBox);
    auto *detHint = new QLabel(QStringLiteral(
        "Tracks YOLO (UDP :5013). Bleu = en validation, vert = OK, orange = mémoire."));
    detHint->setObjectName("hintLabel");
    detHint->setWordWrap(true);
    detLay->addWidget(detHint);
    m_detectLabel = new QLabel(QStringLiteral("aucune détection"));
    m_detectLabel->setWordWrap(true);
    m_detectLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
    detLay->addWidget(m_detectLabel);
    lay->addWidget(detBox);

    auto *colBox = new QGroupBox(QStringLiteral("Collectes (aperçu)"));
    auto *colLay = new QVBoxLayout(colBox);
    auto *colHint = new QLabel(QStringLiteral(
        "Live pick → onglet Collectes pour le tableau CSV complet."));
    colHint->setObjectName("hintLabel");
    colHint->setWordWrap(true);
    colLay->addWidget(colHint);
    m_collectLabel = new QLabel(QStringLiteral("aucune collecte"));
    m_collectLabel->setWordWrap(true);
    m_collectLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
    colLay->addWidget(m_collectLabel);
    lay->addWidget(colBox);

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

    m_robotHostEdit = new QLineEdit(QStringLiteral("10.42.0.1"));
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

    auto *estopDock = new QPushButton(QStringLiteral("Arrêt d'urgence"));
    estopDock->setObjectName("estopDockButton");
    estopDock->setStyleSheet(QStringLiteral(
        "QPushButton#estopDockButton {"
        "  background: #dc2626; color: #fff; font-weight: 800;"
        "  padding: 10px; border: none; border-radius: 6px;"
        "}"));
    connect(estopDock, &QPushButton::clicked, this, &MainWindow::onEmergencyStop);
    rosLay->addWidget(estopDock);

    m_rosLabel = new QLabel;
    m_rosLabel->setWordWrap(true);
    rosLay->addWidget(m_rosLabel);

    auto *patrolPage = new QWidget;
    patrolPage->setObjectName("patrolPanel");
    auto *patrolLay = new QVBoxLayout(patrolPage);
    patrolLay->setContentsMargins(0, 0, 0, 0);
    patrolLay->setSpacing(0);
    patrolLay->addWidget(scroll, 1);
    patrolLay->addWidget(footer);

    auto *tabs = new QTabWidget;
    tabs->setObjectName("sideTabs");
    tabs->addTab(patrolPage, QStringLiteral("Patrouille"));
    auto *collectPage = new QWidget;
    collectPage->setObjectName("collectPanel");
    buildCollectionsTab(collectPage);
    tabs->addTab(collectPage, QStringLiteral("Collectes"));

    dock->setWidget(tabs);
    addDockWidget(Qt::RightDockWidgetArea, dock);

    const QString style = QStringLiteral(
        "QDockWidget#patrolDock { color: #f2f5f8; }"
        "QDockWidget#patrolDock::title { background: #141a20; padding: 8px; font-weight: 600; }"
        "QScrollArea { border: none; background: #1b2129; }"
        "QWidget#patrolPanel, QWidget#patrolBody, QWidget#patrolFooter,"
        "QWidget#collectPanel { background: #1b2129; }"
        "QWidget#patrolFooter { border-top: 1px solid #343d4a; }"
        "QTabWidget#sideTabs::pane { border: none; background: #1b2129; }"
        "QTabWidget#sideTabs QTabBar::tab {"
        "  background: #12171e; color: #93a0b0; padding: 8px 14px;"
        "  border: 1px solid #343d4a; border-bottom: none; margin-right: 2px; }"
        "QTabWidget#sideTabs QTabBar::tab:selected {"
        "  background: #1b2129; color: #ffb15e; font-weight: 700; }"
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
        "QDockWidget#patrolDock QCheckBox { color: #e7edf4; }"
        "QDockWidget#patrolDock QTableWidget {"
        "  background: #12171e; color: #e7edf4; gridline-color: #343d4a;"
        "  border: 1px solid #343d4a; }"
        "QDockWidget#patrolDock QHeaderView::section {"
        "  background: #1b2129; color: #ffb15e; padding: 4px;"
        "  border: 1px solid #343d4a; font-weight: 600; }");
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

void MainWindow::onTracks(const DetectionSnapshot &snap)
{
    m_view->setDetections(snap);
    if (m_detectLabel)
        m_detectLabel->setText(m_view->detectionSummary());
    if (!snap.tracks.isEmpty()) {
        const DetectionMark &t = snap.tracks.first();
        statusBar()->showMessage(
            QStringLiteral("Détection %1 #%2 · base (%3, %4) · conf %5")
                .arg(t.label.isEmpty() ? QStringLiteral("?") : t.label)
                .arg(t.trackId)
                .arg(t.bx, 0, 'f', 2)
                .arg(t.by, 0, 'f', 2)
                .arg(t.conf, 0, 'f', 2),
            2500);
    }
}

void MainWindow::onLinkActivity()
{
    m_linkAge.restart();
    m_linkSeen = true;
    refreshRobotStateBadge();
}

void MainWindow::onRobotState(const RobotState &state)
{
    m_patrolActive = state.patrol;
    m_pickActive = state.pick || state.validating;
    // Champ estop explicite : permet ESTOP → Connected (ne pas coller sur detail)
    m_estopActive = state.estop;
    m_robotDetail = state.detail;
    refreshRobotStateBadge();
}

void MainWindow::onCollection(const CollectionMark &mark)
{
    m_view->addCollection(mark);
    const QString line = QStringLiteral("%1 · %2 · %3 · (%4, %5) · %6, %7")
                             .arg(mark.timestampIso)
                             .arg(mark.label)
                             .arg(mark.status.isEmpty() ? QStringLiteral("success")
                                                       : mark.status)
                             .arg(mark.x, 0, 'f', 2)
                             .arg(mark.y, 0, 'f', 2)
                             .arg(mark.lat, 0, 'f', 5)
                             .arg(mark.lon, 0, 'f', 5);
    if (m_collectLabel) {
        QString cur = m_collectLabel->text();
        if (cur == QStringLiteral("aucune collecte"))
            cur.clear();
        const QStringList parts = cur.isEmpty() ? QStringList{} : cur.split(QLatin1Char('\n'));
        QStringList next = parts;
        next.prepend(line);
        while (next.size() > 12)
            next.removeLast();
        m_collectLabel->setText(next.join(QLatin1Char('\n')));
    }
    reloadCollectionsTable();
    statusBar()->showMessage(
        QStringLiteral("Collecte [%1] %2 · lat=%3 lon=%4")
            .arg(mark.status.isEmpty() ? QStringLiteral("success") : mark.status)
            .arg(mark.label)
            .arg(mark.lat, 0, 'f', 6)
            .arg(mark.lon, 0, 'f', 6),
        4000);
}

void MainWindow::buildCollectionsTab(QWidget *parentTab)
{
    auto *lay = new QVBoxLayout(parentTab);
    lay->setContentsMargins(12, 10, 12, 10);
    lay->setSpacing(8);

    auto *hint = new QLabel(QStringLiteral(
        "Journal CSV des déchets collectés (sequence_done).\n%1")
                                .arg(m_collectionsCsv));
    hint->setObjectName("hintLabel");
    hint->setWordWrap(true);
    lay->addWidget(hint);

    m_collectCountLabel = new QLabel(QStringLiteral("0 ligne(s)"));
    lay->addWidget(m_collectCountLabel);

    m_collectTable = new QTableWidget;
    m_collectTable->setColumnCount(9);
    m_collectTable->setHorizontalHeaderLabels({
        QStringLiteral("Horodatage"),
        QStringLiteral("Type"),
        QStringLiteral("Status"),
        QStringLiteral("Conf"),
        QStringLiteral("Track"),
        QStringLiteral("x"),
        QStringLiteral("y"),
        QStringLiteral("lat"),
        QStringLiteral("lon"),
    });
    m_collectTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
    m_collectTable->setSelectionBehavior(QAbstractItemView::SelectRows);
    m_collectTable->setSelectionMode(QAbstractItemView::SingleSelection);
    m_collectTable->setAlternatingRowColors(true);
    m_collectTable->verticalHeader()->setVisible(false);
    m_collectTable->horizontalHeader()->setStretchLastSection(true);
    m_collectTable->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    m_collectTable->setSortingEnabled(true);
    lay->addWidget(m_collectTable, 1);

    auto *btns = new QHBoxLayout;
    auto *reloadBtn = new QPushButton(QStringLiteral("Recharger"));
    auto *csvBtn = new QPushButton(QStringLiteral("Ouvrir CSV"));
    auto *mapBtn = new QPushButton(QStringLiteral("Carte Folium"));
    connect(reloadBtn, &QPushButton::clicked, this, &MainWindow::onReloadCollectionsTable);
    connect(csvBtn, &QPushButton::clicked, this, &MainWindow::onExportCollectionsCsv);
    connect(mapBtn, &QPushButton::clicked, this, &MainWindow::onOpenCollectionsMap);
    btns->addWidget(reloadBtn);
    btns->addWidget(csvBtn);
    btns->addWidget(mapBtn);
    lay->addLayout(btns);
}

void MainWindow::onReloadCollectionsTable()
{
    reloadCollectionsTable();
    statusBar()->showMessage(QStringLiteral("CSV rechargé · %1").arg(m_collectionsCsv), 2500);
}

void MainWindow::reloadCollectionsTable()
{
    if (!m_collectTable)
        return;

    const bool sorting = m_collectTable->isSortingEnabled();
    m_collectTable->setSortingEnabled(false);
    m_collectTable->setRowCount(0);

    QFile f(m_collectionsCsv);
    if (!f.open(QIODevice::ReadOnly | QIODevice::Text)) {
        if (m_collectCountLabel)
            m_collectCountLabel->setText(QStringLiteral("CSV introuvable"));
        m_collectTable->setSortingEnabled(sorting);
        return;
    }

    QTextStream in(&f);
    QString header = in.readLine();
    Q_UNUSED(header);
    int rows = 0;
    while (!in.atEnd()) {
        const QString line = in.readLine().trimmed();
        if (line.isEmpty())
            continue;
        // Simple CSV split (fields have no embedded commas in our logger)
        const QStringList cols = line.split(QLatin1Char(','));
        if (cols.size() < 8)
            continue;
        const int r = m_collectTable->rowCount();
        m_collectTable->insertRow(r);
        auto put = [&](int c, const QString &text) {
            auto *item = new QTableWidgetItem(text);
            if (c >= 3 && c <= 8)
                item->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
            m_collectTable->setItem(r, c, item);
        };
        // timestamp_iso,unix_time,type,conf,track_id,x_odom,y_odom,z_odom,lat,lon[,status]
        const QString status = cols.size() >= 11
                                   ? cols.value(10)
                                   : QStringLiteral("success");
        put(0, cols.value(0));
        put(1, cols.value(2));
        put(2, status);
        put(3, cols.value(3));
        put(4, cols.value(4));
        put(5, cols.value(5));
        put(6, cols.value(6));
        put(7, cols.value(8));
        put(8, cols.value(9));
        ++rows;
    }
    f.close();

    if (m_collectCountLabel) {
        m_collectCountLabel->setText(
            rows == 0 ? QStringLiteral("Aucune collecte dans le CSV")
                      : QStringLiteral("%1 collecte(s) · %2")
                            .arg(rows)
                            .arg(m_collectionsCsv));
    }
    m_collectTable->setSortingEnabled(sorting);
    if (rows > 0)
        m_collectTable->scrollToBottom();
}

void MainWindow::onExportCollectionsCsv()
{
    QFileInfo fi(m_collectionsCsv);
    if (!fi.exists()) {
        QMessageBox::information(
            this,
            QStringLiteral("Collectes"),
            QStringLiteral("Pas encore de CSV :\n%1").arg(m_collectionsCsv));
        return;
    }
    QDesktopServices::openUrl(QUrl::fromLocalFile(fi.absoluteFilePath()));
}

void MainWindow::onOpenCollectionsMap()
{
    const QString script = QDir(QCoreApplication::applicationDirPath())
                               .absoluteFilePath(QStringLiteral("../../ros2_ws/scripts/export_collections_map.py"));
    QString py = script;
    // Prefer repo path next to sources
    const QString repoScript = QDir::homePath()
        + QStringLiteral("/Documents/ECE/lidar_dog/ros2_ws/scripts/export_collections_map.py");
    if (QFileInfo::exists(repoScript))
        py = repoScript;
    else if (!QFileInfo::exists(script)) {
        QMessageBox::warning(this, QStringLiteral("Carte"),
                             QStringLiteral("Script introuvable:\n%1").arg(repoScript));
        return;
    }

    const QString out = QFileInfo(m_collectionsCsv).absolutePath()
        + QStringLiteral("/collections_map.html");
    QProcess proc;
    proc.setProgram(QStringLiteral("python3"));
    proc.setArguments({py, QStringLiteral("--csv"), m_collectionsCsv,
                       QStringLiteral("--out"), out});
    proc.start();
    if (!proc.waitForFinished(15000) || proc.exitCode() != 0) {
        QMessageBox::warning(
            this,
            QStringLiteral("Carte Folium"),
            QStringLiteral("Échec export (pip install folium ?)\n%1")
                .arg(QString::fromUtf8(proc.readAllStandardError())));
        return;
    }
    QDesktopServices::openUrl(QUrl::fromLocalFile(out));
}

void MainWindow::sendRobotHeartbeat()
{
    if (!m_listenAction || !m_listenAction->isChecked())
        return;
    const QString host = m_robotHostEdit
        ? m_robotHostEdit->text().trimmed()
        : QStringLiteral("10.42.0.1");
    const quint16 port = m_pathPortSpin
        ? static_cast<quint16>(m_pathPortSpin->value())
        : static_cast<quint16>(5006);
    m_ros.sendHeartbeat(host, port, nullptr);
}

void MainWindow::maybeEstopOnDisconnect(bool robotLive)
{
    if (robotLive) {
        m_wasRobotLive = true;
        m_disconnectEstopSent = false;
        // Lien de retour : ne pas rester collé sur le badge ESTOP local
        // (le prochain robot_state remettra estop=true si le robot est encore figé).
        if (m_estopActive
            && m_robotDetail.startsWith(QStringLiteral("estop_link_lost"),
                                       Qt::CaseInsensitive)) {
            m_estopActive = false;
            if (m_robotDetail.startsWith(QStringLiteral("estop_link_lost"),
                                        Qt::CaseInsensitive))
                m_robotDetail.clear();
        }
        return;
    }
    if (!m_wasRobotLive || m_disconnectEstopSent)
        return;
    m_disconnectEstopSent = true;
    // Best-effort : si le lien est déjà mort l'UDP peut échouer — le watchdog
    // robot (pc_watchdog) déclenche aussi StandDown côté Jetson.
    QString err;
    const QString host = m_robotHostEdit
        ? m_robotHostEdit->text().trimmed()
        : QStringLiteral("10.42.0.1");
    const quint16 port = m_pathPortSpin
        ? static_cast<quint16>(m_pathPortSpin->value())
        : static_cast<quint16>(5006);
    m_ros.sendEstop(host, port, &err);
    m_patrolActive = false;
    m_pickActive = false;
    m_estopActive = true;
    m_robotDetail = QStringLiteral("estop_link_lost");
    refreshRobotStateBadge();
    statusBar()->showMessage(
        QStringLiteral("Lien robot perdu → ARRÊT D'URGENCE (couché + reset bras)"),
        5000);
}

void MainWindow::refreshRobotStateBadge()
{
    if (!m_robotStateBadge)
        return;

    // Connected = odom/obstacles from Jetson only (not host pick_trigger tracks).
    const bool robotLive =
        m_linkSeen && m_linkAge.isValid() && m_linkAge.elapsed() <= kDisconnectMs;
    maybeEstopOnDisconnect(robotLive);

    // ESTOP prioritaire même si odom coupe après StandDown
    RobotUiState ui = RobotUiState::Disconnected;
    if (m_estopActive) {
        ui = RobotUiState::Estop;
    } else if (robotLive) {
        if (m_pickActive)
            ui = RobotUiState::PickUp;
        else if (m_patrolActive)
            ui = RobotUiState::Patrouille;
        else
            ui = RobotUiState::Connected;
    }

    QString text;
    QString bg;
    switch (ui) {
    case RobotUiState::Disconnected:
        text = QStringLiteral("Disconnected");
        bg = QStringLiteral("#6b7280");
        break;
    case RobotUiState::Connected:
        text = QStringLiteral("Connected");
        bg = QStringLiteral("#16a34a");
        break;
    case RobotUiState::Patrouille:
        text = QStringLiteral("Patrouille");
        bg = QStringLiteral("#2563eb");
        break;
    case RobotUiState::PickUp:
        text = QStringLiteral("Pick up");
        bg = QStringLiteral("#ea580c");
        break;
    case RobotUiState::Estop:
        text = QStringLiteral("Arrêt d'urgence");
        bg = QStringLiteral("#dc2626");
        break;
    }

    m_robotStateBadge->setText(QStringLiteral(" %1 ").arg(text));
    m_robotStateBadge->setStyleSheet(QStringLiteral(
        "QLabel#robotStateBadge {"
        "  color: #fff; background: %1; border-radius: 6px;"
        "  padding: 4px 12px; font-weight: 700; font-size: 13px;"
        "}").arg(bg));
    if (ui == RobotUiState::Disconnected) {
        m_robotStateBadge->setToolTip(QStringLiteral(
            "Pas de lien robot (odom/obstacles). "
            "perception seule ≠ Connected."));
    } else if (!m_robotDetail.isEmpty()) {
        m_robotStateBadge->setToolTip(m_robotDetail);
    } else {
        m_robotStateBadge->setToolTip(text);
    }
}

void MainWindow::onEmergencyStop()
{
    QString err;
    const QString host = m_robotHostEdit
        ? m_robotHostEdit->text().trimmed()
        : QStringLiteral("10.42.0.1");
    const quint16 port = m_pathPortSpin
        ? static_cast<quint16>(m_pathPortSpin->value())
        : static_cast<quint16>(5006);
    if (!m_ros.sendEstop(host, port, &err)) {
        QMessageBox::warning(this, QStringLiteral("Arrêt d'urgence"), err);
        return;
    }
    m_patrolActive = false;
    m_pickActive = false;
    m_estopActive = true;
    m_robotDetail = QStringLiteral("estop");
    refreshRobotStateBadge();
    statusBar()->showMessage(
        QStringLiteral("ARRÊT D'URGENCE → StandDown + reset bras · %1:%2")
            .arg(host)
            .arg(port),
        5000);
    if (m_rosLabel)
        m_rosLabel->setText(m_ros.status());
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
    // Nouveau path = reprise après ESTOP côté robot
    m_estopActive = false;
    if (m_robotDetail.startsWith(QStringLiteral("estop"), Qt::CaseInsensitive))
        m_robotDetail.clear();
    refreshRobotStateBadge();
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
    sendRobotHeartbeat();
    refreshRobotStateBadge();

    const QString det = m_view->detectionCount() > 0
        ? QStringLiteral("det %1").arg(m_view->detectionCount())
        : QStringLiteral("det —");
    m_statusLabel->setText(
        QStringLiteral("%1  |  %2  |  %3  |  odom pkts: %4  |  carte: %5  |  x=%6 y=%7 yaw=%8°")
            .arg(net)
            .arg(obst)
            .arg(det)
            .arg(m_link.odomCount())
            .arg(m_mapCheck->isChecked() ? QStringLiteral("on") : QStringLiteral("off"))
            .arg(m_pose.x, 0, 'f', 2)
            .arg(m_pose.y, 0, 'f', 2)
            .arg(m_pose.theta * 180.0 / kPi, 0, 'f', 1));
}
