#pragma once
#include <QMainWindow>

#include "CollectionSnapshot.h"
#include "DetectionSnapshot.h"
#include "MapView.h"
#include "ObstacleSnapshot.h"
#include "PathPublisher.h"
#include "PatrolPath.h"
#include "Pose2D.h"
#include "RobotLink.h"
#include "RobotState.h"

#include <QElapsedTimer>

class QAction;
class QButtonGroup;
class QCheckBox;
class QDoubleSpinBox;
class QGroupBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QSpinBox;
class QTableWidget;
class QTimer;
class QWidget;

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget *parent = nullptr);

    bool loadMap(const QString &yamlPath);
    void startListening(quint16 port);
    void startObstaclesListening(quint16 port = 5012);

private slots:
    void onLoadMapClicked();
    void onShowMapToggled(bool on);
    void onScan(const LidarScan &scan);
    void onOdometry(double dx, double dy, double dtheta);
    void onOdomPose(double x, double y, double theta);
    void onPoseReset(double x, double y, double theta);
    void onObstacles(const ObstacleSnapshot &snap);
    void onTracks(const DetectionSnapshot &snap);
    void onRobotState(const RobotState &state);
    void onCollection(const CollectionMark &mark);
    void onExportCollectionsCsv();
    void onOpenCollectionsMap();
    void onReloadCollectionsTable();
    void onLinkActivity();
    void onListenToggled(bool on);
    void applyManualPose();
    void updateStatus();
    void onZoneChanged(const QPolygonF &zone);
    void onToolChanged(int id);
    void rebuildPatrol();
    void onSendPath();
    void onEmergencyStop();

private:
    void buildPatrolDock();
    void buildCollectionsTab(QWidget *parentTab);
    void reloadCollectionsTable();
    void syncPoseWidgets();
    void refreshZoneLabel();
    void setMapUiEnabled(bool on);
    void refreshRobotStateBadge();
    void sendRobotHeartbeat();
    void maybeEstopOnDisconnect(bool robotLive);

    enum class RobotUiState { Disconnected, Connected, Patrouille, PickUp, Estop };

    MapView *m_view;
    RobotLink m_link;
    PathPublisher m_ros;
    Pose2D m_pose;
    Pose2D m_odomAnchor;       // GUI pose when first odom_pose arrived
    bool m_odomAnchored = false;
    bool m_poseUserSet = false;
    QVector<Pose2D> m_patrol;

    QAction *m_listenAction = nullptr;
    QAction *m_loadMapAction = nullptr;
    QSpinBox *m_portSpin = nullptr;
    QCheckBox *m_mapCheck = nullptr;
    QCheckBox *m_followCheck = nullptr;
    QDoubleSpinBox *m_poseX = nullptr;
    QDoubleSpinBox *m_poseY = nullptr;
    QDoubleSpinBox *m_poseYaw = nullptr;
    QWidget *m_latLonRow = nullptr;
    QDoubleSpinBox *m_lat = nullptr;
    QDoubleSpinBox *m_lon = nullptr;
    QDoubleSpinBox *m_spacing = nullptr;
    QDoubleSpinBox *m_angle = nullptr;
    QDoubleSpinBox *m_margin = nullptr;
    QCheckBox *m_loopCheck = nullptr;
    QGroupBox *m_zoneGroup = nullptr;
    QLabel *m_pointsLabel = nullptr;
    QLabel *m_pathLabel = nullptr;
    QLabel *m_rosLabel = nullptr;
    QLineEdit *m_robotHostEdit = nullptr;
    QSpinBox *m_pathPortSpin = nullptr;
    QPushButton *m_sendBtn = nullptr;
    QPushButton *m_estopBtn = nullptr;
    QButtonGroup *m_toolGroup = nullptr;
    QLabel *m_statusLabel = nullptr;
    QLabel *m_detectLabel = nullptr;
    QLabel *m_collectLabel = nullptr;
    QLabel *m_collectCountLabel = nullptr;
    QTableWidget *m_collectTable = nullptr;
    QLabel *m_robotStateBadge = nullptr;
    QTimer *m_statusTimer = nullptr;
    QString m_collectionsCsv;

    QElapsedTimer m_linkAge;
    bool m_linkSeen = false;
    bool m_patrolActive = false;
    bool m_pickActive = false;
    bool m_estopActive = false;
    bool m_wasRobotLive = false;
    bool m_disconnectEstopSent = false;
    QString m_robotDetail;
    static constexpr qint64 kDisconnectMs = 2500;
};
