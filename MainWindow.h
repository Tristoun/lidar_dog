#pragma once
#include <QMainWindow>

#include "MapView.h"
#include "PathPublisher.h"
#include "PatrolPath.h"
#include "Pose2D.h"
#include "RobotLink.h"

class QAction;
class QButtonGroup;
class QCheckBox;
class QDoubleSpinBox;
class QGroupBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QSpinBox;
class QTimer;

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget *parent = nullptr);

    bool loadMap(const QString &yamlPath);
    void startListening(quint16 port);

private slots:
    void onLoadMapClicked();
    void onScan(const LidarScan &scan);
    void onOdometry(double dx, double dy, double dtheta);
    void onOdomPose(double x, double y, double theta);
    void onPoseReset(double x, double y, double theta);
    void onListenToggled(bool on);
    void applyManualPose();
    void updateStatus();
    void onZoneChanged(const QPolygonF &zone);
    void onToolChanged(int id);
    void rebuildPatrol();
    void onSendPath();

private:
    void buildPatrolDock();
    void syncPoseWidgets();
    void refreshZoneLabel();

    MapView *m_view;
    RobotLink m_link;
    PathPublisher m_ros;
    Pose2D m_pose;
    Pose2D m_odomAnchor;       // GUI pose when first odom_pose arrived
    bool m_odomAnchored = false;
    bool m_poseUserSet = false;
    QVector<Pose2D> m_patrol;

    QAction *m_listenAction = nullptr;
    QSpinBox *m_portSpin = nullptr;
    QCheckBox *m_followCheck = nullptr;
    QDoubleSpinBox *m_poseX = nullptr;
    QDoubleSpinBox *m_poseY = nullptr;
    QDoubleSpinBox *m_poseYaw = nullptr;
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
    QLineEdit *m_topicEdit = nullptr;
    QLineEdit *m_frameEdit = nullptr;
    QLineEdit *m_robotHostEdit = nullptr;
    QSpinBox *m_pathPortSpin = nullptr;
    QPushButton *m_sendBtn = nullptr;
    QButtonGroup *m_toolGroup = nullptr;
    QLabel *m_statusLabel = nullptr;
    QTimer *m_statusTimer = nullptr;
};
