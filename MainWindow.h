#pragma once
#include <QMainWindow>

#include "MapView.h"
#include "Pose2D.h"
#include "RobotLink.h"

class QAction;
class QCheckBox;
class QDoubleSpinBox;
class QLabel;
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
    void onPoseReset(double x, double y, double theta);
    void onListenToggled(bool on);
    void applyManualPose();
    void updateStatus();

private:
    MapView *m_view;
    RobotLink m_link;
    Pose2D m_pose;

    QAction *m_listenAction = nullptr;
    QSpinBox *m_portSpin = nullptr;
    QCheckBox *m_followCheck = nullptr;
    QDoubleSpinBox *m_poseX = nullptr;
    QDoubleSpinBox *m_poseY = nullptr;
    QDoubleSpinBox *m_poseYaw = nullptr;
    QLabel *m_statusLabel = nullptr;
    QTimer *m_statusTimer = nullptr;
};
