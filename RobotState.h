#pragma once
#include <QString>

// Mirrored from pick_trigger UDP type=robot_state (:5013).
struct RobotState {
    bool patrol = false;
    bool pick = false;
    bool validating = false;
    QString detail;   // optional free text (robot status)
};
