#pragma once
#include <QString>
#include <QVector>

// One tracked detection (base_link XY) from pick_trigger UDP type=tracks.
struct DetectionMark {
    int trackId = 0;
    QString label;
    double conf = 0.0;
    double bx = 0.0;   // base_link
    double by = 0.0;
    bool confirmed = false;
    bool visible = false;
    double streakSec = 0.0;
};

struct DetectionSnapshot {
    QVector<DetectionMark> tracks;
};
