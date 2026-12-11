#pragma once
#include <QString>
#include <QVector>

struct CollectionMark {
    QString timestampIso;
    QString label;
    double conf = 0.0;
    int trackId = 0;
    double x = 0.0;  // odom / world east-ish
    double y = 0.0;
    double lat = 0.0;
    double lon = 0.0;
    QString status = QStringLiteral("success");  // success | failed
};

struct CollectionSnapshot {
    CollectionMark mark;
};
