/****************************************************************************
** Meta object code from reading C++ file 'RobotLink.h'
**
** Created by: The Qt Meta Object Compiler version 69 (Qt 6.12.0)
**
** WARNING! All changes made in this file will be lost!
*****************************************************************************/

#include "../../../../RobotLink.h"
#include <QtCore/qmetatype.h>

#include <QtCore/qtmochelpers.h>

#include <memory>


#include <QtCore/qxptype_traits.h>
#if !defined(Q_MOC_OUTPUT_REVISION)
#error "The header file 'RobotLink.h' doesn't include <QObject>."
#elif Q_MOC_OUTPUT_REVISION != 69
#error "This file was generated using the moc from 6.12.0. It"
#error "cannot be used with the include files from this version of Qt."
#error "(The moc has changed too much.)"
#endif

#ifndef Q_CONSTINIT
#define Q_CONSTINIT
#endif

QT_WARNING_PUSH
QT_WARNING_DISABLE_DEPRECATED
QT_WARNING_DISABLE_GCC("-Wuseless-cast")
namespace {
struct qt_meta_tag_ZN9RobotLinkE_t {};
} // unnamed namespace

template <> constexpr inline auto RobotLink::qt_create_metaobjectdata<qt_meta_tag_ZN9RobotLinkE_t>()
{
    namespace QMC = QtMocConstants;
    QtMocHelpers::StringRefStorage qt_stringData {
        "RobotLink",
        "scanReceived",
        "",
        "LidarScan",
        "scan",
        "odometryReceived",
        "dx",
        "dy",
        "dtheta",
        "odomPoseReceived",
        "x",
        "y",
        "theta",
        "poseReset",
        "cmdVelReceived",
        "vx",
        "vy",
        "vz",
        "obstaclesReceived",
        "ObstacleSnapshot",
        "snap",
        "tracksReceived",
        "DetectionSnapshot",
        "robotStateReceived",
        "RobotState",
        "state",
        "collectionReceived",
        "CollectionMark",
        "mark",
        "linkActivity",
        "onReadyRead",
        "onObstaclesReadyRead"
    };

    QtMocHelpers::UintData qt_methods {
        // Signal 'scanReceived'
        QtMocHelpers::SignalData<void(const LidarScan &)>(1, 2, QMC::AccessPublic, QMetaType::Void, {{
            { 0x80000000 | 3, 4 },
        }}),
        // Signal 'odometryReceived'
        QtMocHelpers::SignalData<void(double, double, double)>(5, 2, QMC::AccessPublic, QMetaType::Void, {{
            { QMetaType::Double, 6 }, { QMetaType::Double, 7 }, { QMetaType::Double, 8 },
        }}),
        // Signal 'odomPoseReceived'
        QtMocHelpers::SignalData<void(double, double, double)>(9, 2, QMC::AccessPublic, QMetaType::Void, {{
            { QMetaType::Double, 10 }, { QMetaType::Double, 11 }, { QMetaType::Double, 12 },
        }}),
        // Signal 'poseReset'
        QtMocHelpers::SignalData<void(double, double, double)>(13, 2, QMC::AccessPublic, QMetaType::Void, {{
            { QMetaType::Double, 10 }, { QMetaType::Double, 11 }, { QMetaType::Double, 12 },
        }}),
        // Signal 'cmdVelReceived'
        QtMocHelpers::SignalData<void(double, double, double)>(14, 2, QMC::AccessPublic, QMetaType::Void, {{
            { QMetaType::Double, 15 }, { QMetaType::Double, 16 }, { QMetaType::Double, 17 },
        }}),
        // Signal 'obstaclesReceived'
        QtMocHelpers::SignalData<void(const ObstacleSnapshot &)>(18, 2, QMC::AccessPublic, QMetaType::Void, {{
            { 0x80000000 | 19, 20 },
        }}),
        // Signal 'tracksReceived'
        QtMocHelpers::SignalData<void(const DetectionSnapshot &)>(21, 2, QMC::AccessPublic, QMetaType::Void, {{
            { 0x80000000 | 22, 20 },
        }}),
        // Signal 'robotStateReceived'
        QtMocHelpers::SignalData<void(const RobotState &)>(23, 2, QMC::AccessPublic, QMetaType::Void, {{
            { 0x80000000 | 24, 25 },
        }}),
        // Signal 'collectionReceived'
        QtMocHelpers::SignalData<void(const CollectionMark &)>(26, 2, QMC::AccessPublic, QMetaType::Void, {{
            { 0x80000000 | 27, 28 },
        }}),
        // Signal 'linkActivity'
        QtMocHelpers::SignalData<void()>(29, 2, QMC::AccessPublic, QMetaType::Void),
        // Slot 'onReadyRead'
        QtMocHelpers::SlotData<void()>(30, 2, QMC::AccessPrivate, QMetaType::Void),
        // Slot 'onObstaclesReadyRead'
        QtMocHelpers::SlotData<void()>(31, 2, QMC::AccessPrivate, QMetaType::Void),
    };
    QtMocHelpers::UintData qt_properties {
    };
    QtMocHelpers::UintData qt_enums {
    };
    return QtMocHelpers::metaObjectData<RobotLink, qt_meta_tag_ZN9RobotLinkE_t>(QMC::MetaObjectFlag{}, qt_stringData,
            qt_methods, qt_properties, qt_enums);
}
Q_CONSTINIT const QMetaObject RobotLink::staticMetaObject = { {
    QMetaObject::SuperData::link<QObject::staticMetaObject>(),
    qt_staticMetaObjectStaticContent<qt_meta_tag_ZN9RobotLinkE_t>.stringdata,
    qt_staticMetaObjectStaticContent<qt_meta_tag_ZN9RobotLinkE_t>.data,
    qt_static_metacall,
    nullptr,
    qt_staticMetaObjectRelocatingContent<qt_meta_tag_ZN9RobotLinkE_t>.metaTypes,
    nullptr
} };

void RobotLink::qt_static_metacall(QObject *_o, QMetaObject::Call _c, int _id, void **_a)
{
    auto *_t = static_cast<RobotLink *>(_o);
    if (_c == QMetaObject::InvokeMetaMethod) {
        switch (_id) {
        case 0: _t->scanReceived((*reinterpret_cast<std::add_pointer_t<LidarScan>>(_a[1]))); break;
        case 1: _t->odometryReceived((*reinterpret_cast<std::add_pointer_t<double>>(_a[1])),(*reinterpret_cast<std::add_pointer_t<double>>(_a[2])),(*reinterpret_cast<std::add_pointer_t<double>>(_a[3]))); break;
        case 2: _t->odomPoseReceived((*reinterpret_cast<std::add_pointer_t<double>>(_a[1])),(*reinterpret_cast<std::add_pointer_t<double>>(_a[2])),(*reinterpret_cast<std::add_pointer_t<double>>(_a[3]))); break;
        case 3: _t->poseReset((*reinterpret_cast<std::add_pointer_t<double>>(_a[1])),(*reinterpret_cast<std::add_pointer_t<double>>(_a[2])),(*reinterpret_cast<std::add_pointer_t<double>>(_a[3]))); break;
        case 4: _t->cmdVelReceived((*reinterpret_cast<std::add_pointer_t<double>>(_a[1])),(*reinterpret_cast<std::add_pointer_t<double>>(_a[2])),(*reinterpret_cast<std::add_pointer_t<double>>(_a[3]))); break;
        case 5: _t->obstaclesReceived((*reinterpret_cast<std::add_pointer_t<ObstacleSnapshot>>(_a[1]))); break;
        case 6: _t->tracksReceived((*reinterpret_cast<std::add_pointer_t<DetectionSnapshot>>(_a[1]))); break;
        case 7: _t->robotStateReceived((*reinterpret_cast<std::add_pointer_t<RobotState>>(_a[1]))); break;
        case 8: _t->collectionReceived((*reinterpret_cast<std::add_pointer_t<CollectionMark>>(_a[1]))); break;
        case 9: _t->linkActivity(); break;
        case 10: _t->onReadyRead(); break;
        case 11: _t->onObstaclesReadyRead(); break;
        default: ;
        }
    }
    if (_c == QMetaObject::IndexOfMethod) {
        if (QtMocHelpers::indexOfMethod<void (RobotLink::*)(const LidarScan & )>(_a, &RobotLink::scanReceived, 0))
            return;
        if (QtMocHelpers::indexOfMethod<void (RobotLink::*)(double , double , double )>(_a, &RobotLink::odometryReceived, 1))
            return;
        if (QtMocHelpers::indexOfMethod<void (RobotLink::*)(double , double , double )>(_a, &RobotLink::odomPoseReceived, 2))
            return;
        if (QtMocHelpers::indexOfMethod<void (RobotLink::*)(double , double , double )>(_a, &RobotLink::poseReset, 3))
            return;
        if (QtMocHelpers::indexOfMethod<void (RobotLink::*)(double , double , double )>(_a, &RobotLink::cmdVelReceived, 4))
            return;
        if (QtMocHelpers::indexOfMethod<void (RobotLink::*)(const ObstacleSnapshot & )>(_a, &RobotLink::obstaclesReceived, 5))
            return;
        if (QtMocHelpers::indexOfMethod<void (RobotLink::*)(const DetectionSnapshot & )>(_a, &RobotLink::tracksReceived, 6))
            return;
        if (QtMocHelpers::indexOfMethod<void (RobotLink::*)(const RobotState & )>(_a, &RobotLink::robotStateReceived, 7))
            return;
        if (QtMocHelpers::indexOfMethod<void (RobotLink::*)(const CollectionMark & )>(_a, &RobotLink::collectionReceived, 8))
            return;
        if (QtMocHelpers::indexOfMethod<void (RobotLink::*)()>(_a, &RobotLink::linkActivity, 9))
            return;
    }
}

const QMetaObject *RobotLink::metaObject() const
{
    return QObject::d_ptr->metaObject ? QObject::d_ptr->dynamicMetaObject() : &staticMetaObject;
}

void *RobotLink::qt_metacast(const char *_clname)
{
    if (!_clname) return nullptr;
    if (!strcmp(_clname, qt_staticMetaObjectStaticContent<qt_meta_tag_ZN9RobotLinkE_t>.strings))
        return static_cast<void*>(this);
    return QObject::qt_metacast(_clname);
}

int RobotLink::qt_metacall(QMetaObject::Call _c, int _id, void **_a)
{
    _id = QObject::qt_metacall(_c, _id, _a);
    if (_id < 0)
        return _id;
    if (_c == QMetaObject::InvokeMetaMethod) {
        if (_id < 12)
            qt_static_metacall(this, _c, _id, _a);
        _id -= 12;
    }
    if (_c == QMetaObject::RegisterMethodArgumentMetaType) {
        if (_id < 12)
            *reinterpret_cast<QMetaType *>(_a[0]) = QMetaType();
        _id -= 12;
    }
    return _id;
}

// SIGNAL 0
void RobotLink::scanReceived(const LidarScan & _t1)
{
    QMetaObject::activate<void>(this, &staticMetaObject, 0, nullptr, _t1);
}

// SIGNAL 1
void RobotLink::odometryReceived(double _t1, double _t2, double _t3)
{
    QMetaObject::activate<void>(this, &staticMetaObject, 1, nullptr, _t1, _t2, _t3);
}

// SIGNAL 2
void RobotLink::odomPoseReceived(double _t1, double _t2, double _t3)
{
    QMetaObject::activate<void>(this, &staticMetaObject, 2, nullptr, _t1, _t2, _t3);
}

// SIGNAL 3
void RobotLink::poseReset(double _t1, double _t2, double _t3)
{
    QMetaObject::activate<void>(this, &staticMetaObject, 3, nullptr, _t1, _t2, _t3);
}

// SIGNAL 4
void RobotLink::cmdVelReceived(double _t1, double _t2, double _t3)
{
    QMetaObject::activate<void>(this, &staticMetaObject, 4, nullptr, _t1, _t2, _t3);
}

// SIGNAL 5
void RobotLink::obstaclesReceived(const ObstacleSnapshot & _t1)
{
    QMetaObject::activate<void>(this, &staticMetaObject, 5, nullptr, _t1);
}

// SIGNAL 6
void RobotLink::tracksReceived(const DetectionSnapshot & _t1)
{
    QMetaObject::activate<void>(this, &staticMetaObject, 6, nullptr, _t1);
}

// SIGNAL 7
void RobotLink::robotStateReceived(const RobotState & _t1)
{
    QMetaObject::activate<void>(this, &staticMetaObject, 7, nullptr, _t1);
}

// SIGNAL 8
void RobotLink::collectionReceived(const CollectionMark & _t1)
{
    QMetaObject::activate<void>(this, &staticMetaObject, 8, nullptr, _t1);
}

// SIGNAL 9
void RobotLink::linkActivity()
{
    QMetaObject::activate(this, &staticMetaObject, 9, nullptr);
}
QT_WARNING_POP
