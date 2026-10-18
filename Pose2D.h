#pragma once
#include <cmath>

constexpr double kPi = 3.14159265358979323846;

// Robot pose in the map frame. x, y in metres, theta in radians (0 = +X axis, CCW positive).
struct Pose2D {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;

    static double normalize(double a) {
        if (!std::isfinite(a)) return 0.0;
        a = std::fmod(a, 2.0 * kPi);
        if (a > kPi)   a -= 2.0 * kPi;
        if (a <= -kPi) a += 2.0 * kPi;
        return a;
    }

    // Apply an incremental motion expressed in the ROBOT frame
    // (dx = forward, dy = left, dtheta = CCW rotation). Mid-point heading integration.
    void integrate(double dx, double dy, double dtheta) {
        const double mid = theta + dtheta * 0.5;
        const double c = std::cos(mid), s = std::sin(mid);
        x += dx * c - dy * s;
        y += dx * s + dy * c;
        theta = normalize(theta + dtheta);
    }
};
