#pragma once

#include "velocity.hpp"
#include "wheel_speeds.hpp"

class Mecanum
{
private:
    double radius;
    double halfLength;
    double halfWidth;

public:
    Mecanum(double r, double l, double w) : radius(r), halfLength(l), halfWidth(w) {}

    WheelSpeeds InverseKinematics(const Velocity &vel) const
    {
        double k = halfLength + halfWidth;
        return WheelSpeeds{
            (vel.vx - vel.vy - k * vel.omega) / radius,
            (vel.vx + vel.vy + k * vel.omega) / radius,
            (vel.vx + vel.vy - k * vel.omega) / radius,
            (vel.vx - vel.vy + k * vel.omega) / radius};
    }
};