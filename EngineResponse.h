#pragma once

#include <cmath>

inline double advanceEngineResponse(double current, double target, double dt, double upSeconds, double downSeconds)
{
    const double timeConstant = target > current ? upSeconds : downSeconds;
    return current + (target - current) * -std::expm1(-dt / timeConstant);
}
