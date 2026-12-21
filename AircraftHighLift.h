#pragma once

#include <algorithm>
#include <cmath>

struct HighLiftPosition
{
    int lever = 0, configuration = 0;
    double flap = 0, slat = 0;
};

template<class T>
T advanceHighLiftSurface(T actual, T target, T step)
{
    const T difference = target - actual;
    return std::abs(difference) <= step ? target : actual + std::copysign(step, difference);
}
