#pragma once

#include <algorithm>
#include <cmath>

namespace HarrierProfileDrag
{
// The authored Harrier polar and flap multipliers supply non-negative
// profile drag. Use the positive branch of the original sectional mapping,
// independent of the lift sign. It remains bounded as profile drag grows.
inline double coefficient(double profileCd, double sectionScale, double mach)
{
    // Subsonic empirical correction. Hold its value above the diagnostic
    // validity limit so the multiplier remains finite near Mach one.
    constexpr double compressibilityLimit = 0.9;
    const double boundedMach = (std::min)(mach, compressibilityLimit);
    const double pgDenominator = std::sqrt(1 - boundedMach * boundedMach);
    return sectionScale > 0
        ? profileCd / (1 + profileCd / sectionScale) / pgDenominator
        : profileCd / pgDenominator;
}
}
