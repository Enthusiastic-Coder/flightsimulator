#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace AirbusSpoilers
{
enum class Mode { Left, Right, Speedbrake, GroundDump };

struct Parameters
{
    double liftLoss;
    double pressureDrag;
    double affectedChord;
    double angleExponent;
    float limitDeg;
    bool enabled = true;
};

// Engineering estimates for the installed model geometry. These are neither
// Airbus performance data nor deployment limits for operational speedbrakes.
inline constexpr Parameters a320Parameters{0.92,1.25,.68,1.20,50};
inline constexpr Parameters a380Parameters{0.86,1.30,.70,1.25,45};
inline constexpr int maximumGroups=8;

struct Group
{
    double inboard,outboard;
    double projectedArea;
    double chordStation;
    float rateDegPerSecond;
};

// Planform footprints from the A320 authored boundaries and the A380 LOD 0
// spoiler mesh hulls. A380 spans are relative to the mesh symmetry plane.
inline constexpr std::array a320Groups{
    Group{4.12,6.32,1.54,.62,80},
    Group{6.85,13.26,4.02135,.72,40},
};
inline constexpr double a380MeshCentreX=.0285;
inline constexpr std::array a380Groups{
    Group{7.2860-a380MeshCentreX,11.7396-a380MeshCentreX,6.490,.67,45},
    Group{11.8432-a380MeshCentreX,17.0955-a380MeshCentreX,7.643,.66,45},
    Group{17.1749-a380MeshCentreX,21.0338-a380MeshCentreX,5.630,.65,45},
    Group{21.1146-a380MeshCentreX,24.9732-a380MeshCentreX,5.636,.63,45},
};

struct Increment { double liftLoss = 0, profileCd = 0; };

inline Increment evaluate(const Parameters& p,double positiveAngle,double baseCl,double spanCoverage,
                          double panelChordFraction,double chordStation)
{
    if (!p.enabled || positiveAngle<=0 || spanCoverage<=0)
        return {};
    constexpr double radians=.017453292519943295;
    const double exposed=std::sin(std::clamp(positiveAngle,0.0,double(p.limitDeg))*radians);
    const double affected=std::clamp(p.affectedChord-(chordStation-.65),.15,.90);
    const double separated=std::clamp(p.liftLoss*affected*std::pow(exposed,p.angleExponent),0.0,.95);
    return {std::max(baseCl,0.0)*separated*spanCoverage,
            p.pressureDrag*panelChordFraction*spanCoverage*exposed*exposed};
}
}
