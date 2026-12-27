#pragma once

#include <array>

namespace A380GearAerodynamics
{
inline constexpr double legacyCoefficient = .5/845.0;
// Provisional A388 reference. The independent geometry estimate is 10.07 m².
inline constexpr double coefficient = .012;
inline constexpr double bluffDragFactor = .75;
inline constexpr double secondAxleExposure = .30;
inline constexpr double thirdAxleExposure = .20;
// The existing A380 visual leg moves over the middle 60% of the shared
// actuator stroke. The outer phases move the doors alone.
inline constexpr double legStarts = .20;
inline constexpr double legEnds = .80;

struct Assembly
{
    const char* name;
    int axles;
    double tyreDiameter, tyreWidth, structureFrontalArea;

    constexpr double effectiveArea() const
    {
        const double exposedAxles=1+(axles>1?secondAxleExposure:0)+(axles>2?thirdAxleExposure:0);
        return bluffDragFactor*(2*tyreDiameter*tyreWidth*exposedAxles+structureFrontalArea);
    }
};

// Airbus airport planning footprint, with estimated exposed structure
// and tandem-wheel shielding used only to allocate aerodynamic drag.
inline constexpr std::array assemblies{
    Assembly{"Nose",1,1.270,.455,.50},
    Assembly{"Left wing",2,1.400,.530,.80}, Assembly{"Right wing",2,1.400,.530,.80},
    Assembly{"Left body",3,1.400,.530,.93}, Assembly{"Right body",3,1.400,.530,.93}};

inline constexpr double estimatedArea=assemblies[0].effectiveArea()+2*(assemblies[1].effectiveArea()+assemblies[3].effectiveArea());
}
