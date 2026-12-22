#pragma once

#include "Airport.h"
#include "GibraltarLayout.h"
#include <jibbs/math/MathSupport.h>
#include <jibbs/gps/GPSLocation.h>
#include <algorithm>
#include <array>
#include <cmath>

namespace AirportParking
{
enum class Aircraft { A320, A380, SR22, Harrier };

struct Footprint
{
    double halfSpan, nose, tail, height;

    double radius() const { return std::hypot(halfSpan, std::max(nose, tail)); }
};

// Conservative body-origin envelopes, including model alignment and wingtips.
inline constexpr std::array<Footprint, 4> footprints{{
    {19, 19, 22, 14}, {42, 40, 41, 26}, {7, 5, 5, 4}, {6, 8, 9, 6}
}};

struct Layout
{
    double latitude, longitude;
    float runwayHeading;
};

inline constexpr Layout heathrow{51.477675, -0.433283, -90.29f};
inline constexpr Layout gibraltar{GibraltarLayout::eastLat, GibraltarLayout::eastLon, GibraltarLayout::heading};

struct Stand
{
    Airport airport;
    Aircraft aircraft;
    float lateral, along, headingOffset;
};

// Coordinates share the scenery frame. Along is west from its eastern datum,
// and positive lateral is north. LXGB's A380 points south into the apron.
inline constexpr std::array<Stand, 8> stands{{
    {Airport::EGLL, Aircraft::A320,   -650, 1800, 0}, // Terminals 2 and 3
    {Airport::EGLL, Aircraft::A380,   -645, 3495, 0}, // Terminal 5
    {Airport::EGLL, Aircraft::SR22,   -660,  785, 0}, // Eastern maintenance
    {Airport::EGLL, Aircraft::Harrier, -1690, 1420, 0}, // Terminal 4 and cargo
    {Airport::LXGB, Aircraft::A320,    -91,  870, 0}, // South apron
    {Airport::LXGB, Aircraft::A380,    116,  540, -90}, // North apron, tail over grass
    {Airport::LXGB, Aircraft::SR22,    107,  350, 0}, // North apron
    {Airport::LXGB, Aircraft::Harrier, -91,  951, 0}  // South apron
}};

inline const Layout& layout(Airport airport) { return airport == Airport::EGLL ? heathrow : gibraltar; }

inline GPSLocation location(const Stand& stand)
{
    const auto& frame = layout(stand.airport);
    return GPSLocation(frame.latitude, frame.longitude) + QVRotate(
        MathSupport<float>::MakeQHeading(frame.runwayHeading), Vector3F(stand.lateral, 0, -stand.along));
}
} // namespace AirportParking
