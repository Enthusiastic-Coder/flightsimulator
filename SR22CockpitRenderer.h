#pragma once

#include <optional>

#include "Airport.h"
#include "PfdRenderer.h"
#include "NavigationDisplayRenderer.h"
#include "ThrottleQuadrantRenderer.h"

class QPainter;

// A display snapshot, not an engine model. Uses existing live/replay state.
struct SR22CockpitParameters
{
    int rpm = 0;
    int flapDegrees = 0;
    int flapDetent = 0;
    bool flightDataAvailable = false;
    Airport airport = Airport::EGLL;
    std::optional<double> manualTrim;

    bool operator==(const SR22CockpitParameters& other) const noexcept
    {
        return rpm == other.rpm && flapDegrees == other.flapDegrees && flapDetent == other.flapDetent &&
               flightDataAvailable == other.flightDataAvailable && airport == other.airport && manualTrim==other.manualTrim;
    }
    bool operator!=(const SR22CockpitParameters& other) const noexcept { return !(*this == other); }
};

class SR22CockpitRenderer
{
public:
    static constexpr int Width = 3 * PfdRenderer::DesignSize + ThrottleQuadrantRenderer::Width;
    static constexpr int Height = PfdRenderer::DesignSize;

    // Keeps the last 210 design pixels aligned with existing throttle hit testing.
    static void render(QPainter& painter, const QRectF& viewport,
                       const PfdParameters& flight, const NdParameters& nav,
                       const SR22CockpitParameters& piston,
                       const ThrottleQuadrantParameters& throttle);
};
