#pragma once

#include "Airport.h"
#include <QLineF>
#include <optional>
#include <vector>

class QPainter;
class QRectF;

struct NdParameters
{
    bool available = false;
    double headingDegrees = 0;
    double trackDegrees = 0;
    std::optional<int> selectedTrue;
    double groundSpeedKnots = 0;
    double trueAirspeedKnots = 0;
    std::vector<QLineF> heathrowRunways; // Existing name; holds active airport runways.
    Airport airport = Airport::EGLL;
    std::optional<QLineF> approachExtension;

    bool operator==(const NdParameters& other) const;
};

class NavigationDisplayRenderer
{
public:
    static void render(QPainter& painter, const QRectF& viewport, const NdParameters& parameters);
};
