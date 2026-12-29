#pragma once

#include <array>
#include <optional>
#include <QRectF>
#include <QString>

class QPainter;

struct EngineDisplayReading
{
    int n1Tenths = 0;
    int n2Tenths = 0;
    int n3Tenths = 0;
    bool available = true;
    std::optional<int> commandedN1Tenths;
    bool operator==(const EngineDisplayReading& other) const
    {
        return n1Tenths == other.n1Tenths && n2Tenths == other.n2Tenths && n3Tenths == other.n3Tenths &&
            available == other.available &&
            commandedN1Tenths == other.commandedN1Tenths;
    }
};

struct EngineDisplaySet
{
    enum class Layout { AirbusTwin, AirbusFour, Pegasus };
    Layout layout = Layout::AirbusTwin;
    std::array<EngineDisplayReading, 4> values{};
    int nozzleTenths = 0;
    QString assistance;
    bool assistanceLimited=false;
    bool operator==(const EngineDisplaySet& other) const
    {
        return layout == other.layout && values == other.values && nozzleTenths == other.nozzleTenths &&
            assistance==other.assistance && assistanceLimited==other.assistanceLimited;
    }
    bool operator!=(const EngineDisplaySet& other) const { return !(*this == other); }
};

using EngineDisplayParameters = std::optional<EngineDisplaySet>;

struct HighLiftDisplayReading
{
    int configuration;
    int flapTenths;
    int slatTenths;
    int targetFlapTenths;
    int targetSlatTenths;
    bool moving;

    bool operator==(const HighLiftDisplayReading& other) const
    {
        return configuration == other.configuration && flapTenths == other.flapTenths &&
            slatTenths == other.slatTenths && targetFlapTenths == other.targetFlapTenths &&
            targetSlatTenths == other.targetSlatTenths && moving == other.moving;
    }
    bool operator!=(const HighLiftDisplayReading& other) const { return !(*this == other); }
};

class EngineDisplayRenderer
{
public:
    static void render(QPainter& painter, const QRectF& viewport, const EngineDisplayParameters& engines,
                       const std::optional<HighLiftDisplayReading>& highLift = std::nullopt);
};
