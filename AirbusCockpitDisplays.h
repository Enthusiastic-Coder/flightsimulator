#pragma once

#include "EngineDisplayRenderer.h"
#include "NavigationDisplayRenderer.h"
#include "PfdRenderer.h"
#include "ThrottleQuadrantRenderer.h"

#include <QImage>
#include <QJsonObject>
#include <QOpenGLTexture>
#include <array>
#include <memory>

class AirbusCockpitDisplays
{
public:
    enum Display { Pfd, Nd, Engine, Throttle, Count };
    struct Statistics { QSize size; quint64 hits = 0, misses = 0; };
    AirbusCockpitDisplays();
    bool initialise();
    void release();
    void invalidate();
    bool ready() const { return _ready; }
    QOpenGLTexture& texture(Display display) { return *_entries[display].texture; }
    void ensureSide(Display display, qreal pixels);
    int refreshRate(Display display) const { return _entries[display].hz; }
    Statistics statistics(Display display) const { return _entries[display].statistics; }
    void setRefreshRate(Display display, int hz);
    QJsonObject save() const;
    void restore(const QJsonObject& settings);
    // A negative time means that the display reused its previous texture.
    std::array<double, Count> refresh(double seconds, const PfdParameters& pfd, const NdParameters& nd,
        const EngineDisplayParameters& engines, const std::optional<HighLiftDisplayReading>& highLift,
        const ThrottleQuadrantParameters& throttle);

private:
    struct Entry
    {
        std::unique_ptr<QOpenGLTexture> texture;
        QImage image;
        std::optional<qint64> interval;
        int hz = 0;
        Statistics statistics;
        int failedSide = 0;
    };
    static bool allocate(Entry& entry, QSize size, QImage::Format imageFormat);
    std::array<Entry, Count> _entries;
    PfdParameters _pfd;
    NdParameters _nd;
    EngineDisplayParameters _engines;
    std::optional<HighLiftDisplayReading> _highLift;
    ThrottleQuadrantParameters _throttle;
    bool _ready = false;
};
