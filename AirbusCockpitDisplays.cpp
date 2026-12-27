#include "AirbusCockpitDisplays.h"
#include "TextureLoader.h"

#include <QElapsedTimer>
#include <QPainter>
#include <algorithm>
#include <cmath>
#include <utility>

namespace
{
const std::array<QSize, AirbusCockpitDisplays::Count> displaySizes{
    QSize(1024, 1024), QSize(512, 512), QSize(512, 512),
    QSize(ThrottleQuadrantRenderer::Width, ThrottleQuadrantRenderer::Height)};
const std::array<QString, 3> rateKeys{QStringLiteral("PFD"), QStringLiteral("ND"), QStringLiteral("Engine")};
}

AirbusCockpitDisplays::AirbusCockpitDisplays()
{
    _entries[Pfd].hz = 30;
    _entries[Nd].hz = _entries[Engine].hz = 18;
    _entries[Throttle].hz = 60;
}

bool AirbusCockpitDisplays::initialise()
{
    for (int i = 0; i < Count; ++i)
    {
        // The PFD is painted on opaque black. Premultiplied RGBA gives
        // QPainter a faster composition path with the same upload byte order.
        const auto format = i == Pfd ? QImage::Format_RGBA8888_Premultiplied : QImage::Format_RGBA8888;
        if (!allocate(_entries[i], displaySizes[i], format))
        {
            release();
            return false;
        }
    }
    _ready = true;
    invalidate();
    return true;
}

bool AirbusCockpitDisplays::allocate(Entry& entry, QSize size, QImage::Format imageFormat)
{
    QImage image(size, imageFormat);
    auto texture = std::make_unique<QOpenGLTexture>(QOpenGLTexture::Target2D);
    if (image.isNull() || !TextureLoader::allocateRenderTexture(*texture, size.width(), size.height(), QOpenGLTexture::RGBA8_UNorm))
        return false;
    texture->setWrapMode(QOpenGLTexture::ClampToEdge);
    entry.image = std::move(image);
    entry.texture = std::move(texture);
    entry.statistics.size = size;
    entry.interval.reset();
    return true;
}

void AirbusCockpitDisplays::ensureSide(Display display, qreal pixels)
{
    auto& entry = _entries[display];
    if (pixels <= entry.image.width())
        return;
    const int side = pixels <= 1024 ? 1024 : pixels <= 1536 ? 1536 : 2048;
    if (side <= entry.image.width() || side == entry.failedSide)
        return;
    if (!allocate(entry, QSize(side, side), entry.image.format()))
        entry.failedSide = side;
}

void AirbusCockpitDisplays::release()
{
    for (auto& entry : _entries)
    {
        entry.texture.reset();
        entry.image = {};
        entry.statistics = {};
        entry.failedSide = 0;
    }
    invalidate();
    _ready = false;
}

void AirbusCockpitDisplays::invalidate()
{
    for (auto& entry : _entries)
        entry.interval.reset();
}

void AirbusCockpitDisplays::setRefreshRate(Display display, int hz)
{
    auto& entry = _entries[display];
    entry.hz = std::clamp(hz, 5, 60);
    entry.interval.reset();
}

QJsonObject AirbusCockpitDisplays::save() const
{
    QJsonObject settings;
    for (int i = 0; i < static_cast<int>(rateKeys.size()); ++i)
        settings.insert(rateKeys[i], _entries[i].hz);
    return settings;
}

void AirbusCockpitDisplays::restore(const QJsonObject& settings)
{
    for (int i = 0; i < static_cast<int>(rateKeys.size()); ++i)
        setRefreshRate(static_cast<Display>(i), settings.value(rateKeys[i]).toInt(_entries[i].hz));
}

std::array<double, AirbusCockpitDisplays::Count> AirbusCockpitDisplays::refresh(double seconds,
    const PfdParameters& pfd, const NdParameters& nd, const EngineDisplayParameters& engines,
    const std::optional<HighLiftDisplayReading>& highLift, const ThrottleQuadrantParameters& throttle)
{
    std::array<double, Count> timings;
    timings.fill(-1.0);
    const auto redraw = [&](Display display, bool changed, auto paint) {
        auto& entry = _entries[display];
        const auto interval = static_cast<qint64>(std::floor(seconds * entry.hz + 1.0e-6));
        if (entry.interval && (!changed || interval == *entry.interval))
        {
            ++entry.statistics.hits;
            return false;
        }
        ++entry.statistics.misses;
        QElapsedTimer elapsed;
        elapsed.start();
        // PfdRenderer already clears its entire viewport to opaque black.
        if (display != Pfd)
            entry.image.fill(display == Throttle ? QColor(20, 24, 27) : QColor(Qt::black));
        {
            QPainter painter(&entry.image);
            painter.translate(0, entry.image.height());
            painter.scale(1, -1);
            paint(painter, QRectF(entry.image.rect()));
        }
        timings[display] = elapsed.nsecsElapsed() / 1.0e6;
        entry.texture->setData(0, QOpenGLTexture::RGBA, QOpenGLTexture::UInt8, entry.image.constBits());
        entry.interval = interval;
        return true;
    };
    if (redraw(Pfd, !(_pfd == pfd), [&](QPainter& painter, const QRectF& bounds) { PfdRenderer::render(painter, bounds, pfd); }))
        _pfd = pfd;
    if (redraw(Nd, !(_nd == nd), [&](QPainter& painter, const QRectF& bounds) { NavigationDisplayRenderer::render(painter, bounds, nd); }))
        _nd = nd;
    if (redraw(Engine, _engines != engines || _highLift != highLift, [&](QPainter& painter, const QRectF& bounds) {
            EngineDisplayRenderer::render(painter, bounds, engines, highLift);
        }))
    {
        _engines = engines;
        _highLift = highLift;
    }
    if (redraw(Throttle, !(_throttle == throttle), [&](QPainter& painter, const QRectF& bounds) {
            ThrottleQuadrantRenderer::render(painter, bounds, throttle);
        }))
        _throttle = throttle;
    return timings;
}
