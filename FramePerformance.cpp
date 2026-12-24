#include "FramePerformance.h"

#include <QOpenGLContext>
#include <algorithm>
#include <numeric>
#include <utility>

void FramePerformance::setGpuEnabled(bool enabled)
{
    _gpuRequested = enabled;
    if (!enabled)
        _sample.gpu.reset();
}

void FramePerformance::resetFrameHistory()
{
    _nextInterval = _intervalCount = 0;
    _sample.meanIntervalMs = _sample.p95IntervalMs = 0;
    _sample.gpu.reset();
    ++_viewGeneration;
}

void FramePerformance::beginFrame(double intervalMs)
{
    _sample.intervalMs = intervalMs;
    if (intervalMs > 0.0)
    {
        _intervals[_nextInterval] = intervalMs;
        _nextInterval = (_nextInterval + 1) % _intervals.size();
        _intervalCount = std::min(_intervalCount + 1, _intervals.size());
    }
    _sample.physicsCpuMs = _sample.sceneCpuMs = _sample.cockpitCpuMs = 0;
    _sample.shadowCpuMs = _sample.reflectionCpuMs = _sample.uiCpuMs = 0;
    if (!_refreshClock.isValid())
        _refreshClock.start();
    _cpu.start();
}

void FramePerformance::beginGpuFrame()
{
    if (!_gpuRequested || !_gpuSupported)
        return;
    const auto* context = QOpenGLContext::currentContext();
    if (!context || context->isOpenGLES() ||
        (context->format().version() < std::pair<int, int>(3, 3) && !context->hasExtension(QByteArrayLiteral("GL_ARB_timer_query"))))
    {
        _gpuSupported = false;
        return;
    }
    for (auto& frame : _queryFrames)
    {
        if (!frame.pending || !std::all_of(frame.queries.begin(), frame.queries.end(),
                                           [](const auto& query) { return query.isResultAvailable(); }))
            continue;
        frame.pending = false;
        if (frame.viewGeneration != _viewGeneration)
            continue;
        const auto duration = [&](Timestamp begin, Timestamp end) {
            // Read only completed timestamps. Query exhaustion skips a sample.
            return (frame.queries[end].waitForResult() - frame.queries[begin].waitForResult()) / 1.0e6;
        };
        _sample.gpu = Sample::Gpu{duration(SceneStart, FrameEnd), duration(SceneStart, SceneEnd),
                                 duration(SceneEnd, CockpitEnd) + duration(OverlayStart, OverlayEnd),
                                 duration(ReflectionStart, ReflectionEnd), duration(ReflectionEnd, ShadowEnd)};
    }
    if (_gpuClock.isValid() && _gpuClock.elapsed() < 100)
        return;
    for (auto& frame : _queryFrames)
    {
        if (frame.pending)
            continue;
        for (auto& query : frame.queries)
        {
            if (!query.isCreated() && !query.create())
            {
                release();
                _gpuSupported = false;
                return;
            }
        }
        _gpuFrame = &frame;
        frame.viewGeneration = _viewGeneration;
        _gpuClock.start();
        mark(SceneStart);
        break;
    }
}

void FramePerformance::mark(Timestamp timestamp)
{
    if (_gpuFrame)
        _gpuFrame->queries[timestamp].recordTimestamp();
}

void FramePerformance::endFrame()
{
    if (_gpuFrame)
    {
        mark(FrameEnd);
        _gpuFrame->pending = true;
        _gpuFrame = nullptr;
    }
    _sample.frameCpuMs = _cpu.nsecsElapsed() / 1.0e6;
    const auto elapsed = _refreshClock.elapsed();
    if (elapsed >= 1000)
    {
        if (_intervalCount > 0)
        {
            auto intervals = _intervals;
            const auto end = intervals.begin() + _intervalCount;
            _sample.meanIntervalMs = std::accumulate(intervals.begin(), end, 0.0) / _intervalCount;
            const auto percentile = intervals.begin() + (_intervalCount * 95 + 99) / 100 - 1;
            std::nth_element(intervals.begin(), percentile, end);
            _sample.p95IntervalMs = *percentile;
        }
        for (int i = 0; i < 3; ++i)
        {
            _sample.instrumentHz[i] = _refreshCount[i] * 1000.0 / elapsed;
            _sample.instrumentCpuMs[i] = _lastInstrumentMs[i];
        }
        _refreshCount = {};
        _lastInstrumentMs = {};
        _refreshClock.restart();
    }
}

void FramePerformance::recordInstrument(int index, double milliseconds)
{
    if (milliseconds >= 0)
    {
        ++_refreshCount[index];
        _lastInstrumentMs[index] = milliseconds;
    }
}

void FramePerformance::recordView(const QString& camera, QSize framebuffer, QSize viewport, QSize reflection, double pixelRatio,
                                  int shadowPasses, int redrawIntervalMs, int swapInterval)
{
    if (_sample.camera != camera || _sample.framebuffer != framebuffer || _sample.sceneViewport != viewport ||
        _sample.reflectionSize != reflection || _sample.shadowPasses != shadowPasses)
        resetFrameHistory();
    _sample.camera = camera;
    _sample.framebuffer = framebuffer;
    _sample.sceneViewport = viewport;
    _sample.reflectionSize = reflection;
    _sample.pixelRatio = pixelRatio;
    _sample.shadowPasses = shadowPasses;
    _sample.redrawIntervalMs = redrawIntervalMs;
    _sample.swapInterval = swapInterval;
}

void FramePerformance::release()
{
    _gpuFrame = nullptr;
    for (auto& frame : _queryFrames)
    {
        for (auto& query : frame.queries)
            query.destroy();
        frame.pending = false;
    }
    _gpuSupported = true;
    _gpuClock.invalidate();
    _sample.gpu.reset();
}
