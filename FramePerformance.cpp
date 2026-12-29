#include "FramePerformance.h"

#include <QOpenGLContext>
#include <QOpenGLExtraFunctions>
#include <QSaveFile>
#include <QTextStream>
#include <algorithm>
#include <numeric>
#include <utility>
#ifdef Q_OS_WIN
#include <qt_windows.h>
#endif

namespace
{
constexpr std::size_t maxSavedFrames = 6000;

std::optional<double> threadMilliseconds()
{
#ifdef Q_OS_WIN
    FILETIME creation{}, exit{}, kernel{}, user{};
    if (GetThreadTimes(GetCurrentThread(), &creation, &exit, &kernel, &user))
    {
        const auto ticks = [](const FILETIME& time) {
            return (quint64(time.dwHighDateTime) << 32) | time.dwLowDateTime;
        };
        return (ticks(kernel) + ticks(user)) / 10000.0;
    }
#endif
    return std::nullopt;
}

void deriveExclusiveTimings(FramePerformance::Timings& times)
{
    using P = FramePerformance;
    const auto subtract = [&](P::Stage parent, P::Stage start, P::Stage end, P::Stage remainder) {
        if (!times[parent])
            return;
        double classified = 0;
        for (int stage = start; stage <= end; ++stage)
            classified += times[stage].value_or(0.0);
        times[remainder] = std::max(0.0, *times[parent] - classified);
    };
    subtract(P::Scene, P::Sky, P::GlState, P::SceneRemainder);
    if (times[P::SceneRemainder] && times[P::AerodynamicFlow])
        times[P::SceneRemainder] = std::max(0.,*times[P::SceneRemainder]-*times[P::AerodynamicFlow]);
    subtract(P::Cockpit, P::InstrumentUpdate, P::InstrumentUpdate, P::CockpitComposition);
    subtract(P::Ui, P::InstrumentOverlays, P::InstrumentOverlays, P::UiRemainder);
}

QString sizeText(QSize size)
{
    return size.isValid() ? QStringLiteral("%1x%2").arg(size.width()).arg(size.height()) : QString();
}

QString csvText(QString value)
{
    value.replace(QStringLiteral("\""), QStringLiteral("\"\""));
    return QLatin1Char('"') + value + QLatin1Char('"');
}
}

const char* FramePerformance::stageName(Stage stage)
{
    static constexpr std::array<const char*, StageCount> names{
        "scene_inclusive", "sky_atmosphere", "environment_setup", "replay_effects_update",
        "aircraft_lod_prepare", "ocean_reflection", "shadow_depth", "terrain", "runways_taxiways",
        "static_airport_scenery", "aircraft_exteriors", "other_vehicles", "main_ocean",
        "runway_aircraft_lights", "clouds", "particles_decals", "scene_gl_state",
        "cockpit_inclusive", "instrument_updates", "ui_inclusive", "instrument_overlays", "scene_unclassified",
        "cockpit_composition_exclusive", "ui_without_overlay_quads", "aerodynamic_flow"
    };
    return names[stage];
}

FramePerformance::Scope::Scope(FramePerformance* owner, Stage stage, bool gpu)
    : _owner(owner && owner->detailed() ? owner : nullptr), _stage(stage)
{
    if (!_owner)
        return;
    if (gpu)
        _query = _owner->beginSegment(stage);
    if (stage == Scene)
        _threadStart = threadMilliseconds();
    _clock.start();
}

FramePerformance::Scope::~Scope()
{
    finish();
}

void FramePerformance::Scope::finish()
{
    if (!_owner)
        return;
    _owner->recordStage(_stage, _clock.nsecsElapsed() / 1.0e6);
    if (_threadStart)
        if (const auto threadEnd = threadMilliseconds())
            _owner->_sample.sceneThreadMs = std::max(0.0, *threadEnd - *_threadStart);
    _owner->endSegment(_query);
    _owner = nullptr;
}

void FramePerformance::recordStage(Stage stage, double milliseconds)
{
    _sample.cpu[stage] = _sample.cpu[stage].value_or(0.0) + milliseconds;
}

void FramePerformance::setGpuEnabled(bool enabled)
{
    _requested = enabled;
    if (!detailed())
        resetFrameHistory();
}

void FramePerformance::resetFrameHistory()
{
    _nextInterval = _intervalCount = 0;
    _sample.meanIntervalMs = _sample.p95IntervalMs = 0;
    _sample.gpu = {};
    _sample.gpuFrameMs.reset();
    _sample.gpuResultLagMs.reset();
    _sample.gpuFrameId = 0;
    ++_viewGeneration;
}

void FramePerformance::beginFrame(double intervalMs)
{
    _awaitingPresentation = 0;
    ++_nextId;
    _sample.id = _nextId;
    _sample.intervalMs = intervalMs;
    if (intervalMs > 0.0)
    {
        _intervals[_nextInterval] = intervalMs;
        _nextInterval = (_nextInterval + 1) % _intervals.size();
        _intervalCount = std::min(_intervalCount + 1, _intervals.size());
    }
    _sample.cpu = {};
    _sample.instrumentFrameMs = {};
    _sample.instrumentCache = {};
    _sample.physicsCpuMs = 0;
    _sample.draws = _sample.triangles = _sample.textures = _sample.shaders = _sample.visibleMeshes = 0;
    _sample.aircraftLods.clear();
    _sample.sceneThreadMs.reset();
    _sample.frameThreadMs.reset();
    _sample.presentationMs.reset();
    _sample.gpuSampleSkipped = false;
    _threadStart = detailed() ? threadMilliseconds() : std::nullopt;
    if (!_refreshClock.isValid())
        _refreshClock.start();
    _cpu.start();
}

void FramePerformance::beginGpuFrame()
{
    if ((!detailed() && !_draining) || !_gpuSupported)
        return;
    auto* context = QOpenGLContext::currentContext();
    if (!context)
        return;
    if (!_readTimestamp)
    {
        if (!context->isOpenGLES() && (context->format().version() >= std::pair<int, int>(3, 3) ||
            context->hasExtension(QByteArrayLiteral("GL_ARB_timer_query"))))
        {
            _readTimestamp = reinterpret_cast<ReadTimestamp>(context->getProcAddress("glGetQueryObjectui64v"));
            _recordTimestamp = reinterpret_cast<RecordTimestamp>(context->getProcAddress("glQueryCounter"));
        }
        if (!_readTimestamp || !_recordTimestamp)
        {
            _gpuSupported = false;
            return;
        }
    }
    auto* gl = context->extraFunctions();
    const auto available = [gl](GLuint query) {
        GLuint ready = GL_FALSE;
        gl->glGetQueryObjectuiv(query, GL_QUERY_RESULT_AVAILABLE, &ready);
        return ready == GL_TRUE;
    };
    const auto now = _gpuClock.isValid() ? _gpuClock.elapsed() : 0;
    _sample.pendingGpuFrames = 0;
    for (auto& frame : _queryFrames)
    {
        if (!frame.pending)
            continue;
        // The frame-end marker is submitted last. Check each result before reading it.
        const auto ready = [&] {
            if (!available(frame.segments[0].queries[1]))
                return false;
            for (int i = 0; i < frame.used; ++i)
                if (!available(frame.segments[i].queries[0]) || !available(frame.segments[i].queries[1]))
                    return false;
            return true;
        };
        if (!ready())
        {
            ++_sample.pendingGpuFrames;
            continue;
        }
        frame.pending = false;
        if (frame.incomplete)
            continue;
        Timings times{};
        double total = 0;
        for (int i = 0; i < frame.used; ++i)
        {
            const auto& segment = frame.segments[i];
            GLuint64 start = 0, end = 0;
            _readTimestamp(segment.queries[0], GL_QUERY_RESULT, &start);
            _readTimestamp(segment.queries[1], GL_QUERY_RESULT, &end);
            const double ms = end >= start ? (end - start) / 1.0e6 : 0.0;
            if (segment.stage == StageCount)
                total = ms;
            else
                times[segment.stage] = times[segment.stage].value_or(0.0) + ms;
        }
        deriveExclusiveTimings(times);
        const auto apply = [&](Sample& sample) {
            sample.gpu = times;
            sample.gpuFrameMs = total;
            sample.gpuFrameId = frame.id;
            sample.gpuResultLagMs = double(now - frame.submitMs);
        };
        if (frame.viewGeneration == _viewGeneration && frame.id > _sample.gpuFrameId)
            apply(_sample);
        if (auto* stored = captured(frame.id))
            apply(*stored);
    }
    if (!_gpuClock.isValid())
        _gpuClock.start();
    if (_draining || !_gpuSupported)
        return;
    // CPU and counters are per-frame. Sample GPU work at about 10 Hz.
    if (_lastGpuSubmission >= 0 && now - _lastGpuSubmission < 100)
        return;
    for (auto& frame : _queryFrames)
    {
        if (frame.pending)
            continue;
        frame.used = 0;
        frame.incomplete = false;
        frame.id = _sample.id;
        frame.viewGeneration = _viewGeneration;
        _gpuFrame = &frame;
        if (beginSegment(StageCount) < 0)
        {
            _gpuFrame = nullptr;
            _sample.gpuSampleSkipped = true;
            return;
        }
        _lastGpuSubmission = now;
        return;
    }
    _sample.gpuSampleSkipped = true;
}

int FramePerformance::beginSegment(Stage stage)
{
    if (!_gpuFrame || _gpuFrame->incomplete)
        return -1;
    auto& frame = *_gpuFrame;
    if (frame.used == int(frame.segments.size()))
    {
        frame.incomplete = _sample.gpuSampleSkipped = true;
        return -1;
    }
    auto& segment = frame.segments[frame.used];
    if (!segment.queries[0])
        QOpenGLContext::currentContext()->extraFunctions()->glGenQueries(2, segment.queries.data());
    if (!segment.queries[0] || !segment.queries[1])
    {
        frame.incomplete = _sample.gpuSampleSkipped = true;
        _gpuSupported = false;
        return -1;
    }
    segment.stage = stage;
    _recordTimestamp(segment.queries[0], GL_TIMESTAMP);
    return frame.used++;
}

void FramePerformance::endSegment(int segment)
{
    if (_gpuFrame && segment >= 0)
        _recordTimestamp(_gpuFrame->segments[segment].queries[1], GL_TIMESTAMP);
}

void FramePerformance::endFrame()
{
    if (_gpuFrame)
    {
        endSegment(0);
        _gpuFrame->submitMs = _gpuClock.elapsed();
        _gpuFrame->pending = true;
        _gpuFrame = nullptr;
    }
    _sample.frameCpuMs = _cpu.nsecsElapsed() / 1.0e6;
    if (_threadStart)
        if (const auto threadEnd = threadMilliseconds())
            _sample.frameThreadMs = std::max(0.0, *threadEnd - *_threadStart);
    deriveExclusiveTimings(_sample.cpu);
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
    if (_capturing)
    {
        _capture.push_back(_sample);
        auto& frame = _capture.back();
        frame.gpu = {};
        frame.gpuFrameMs.reset();
        frame.gpuResultLagMs.reset();
        frame.gpuFrameId = 0;
        if (_capture.size() >= maxSavedFrames)
            stopCapture();
    }
    if (detailed() || captured(_sample.id))
    {
        _awaitingPresentation = _sample.id;
        _paintEnd.start();
    }
}

void FramePerformance::presented()
{
    if (!_awaitingPresentation)
        return;
    _sample.presentationMs = _paintEnd.nsecsElapsed() / 1.0e6;
    if (auto* frame = captured(_awaitingPresentation))
        frame->presentationMs = _sample.presentationMs;
    _awaitingPresentation = 0;
}

void FramePerformance::recordInstrument(int index, double milliseconds)
{
    if (milliseconds >= 0)
    {
        ++_refreshCount[index];
        _lastInstrumentMs[index] = milliseconds;
        _sample.instrumentFrameMs[index] = milliseconds;
    }
}

void FramePerformance::recordView(const QString& camera, QSize framebuffer, QSize viewport, QSize reflection, double pixelRatio,
                                  const std::array<QSize, 3>& shadows, int redrawIntervalMs, int swapInterval)
{
    if (_sample.camera != camera || _sample.framebuffer != framebuffer || _sample.sceneViewport != viewport ||
        _sample.reflectionSize != reflection || _sample.shadowSizes != shadows)
        resetFrameHistory();
    _sample.camera = camera;
    _sample.framebuffer = framebuffer;
    _sample.sceneViewport = viewport;
    _sample.reflectionSize = reflection;
    _sample.pixelRatio = pixelRatio;
    _sample.shadowSizes = shadows;
    _sample.redrawIntervalMs = redrawIntervalMs;
    _sample.swapInterval = swapInterval;
}

void FramePerformance::recordContext(QString airport, QString settings, std::optional<double> seconds, bool paused, double speed)
{
    _sample.airport = std::move(airport);
    _sample.settings = std::move(settings);
    _sample.replaySeconds = seconds;
    _sample.replayPaused = paused;
    _sample.replaySpeed = speed;
}

void FramePerformance::recordDraw(GLenum mode, unsigned int count)
{
    ++_sample.draws;
    switch (mode)
    {
    case GL_TRIANGLES: _sample.triangles += count / 3; break;
    case GL_TRIANGLE_STRIP:
    case GL_TRIANGLE_FAN: _sample.triangles += count >= 3 ? count - 2 : 0; break;
    case GL_QUADS: _sample.triangles += (count / 4) * 2; break;
    case GL_QUAD_STRIP: _sample.triangles += count >= 4 ? (count / 2 - 1) * 2 : 0; break;
    }
}

void FramePerformance::release()
{
    _gpuFrame = nullptr;
    auto* context = QOpenGLContext::currentContext();
    auto* gl = context ? context->extraFunctions() : nullptr;
    for (auto& frame : _queryFrames)
    {
        for (auto& segment : frame.segments)
        {
            if (gl && (segment.queries[0] || segment.queries[1]))
                gl->glDeleteQueries(2, segment.queries.data());
            segment.queries = {};
        }
        frame.pending = false;
    }
    _gpuSupported = true;
    _readTimestamp = nullptr;
    _recordTimestamp = nullptr;
    _gpuClock.invalidate();
    _lastGpuSubmission = -1;
    resetFrameHistory();
}

void FramePerformance::startCapture()
{
    _capture.clear();
    _capture.reserve(maxSavedFrames);
    _capturing = true;
}

bool FramePerformance::captureGpuPending() const
{
    if (_capture.empty())
        return false;
    return std::any_of(_queryFrames.begin(), _queryFrames.end(), [&](const QueryFrame& frame) {
        return frame.pending && !frame.incomplete && frame.id >= _capture.front().id && frame.id <= _capture.back().id;
    });
}

FramePerformance::Capture FramePerformance::takeCapture()
{
    _capturing = _draining = false;
    return std::exchange(_capture, Capture{});
}

FramePerformance::Sample* FramePerformance::captured(quint64 id)
{
    if (_capture.empty() || id < _capture.front().id || id > _capture.back().id)
        return nullptr;
    const auto offset = id - _capture.front().id;
    if (offset < _capture.size() && _capture[offset].id == id)
        return &_capture[offset];
    const auto it = std::lower_bound(_capture.begin(), _capture.end(), id,
                                      [](const Sample& frame, quint64 value) { return frame.id < value; });
    return it != _capture.end() && it->id == id ? &*it : nullptr;
}

bool FramePerformance::saveCapture(const QString& path, QString& error) const
{
    return saveCapture(_capture, path, error);
}

bool FramePerformance::saveCapture(const Capture& capture, const QString& path, QString& error)
{
    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text))
    {
        error = file.errorString();
        return false;
    }
    QTextStream out(&file);
    out.setRealNumberPrecision(10);
    out << "row,frame,camera,airport,framebuffer,viewport,dpr,shadow_near,shadow_middle,shadow_far,reflection,"
           "redraw_ms,swap_interval,replay_s,replay_paused,replay_speed,settings,active_aircraft_lods,gpu_frame";
    const auto metricNames = QStringList{
        "interval_ms", "frame_wall_ms", "frame_thread_ms", "scene_thread_ms", "physics_wall_ms",
        "paint_end_to_swapped_ms", "frame_gpu_ms", "gpu_result_lag_ms", "gpu_pending", "gpu_sample_skipped",
        "tracked_draw_calls", "submitted_triangles", "main_visible_mesh_instances", "tracked_texture_binds", "tracked_shader_binds",
        "pfd_paint_ms", "nd_paint_ms", "ewd_paint_ms",
        "pfd_cache_hits", "pfd_cache_misses", "pfd_width", "pfd_height",
        "nd_cache_hits", "nd_cache_misses", "nd_width", "nd_height",
        "ewd_cache_hits", "ewd_cache_misses", "ewd_width", "ewd_height"
    };
    for (const auto& name : metricNames)
        out << ',' << name;
    for (int stage = 0; stage < StageCount; ++stage)
        out << ',' << stageName(Stage(stage)) << "_wall_ms," << stageName(Stage(stage)) << "_gpu_ms";
    out << '\n';

    std::vector<std::vector<double>> columns(metricNames.size() + 2 * StageCount);
    for (const auto& frame : capture)
    {
        out << "frame," << frame.id << ',' << csvText(frame.camera) << ',' << csvText(frame.airport)
            << ',' << sizeText(frame.framebuffer) << ',' << sizeText(frame.sceneViewport) << ',' << frame.pixelRatio;
        for (const auto& size : frame.shadowSizes)
            out << ',' << sizeText(size);
        out << ',' << sizeText(frame.reflectionSize) << ',' << frame.redrawIntervalMs << ',' << frame.swapInterval << ',';
        if (frame.replaySeconds)
            out << *frame.replaySeconds << ',' << int(frame.replayPaused) << ',' << frame.replaySpeed;
        else
            out << ",,";
        out << ',' << csvText(frame.settings) << ',' << csvText(frame.aircraftLods.join(QStringLiteral("; "))) << ',';
        if (frame.gpuFrameId)
            out << frame.gpuFrameId;

        std::size_t column = 0;
        const auto metric = [&](std::optional<double> value) {
            out << ',';
            if (value)
            {
                out << *value;
                columns[column].push_back(*value);
            }
            ++column;
        };
        for (const auto value : {std::optional<double>(frame.intervalMs), std::optional<double>(frame.frameCpuMs),
                                 frame.frameThreadMs, frame.sceneThreadMs, std::optional<double>(frame.physicsCpuMs),
                                 frame.presentationMs, frame.gpuFrameMs, frame.gpuResultLagMs})
            metric(value);
        for (auto value : {quint64(frame.pendingGpuFrames), quint64(frame.gpuSampleSkipped), frame.draws,
                           frame.triangles, frame.visibleMeshes, frame.textures, frame.shaders})
            metric(double(value));
        for (auto value : frame.instrumentFrameMs)
            metric(value);
        for (const auto& cache : frame.instrumentCache)
        {
            metric(cache.size.isValid() ? std::optional<double>(cache.hits) : std::nullopt);
            metric(cache.size.isValid() ? std::optional<double>(cache.misses) : std::nullopt);
            metric(cache.size.isValid() ? std::optional<double>(cache.size.width()) : std::nullopt);
            metric(cache.size.isValid() ? std::optional<double>(cache.size.height()) : std::nullopt);
        }
        for (int stage = 0; stage < StageCount; ++stage)
        {
            metric(frame.cpu[stage]);
            metric(frame.gpu[stage]);
        }
        out << '\n';
    }
    for (auto& values : columns)
        std::sort(values.begin(), values.end());
    for (int stat = 0; stat < 5; ++stat)
    {
        static const char* names[] = {"samples", "min", "mean", "p95", "max"};
        out << names[stat] << QString(18, QLatin1Char(','));
        for (const auto& values : columns)
        {
            out << ',';
            if (stat == 0)
                out << qulonglong(values.size());
            else if (!values.empty())
            {
                if (stat == 1) out << values.front();
                if (stat == 2) out << std::accumulate(values.begin(), values.end(), 0.0) / values.size();
                if (stat == 3) out << values[(values.size() * 95 + 99) / 100 - 1];
                if (stat == 4) out << values.back();
            }
        }
        out << '\n';
    }
    out.flush();
    if (out.status() == QTextStream::Ok && file.commit())
        return true;
    error = file.errorString();
    return false;
}
