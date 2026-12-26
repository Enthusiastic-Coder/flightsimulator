#include "stdafx.h"
#include "QtSimulatorWindow.h"
#include "AerodynamicDiagnosticsWindow.h"

#include <QDir>
#include <QFileInfo>
#include <QJsonDocument>
#include <QOpenGLContext>
#include <QProcess>
#include <QSaveFile>
#include <QSettings>
#include <QSysInfo>
#include <QTextStream>
#include <algorithm>
#include <iterator>
#include <numeric>

namespace
{
using Mode = WorldSystem::CameraMode;
using Profile = FramePerformance;
constexpr int settleMs = 5000, captureMs = 15000, drainLimitMs = 4000;
struct Test { const char* name; Mode camera; bool moving; };
constexpr Test tests[] = {
    {"Cockpit_Paused", Mode::Cockpit, false},
    {"Chase_Paused", Mode::Chase, false},
    {"Fixed_Paused", Mode::FreeLooking, false},
    {"Cockpit_Moving", Mode::Cockpit, true}
};

QString resolution(QSize size)
{
    return QStringLiteral("%1x%2").arg(size.width()).arg(size.height());
}

QString quoted(QString text)
{
    text.replace(QStringLiteral("\""), QStringLiteral("\"\""));
    return QLatin1Char('"') + text + QLatin1Char('"');
}

template<class Write>
QString writeReport(const QString& path, Write write)
{
    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text))
        return file.errorString();
    QTextStream out(&file);
    out.setRealNumberPrecision(10);
    write(out);
    out.flush();
    if (out.status() != QTextStream::Ok)
        return QStringLiteral("Could not write %1").arg(path);
    return file.commit() ? QString() : file.errorString();
}

struct Result
{
    Profile::Capture frames;
    std::array<Profile::Sample::InstrumentCache, 3> cacheStart{};
    double duration = 0;
    bool complete = false, gpuTimedOut = false;
};

template<class Value>
std::optional<double> mean(const Profile::Capture& frames, Value value)
{
    double total = 0;
    std::size_t count = 0;
    for (const auto& frame : frames)
        if (const auto sample = value(frame))
        {
            total += *sample;
            ++count;
        }
    return count ? std::optional<double>(total / count) : std::nullopt;
}

void writeSummary(QTextStream& out, const std::array<Result, std::size(tests)>& results)
{
    out << "test,status,duration_s,frames,gpu_samples,gpu_drain_timed_out,framebuffer,viewport,zoom,"
           "avg_fps,median_frame_ms,p95_frame_ms,p99_frame_ms,mean_frame_wall_ms,mean_frame_gpu_ms,"
           "mean_frame_thread_ms,mean_scene_thread_ms,mean_replay_update_ms,mean_presentation_ms,"
           "mean_gpu_backlog,gpu_samples_skipped,mean_draw_calls,mean_triangles,mean_visible_mesh_instances,"
           "mean_texture_binds,mean_shader_binds";
    for (const char* instrument : {"pfd", "nd", "ewd"})
        out << ',' << instrument << "_renders," << instrument << "_hz," << instrument << "_mean_paint_ms,"
            << instrument << "_cache_hits," << instrument << "_cache_misses";
    for (int stage = 0; stage < Profile::StageCount; ++stage)
    {
        const auto name = Profile::stageName(static_cast<Profile::Stage>(stage));
        out << ',' << name << "_mean_wall_ms," << name << "_mean_gpu_ms";
    }
    out << ",largest_measured_wall_cost,largest_measured_gpu_cost\n";
    for (std::size_t index = 0; index < results.size(); ++index)
    {
        const auto& result = results[index];
        const auto& frames = result.frames;
        if (frames.empty())
            continue;
        const auto& first = frames.front();
        const auto& last = frames.back();
        out << tests[index].name << ',' << (result.complete ? "complete" : "partial") << ',' << result.duration
            << ',' << qulonglong(frames.size()) << ','
            << qlonglong(std::count_if(frames.begin(), frames.end(), [](const auto& f) { return f.gpuFrameId != 0; }))
            << ',' << int(result.gpuTimedOut) << ',' << resolution(first.framebuffer) << ','
            << resolution(first.sceneViewport) << ',' << first.settings.section(QStringLiteral("zoom="), 1, 1).section(';', 0, 0);
        const auto field = [&](std::optional<double> value) {
            out << ',';
            if (value)
                out << *value;
        };
        std::vector<double> intervals;
        for (const auto& frame : frames)
            if (frame.intervalMs > 0)
                intervals.push_back(frame.intervalMs);
        std::sort(intervals.begin(), intervals.end());
        const auto percentile = [&](double p) -> std::optional<double> {
            if (intervals.empty())
                return std::nullopt;
            const double rank = p * (intervals.size() - 1);
            const auto low = static_cast<std::size_t>(rank);
            const auto high = std::min(low + 1, intervals.size() - 1);
            return intervals[low] + (intervals[high] - intervals[low]) * (rank - low);
        };
        const double total = std::accumulate(intervals.begin(), intervals.end(), 0.0);
        field(total > 0 ? std::optional<double>(1000 * intervals.size() / total) : std::nullopt);
        for (double p : {0.50, 0.95, 0.99})
            field(percentile(p));

        const auto scalar = [&](auto member) {
            return mean(frames, [member](const auto& f) { return std::optional<double>(f.*member); });
        };
        field(scalar(&Profile::Sample::frameCpuMs));
        field(scalar(&Profile::Sample::gpuFrameMs));
        field(scalar(&Profile::Sample::frameThreadMs));
        field(scalar(&Profile::Sample::sceneThreadMs));
        field(scalar(&Profile::Sample::physicsCpuMs));
        field(scalar(&Profile::Sample::presentationMs));
        field(scalar(&Profile::Sample::pendingGpuFrames));
        field(double(std::count_if(frames.begin(), frames.end(), [](const auto& f) { return f.gpuSampleSkipped; })));
        field(scalar(&Profile::Sample::draws));
        field(scalar(&Profile::Sample::triangles));
        field(scalar(&Profile::Sample::visibleMeshes));
        field(scalar(&Profile::Sample::textures));
        field(scalar(&Profile::Sample::shaders));
        for (int instrument = 0; instrument < 3; ++instrument)
        {
            const auto paint = [instrument](const auto& f) { return f.instrumentFrameMs[instrument]; };
            const double renders = double(std::count_if(frames.begin(), frames.end(),
                [&](const auto& f) { return paint(f).has_value(); }));
            field(renders);
            field(result.duration > 0 ? std::optional<double>(renders / result.duration) : std::nullopt);
            field(mean(frames, paint));
            const auto& before = result.cacheStart[instrument];
            const auto& after = last.instrumentCache[instrument];
            field(after.size.isValid() && after.hits >= before.hits
                ? std::optional<double>(double(after.hits - before.hits)) : std::nullopt);
            field(after.size.isValid() && after.misses >= before.misses
                ? std::optional<double>(double(after.misses - before.misses)) : std::nullopt);
        }

        auto largestWall = std::pair<double, const char*>{0, ""};
        auto largestGpu = largestWall;
        for (int stage = 0; stage < Profile::StageCount; ++stage)
        {
            const auto wall = mean(frames, [stage](const auto& f) { return f.cpu[stage]; });
            const auto gpu = mean(frames, [stage](const auto& f) { return f.gpu[stage]; });
            field(wall);
            field(gpu);
            if (stage != Profile::Scene && stage != Profile::Cockpit && stage != Profile::Ui)
            {
                const auto name = Profile::stageName(static_cast<Profile::Stage>(stage));
                if (wall && *wall > largestWall.first)
                    largestWall = {*wall, name};
                if (gpu && *gpu > largestGpu.first)
                    largestGpu = {*gpu, name};
            }
        }
        out << ',' << largestWall.second << ',' << largestGpu.second << '\n';
    }
}
}

struct QtSimulatorWindow::PerformanceBenchmark
{
    enum class Phase { Settling, Capturing, Draining };
    PerformanceBenchmark(JSONRigidBody& vehicle, const WorldSystem::ReplayCameraState& view,
                         const std::array<InstrumentOverlay, 3>& instruments)
        : body(vehicle), worldCamera(view), overlays(instruments) {}
    JSONRigidBody& body;
    WorldSystem::ReplayCameraState worldCamera;
    Camera camera;
    CameraView renderCamera;
    std::array<InstrumentOverlay, 3> overlays;
    bool originalPaused = false, originalRunning = false, cancelled = false;
    double start = 0, speed = 1, lightSeconds = 0;
    QSize window, framebuffer;
    qreal pixelRatio = 1;
    QDateTime utc;
    WeatherConditions weather;
    GPSLocation position;
    EnvironmentClouds::Drift cloudDrift;
    QString metadata, reason;
    QStringList errors;
    Phase phase = Phase::Settling;
    std::size_t test = 0;
    QElapsedTimer phaseClock, lastFrame;
    QTimer* watchdog = nullptr;
    Profile::Capture previousCapture;
    std::array<Result, std::size(tests)> results;
};

QString QtSimulatorWindow::startPerformanceBenchmark(const QString& directory)
{
    if (_benchmark || benchmarkPackaging() || _videoCapture || _performance.capturing() ||
        (_aerodynamicWindow && _aerodynamicWindow->isRecording()))
        return tr("Stop the current capture, export or recording first.");
    auto* body = _WorldSystem.focusedRigidBody();
    if (!body || !body->getShowState() || body->getState() != JSONRigidBody::STATE::PLAYBACK ||
        QFileInfo(QString::fromStdString(body->recordingSource())).suffix().compare(QStringLiteral("bin"), Qt::CaseInsensitive))
        return tr("Load a native BIN replay before running the benchmark.");

    auto& recorder = body->getFlightRecorder();
    if (recorder.totalTime() - recorder.timeSoFar() < captureMs / 1000.0)
        return tr("Seek to a point with at least 15 seconds of replay remaining.");
    if (!isExposed() || width() <= 0 || height() <= 0)
        return tr("Keep the simulator window visible during the benchmark.");

    QDir parent(directory);
    if (!QDir().mkpath(parent.absolutePath()))
        return tr("Could not create the benchmark output directory.");
    const auto now = QDateTime::currentDateTimeUtc();
    const auto folderName = QStringLiteral("FlightPerformance_%1")
        .arg(now.toString(QStringLiteral("yyyyMMdd_HHmmss_zzz")));
    if (!parent.mkdir(folderName))
        return tr("Could not create the timestamped benchmark folder.");
    _benchmarkFolder = parent.absoluteFilePath(folderName);
    _benchmarkZip.clear();
    _benchmarkStatus.clear();
    _benchmarkProgress = 0;

    releaseInstrumentOverlays();
    auto session = std::make_shared<PerformanceBenchmark>(*body, _WorldSystem.captureReplayCamera(*body), _instrumentOverlays);
    session->originalPaused = body->playbackPaused();
    session->originalRunning = isRunning();
    session->start = recorder.timeSoFar();
    session->speed = body->playbackSpeed();
    session->camera = _camera;
    session->renderCamera = _renderCameraView;
    for (auto& overlay : _instrumentOverlays)
        if (overlay.visible())
            overlay.toggle();
    session->window = size();
    int width, height;
    GetScreenDims(width, height);
    session->framebuffer = QSize(width, height);
    session->pixelRatio = devicePixelRatio();
    session->position = body->getGPSLocation();
    session->weather = _environment.weather().conditions();
    session->utc = _environment.clock().utc();
    session->lightSeconds = renderSeconds();
    session->cloudDrift = _environmentClouds.drift();
    session->previousCapture = _performance.takeCapture();

    makeCurrent();
    const bool current = context() && QOpenGLContext::currentContext() == context();
    const auto glText = [current](GLenum key) {
        const auto* value = current ? glGetString(key) : nullptr;
        return value ? QString::fromLatin1(reinterpret_cast<const char*>(value)) : QStringLiteral("Unavailable");
    };
    const auto vendor = glText(GL_VENDOR), renderer = glText(GL_RENDERER), version = glText(GL_VERSION);
    if (current)
        doneCurrent();
    QSettings cpu(QStringLiteral("HKEY_LOCAL_MACHINE\\HARDWARE\\DESCRIPTION\\System\\CentralProcessor\\0"), QSettings::NativeFormat);
    QTextStream info(&session->metadata);
    info << "FlightSimulator performance benchmark\n"
         << "Started UTC: " << now.toString(Qt::ISODateWithMs) << '\n'
         << "Git commit at configure: " << FLIGHTSIM_BUILD_COMMIT << '\n'
         << "Build configuration: " << FLIGHTSIM_BUILD_CONFIG << '\n'
         << "OS: " << QSysInfo::prettyProductName() << " (" << QSysInfo::currentCpuArchitecture() << ")\n"
         << "CPU: " << cpu.value(QStringLiteral("ProcessorNameString"), QStringLiteral("Unavailable")).toString().trimmed() << '\n'
         << "GPU / OpenGL renderer: " << renderer << '\n'
         << "OpenGL vendor: " << vendor << '\n' << "OpenGL version: " << version << '\n'
         << "Window (logical): " << resolution(session->window) << '\n'
         << "Framebuffer (pixels): " << resolution(session->framebuffer) << '\n'
         << "Device pixel ratio: " << session->pixelRatio << '\n'
         << "Aircraft: " << QString::fromStdString(body->getName()) << '\n'
         << "Airport: " << (_airport == Airport::LXGB ? "LXGB" : "EGLL") << '\n'
         << "Replay: " << QFileInfo(QString::fromStdString(body->recordingSource())).fileName() << '\n'
         << "Replay start (s): " << session->start << '\n'
         << "Fixed environmental UTC: " << session->utc.toUTC().toString(Qt::ISODateWithMs) << '\n'
         << "Weather visibility (m): " << session->weather.visibilityMetres << '\n'
         << "Weather wind (kt, from degrees): " << session->weather.windKnots << ", " << session->weather.windFrom << '\n'
         << "Redraw interval (ms): " << redrawIntervalMilliseconds() << '\n'
         << "Swap interval: " << format().swapInterval() << '\n'
         << "Wireframe: " << _bUserPolygonLineView << '\n'
         << "Saved environmental settings:\n" << QJsonDocument(_environment.save()).toJson(QJsonDocument::Indented)
         << "Each test settles paused for 5 s, then captures onscreen for 15 s. The moving test starts at 1x.\n"
         << "Other world objects and environmental animation are held at their starting state.\n"
         << "Cockpit and exterior use their normal viewport layouts and the existing zoom of each camera.\n"
         << "GPU samples are asynchronous (up to 10 Hz). Empty fields have no sample. Drain timeout is 4 s.\n";
    for (const auto& layer : session->weather.layers)
        info << "Cloud layer (base m, coverage, thickness m): " << layer.baseMetres << ", "
             << layer.coverage << ", " << layer.thickness << '\n';
    info.flush();

    _benchmark = std::move(session);
    _performance.setBenchmark(true);
    cancelPendingApproachResets();
    releasePlaybackPanel();
    releaseRelativeMouse();
    setRunning(true);
    _benchmark->watchdog = new QTimer(this);
    connect(_benchmark->watchdog, &QTimer::timeout, this, [this] {
        if ((!isExposed() || _benchmark->lastFrame.elapsed() > 8000) && !_benchmark->cancelled)
        {
            _benchmark->reason = tr("The simulator stopped presenting frames.");
            cancelPerformanceBenchmark();
        }
        if (_benchmark && _benchmark->phase == PerformanceBenchmark::Phase::Draining &&
            (!_performance.captureGpuPending() || _benchmark->phaseClock.elapsed() >= drainLimitMs))
            finishBenchmarkCase();
    });
    _benchmark->watchdog->start(100);
    startBenchmarkCase();
    return {};
}

void QtSimulatorWindow::startBenchmarkCase()
{
    auto& session = *_benchmark;
    auto& body = session.body;
    body.setPlaybackPaused(true);
    body.setPlaybackSpeed(1);
    _WorldSystem.restoreReplayCamera(body, session.worldCamera);
    _WorldSystem.selectCamera(tests[session.test].camera);
    _camera = Camera();
    seekPlayback(body, session.start);
    _performance.resetFrameHistory();
    session.phase = PerformanceBenchmark::Phase::Settling;
    session.lastFrame.start();
    session.phaseClock.start();
}

bool QtSimulatorWindow::updateBenchmarkReplay(double dt)
{
    if (!_benchmark)
        return false;
    auto& body = _benchmark->body;
    QElapsedTimer timer;
    timer.start();
    if (body.getFlightRecorder().timeSoFar() < body.getFlightRecorder().totalTime())
        body.onPlayRecording(dt);
    _performance.recordPhysics(timer.nsecsElapsed() / 1.0e6);
    _WorldSystem.updateCameraView();
    _camera.setRemoteViewPtr(_WorldSystem.getCameraView());
    _camera.onUpdate(dt);
    ensureCameraAboveGround();
    return true;
}

void QtSimulatorWindow::benchmarkFramePresented()
{
    if (!_benchmark)
        return;
    auto& session = *_benchmark;
    session.lastFrame.restart();
    if (size() != session.window || _performance.sample().framebuffer != session.framebuffer ||
        devicePixelRatio() != session.pixelRatio)
    {
        if (!session.cancelled)
        {
            session.reason = tr("Window resolution changed during the benchmark.");
            cancelPerformanceBenchmark();
        }
        return;
    }
    const auto elapsed = session.phaseClock.elapsed();
    if (session.phase == PerformanceBenchmark::Phase::Settling && elapsed >= settleMs)
    {
        auto& result = session.results[session.test];
        for (int i = 0; i < 3; ++i)
        {
            const auto stats = instrumentStatistics(static_cast<AirbusCockpitDisplays::Display>(i));
            result.cacheStart[i] = {stats.size, stats.hits, stats.misses};
        }
        _performance.startCapture();
        session.body.setPlaybackPaused(!tests[session.test].moving);
        session.phase = PerformanceBenchmark::Phase::Capturing;
        session.phaseClock.restart();
    }
    else if (session.phase == PerformanceBenchmark::Phase::Capturing && (elapsed >= captureMs || !_performance.capturing()))
    {
        auto& result = session.results[session.test];
        result.duration = elapsed / 1000.0;
        result.complete = elapsed >= captureMs;
        session.body.setPlaybackPaused(true);
        _performance.drainCapture();
        session.phase = PerformanceBenchmark::Phase::Draining;
        session.phaseClock.restart();
    }
}

void QtSimulatorWindow::cancelPerformanceBenchmark()
{
    if (!_benchmark || _benchmark->cancelled)
        return;
    _benchmarkProgress = benchmarkProgress();
    auto& session = *_benchmark;
    session.cancelled = true;
    if (session.reason.isEmpty())
        session.reason = tr("Cancelled.");
    if (session.phase == PerformanceBenchmark::Phase::Settling)
    {
        finishPerformanceBenchmark();
        return;
    }
    if (session.phase == PerformanceBenchmark::Phase::Capturing)
    {
        session.results[session.test].duration = session.phaseClock.elapsed() / 1000.0;
        session.body.setPlaybackPaused(true);
        _performance.drainCapture();
        session.phase = PerformanceBenchmark::Phase::Draining;
        session.phaseClock.restart();
    }
}

void QtSimulatorWindow::finishBenchmarkCase()
{
    auto& session = *_benchmark;
    auto& result = session.results[session.test];
    result.gpuTimedOut = _performance.captureGpuPending();
    result.frames = _performance.takeCapture();
    result.frames.erase(std::remove_if(result.frames.begin(), result.frames.end(), [&](const auto& frame) {
        return frame.framebuffer != session.framebuffer || frame.pixelRatio != session.pixelRatio;
    }), result.frames.end());
    const auto path = QDir(_benchmarkFolder).filePath(QStringLiteral("Performance_%1.csv")
        .arg(QString::fromLatin1(tests[session.test].name)));
    QString error;
    if (!FramePerformance::saveCapture(result.frames, path, error))
        session.errors.append(tr("%1: %2").arg(QFileInfo(path).fileName(), error));
    if (session.cancelled || ++session.test == std::size(tests))
        finishPerformanceBenchmark();
    else
        startBenchmarkCase();
}

void QtSimulatorWindow::finishPerformanceBenchmark()
{
    auto session = std::move(_benchmark);
    session->watchdog->stop();
    session->watchdog->deleteLater();
    _performance.takeCapture();
    _performance.restoreCapture(std::move(session->previousCapture));
    _performance.setBenchmark(false);
    auto& body = session->body;
    seekPlayback(body, session->start);
    _WorldSystem.restoreReplayCamera(body, session->worldCamera);
    _camera = session->camera;
    _camera.setRemoteViewPtr(_WorldSystem.getCameraView());
    _renderCameraView = session->renderCamera;
    _instrumentOverlays = session->overlays;
    _environmentClouds.setDrift(session->cloudDrift);
    _cloudClock.start();
    body.setPlaybackSpeed(session->speed);
    body.setPlaybackPaused(session->originalPaused);
    setRunning(session->originalRunning);

    const QDir folder(_benchmarkFolder);
    const auto summaryError = writeReport(folder.filePath(QStringLiteral("Summary.csv")),
        [&](QTextStream& out) { writeSummary(out, session->results); });
    if (!summaryError.isEmpty())
        session->errors.append(tr("Summary.csv: %1").arg(summaryError));
    const auto infoError = writeReport(folder.filePath(QStringLiteral("BenchmarkInfo.txt")), [&](QTextStream& out) {
        out << session->metadata;
        out << "Outcome: " << (session->cancelled ? session->reason : tr("Completed.")) << '\n';
        for (std::size_t i = 0; i < session->results.size(); ++i)
        {
            const auto& result = session->results[i];
            if (!result.frames.empty())
                out << tests[i].name << " (" << resolution(result.frames.front().sceneViewport) << "): "
                    << result.frames.front().settings << '\n';
            if (result.gpuTimedOut)
                out << tests[i].name << ": GPU drain deadline reached; unavailable timestamps are blank.\n";
        }
        for (const auto& error : session->errors)
            out << "Output error: " << error << '\n';
    });
    if (!infoError.isEmpty())
        session->errors.append(tr("BenchmarkInfo.txt: %1").arg(infoError));
    if (!session->cancelled)
        _benchmarkProgress = 100;
    _benchmarkStatus = session->cancelled ? session->reason : tr("Benchmark finished.");
    if (!session->errors.isEmpty())
        _benchmarkStatus += QLatin1Char(' ') + session->errors.join(QStringLiteral(" | "));

    const auto archive = folder.filePath(QStringLiteral("FlightPerformance.zip"));
    auto* process = new QProcess(this);
    _benchmarkZipProcess = process;
    QProcessEnvironment env = QProcessEnvironment::systemEnvironment();
    env.insert(QStringLiteral("FLIGHTSIM_BENCHMARK_DIR"), QDir::toNativeSeparators(folder.absolutePath()));
    env.insert(QStringLiteral("FLIGHTSIM_BENCHMARK_ZIP"), QDir::toNativeSeparators(archive));
    process->setProcessEnvironment(env);
    const auto finishZip = [this, process, archive](bool ok) {
        if (_benchmarkZipProcess != process)
            return;
        _benchmarkZipProcess = nullptr;
        if (ok && QFileInfo(archive).size() > 0)
        {
            _benchmarkZip = archive;
            _benchmarkStatus += tr(" ZIP ready.");
        }
        else
        {
            const auto error = QString::fromLocal8Bit(process->readAllStandardError()).trimmed();
            _benchmarkStatus += tr(" ZIP failed (%1). Individual files are in the benchmark folder.")
                .arg(error.isEmpty() ? process->errorString() : error);
        }
        process->deleteLater();
    };
    connect(process, &QProcess::finished, this, [finishZip](int code, QProcess::ExitStatus status) {
        finishZip(status == QProcess::NormalExit && code == 0);
    });
    connect(process, &QProcess::errorOccurred, this, [finishZip](QProcess::ProcessError error) {
        if (error == QProcess::FailedToStart)
            finishZip(false);
    });
    process->start(QStringLiteral("powershell.exe"), {QStringLiteral("-NoProfile"), QStringLiteral("-NonInteractive"),
        QStringLiteral("-Command"), QStringLiteral(
            "$ErrorActionPreference='Stop'; $reports = @(Get-ChildItem -LiteralPath $env:FLIGHTSIM_BENCHMARK_DIR -File | "
            "Where-Object { $_.Extension -eq '.csv' -or $_.Name -eq 'BenchmarkInfo.txt' }); "
            "Compress-Archive -LiteralPath $reports.FullName -DestinationPath $env:FLIGHTSIM_BENCHMARK_ZIP")});
    QTimer::singleShot(30000, process, [process] {
        if (process->state() != QProcess::NotRunning)
            process->kill();
    });
}

int QtSimulatorWindow::benchmarkProgress() const
{
    if (!_benchmark)
        return _benchmarkProgress;
    const auto& session = *_benchmark;
    int elapsed = settleMs + captureMs;
    if (session.phase != PerformanceBenchmark::Phase::Draining)
        elapsed = (session.phase == PerformanceBenchmark::Phase::Capturing ? settleMs : 0)
            + int(std::min<qint64>(session.phaseClock.elapsed(), session.phase == PerformanceBenchmark::Phase::Settling ? settleMs : captureMs));
    const int total = settleMs + captureMs;
    return (int(session.test) * total + elapsed) * 100 / (int(std::size(tests)) * total);
}

QString QtSimulatorWindow::benchmarkStatus() const
{
    if (!_benchmark)
        return _benchmarkStatus + (benchmarkPackaging() ? tr(" Packaging ZIP…") : QString());
    const auto& session = *_benchmark;
    const auto phase = session.phase == PerformanceBenchmark::Phase::Settling ? tr("Settling")
        : session.phase == PerformanceBenchmark::Phase::Capturing ? tr("Capturing") : tr("Collecting GPU results");
    return tr("%1 of %2 · %3 · %4").arg(session.test + 1).arg(std::size(tests))
        .arg(QString::fromLatin1(tests[session.test].name), phase);
}

QDateTime QtSimulatorWindow::renderEnvironmentUtc() const
{
    return _benchmark ? _benchmark->utc : _environment.clock().utc();
}

WeatherConditions QtSimulatorWindow::renderWeather() const
{
    if (_benchmark)
        return _benchmark->weather;
    return _videoCapture ? _videoCapture->weather : _environment.weather().conditions();
}

double QtSimulatorWindow::runwayLightSeconds() const
{
    return _benchmark ? _benchmark->lightSeconds : renderSeconds();
}

GPSLocation QtSimulatorWindow::environmentalReference(const GPSLocation& current) const
{
    return _benchmark ? _benchmark->position : current;
}
