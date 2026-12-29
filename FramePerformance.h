#pragma once

#include <QElapsedTimer>
#include <QtGui/qopengl.h>
#include <QSize>
#include <QString>
#include <QStringList>
#include <array>
#include <optional>
#include <utility>
#include <vector>

class FramePerformance
{
public:
    enum Stage {
        Scene, Sky, Environment, ReplayEffects, AircraftPreparation, Reflection, Shadows, Terrain,
        Pavement, Scenery, Aircraft, Vehicles, Ocean, Lighting, Clouds, Particles, GlState,
        Cockpit, InstrumentUpdate, Ui, InstrumentOverlays, SceneRemainder, CockpitComposition, UiRemainder, AerodynamicFlow, StageCount
    };
    using Timings = std::array<std::optional<double>, StageCount>;
    struct Sample
    {
        quint64 id = 0, gpuFrameId = 0;
        double intervalMs = 0, frameCpuMs = 0, physicsCpuMs = 0;
        double meanIntervalMs = 0, p95IntervalMs = 0;
        std::optional<double> frameThreadMs, sceneThreadMs, presentationMs, gpuFrameMs, gpuResultLagMs;
        Timings cpu{}, gpu{};
        QSize framebuffer, sceneViewport, reflectionSize;
        std::array<QSize, 3> shadowSizes{};
        QString camera, airport, settings;
        QStringList aircraftLods;
        std::optional<double> replaySeconds;
        double replaySpeed = 0, pixelRatio = 1;
        bool replayPaused = false;
        int redrawIntervalMs = 0, swapInterval = 0, pendingGpuFrames = 0;
        bool gpuSampleSkipped = false;
        quint64 draws = 0, triangles = 0, visibleMeshes = 0, textures = 0, shaders = 0;
        std::array<std::optional<double>, 3> instrumentCpuMs{}, instrumentFrameMs{};
        std::array<double, 3> instrumentHz{};
        struct InstrumentCache { QSize size; quint64 hits = 0, misses = 0; };
        std::array<InstrumentCache, 3> instrumentCache{};
    };
    using Capture = std::vector<Sample>;

    class Scope
    {
    public:
        Scope(FramePerformance* owner, Stage stage, bool gpu = true);
        ~Scope();
        void finish();
        Scope(const Scope&) = delete;
        Scope& operator=(const Scope&) = delete;
    private:
        FramePerformance* _owner;
        Stage _stage;
        QElapsedTimer _clock;
        int _query = -1;
        std::optional<double> _threadStart;
    };

    static const char* stageName(Stage stage);
    void setGpuEnabled(bool enabled);
    bool detailed() const { return _requested || _capturing || _benchmark; }
    void setBenchmark(bool enabled) { _benchmark = enabled; }
    void resetFrameHistory();
    void beginFrame(double intervalMs);
    void beginGpuFrame();
    void endFrame();
    void presented();
    void release();
    void recordPhysics(double milliseconds) { _sample.physicsCpuMs = milliseconds; }
    void recordView(const QString& camera, QSize framebuffer, QSize viewport, QSize reflection, double pixelRatio,
                    const std::array<QSize, 3>& shadows, int redrawIntervalMs, int swapInterval);
    void recordContext(QString airport, QString settings, std::optional<double> replaySeconds, bool paused, double speed);
    void recordLod(const QString& selection) { if (detailed()) _sample.aircraftLods.push_back(selection); }
    void recordInstrument(int index, double milliseconds);
    void recordInstrumentCache(int index, Sample::InstrumentCache statistics) { _sample.instrumentCache[index] = statistics; }
    void recordDraw(GLenum mode, unsigned int count);
    void recordTexture() { ++_sample.textures; }
    void recordShader() { ++_sample.shaders; }
    quint64 drawCount() const { return _sample.draws; }
    void recordMeshSince(quint64 draws) { _sample.visibleMeshes += _sample.draws > draws; }
    const Sample& sample() const { return _sample; }

    void startCapture();
    void stopCapture() { _capturing = false; }
    void drainCapture() { stopCapture(); _draining = true; }
    bool captureGpuPending() const;
    Capture takeCapture();
    void restoreCapture(Capture capture) { _capture = std::move(capture); }
    bool capturing() const { return _capturing; }
    std::size_t capturedFrames() const { return _capture.size(); }
    bool saveCapture(const QString& path, QString& error) const;
    static bool saveCapture(const Capture& capture, const QString& path, QString& error);

private:
    struct Segment
    {
        std::array<GLuint, 2> queries{};
        Stage stage = StageCount;
    };
    struct QueryFrame
    {
        std::array<Segment, 64> segments;
        int used = 0;
        bool pending = false, incomplete = false;
        quint64 id = 0, viewGeneration = 0;
        qint64 submitMs = 0;
    };
    int beginSegment(Stage stage);
    void endSegment(int segment);
    void recordStage(Stage stage, double milliseconds);
    Sample* captured(quint64 id);

    Sample _sample;
    QElapsedTimer _cpu, _refreshClock, _gpuClock, _paintEnd;
    std::optional<double> _threadStart;
    std::array<int, 3> _refreshCount{};
    std::array<double, 512> _intervals{};
    std::size_t _nextInterval = 0, _intervalCount = 0;
    std::array<std::optional<double>, 3> _lastInstrumentMs{};
    std::array<QueryFrame, 3> _queryFrames;
    QueryFrame* _gpuFrame = nullptr;
    quint64 _viewGeneration = 0, _awaitingPresentation = 0, _nextId = 0;
    qint64 _lastGpuSubmission = -1;
    using ReadTimestamp = void (QT_APIENTRYP)(GLuint, GLenum, GLuint64*);
    using RecordTimestamp = void (QT_APIENTRYP)(GLuint, GLenum);
    ReadTimestamp _readTimestamp = nullptr;
    RecordTimestamp _recordTimestamp = nullptr;
    bool _requested = false, _gpuSupported = true, _capturing = false, _benchmark = false, _draining = false;
    Capture _capture;
};
