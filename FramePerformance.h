#pragma once

#include <QElapsedTimer>
#include <QOpenGLTimerQuery>
#include <array>
#include <optional>

class FramePerformance
{
public:
    struct Sample
    {
        double intervalMs = 0, frameCpuMs = 0, sceneCpuMs = 0, cockpitCpuMs = 0, physicsCpuMs = 0;
        double meanIntervalMs = 0, p95IntervalMs = 0;
        std::array<std::optional<double>, 3> instrumentCpuMs{};
        std::array<double, 3> instrumentHz{};
        struct Gpu { double frameMs, sceneMs, cockpitMs; };
        std::optional<Gpu> gpu;
    };

    enum Timestamp { SceneStart, SceneEnd, CockpitEnd, OverlayStart, OverlayEnd, FrameEnd, Count };
    void setGpuEnabled(bool enabled);
    void resetFrameHistory();
    void beginFrame(double intervalMs);
    void beginGpuFrame();
    void mark(Timestamp timestamp);
    void endFrame();
    void release();
    void recordPhysics(double milliseconds) { _sample.physicsCpuMs = milliseconds; }
    void recordScene(double milliseconds) { _sample.sceneCpuMs = milliseconds; }
    void addCockpit(double milliseconds) { _sample.cockpitCpuMs += milliseconds; }
    void recordInstrument(int index, double milliseconds);
    const Sample& sample() const { return _sample; }

private:
    struct QueryFrame
    {
        std::array<QOpenGLTimerQuery, Count> queries;
        bool pending = false;
    };
    Sample _sample;
    QElapsedTimer _cpu, _refreshClock, _gpuClock;
    std::array<int, 3> _refreshCount{};
    std::array<double, 512> _intervals{};
    std::size_t _nextInterval = 0, _intervalCount = 0;
    std::array<std::optional<double>, 3> _lastInstrumentMs{};
    std::array<QueryFrame, 3> _queryFrames;
    QueryFrame* _gpuFrame = nullptr;
    bool _gpuRequested = false;
    bool _gpuSupported = true;
};
