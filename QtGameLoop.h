#pragma once

#include "Interfaces.h"

#include <QElapsedTimer>
#include <QOpenGLWindow>
#include <QSet>
#include <deque>
#include "SimulationTiming.h"
#include <QTimer>

class QtGameLoop : public QOpenGLWindow, public IScreenMouseInfo
{
public:
    QtGameLoop();

    bool run(const QString& title);
    void resetTimer();
    void setFramePerSecond(float fps);
    void setRunning(bool running);
    bool isRunning() const;
    float frameTime() const;
    void postQuit();
    bool isKeyDown(Qt::Key key) const;

    virtual bool mouseControlNeutral() const { return false; }
    void GetMousePos(int& x, int& y) const override;
    void GetScreenDims(int& w, int& h) const override;
    void GetScreenPos(int& x, int& y) const override;

protected:
    virtual bool onInitialise() = 0;
    virtual void onUnInitialise() = 0;
    virtual void onUpdate() = 0;
    SimulationTiming::Clock _simulationClock{SimulationTiming::config.hz ? SimulationTiming::config.hz : 180};
    qint64 frameNs = 0, frameDurationNs = 0;
    void consumeTimedKeys(qint64 boundary);
    void clearTimedKeys();
    bool timedInput = false;
    virtual void onRender() = 0;
    virtual void onSize(int width, int height);
    virtual void onKeyDown(QKeyEvent* event) = 0;
    virtual bool handleEscape() { return false; }
    virtual bool canClose() { return true; }
    void focusOutEvent(QFocusEvent* event) override;

    QPoint framebufferPoint(const QPointF& point) const;
    qint64 elapsedMilliseconds() const;
    double frameIntervalMilliseconds() const { return _frameIntervalMs; }
    int redrawIntervalMilliseconds() const { return _redrawTimer.interval(); }

private:
    void initializeGL() override;
    void resizeGL(int width, int height) override;
    void paintGL() override;
    void keyPressEvent(QKeyEvent* event) override;
    void keyReleaseEvent(QKeyEvent* event) override;
    bool event(QEvent* event) override;
    void shutDown();

    QTimer _redrawTimer;
    QElapsedTimer _frameClock;
    QElapsedTimer _applicationClock;
    struct KeyChange { qint64 tick; int key; bool down; Qt::KeyboardModifiers mods; };
    std::deque<KeyChange> _changes;
    QSet<int> _pressedKeys;
    float _dt = 0.0f;
    double _frameIntervalMs = 0;
    bool _running = true;
    bool _initialised = false;
};
