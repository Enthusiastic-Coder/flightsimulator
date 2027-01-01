#include "stdafx.h"
#include "QtGameLoop.h"
#include "QtKeyState.h"

#include <QCoreApplication>
#include <QCursor>
#include <QGuiApplication>
#include <QKeyEvent>
#include <QOpenGLContext>
#include <QScreen>
#include <QSurfaceFormat>
#include <QtLogging>

bool simulatorKeyDown(Qt::Key key)
{
    auto* window = dynamic_cast<QtGameLoop*>(QGuiApplication::focusWindow());
    return window && window->isKeyDown(key);
}

QtGameLoop::QtGameLoop()
{
    QSurfaceFormat surfaceFormat;
    surfaceFormat.setRenderableType(QSurfaceFormat::OpenGL);
    surfaceFormat.setDepthBufferSize(24);
    surfaceFormat.setStencilBufferSize(8);
    surfaceFormat.setSwapInterval(1);
    setFormat(surfaceFormat);

    _redrawTimer.setTimerType(Qt::PreciseTimer);
    connect(&_redrawTimer, &QTimer::timeout, this, [this] { update(); });
    setFramePerSecond(30.0f);
}

bool QtGameLoop::run(const QString& title)
{
    setTitle(title);
    _applicationClock.start();
#ifdef _DEBUG
    const QSize screenSize = screen()->availableGeometry().size();
    resize(screenSize / 2);
    show();
#else
    showFullScreen();
#endif
    const int result = QCoreApplication::exec();
    shutDown();
    return result == 0;
}

void QtGameLoop::initializeGL()
{
    _initialised = onInitialise();
    if (!_initialised)
    {
        postQuit();
        return;
    }
    resetTimer();
    if (_running)
        _redrawTimer.start();
}

void QtGameLoop::resizeGL(int, int)
{
    int w, h;
    GetScreenDims(w, h);
    if (_initialised && w > 0 && h > 0)
        onSize(w, h);
}

void QtGameLoop::paintGL()
{
    if (!_initialised || width() <= 0 || height() <= 0)
        return;

    const qint64 now = _frameClock.nsecsElapsed();
    const qint64 elapsed = SimulationTiming::config.mode ? now-frameNs : now;
    if(SimulationTiming::config.mode)frameNs=now;
    else _frameClock.restart();
    frameDurationNs=elapsed;
    _frameIntervalMs = elapsed / 1.0e6;
    _dt = _running ? static_cast<float>(elapsed / 1.0e9) : 0.0f;
    onUpdate();
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    onRender();
}

void QtGameLoop::onSize(int width, int height)
{
    glViewport(0, 0, width, height);
}

void QtGameLoop::resetTimer()
{
    frameNs=0;
    _frameClock.start();
}

void QtGameLoop::setFramePerSecond(float fps)
{
    _redrawTimer.setInterval(qRound(1000.0f / qMax(1.0f, fps)));
}

void QtGameLoop::setRunning(bool running)
{
    if(timedInput && !running)clearTimedKeys();
    _running = running;
    resetTimer();
    if (_initialised && _running)
        _redrawTimer.start();
    else
        _redrawTimer.stop();
    update();
}

bool QtGameLoop::isRunning() const
{
    return _running;
}

float QtGameLoop::frameTime() const
{
    return _dt;
}

void QtGameLoop::postQuit()
{
    _redrawTimer.stop();
    QMetaObject::invokeMethod(this, [] { QCoreApplication::exit(1); }, Qt::QueuedConnection);
}

// Delay continuous flight/driving keys until the first causal tick.
static bool physicalKey(int key){
    return key==Qt::Key_B || (key>=Qt::Key_I && key<=Qt::Key_M) ||
           (key>=Qt::Key_Left && key<=Qt::Key_Down) || key==Qt::Key_Shift;
}
void QtGameLoop::clearTimedKeys(){
    _changes.clear();
    _pressedKeys.clear();
}
void QtGameLoop::consumeTimedKeys(qint64 boundary){
    while(!_changes.empty() && _changes.front().tick<=boundary){
        const auto e=_changes.front();
        _changes.pop_front();
        if(e.down){
            _pressedKeys.insert(e.key);
            QKeyEvent press(QEvent::KeyPress,e.key,e.mods);
            onKeyDown(&press);
        }else _pressedKeys.remove(e.key);
    }
}
void QtGameLoop::keyPressEvent(QKeyEvent* event)
{
    if(timedInput && _running && physicalKey(event->key())){
        if(!event->isAutoRepeat())
            _changes.push_back({_simulationClock.boundary(_frameClock.nsecsElapsed()-frameNs),event->key(),true,event->modifiers()});
        return;
    }
    _pressedKeys.insert(event->key());
    if (event->key() == Qt::Key_Escape)
    {
        if (!event->isAutoRepeat() && !handleEscape())
            close();
        return;
    }
    if (_initialised)
    {
        onKeyDown(event);
        if (!_running)
            update();
    }
}

void QtGameLoop::keyReleaseEvent(QKeyEvent* event)
{
    if (!event->isAutoRepeat()){
        if(timedInput && _running && physicalKey(event->key()))
            _changes.push_back({_simulationClock.boundary(_frameClock.nsecsElapsed()-frameNs),event->key(),false,event->modifiers()});
        else _pressedKeys.remove(event->key());
    }
}

void QtGameLoop::focusOutEvent(QFocusEvent* event)
{
    clearTimedKeys();
    QOpenGLWindow::focusOutEvent(event);
}

bool QtGameLoop::event(QEvent* event)
{
    if (event->type() == QEvent::Close)
    {
        if (!canClose())
        {
            event->ignore();
            return true;
        }
        shutDown();
        const auto handled = QOpenGLWindow::event(event);
        if (event->isAccepted())
            QMetaObject::invokeMethod(this, &QCoreApplication::quit, Qt::QueuedConnection);
        return handled;
    }
    return QOpenGLWindow::event(event);
}

void QtGameLoop::shutDown()
{
    _redrawTimer.stop();
    if (_initialised)
    {
        makeCurrent();
        if (context() && QOpenGLContext::currentContext() == context())
        {
            onUnInitialise();
            doneCurrent();
        }
        else
            qWarning("Could not make the simulator's OpenGL context current during shutdown");
        _initialised = false;
    }
}

bool QtGameLoop::isKeyDown(Qt::Key key) const
{
    return _pressedKeys.contains(key);
}

QPoint QtGameLoop::framebufferPoint(const QPointF& point) const
{
    return (point * devicePixelRatio()).toPoint();
}

qint64 QtGameLoop::elapsedMilliseconds() const
{
    return _applicationClock.elapsed();
}

void QtGameLoop::GetMousePos(int& x, int& y) const
{
    if (mouseControlNeutral())
    {
        GetScreenDims(x, y);
        x /= 2;
        y /= 2;
        return;
    }

    const QPoint point = framebufferPoint(mapFromGlobal(QCursor::pos()));
    x = point.x();
    y = point.y();
}

void QtGameLoop::GetScreenDims(int& w, int& h) const
{
    w = qRound(width() * devicePixelRatio());
    h = qRound(height() * devicePixelRatio());
}

void QtGameLoop::GetScreenPos(int& x, int& y) const
{
    x = this->x();
    y = this->y();
}
