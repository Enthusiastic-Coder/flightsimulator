#include "stdafx.h"
#include "QtSimulatorWindow.h"
#include "AudiA8RigidBody.h"
#include "AerodynamicDiagnosticsWindow.h"
#include "TrackerAirbusRigidBody.h"
#include "OpenGLPipeline.h"
#include "OpenGLFunctions.h"
#include "OceanReference.h"

#include <QMessageBox>
#include <QOpenGLPaintDevice>
#include <QPainter>
#include <QRegularExpression>
#include <QScopeGuard>
#include <algorithm>
#include <cmath>

namespace
{
class CaptureContext
{
public:
    explicit CaptureContext(QOpenGLWindow& window)
        : _window(window), _previous(QOpenGLContext::currentContext()),
          _surface(_previous ? _previous->surface() : nullptr)
    {
        if (_previous != _window.context())
            _window.makeCurrent();
    }

    ~CaptureContext()
    {
        if (_previous == _window.context())
            return;
        if (_previous && _surface)
            _previous->makeCurrent(_surface);
        else if (isCurrent())
            _window.doneCurrent();
    }

    bool isCurrent() const
    {
        return _window.context() && QOpenGLContext::currentContext() == _window.context();
    }

private:
    QOpenGLWindow& _window;
    QOpenGLContext* _previous;
    QSurface* _surface;
};

// All capture renders run on the GUI thread with the simulator's existing
// compatibility context. Save the core bindings in addition to legacy state.
class CaptureGlState
{
public:
    CaptureGlState()
    {
        glPushAttrib(GL_ALL_ATTRIB_BITS);
        glPushClientAttrib(GL_CLIENT_PIXEL_STORE_BIT);
        glMatrixMode(GL_PROJECTION);
        glPushMatrix();
        glMatrixMode(GL_MODELVIEW);
        glPushMatrix();
        glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &_draw);
        glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &_read);
        glGetIntegerv(GL_CURRENT_PROGRAM, &_program);
        glGetIntegerv(GL_RENDERBUFFER_BINDING, &_renderbuffer);
        glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &_vao);
        glGetIntegerv(GL_ARRAY_BUFFER_BINDING, &_array);
        glGetIntegerv(GL_ELEMENT_ARRAY_BUFFER_BINDING, &_elements);
        glGetIntegerv(GL_PIXEL_PACK_BUFFER_BINDING, &_pack);
        glGetIntegerv(GL_PIXEL_UNPACK_BUFFER_BINDING, &_unpack);
    }

    ~CaptureGlState()
    {
        auto& gl = glFunctions();
        gl.glBindFramebuffer(GL_DRAW_FRAMEBUFFER, _draw);
        gl.glBindFramebuffer(GL_READ_FRAMEBUFFER, _read);
        gl.glBindRenderbuffer(GL_RENDERBUFFER, _renderbuffer);
        gl.glUseProgram(_program);
        gl.glBindVertexArray(_vao);
        gl.glBindBuffer(GL_ARRAY_BUFFER, _array);
        gl.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, _elements);
        gl.glBindBuffer(GL_PIXEL_PACK_BUFFER, _pack);
        gl.glBindBuffer(GL_PIXEL_UNPACK_BUFFER, _unpack);
        glMatrixMode(GL_MODELVIEW);
        glPopMatrix();
        glMatrixMode(GL_PROJECTION);
        glPopMatrix();
        glPopClientAttrib();
        glPopAttrib();
    }

private:
    GLint _draw, _read, _program, _renderbuffer, _vao, _array, _elements, _pack, _unpack;
};

QSize sceneSize(const ReplayVideoOptions& options, int sceneHeight)
{
    const int width = options.size.width();
    if (options.framing == ReplayVideoOptions::Framing::Native)
        return {width, sceneHeight};
    const int landscapeHeight = options.framing == ReplayVideoOptions::Framing::Crop
        ? sceneHeight : std::max(1, qRound(width * 9.0 / 16.0));
    return {qRound(landscapeHeight * 16.0 / 9.0), landscapeHeight};
}

void clearGlErrors()
{
    for (int i = 0; i < 16 && glGetError() != GL_NO_ERROR; ++i) {}
}

void blit(QOpenGLFramebufferObject& source, QRect crop, QOpenGLFramebufferObject& target,
          QRect destination, GLenum filter)
{
    auto& gl = glFunctions();
    gl.glBindFramebuffer(GL_READ_FRAMEBUFFER, source.handle());
    gl.glBindFramebuffer(GL_DRAW_FRAMEBUFFER, target.handle());
    glReadBuffer(GL_COLOR_ATTACHMENT0);
    glDrawBuffer(GL_COLOR_ATTACHMENT0);
    gl.glBlitFramebuffer(crop.x(), crop.y(), crop.x() + crop.width(), crop.y() + crop.height(),
                         destination.x(), destination.y(), destination.x() + destination.width(),
                         destination.y() + destination.height(), GL_COLOR_BUFFER_BIT, filter);
}
}

void QtSimulatorWindow::GetScreenDims(int& width, int& height) const
{
    if (_videoViewport.isValid())
    {
        width = _videoViewport.width();
        height = _videoViewport.height();
    }
    else
        QtGameLoop::GetScreenDims(width, height);
}

double QtSimulatorWindow::renderSeconds() const
{
    return _videoCapture ? _videoCapture->seconds : elapsedMilliseconds() * 0.001;
}

float QtSimulatorWindow::renderStepSeconds() const
{
    return _videoCapture ? static_cast<float>(_videoCapture->step) : frameTime();
}

void QtSimulatorWindow::showVideoExport()
{
    if (_videoDialog && _videoDialog->isVisible())
    {
        _videoDialog->raise();
        _videoDialog->activateWindow();
        return;
    }
    auto* body = _WorldSystem.focusedRigidBody();
    if (!body || body->getState() != JSONRigidBody::STATE::PLAYBACK || body->getFlightRecorder().totalTime() <= 0.0)
    {
        QMessageBox::information(nullptr, tr("Export Replay Video"), tr("Open a native BIN replay first."));
        return;
    }
    QString aircraft = QString::fromStdString(body->getID()).section(QLatin1Char(':'), -1).section(QLatin1Char('_'), 0, 0);
    aircraft.replace(QRegularExpression(QStringLiteral("[^A-Za-z0-9-]")), QStringLiteral("-"));
    const auto airport = _airport == Airport::LXGB ? QStringLiteral("LXGB") : QStringLiteral("EGLL");
    _videoDialog = std::make_unique<ReplayVideoExportDialog>(aircraft + QLatin1Char('_') + airport,
        body->getFlightRecorder().totalTime(), static_cast<WorldSystem::CameraMode>(_WorldSystem.curViewIdx()),
        WorldSystem::isCockpitCamera(WorldSystem::CameraMode::Passenger, *body),
        dynamic_cast<const TrackerAirbusRigidBody*>(body) != nullptr,
        ReplayVideoExportDialog::Capture{
            [this](const auto& options) { return beginVideoCapture(options); },
            [this](double seconds, auto camera, QString& error) { return captureVideoFrame(seconds, camera, error); },
            [this] { endVideoCapture(); }
        });
    connect(_videoDialog.get(), &QDialog::finished, this, [this] { requestActivate(); });
    _videoDialog->winId();
    _videoDialog->windowHandle()->setTransientParent(this);
    _videoDialog->show();
}

QString QtSimulatorWindow::beginVideoCapture(const ReplayVideoOptions& options)
{
    if (benchmarkRunning())
        return tr("Cancel the performance benchmark before exporting video.");
    auto* body = _WorldSystem.focusedRigidBody();
    if (_videoCapture || !body || body->getState() != JSONRigidBody::STATE::PLAYBACK ||
        options.end > body->getFlightRecorder().totalTime() + 1e-6)
        return tr("The selected replay is no longer available.");
    if (_aerodynamicWindow && _aerodynamicWindow->isRecording())
        return tr("Stop diagnostic recording before exporting video.");

    auto capture = std::make_unique<VideoCaptureState>();
    capture->options = options;
    capture->body = body;
    const int width = options.size.width(), height = options.size.height();
    if (options.cockpit && (options.mix || WorldSystem::isCockpitCamera(options.camera, *body)))
        capture->cockpitPanelHeight = dynamic_cast<const AudiA8RigidBody*>(body)
            ? driverPanelHeight(width, height) : std::min(height / 2, qRound(width * 0.38));
    // Allocate once for the largest shot. Cockpit shots use a smaller viewport.
    capture->panelHeight = options.mix ? 0 : capture->cockpitPanelHeight;
    const int sceneHeight = height - capture->panelHeight;
    const QSize viewSize = sceneSize(options, sceneHeight);
    {
        const CaptureContext current(*this);
        if (!current.isCurrent())
            return tr("Could not activate the simulator OpenGL context.");
        if (!QOpenGLFramebufferObject::hasOpenGLFramebufferBlit())
            return tr("This OpenGL context does not support framebuffer blitting.");
        const CaptureGlState state;
        GLint maxTexture = 0, maxBuffer = 0, maxSamples = 0;
        glGetIntegerv(GL_MAX_TEXTURE_SIZE, &maxTexture);
        glGetIntegerv(GL_MAX_RENDERBUFFER_SIZE, &maxBuffer);
        glGetIntegerv(GL_MAX_SAMPLES, &maxSamples);
        const int limit = std::min(maxTexture, maxBuffer);
        if (std::max({width, height, viewSize.width(), viewSize.height()}) > limit ||
            qint64(viewSize.width()) * viewSize.height() > 8192LL * 4320)
            return tr("This resolution and framing exceed the OpenGL capture limits. Choose a smaller size.");

        capture->readback = QImage(options.size, QImage::Format_RGBA8888);
        if (capture->readback.isNull())
            return tr("Could not allocate pixel readback for this resolution.");

        QOpenGLFramebufferObjectFormat sceneFormat;
        sceneFormat.setInternalTextureFormat(GL_RGBA8);
        sceneFormat.setAttachment(QOpenGLFramebufferObject::CombinedDepthStencil);
        capture->scene = std::make_unique<QOpenGLFramebufferObject>(viewSize, sceneFormat);
        capture->output = std::make_unique<QOpenGLFramebufferObject>(options.size, QOpenGLFramebufferObject::NoAttachment, GL_TEXTURE_2D, GL_RGBA8);
        if (options.framing == ReplayVideoOptions::Framing::Blurred)
        {
            // A small, aspect-matched texture filters the centred backdrop on
            // upscale. The foreground remains a full-size landscape image.
            capture->blur = std::make_unique<QOpenGLFramebufferObject>(
                QSize(std::max(2, qRound(24.0 * width / sceneHeight)), 24), QOpenGLFramebufferObject::NoAttachment, GL_TEXTURE_2D, GL_RGBA8);
        }
        if (!capture->scene->isValid() || !capture->output->isValid() || (capture->blur && !capture->blur->isValid()))
        {
            capture.reset();
            return tr("OpenGL could not allocate the requested framebuffer.");
        }
        const qint64 pixels = qint64(viewSize.width()) * viewSize.height();
        if (maxSamples > 1 && pixels <= 3840LL * 2160)
        {
            sceneFormat.setSamples(std::min(maxSamples, 4));
            capture->multisample = std::make_unique<QOpenGLFramebufferObject>(viewSize, sceneFormat);
            if (!capture->multisample->isValid() || capture->multisample->format().samples() < 2)
                capture->multisample.reset();
        }
        if (capture->cockpitPanelHeight > 0 && _airbusDisplays.ready() && dynamic_cast<const TrackerAirbusRigidBody*>(body))
        {
            auto displays = std::make_unique<AirbusCockpitDisplays>();
            displays->restore(_airbusDisplays.save());
            if (displays->initialise())
                capture->displays = std::move(displays);
        }
    }
    releasePlaybackPanel();
    capture->savedSeconds = body->getFlightRecorder().timeSoFar();
    capture->worldCamera = _WorldSystem.captureReplayCamera(*body);
    capture->camera = _camera;
    capture->renderCamera = _renderCameraView;
    capture->pfd = _pfdParameters;
    capture->flightEnvelope = _flightEnvelope;
    capture->nd = _ndParameters;
    capture->pfdBody = _pfdBody;
    capture->flightDirector = _flightDirector;
    capture->directorBody = _flightDirectorBody;
    capture->directorMilliseconds = _flightDirectorFrameMs;
    capture->throttleViewport = _cockpitThrottleViewport;
    capture->cockpit = _cockpitView;
    capture->running = isRunning();
    capture->utc = _environment.clock().utc();
    capture->cloudDrift = _environmentClouds.drift();
    capture->weather = _environment.weather().conditions();
    capture->cloudOpacity = _environment.weather().opacity;
    capture->oceanSeconds = _oceanSeconds;
    capture->waterOffset = _nUVOffset;
    capture->sky = _skyConditions;
    capture->visibility = _weatherVisibility;
    capture->lightDirection = _WorldSystem.getLightDirection();
    capture->lightFraction = _WorldSystem.getLightFraction();
    capture->loading.start();
    _videoCapture = std::move(capture);
    if (options.flow) _flowView.reset();
    _airbusDisplays.invalidate();
    _flightEffects.resetReplay();
    _flightDirector = {};
    _flightDirectorBody = nullptr;
    _pfdBody = nullptr;
    _camera = Camera();
    _WorldSystem.selectCamera(options.camera);
    _cockpitView = _WorldSystem.isCockpitCamera();
    setRunning(false);
    return {};
}

QImage QtSimulatorWindow::captureVideoFrame(double seconds, WorldSystem::CameraMode camera, QString& error)
{
    if (!_videoCapture)
    {
        error = tr("Replay capture has ended.");
        return {};
    }
    auto& capture = *_videoCapture;
    const CaptureContext current(*this);
    if (!current.isCurrent())
    {
        error = tr("The simulator OpenGL context is unavailable.");
        return {};
    }
    const CaptureGlState glState;
    std::array<OpenGLPipeline, 4> pipelines{
        OpenGLPipeline::Get(0), OpenGLPipeline::Get(1), OpenGLPipeline::Get(2), OpenGLPipeline::Get(3)};
    const auto rendererStep = _renderer->dt;
    const auto rendererCamera = _renderer->camID;
    const auto rendererLight = _renderer->fLightingFraction;
    const auto restorePipelines = qScopeGuard([&] {
        _videoViewport = {};
        _renderer->dt = rendererStep;
        _renderer->camID = rendererCamera;
        _renderer->fLightingFraction = rendererLight;
        for (unsigned i = 0; i < pipelines.size(); ++i)
            OpenGLPipeline::Get(i) = std::move(pipelines[i]);
    });
    if (!capture.body->seekPlayback(seconds, true))
    {
        error = tr("Could not sample the native replay at %1 s.").arg(seconds, 0, 'f', 3);
        return {};
    }
    // A fresh seek above restores the recorded coordinates for every frame.
    // A synthetic plane has no scenery altitude. Translate for display only.
    if (capture.fixtureDisplayLift != 0.0)
    {
        auto point = capture.body->getGPSLocation();
        point._height += static_cast<float>(capture.fixtureDisplayLift);
        capture.body->setPosition(point);
    }
    capture.seconds = seconds;
    capture.step = capture.previousSeconds ? seconds - *capture.previousSeconds : 0.0;
    const double offset = seconds - capture.options.start;
    const auto utc = _environment.clock().isLive() ? capture.utc.addMSecs(qRound64(offset * 1000)) : capture.utc;
    _oceanSeconds = std::fmod(capture.oceanSeconds + offset, GibraltarOcean::period);
    _nUVOffset = capture.waterOffset + g_WaterFlow * static_cast<float>(offset);
    if (_WorldSystem.curViewIdx() != static_cast<int>(camera))
    {
        _WorldSystem.selectCamera(camera);
        _cockpitView = _WorldSystem.isCockpitCamera();
        capture.panelHeight = _cockpitView ? capture.cockpitPanelHeight : 0;
        _camera = Camera();
    }
    else
        _WorldSystem.updateCameraView();
    const QSize viewSize = sceneSize(capture.options, capture.options.size.height() - capture.panelHeight);
    _camera.setRemoteViewPtr(_WorldSystem.getCameraView());
    _camera.fastForwardLocalView();
    ensureCameraAboveGround();

    auto& draw = capture.multisample ? *capture.multisample : *capture.scene;
    if (!draw.bind())
    {
        error = tr("Could not bind the replay framebuffer.");
        return {};
    }
    _videoViewport = viewSize;
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_FRAMEBUFFER_SRGB);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_MULTISAMPLE);
    glDepthMask(GL_TRUE);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glClear(GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    const auto drift = _environmentClouds.drift();
    if (!renderSceneFrame(viewSize.width(), viewSize.height(), 0, utc))
    {
        _environmentClouds.setDrift(drift);
        if (capture.loading.elapsed() > 45000)
            error = tr("Timed out waiting for the replay aircraft models to load.");
        return {};
    }
    clearGlErrors();
    capture.loading.restart();
    capture.previousSeconds = seconds;
    const QRect fullScene(QPoint(0, 0), viewSize);
    if (capture.multisample)
        blit(draw, fullScene, *capture.scene, fullScene, GL_NEAREST);

    const QSize outputSize = capture.options.size;
    if (!capture.output->bind())
    {
        error = tr("Could not bind the output framebuffer.");
        return {};
    }
    _videoViewport = outputSize;
    glViewport(0, 0, outputSize.width(), outputSize.height());
    glClearColor(0, 0, 0, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    const QRect view(0, capture.panelHeight, outputSize.width(), outputSize.height() - capture.panelHeight);
    if (capture.options.framing == ReplayVideoOptions::Framing::Native)
        blit(*capture.scene, fullScene, *capture.output, view, GL_NEAREST);
    else
    {
        const int cropWidth = std::max(1, qRound(fullScene.height() * double(view.width()) / view.height()));
        const QRect crop((fullScene.width() - cropWidth) / 2, 0, cropWidth, fullScene.height());
        if (capture.blur)
        {
            const QRect blurViewport(QPoint(0, 0), capture.blur->size());
            blit(*capture.scene, crop, *capture.blur, blurViewport, GL_LINEAR);
            blit(*capture.blur, blurViewport, *capture.output, view, GL_LINEAR);
            const int fittedHeight = std::min(view.height(), qRound(view.width() * 9.0 / 16.0));
            const QRect fitted(0, view.y() + (view.height() - fittedHeight) / 2, view.width(), fittedHeight);
            blit(*capture.scene, fullScene, *capture.output, fitted, GL_LINEAR);
        }
        else
            blit(*capture.scene, crop, *capture.output, view, GL_LINEAR);
    }

    if (glGetError() != GL_NO_ERROR)
    {
        error = tr("OpenGL could not compose the exported frame.");
        return {};
    }
    if (!capture.output->bind())
    {
        error = tr("Could not rebind the output framebuffer for cockpit rendering.");
        return {};
    }
    glViewport(0, 0, outputSize.width(), outputSize.height());
    const bool cockpit = capture.panelHeight > 0;
    if (cockpit)
    {
        updateInstruments(static_cast<float>(capture.step));
        renderCockpitPanel(outputSize.width(), outputSize.height(), capture.panelHeight);
    }
    if (capture.options.info || cockpit)
    {
        QOpenGLPaintDevice device(outputSize);
        QPainter painter(&device);
        if (capture.options.info)
            paintFlightInfo(painter, capture.body);
        if (cockpit)
        {
            if (auto* audi = dynamic_cast<AudiA8RigidBody*>(capture.body))
                paintDriverPanel(painter, QRectF(0, outputSize.height() - capture.panelHeight,
                                                 outputSize.width(), capture.panelHeight), *audi);
            if (auto* airbus = dynamic_cast<TrackerAirbusRigidBody*>(capture.body))
                paintLandingGearPanel(painter, *airbus);
            if (dynamic_cast<const TrackerAirbusRigidBody*>(capture.body))
                paintInstrumentOverlays(painter, outputSize, 1.0, false, capture.options.instrumentOverlays);
        }
    }

    // Feed tightly packed, top-down RGBA bytes. Flip in place and keep the
    // offscreen target's display RGB values for FFmpeg's BT.709 conversion.
    // The encoder releases its reference before requesting the next frame.
    QImage& image = capture.readback;
    auto& gl = glFunctions();
    gl.glBindFramebuffer(GL_READ_FRAMEBUFFER, capture.output->handle());
    glReadBuffer(GL_COLOR_ATTACHMENT0);
    gl.glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
    glPixelStorei(GL_PACK_ALIGNMENT, 4);
    glPixelStorei(GL_PACK_ROW_LENGTH, 0);
    glPixelStorei(GL_PACK_SKIP_PIXELS, 0);
    glPixelStorei(GL_PACK_SKIP_ROWS, 0);
    clearGlErrors();
    glReadPixels(0, 0, image.width(), image.height(), GL_RGBA, GL_UNSIGNED_BYTE, image.bits());
    if (glGetError() != GL_NO_ERROR)
    {
        error = tr("OpenGL failed to read the rendered frame.");
        return {};
    }
    for (int y = 0; y < image.height() / 2; ++y)
    {
        auto* row = image.scanLine(y);
        std::swap_ranges(row, row + image.bytesPerLine(), image.scanLine(image.height() - 1 - y));
    }
    return image;
}

void QtSimulatorWindow::endVideoCapture()
{
    if (!_videoCapture)
        return;
    auto capture = std::move(_videoCapture);
    if (capture->options.flow) _flowView.reset();
    _airbusDisplays.invalidate();
    _flightEffects.resetReplay();
    capture->body->seekPlayback(capture->savedSeconds);
    _WorldSystem.restoreReplayCamera(*capture->body, *capture->worldCamera);
    _camera = capture->camera;
    _camera.setRemoteViewPtr(_WorldSystem.getCameraView());
    _renderCameraView = capture->renderCamera;
    _pfdParameters = capture->pfd;
    _flightEnvelope = capture->flightEnvelope;
    _ndParameters = capture->nd;
    _pfdBody = capture->pfdBody;
    _flightDirector = capture->flightDirector;
    _flightDirectorBody = capture->directorBody;
    _flightDirectorFrameMs = capture->directorMilliseconds;
    _cockpitView = capture->cockpit;
    _cockpitThrottleViewport = capture->throttleViewport;
    _environmentClouds.setDrift(capture->cloudDrift);
    _cloudClock.start();
    _oceanSeconds = capture->oceanSeconds;
    _nUVOffset = capture->waterOffset;
    _skyConditions = capture->sky;
    _weatherVisibility = capture->visibility;
    _WorldSystem.setLightDirection(capture->lightDirection);
    _WorldSystem.setLightFraction(capture->lightFraction);
    const bool running = capture->running;
    {
        const CaptureContext current(*this);
        capture.reset();
    }
    setRunning(running);
}
