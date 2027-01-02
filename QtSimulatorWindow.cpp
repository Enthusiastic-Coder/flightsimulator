#include "stdafx.h"
#include "QtSimulatorWindow.h"
#include "PresentationPose.h"
#include "AudiPresentation.h"
#include "WheelSpringForceGenerator.h"
#include "SuspensionClock.h"
#include "AirbusAvionics.h"
#include <QInputDialog>
#include <QMenu>
#include "AerodynamicDiagnosticsWindow.h"
#include "AtmospherePersistence.h"
#include "A320TrimSolver.h"
#include "FlightCalibration.h"
#include "SimulatorShortcuts.h"
#include <QCursor>
#include "ShaderFiles.h"
#include "OceanReference.h"
#include "ShadowReference.h"
#include "PlaybackPanel.h"
#include "ReplayLibrary.h"
#include "TextureLoader.h"
#include <QFile>
#include <QFontDatabase>
#include <QFontMetricsF>
#include <QGuiApplication>
#include <QJsonDocument>
#include <QJsonObject>
#include <QPainter>
#include <QRegion>
#include <QOpenGLPaintDevice>
#include <QOpenGLContext>
#include <QSaveFile>
#include <QScopeGuard>
#include <QVector4D>
#include <QMessageBox>
#include <QToolTip>
#include <QMenu>
#include <QAction>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QtCore/qt_windows.h>
#include <QtLogging>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <future>
#include <initializer_list>
#include <limits>
#include <string>
#include <variant>
//
//#include "RunwayLites.h"
//#include "LondonGroundTile.h"
//#include "WaterTile.h"
//#include "PerlinNoise.h"
//#include "FlatLifterRigidBody.h"
//#include "RingRoad.h"
#include "StuntRoad.h"
//#include "PiccadillyLineTrainARigidBody.h"
#include "AudiA8RigidBody.h"
//#include "TowTruckRigidBody.h"
//#include "TowBarRigidBody.h"

#include "AirProperties.h"
#include "BA320RigidBody.h"
#include "HeathrowTower.h"
#include "GibraltarTower.h"
#include "GibraltarLayout.h"
#include "BA320RigidBody.h"
#include "BA380RigidBody.h"
#include "SR22RigidBody.h"
#include <stdexcept>
#include "HarrierRigidBody.h"
#include "AircraftCarrierRigidBody.h"
#include "HeathrowRadar.h"
#include "CircularRunwayRigidBody.h"
#include <iostream>

#include "OpenGLFontTexture.h"
#include "OpenGLFontRenderer.h"
#include "OpenGLTextureRenderer2D.h"
#include "OpenGLPainter.h"


#define MS_TO_KTS( value ) fabs(value*3.2808*3600/5280/1.15f)
#define MS_TO_MPH( value ) MS_TO_KTS( value*1.15 )

namespace
{
constexpr int displaySize = PfdRenderer::DesignSize;
constexpr int flightDisplaysWidth = 3 * displaySize;
constexpr int cockpitPanelWidth = flightDisplaysWidth + ThrottleQuadrantRenderer::Width;
const QRectF throttleDesignViewport(flightDisplaysWidth, 0, ThrottleQuadrantRenderer::Width, displaySize);
static_assert(SR22CockpitRenderer::Width == cockpitPanelWidth &&
              SR22CockpitRenderer::Height == displaySize, "SR22 panel must preserve throttle mapping");
constexpr qreal gearPanelWidth = 158;
constexpr qreal gearPanelHeight = 78;
const QRectF gearLeverRect(109, 8, 41, 62);
constexpr int cockpitDisplayBezel = 10;
constexpr double relativeMouseFullTravel = 240.0; // Raw mouse counts from neutral to full command.
const std::array<QString, 3> airbusInstrumentKeys{QStringLiteral("PFD"), QStringLiteral("ND"), QStringLiteral("EWD")};

int sidestickAreaWidth(int width, int panelHeight)
{
    return std::min(qRound(width * 0.17), qRound(panelHeight * 0.62));
}

QRectF sidestickArea(int width, int height, qreal ratio)
{
    const int panelHeight = height / 2;
    const qreal margin = std::max(1, panelHeight / 36) / ratio;
    const int side = sidestickAreaWidth(width, panelHeight);
    return QRectF((width - side) / ratio, (height - panelHeight) / ratio, side / ratio, panelHeight / ratio)
        .adjusted(margin, margin, -margin, -margin);
}

QRectF joystickLayoutIn(QRectF area, MouseJoystickLayout layout)
{
    if (area.isEmpty())
        return {};
    const QSizeF box(area.width() * layout.width, area.height() * layout.height);
    return QRectF(area.topLeft() + QPointF((area.width() - box.width()) * layout.x,
                                          (area.height() - box.height()) * layout.y), box);
}

RECT nativeCursorClip(const QRect& box)
{
    return {box.x(), box.y(), box.x() + box.width(), box.y() + box.height()};
}

QRectF landingGearLeverAt(const QRectF& panel)
{
    const qreal scale = panel.width() / gearPanelWidth;
    return QRectF(panel.topLeft() + gearLeverRect.topLeft() * scale, gearLeverRect.size() * scale);
}

void applyAircraftLightTransform(OpenGLMatrixStack& model, const JSONRigidBody& body)
{
    model.TranslateLocation(body.getGPSLocation());
    model.Translate(body.cg());
    model.Rotate(body.getEuler());
    model.Translate(-body.cg());
}
}

struct QtSimulatorWindow::ApproachResetJob
{
    using Solution = std::variant<A320TrimResult, FlightCalibration::Result>;
    JSONRigidBody* body;
    Airport airport;
    IlsRunway runway;
    WorldSystem::ApproachStart start;
    double mass;
    std::future<Solution> solution;
    bool cancelled = false;
};

#include "AirbusFCURenderer.inl"
void QtSimulatorWindow::mouseReleaseEvent(QMouseEvent* e)
{
    if (_fcuPress>=0) { _fcuPress=-1; e->accept(); return; }
    if (_flowMode==AeroFlow::Mode::Tunnel)
    {

        e->accept();
        return;
    }
    if (benchmarkRunning())
        return;
    if (_relativeMouseBody && e->button() == Qt::MiddleButton)
        return;
    if (e->button() == Qt::LeftButton && std::exchange(_consumeMouseControlRelease, false))
        return;
    if (e->button() == Qt::LeftButton && _relativeMousePressed)
    {
        auto* pressed = std::exchange(_relativeMousePressed, nullptr);
        if (pressed == _WorldSystem.focusedRigidBody() && isRunning() &&
            relativeMouseSelected() && aircraftMouseCanToggleAt(e->position()))
            engageRelativeMouse(*pressed);
        return;
    }
    if (e->button() == Qt::LeftButton && releaseInstrumentOverlays())
    {
        update();
        return;
    }
    if (e->button() == Qt::LeftButton && _playbackPanelBody)
    {
        scrubPlayback(e->position());
        releasePlaybackPanel();
        update();
        return;
    }
    if (e->button() == Qt::LeftButton && _gearLeverPressed)
    {
        const auto* aircraft = _gearLeverPressed;
        _gearLeverPressed = nullptr;
        if (_cockpitView && aircraft == _WorldSystem.focusedRigidBody()
            && landingGearLeverAt(landingGearPanelRect()).contains(e->position()))
            commandLandingGear();
        update();
        return;
    }
    if (e->button() == Qt::LeftButton && _mouseToggleBody)
    {
        const auto* pressedBody = std::exchange(_mouseToggleBody, nullptr);
        auto* focus = _WorldSystem.focusedRigidBody();
        if (focus == pressedBody && activeMouseJoystickProfile())
        {
            if (!relativeMouseSelected() && aircraftMouseCanToggleAt(e->position()))
                setVirtualMouseControl(*focus, !focus->isUsingMouse());
        }
        else if (_cockpitView && focus == pressedBody && focus->getState() != JSONRigidBody::STATE::PLAYBACK &&
                 mouseJoystickRect().contains(e->position()) && !mouseOverInstrumentControls(e->position()) &&
                 !landingGearLeverAt(landingGearPanelRect()).contains(e->position()) &&
                 !_cockpitThrottleViewport.contains(framebufferPoint(e->position())))
        {
            _pendingMouseToggle = _pendingMouseToggle == focus ? nullptr : focus;
        }
        update();
        return;
    }
    auto action = EnvironmentControls::Action::None;
    if (e->button() == Qt::LeftButton && _environment.release(e->position(), environmentViewport(), action))
    {
        handleSimulatorAction(action);
        update();
        return;
    }
    if (e->button() == Qt::LeftButton && _throttleDragBody)
    {
        _throttleDragBody = nullptr;
        return;
    }
    const QPoint point = framebufferPoint(e->position());
    _powerSliderControl.handleMouseUp({point.x(), point.y()});
}

void QtSimulatorWindow::focusOutEvent(QFocusEvent* e)
{
    _fcuPress=_fcuHover=-1;
    _fcuWheel=0;
    releaseRelativeMouse();
    _consumeMouseControlRelease = false;
    releaseInstrumentOverlays();
    _mouseToggleBody = nullptr;
    _pendingMouseToggle = nullptr;
    auto* focus = _WorldSystem.focusedRigidBody();
    if (focus && focus->isUsingMouse() && activeMouseJoystickProfile())
        _mouseNeutralBody = focus;
    if (auto* harrier=dynamic_cast<HarrierJSONRigidBody*>(focus))
    {
        harrier->_engineFG.resetAssistance();
        harrier->_engineFG.suspendHover();
    }
    if (auto* audi = dynamic_cast<AudiA8RigidBody*>(_WorldSystem.focusedRigidBody()))
        if (audi->getState() != JSONRigidBody::STATE::PLAYBACK)
            audi->clearDriveInput();
    QtGameLoop::focusOutEvent(e);
}

void QtSimulatorWindow::wheelEvent(QWheelEvent* e)
{
    if (_flowMode==AeroFlow::Mode::Tunnel)
    {
        _flowView.zoom(std::exp(e->angleDelta().y()/940.));
        update();
        e->accept();
        return;
    }
    if (benchmarkRunning())
        return;
    if (const int id=fcuHit(e->position()); id>=0) {
        auto* jet=dynamic_cast<AirbusFCU::Jet*>(_WorldSystem.focusedRigidBody());
        if (jet && jet->getState()!=JSONRigidBody::STATE::PLAYBACK) {
            auto& t=jet->fcu.targets;
            if (const auto field=AirbusFCU::field(id,t)) {
                if (_fcuHover!=id) _fcuWheel=0;
                _fcuHover=id;
                _fcuWheel+=e->angleDelta().y();
                t.step(*field,_fcuWheel/120,e->modifiers().testFlag(Qt::ShiftModifier));
                _fcuWheel%=120;
                update();
            }
        }
        e->accept();return;
    }
    if (mouseOverInstrumentControls(e->position()))
        return;
    constexpr int unitsPerStep = 120;
    _wheelDelta += e->angleDelta().y();
    const int steps = _wheelDelta / unitsPerStep;
    if (steps == 0)
        return;
    _wheelDelta %= unitsPerStep;
    JSONRigidBody *focus = _WorldSystem.focusedRigidBody();
    if (focus && focus->getState() != JSONRigidBody::STATE::PLAYBACK)
    {
        _WorldSystem.onMouseWheel(steps);
        focus->getPower(0);
        _powerSliderControl.setValue(focus->getPowerOutput(0));
    }
}

void QtSimulatorWindow::mouseMoveEvent(QMouseEvent* e)
{
    if (_flowMode==AeroFlow::Mode::Tunnel)
    {
        const QPointF movement=e->position()-_flowDrag;
        _flowDrag=e->position();
        if (e->buttons() & Qt::LeftButton) _flowView.orbit(-movement.x()*.35,movement.y()*.35);
        if (e->buttons() & Qt::RightButton) _flowView.pan(-movement.x()*.002,movement.y()*.002);
        if (e->buttons()) update();
        e->accept();
        return;
    }
    if (benchmarkRunning())
        return;
    if (_fcuPress>=0 && !(e->buttons() & Qt::LeftButton)) _fcuPress=-1;
    if (!_relativeMouseBody) {
        const int id=fcuHit(e->position());
        if (id!=_fcuHover) { _fcuHover=id; _fcuWheel=0; update(); }
        if (_fcuPress>=0) {
            auto* jet=dynamic_cast<AirbusFCU::Jet*>(_WorldSystem.focusedRigidBody());
            if (jet && jet->getState()!=JSONRigidBody::STATE::PLAYBACK) {
                auto& t=jet->fcu.targets;
                if (const auto field=AirbusFCU::field(_fcuPress,t)) {
                    const int ticks=int((_fcuY-e->position().y())/6);
                    t.step(*field,ticks,e->modifiers().testFlag(Qt::ShiftModifier));
                    _fcuY-=6*ticks;
                    update();
                }
            }
            e->accept(); return;
        }
    }
    if (_relativeMouseBody)
        return; // Qt motion events, including generated recenter events, never feed raw flight input.
    if (_relativeMousePressed && !e->buttons().testFlag(Qt::LeftButton))
        _relativeMousePressed = nullptr;
    if (!e->buttons().testFlag(Qt::LeftButton))
        releaseInstrumentOverlays();
    bool instrumentGesture = false;
    if (instrumentOverlaysAvailable())
    {
        const auto area = instrumentOverlayArea(size(), true);
        for (auto& instrument : _instrumentOverlays)
            instrumentGesture |= instrument.move(e->position(), area);
    }
    if (instrumentGesture)
    {
        update();
        return;
    }
    if (_playbackPanelBody)
    {
        if (e->buttons().testFlag(Qt::LeftButton))
        {
            scrubPlayback(e->position());
            return;
        }
        releasePlaybackPanel();
    }
    if (!isRunning())
        update();
    if (_gearLeverPressed)
    {
        if (e->buttons().testFlag(Qt::LeftButton))
            return;
        _gearLeverPressed = nullptr;
    }
    if (_mouseToggleBody)
    {
        if (e->buttons().testFlag(Qt::LeftButton))
        {
            update();
            return;
        }
        _mouseToggleBody = nullptr;
    }
    if (_environment.move(e->position(), environmentViewport()))
    {
        update();
        return;
    }
    const QPoint point = framebufferPoint(e->position());
    if (_throttleDragBody && e->buttons().testFlag(Qt::LeftButton))
    {
        dragCockpitThrottle(point.y());
        return;
    }
    _throttleDragBody = nullptr;
    if (!_cockpitView && _powerSliderControl.handleMouseMove({point.x(), point.y()}))
    {
        JSONRigidBody *focus = _WorldSystem.focusedRigidBody();
        if (focus && focus->getState() != JSONRigidBody::STATE::PLAYBACK)
            focus->setPower(_powerSliderControl.getValue());
    }
}

void QtSimulatorWindow::handleSimulatorAction(EnvironmentControls::Action action)
{
    using Action = EnvironmentControls::Action;
    if (action == Action::ToggleInfo)
    {
        global_info = !global_info;
        return;
    }
    if (action == Action::TogglePfd || action == Action::ToggleNd || action == Action::ToggleEngine)
    {
        const int index = action == Action::TogglePfd ? 0 : action == Action::ToggleNd ? 1 : 2;
        _instrumentOverlays[index].toggle();
        if (_instrumentOverlays[index].visible())
            raiseInstrumentOverlay(index);
        return;
    }

    if (action == Action::PreviousCamera)
    {
        _WorldSystem.prevView();
        refreshActiveCamera();
        return;
    }
    if (action == Action::NextCamera)
    {
        _WorldSystem.nextView();
        refreshActiveCamera();
        return;
    }

    if (action == Action::Record)
    {
        toggleFlightRecording();
        return;
    }
    if (action == Action::Playback)
    {
        aerodynamicWindow().showRecordingLibrary();
        return;
    }
    if (action == Action::PlayLast)
    {
        aerodynamicWindow().playLastReplay();
        return;
    }
    auto* body = _WorldSystem.focusedRigidBody();
    if (!body)
        return;

    switch (action)
    {
    case Action::ResetPosition:
        AudiPresentation::wheels={};
        _resetTiming=true;
        SimulationTiming::presentation.clear();
    {
        cancelPendingApproachResets();
        using SpawnStatus = WorldSystem::GroundSpawn::Status;
        if (body->getState() == JSONRigidBody::STATE::PLAYBACK || _videoCapture)
            break;
        const auto spawn = _WorldSystem.groundSpawn(*body, _airport);
        if (spawn.status == SpawnStatus::Occupied || spawn.status == SpawnStatus::Unavailable)
        {
            QToolTip::showText(mapToGlobal(QPoint(width() / 2, 38)), spawn.status == SpawnStatus::Occupied
                ? tr("Parking stand occupied. Vehicle position unchanged.")
                : tr("Parking surface is unavailable. Vehicle position unchanged."));
            break;
        }
        stopDiagnosticRecording();
        if (spawn.status == SpawnStatus::Ready)
            _WorldSystem.applyGroundSpawn(*body, spawn);
        else
            body->airResetPos();
        refreshActiveCamera(true);
        break;
    }
    case Action::ResetApproach:
        resetApproach(*body);
        break;
    case Action::Brakes:
        if (auto* audi = dynamic_cast<AudiA8RigidBody*>(body))
        {
            if (audi->getState() != JSONRigidBody::STATE::PLAYBACK)
                audi->applyBrakes(!audi->brakesSelected());
        }
        else
        {
            _brakesSelected = !_brakesSelected;
            body->applyBrakes(_brakesSelected);
        }
        break;
    case Action::Record:
    case Action::Playback:
    case Action::PlayLast:
    case Action::None:
    case Action::ToggleInfo:
    case Action::PreviousCamera:
    case Action::NextCamera:
        break;
    }
}

void QtSimulatorWindow::resetApproach(JSONRigidBody& body)
{
    if (body.getState() != JSONRigidBody::STATE::NORMAL || _videoCapture ||
        (_aerodynamicWindow && _aerodynamicWindow->isRecording()))
    {
        showApproachStatus(tr("Stop recording, replay or export before resetting the approach."));
        return;
    }
    const bool a320 = dynamic_cast<BAAirbus320JSONRigidBody*>(&body) != nullptr;
    const bool a380 = dynamic_cast<BAAirbus380JSONRigidBody*>(&body) != nullptr;
    const bool sr22 = dynamic_cast<SR22RigidBody*>(&body) != nullptr;
    auto* harrier = dynamic_cast<HarrierJSONRigidBody*>(&body);
    if (!a320 && !a380 && !sr22 && !harrier)
    {
        showApproachStatus(tr("Approach reset is unavailable for this vehicle."));
        return;
    }

    const auto runway = _ilsRunway == IlsRunway::Off
        ? (_airport == Airport::LXGB ? IlsRunway::R09 : IlsRunway::R09R) : _ilsRunway;
    const auto start = _WorldSystem.ilsApproachStart(runway, _approachResetDistanceNm);
    if (!start)
    {
        showApproachStatus(tr("The selected runway has no approach start at this airport."));
        return;
    }
    if (harrier)
    {
        if (harrier->initialiseForwardApproach(start->position, start->heading, start->flightPathDeg))
        {
            // A missing parking fit must not prevent a validated airborne placement.
            body.setShowState(true);
            completeApproachReset(runway, tr("Harrier forward-flight approach preset applied. Adjust elevator and power as needed."));
        }
        else
            showApproachStatus(tr("Could not initialise the Harrier approach. Aircraft position unchanged."));
        return;
    }

    if (std::any_of(_approachResets.begin(), _approachResets.end(), [&](const auto& job) {
            return !job->cancelled && job->body == &body;
        }))
    {
        showApproachStatus(tr("Approach trim is already being calculated for this aircraft."));
        return;
    }
    if (_approachResets.size() >= 4)
    {
        showApproachStatus(tr("Previous approach trim calculations are still finishing. Try again shortly."));
        return;
    }

    const double mass = body.getMass();
    if (!std::isfinite(mass) || mass <= 0)
    {
        showApproachStatus(tr("The aircraft mass is invalid. Aircraft position unchanged."));
        return;
    }
    // Mass-scaled simulator test speeds with limits from the approach presets.
    const double ias = a320 ? std::clamp(135.0 * std::sqrt(mass / 62500.0), 120.0, 160.0)
        : a380 ? std::clamp(150.0 * std::sqrt(mass / 400000.0), 140.0, 160.0)
               : std::clamp(85.0 * std::sqrt(mass / 1400.0), 75.0, 95.0);
    const FlightCalibration::Input input{a380 ? FlightCalibration::Aircraft::A380 : FlightCalibration::Aircraft::SR22,
        A320TrimCase::Approach, mass, start->position._height / 0.3048, ias, a380 ? 4 : 2, start->flightPathDeg};

    try
    {
        auto solver = a320 ? std::make_unique<A320TrimSolver>() : nullptr;
        auto work = std::async(std::launch::async,
            [solver = std::move(solver), input, start = *start]() -> ApproachResetJob::Solution {
                if (solver)
                    return solver->solveApproachAt(input.massKg, input.speed, start.position._height, start.flightPathDeg);
                return FlightCalibration::run(input, true, false);
            });
        const bool first = _approachResets.empty();
        _approachResets.push_back(std::make_unique<ApproachResetJob>(
            ApproachResetJob{&body, _airport, runway, *start, mass, std::move(work)}));
        if (first)
            QTimer::singleShot(50, this, &QtSimulatorWindow::pollApproachResets);
        showApproachStatus(tr("Calculating approach trim at %1 kt IAS…").arg(ias, 0, 'f', 0));
    }
    catch (const std::exception& error)
    {
        showApproachStatus(tr("Could not start approach trim. %1").arg(QString::fromUtf8(error.what())));
    }
}

void QtSimulatorWindow::pollApproachResets()
{
    for (auto it = _approachResets.begin(); it != _approachResets.end();)
    {
        if ((*it)->solution.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        {
            ++it;
            continue;
        }
        auto job = std::move(*it);
        it = _approachResets.erase(it);
        auto* body = _WorldSystem.focusedRigidBody();
        if (job->cancelled || job->airport != _airport || body != job->body || !body ||
            body->getMass() != job->mass || body->getState() != JSONRigidBody::STATE::NORMAL ||
            _videoCapture || (_aerodynamicWindow && _aerodynamicWindow->isRecording()))
        {
            qInfo("Discarded approach reset result because its request is no longer current");
            continue;
        }

        try
        {
            const auto solution = job->solution.get();
            QString error;
            bool applied = false;
            if (const auto* result = std::get_if<A320TrimResult>(&solution))
            {
                const auto& trim = result->neutral.converged ? result->neutral : result->sustained;
                if (result->error.empty() && trim.converged && trim.point)
                    if (auto* aircraft = dynamic_cast<BAAirbus320JSONRigidBody*>(body))
                        applied = aircraft->initialiseTrimState(result->condition, *trim.point, job->start.position, job->start.heading);
                error = QString::fromStdString(result->error);
            }
            else
            {
                const auto& calibrated = std::get<FlightCalibration::Result>(solution);
                applied = FlightCalibration::apply(calibrated, *body, _WorldSystem, job->start.position, job->start.heading);
                error = calibrated.error;
                if (error.isEmpty() && !calibrated.applicable())
                    error = calibrated.trim.converged ? tr("Could not verify positive lift slope at trim.")
                                                     : tr("Approach trim did not converge.");
            }
            if (applied)
            {
                body->setShowState(true);
                completeApproachReset(job->runway, dynamic_cast<SR22RigidBody*>(body)
                    ? tr("SR22 approach and manual pitch trim applied.")
                    : tr("Approach trim applied."));
            }
            else
                showApproachStatus(tr("Aircraft position unchanged. %1").arg(error.isEmpty()
                    ? tr("Could not apply approach trim. Check terrain clearance.") : error));
        }
        catch (const std::exception& error)
        {
            showApproachStatus(tr("Approach trim failed. Aircraft position unchanged. %1").arg(QString::fromUtf8(error.what())));
        }
    }
    if (!_approachResets.empty())
        QTimer::singleShot(50, this, &QtSimulatorWindow::pollApproachResets);
}

void QtSimulatorWindow::cancelPendingApproachResets()
{
    for (auto& job : _approachResets)
        job->cancelled = true;
}

void QtSimulatorWindow::completeApproachReset(IlsRunway runway, const QString& message)
{
    _ilsRunway = runway;
    finishFlightPlacement(false);
    showApproachStatus(message);
}

void QtSimulatorWindow::showApproachStatus(const QString& message)
{
    qInfo().noquote() << "Approach reset:" << message;
    QToolTip::showText(mapToGlobal(QPoint(width() / 2, 38)), message);
}

void QtSimulatorWindow::mousePressEvent(QMouseEvent* e)
{
    if (_flowMode==AeroFlow::Mode::Tunnel)
    {
        _flowDrag=e->position();
        if (e->button()==Qt::LeftButton && _flowPreview.frame && width() && height())
        {
            _panelHit=_flowView.pick(*_flowPreview.frame,_flowDrag.x()/width(),_flowDrag.y()/height());
            if (_panelHit>=0) selectFlowPanel(_panelHit);
        }
        e->accept();
        return;
    }
    if (benchmarkRunning())
        return;
    if (_relativeMouseBody && e->button() == Qt::MiddleButton)
    {
        centreRelativeMouse();
        update();
        return;
    }
    if (_relativeMouseBody && e->button() == Qt::LeftButton)
    {
        _consumeMouseControlRelease = true;
        releaseRelativeMouse();
        update();
        return;
    }
    if (const int id=fcuHit(e->position()); id>=0) {
        e->accept();
        auto* jet=dynamic_cast<AirbusFCU::Jet*>(_WorldSystem.focusedRigidBody());
        if (!jet || jet->getState()==JSONRigidBody::STATE::PLAYBACK) return;
        auto& t=jet->fcu.targets;
        const auto field=AirbusFCU::field(id,t);
        if (id==AirbusFCU::Energy && e->button()==Qt::RightButton) {
            auto* menu=new QMenu;
            connect(this,&QObject::destroyed,menu,&QObject::deleteLater);
            connect(menu,&QMenu::aboutToHide,menu,&QObject::deleteLater);
            auto option=[&](QString label,bool AirbusAT::Options::*setting) {
                auto* item=menu->addAction(label);
                item->setCheckable(true);
                item->setChecked(jet->thrustOptions.*setting);
                connect(item,&QAction::triggered,this,[this,jet,setting](bool enabled) {
                    if (_WorldSystem.focusedRigidBody()==jet && jet->getState()!=JSONRigidBody::STATE::PLAYBACK)
                        jet->thrustOptions.*setting=enabled;
                });
            };
            option(tr("Energy-aware V/S"),&AirbusAT::Options::coordinate);
            option(tr("Cruise turbulence filter"),&AirbusAT::Options::smooth);
            option(tr("Pressure reserve (requires energy-aware V/S)"),&AirbusAT::Options::robust);
            menu->popup(e->globalPosition().toPoint());
        } else if (e->button()==Qt::RightButton && field) {
            const auto f=*field;
            const double unit=f==AirbusFCU::Mach?.001:1.;
            auto* dialog=new QInputDialog;
            connect(this,&QObject::destroyed,dialog,&QObject::deleteLater);
            dialog->setAttribute(Qt::WA_DeleteOnClose);
            dialog->setWindowTitle(tr("FCU selection"));
            dialog->setLabelText(_fcuLast.value(id-1));
            dialog->setInputMode(QInputDialog::DoubleInput);
            dialog->setDoubleDecimals(f==AirbusFCU::Mach?3:0);
            dialog->setDoubleRange(unit*t.low[f],unit*t.high[f]);
            dialog->setDoubleValue(unit*t.value[f]);
            connect(dialog,&QInputDialog::doubleValueSelected,this,[this,jet,f,unit](double value){
                if (_WorldSystem.focusedRigidBody()==jet && jet->getState()!=JSONRigidBody::STATE::PLAYBACK)
                    jet->fcu.targets.set(f,std::round(value/unit));
            });
            dialog->open();
        } else if (e->button()==Qt::LeftButton) {
            _fcuPress=id;
            _fcuY=e->position().y();
            if (!field) AirbusFCU::press(*jet,id);
            update();
        }
        return;
    }
    const bool instruments = instrumentOverlaysAvailable();
    const QPoint point = framebufferPoint(e->position());
    if (e->button() == Qt::LeftButton && instruments)
    {
        const auto area = instrumentOverlayArea(size(), true);
        for (auto order = _instrumentOverlayOrder.rbegin(); order != _instrumentOverlayOrder.rend(); ++order)
        {
            const int index = *order;
            if (_instrumentOverlays[index].press(e->position(), area))
            {
                holdSidestickAtNeutral();
                raiseInstrumentOverlay(index);
                update();
                return;
            }
        }
        for (int index = 0; index < 3; ++index)
        {
            if (_cockpitInstrumentViewports[index].contains(point))
            {
                holdSidestickAtNeutral();
                _instrumentOverlays[index].toggle();
                if (_instrumentOverlays[index].visible())
                    raiseInstrumentOverlay(index);
                update();
                return;
            }
        }
    }
    if (e->button() == Qt::LeftButton && pressPlaybackPanel(e->position()))
        return;
    if (e->button() == Qt::LeftButton && _cockpitView
        && landingGearLeverAt(landingGearPanelRect()).contains(e->position()))
    {
        if (auto* aircraft = dynamic_cast<TrackerAirbusRigidBody*>(_WorldSystem.focusedRigidBody()))
        {
            _gearLeverPressed = aircraft;
            holdSidestickAtNeutral();
            update();
            return;
        }
    }
    Airport requestedAirport = _airport;
    auto action = EnvironmentControls::Action::None;
    if (e->button() == Qt::LeftButton && _environment.press(e->position(), environmentViewport(), *this,
                                                           requestedAirport, action, instruments))
    {
        if (requestedAirport != _airport)
            switchAirport(requestedAirport);
        handleSimulatorAction(action);
        update();
        return;
    }
    if (e->button() == Qt::LeftButton && _cockpitThrottleViewport.contains(point))
    {
        const QPointF designPoint(
            (point.x() - _cockpitThrottleViewport.x()) * ThrottleQuadrantRenderer::Width / _cockpitThrottleViewport.width(),
            (point.y() - _cockpitThrottleViewport.y()) * ThrottleQuadrantRenderer::Height / _cockpitThrottleViewport.height());
        if (ThrottleQuadrantRenderer::controlBounds().contains(designPoint))
        {
            auto* focus = _WorldSystem.focusedRigidBody();
            if (focus && focus->getState() != JSONRigidBody::STATE::PLAYBACK)
            {
                _throttleDragBody = focus;
                holdSidestickAtNeutral();
                dragCockpitThrottle(point.y());
            }
            return;
        }
    }
    if (e->button() == Qt::LeftButton && !activeMouseJoystickProfile() &&
        _cockpitView && mouseJoystickRect().contains(e->position()) &&
        !mouseOverInstrumentControls(e->position()))
    {
        auto* focus = _WorldSystem.focusedRigidBody();
        if (focus && focus->getState() != JSONRigidBody::STATE::PLAYBACK)
        {
            _mouseToggleBody = focus;
            update();
            return;
        }
    }
    if (!_cockpitView && _powerSliderControl.handleMouseDown({point.x(), point.y()}))
    {
        JSONRigidBody *focus = _WorldSystem.focusedRigidBody();
        if (focus && focus->getState() != JSONRigidBody::STATE::PLAYBACK)
            focus->setPower(_powerSliderControl.getValue());
        return;
    }
    if (e->button() == Qt::LeftButton && aircraftMouseCanToggleAt(e->position()))
    {
        auto* focus = _WorldSystem.focusedRigidBody();
        if (relativeMouseSelected())
        {
            if (isRunning())
                _relativeMousePressed = focus;
        }
        else
        {
            _mouseToggleBody = focus;
            holdSidestickAtNeutral();
        }
    }
}

void QtSimulatorWindow::dragCockpitThrottle(int y)
{
    auto* focus = _WorldSystem.focusedRigidBody();
    if (focus != _throttleDragBody || !focus || focus->getState() == JSONRigidBody::STATE::PLAYBACK ||
        _cockpitThrottleViewport.isEmpty())
    {
        _throttleDragBody = nullptr;
        return;
    }
    const double designY = (y - _cockpitThrottleViewport.y()) * ThrottleQuadrantRenderer::Height /
        _cockpitThrottleViewport.height();
    const auto value=ThrottleQuadrantRenderer::commandAt(designY);
    if (auto* jet=dynamic_cast<TrackerAirbusRigidBody*>(focus)) jet->moveThrottleLever(value);
    else focus->setPower(value);
    update();
}

void QtSimulatorWindow::onSize(int width, int height)
{
    _relativeMousePressed = nullptr;
    const auto profile = activeMouseJoystickProfile();
    if (profile && mouseFlightMode(*profile) == MouseFlightMode::VirtualJoystick)
    {
        holdSidestickAtNeutral();
        _mouseToggleBody = nullptr;
        _pendingMouseToggle = nullptr;
    }
    _currentDims = { width, height };
    QtGameLoop::onSize(width, height);
    _textureRenderer.onSize(0,0, width, height);
    _powerSliderControl.onSize(width, height);
    updateRelativeMouseReference();

    for(int i=0; i < 3; ++i)
    {
        OpenGLMatrixStack & mat = OpenGLPipeline::Get(i).GetProjection();
        mat.LoadIdentity();
        mat.SetPerspective(55, float(width)/height, 1, 120000);
    }
}

QtSimulatorWindow::QtSimulatorWindow() :
    _showCursor(true),
    _bUserPolygonLineView(false),
    //_paused(false),
    _font(_renderer),
    _textureRenderer(_renderer)

{
    connect(this, &QOpenGLWindow::frameSwapped, this, [this] {
        _performance.presented();
        benchmarkFramePresented();
    });
    auto* environmentTimer = new QTimer(this);
    connect(environmentTimer, &QTimer::timeout, this, [this] {
        auto& weather = _environment.weather();
        if (!isRunning() && (_environment.clock().isLive() || weather.live ||
            atmosphere().field().settings().source == Atmosphere::Source::Metar ||
            (weather.coverage > 0 && weather.windKnots > 0)))
            update();
    });
    environmentTimer->start(100);
}

QtSimulatorWindow::~QtSimulatorWindow()
{
    _approachResets.clear();
    _videoDialog.reset();
    stopDiagnosticRecording();
    delete _renderer;
}

bool QtSimulatorWindow::createFrameBufferAndShaders()
{
    _simpleShaderProgram = loadShaderProgram("shaders/simpleShader.vert", "shaders/simpleShader.frag");
    if (!_simpleShaderProgram)
        return false;

    _shadowShaderProgram = loadShaderProgram("shaders/shadowShader-mobile.vert", "shaders/shadowShader-mobile.frag");
    if (!_shadowShaderProgram)
        return false;

    _simplePrimitiveShaderProgram = loadShaderProgram("shaders/simplePrimitiveShader.vert", "shaders/simplePrimitiveShader.frag");
    if (!_simplePrimitiveShaderProgram)
        return false;

    _simpleColorPrimitiveShaderProgram = loadShaderProgram("shaders/simpleColorPrimitiveShader.vert", "shaders/simpleColorPrimitiveShader.frag");
    if (!_simpleColorPrimitiveShaderProgram)
        return false;

    _runwayLightsShader = loadShaderProgram("shaders/runwayLights.vert", "shaders/runwayLights.frag");
    if (!_runwayLightsShader)
        return false;
    _aircraftLightsShader = loadShaderProgram("shaders/aircraftLightGlow.vert", "shaders/aircraftLightGlow.frag");
    if (!_aircraftLightsShader)
        return false;

    _fontShaderProgram = loadShaderProgram("shaders/fontShader.vert", "shaders/fontShader.frag");
    if (!_fontShaderProgram)
        return false;

    _textureShaderProgram = loadShaderProgram("shaders/textureShader.vert", "shaders/textureShader.frag");
    if (!_textureShaderProgram)
        return false;

    if (!_openGLFrameBuffer.generate())
    {
        qInfo("Failed to be created. - FrameBuffer Failed");
        return false;
    }

    int f[3] = {
#ifdef ANDROID
     2, 2, 4
#else
     4, 4 ,4
#endif
    };


    if (!TextureLoader::allocateRenderTexture(_shadowDepthMap1, 512 * f[0], 512 * f[0], QOpenGLTexture::D24))
    {
        qInfo("Failed to be created. - Depth Texure Buffer Failed");
        return false;
    }


    _shadowDepthMap1.setMinMagFilters(QOpenGLTexture::Nearest, QOpenGLTexture::Nearest);

    if (!TextureLoader::allocateRenderTexture(_shadowTextureMap1, 512 * f[0], 512 * f[0], QOpenGLTexture::RGBA8_UNorm))
    {
        qInfo( "Failed to be created. - Depth Color Texure Buffer Failed");
        return false;
    }

    _cockpitPanelImage = QImage(cockpitPanelWidth, displaySize, QImage::Format_RGBA8888);
    if (_cockpitPanelImage.isNull() || !TextureLoader::allocateRenderTexture(_cockpitPanelTexture, cockpitPanelWidth, displaySize, QOpenGLTexture::RGBA8_UNorm))
    {
        qInfo("Failed to create cockpit display texture");
        return false;
    }
    if (!_airbusDisplays.initialise())
        qWarning("Could not allocate cached A320 displays; using the shared panel texture.");

    qInfo("(%s, %d) - createFrameBufferAndShaders OK", __FUNCTION__, __LINE__);

    return true;
}

bool QtSimulatorWindow::initialiseGibraltarGraphics()
{
    if (_gibraltarGraphics)
        return true;

    auto graphics = std::make_unique<GibraltarGraphics>();
    constexpr int shadowSize = 2048;
    graphics->shadowShader = loadShaderProgram("shaders/shadowShader.vert", "shaders/shadowShader.frag");
    if (!graphics->shadowShader)
        return false;

    graphics->reflectionShader = loadShaderProgram("shaders/reflectionShader.vert", "shaders/reflectionShader.frag");
    if (!graphics->reflectionShader)
        return false;

    graphics->waterShader = loadShaderProgram("shaders/water.vert", "shaders/water.frag");
    if (!graphics->waterShader)
        return false;
    // A missing or incompatible ocean shader leaves the original sea path active.
    graphics->enhancedOceanShader = loadShaderProgram("shaders/gibraltarOcean.vert", "shaders/gibraltarOcean.frag");
    if (!TextureLoader::allocateRenderTexture(graphics->shadowMap2, shadowSize, shadowSize, QOpenGLTexture::D24))
    {
        qInfo("Failed to be created. - Depth Texure 2 Buffer Failed");
        return false;
    }

    if (!TextureLoader::allocateRenderTexture(graphics->shadowMap3, shadowSize, shadowSize, QOpenGLTexture::D24))
    {
        qInfo("Failed to be created. - Depth Texure 3 Buffer Failed");
        return false;
    }
    graphics->shadowMap2.setMinMagFilters(QOpenGLTexture::Nearest, QOpenGLTexture::Nearest);
    graphics->shadowMap3.setMinMagFilters(QOpenGLTexture::Nearest, QOpenGLTexture::Nearest);

    if (!TextureLoader::allocateRenderTexture(graphics->shadowColor2, shadowSize, shadowSize, QOpenGLTexture::RGBA8_UNorm))
    {
        qInfo("Failed to be created. - Depth Color Texure 2 Buffer Failed");
        return false;
    }

    if (!TextureLoader::allocateRenderTexture(graphics->shadowColor3, shadowSize, shadowSize, QOpenGLTexture::RGBA8_UNorm))
    {
        qInfo( "Failed to be created. - Depth Color Texure 3 Buffer Failed");
        return false;
    }
    int width, height;
    GetScreenDims(width, height);
    if (width <= 0 || height <= 0)
        return false;

    if (!graphics->reflectionDepth.generateDepth(width, height))
    {
        qInfo("Depth Render buffer not complete. - FrameBuffer Failed");
        return false;
    }

    if (!TextureLoader::allocateRenderTexture(graphics->reflectionTexture, width, height, QOpenGLTexture::RGBA8_UNorm))
    {
        qInfo( "Failed to be created. - Reflection Texure");
        return false;
    }

    if (!TextureLoader::loadTexture(graphics->distortionMap, ROOT_APP_TEXTURES_DIRECTORY"dudvmap.bmp", QOpenGLTexture::LinearMipMapNearest))
    {
        qInfo("Failed to be load. - dU/dV Texure");
        return false;
    }

    if (!TextureLoader::loadTexture(graphics->normalMap, ROOT_APP_TEXTURES_DIRECTORY"normalmap.bmp", QOpenGLTexture::LinearMipMapNearest))
    {
        qInfo("Failed to be load.  - Normal Texure");
        return false;
    }

    _openGLFrameBuffer.bind();
    _openGLFrameBuffer.attachDepthRenderBuffer(graphics->reflectionDepth);
    _openGLFrameBuffer.attachColorTexture2D(0, graphics->reflectionTexture.textureId());
    const bool reflectionReady = _openGLFrameBuffer.checkFrameBufferStatusComplete() == GL_FRAMEBUFFER_COMPLETE;
    _openGLFrameBuffer.attachDepthTexture2D(graphics->shadowMap2.textureId());
    _openGLFrameBuffer.attachColorTexture2D(0, graphics->shadowColor2.textureId());
    const bool nearShadowReady = _openGLFrameBuffer.checkFrameBufferStatusComplete() == GL_FRAMEBUFFER_COMPLETE;
    _openGLFrameBuffer.attachDepthTexture2D(graphics->shadowMap3.textureId());
    _openGLFrameBuffer.attachColorTexture2D(0, graphics->shadowColor3.textureId());
    const bool farShadowReady = _openGLFrameBuffer.checkFrameBufferStatusComplete() == GL_FRAMEBUFFER_COMPLETE;
    _openGLFrameBuffer.attachDepthTexture2D(0);
    _openGLFrameBuffer.attachColorTexture2D(0, 0);
    glFunctions().glBindFramebuffer(GL_FRAMEBUFFER, defaultFramebufferObject());
    if (!reflectionReady || !nearShadowReady || !farShadowReady)
    {
        qWarning("Could not initialise Gibraltar reflection or shadow framebuffer");
        return false;
    }

    _gibraltarGraphics = std::move(graphics);
    return true;
}

bool QtSimulatorWindow::onInitialise()
{
    auto cleanup = qScopeGuard([this] { releaseGraphics(); });
    try
    {
        if (!createFrameBufferAndShaders() || !_environmentSky.initialise() || !_environmentClouds.initialise())
            return false;
        if (!_flightEffects.initialise())
            qWarning("Could not initialise flight effects");

        //_myFontTexture.loadfile("fonts/MS Shell Dlg 2-16.png");
        //_myFontTexture.loadfile("fonts/Verdana-20.png");
        //_myFontTexture.loadfile("fonts/MS Shell Dlg 2-28.png");
        //_myFontTexture.loadfile("fonts/Verdana-11-Bold.png");
        _myFontTexture.loadfile("fonts/Verdana-10.png");

        _font.selectShader(_fontShaderProgram.get());

        const auto settings = readSettings();
        const Airport preferred = settings.value(QStringLiteral("Airport")).toString() == QStringLiteral("LXGB")
            ? Airport::LXGB : Airport::EGLL;
        if (!loadAirportScene(preferred))
        {
            if (preferred == Airport::EGLL || !loadAirportScene(Airport::EGLL))
                return false;
        }

        restoreSettings(settings);
        if (_airport == preferred)
        {
            _WorldSystem.persistReadState(settings);
            _WorldSystem.updateCameraView();
            _camera.setRemoteViewPtr(_WorldSystem.getCameraView());
            _camera.fastForwardLocalView();
        }

        OnInitPolyMode();

        glEnable(GL_DEPTH_TEST);

        glBlendFunc( GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA );
        //glPolygonMode(GL_FRONT_AND_BACK, GL_LINE );

        glClearColor(0.0f,0.0f,0.0f, 1.0f);

    #if defined _DEBUG
        setFramePerSecond(30);
    #else
        setFramePerSecond(40);
    #endif

        glClearStencil(0);

        setTitle(QStringLiteral("OpenGL Simulation by Mo"));

        /*_runwayscene.setPosition(GPSLocation(51.46158,-0.459402)+ VectorD(120,0,-325) );
        _runwaylites.setPosition(GPSLocation(51.46158,-0.459402) + GPSLocation(0.0032569999999978450, -0.014778000000000013) );
        _runwaylites.setOrientation(0,90,0);
        _runwaylites2.setPosition(_runwaylites.getGPSLocation() + VectorD(2600,0,0));
        _runwaylites2.setOrientation(0,270,0);
        _londonTile.setPosition(_runwayscene.getGPSLocation() + VectorD(1000,0,-1000)  );
        _waterTile.setPosition( GPSLocation(51.46158,-0.459402) + VectorD(0,0,500 ));
    */

    //	_crossRoads.setPosition( GPSLocation(51.4648,-0.4719087,0) + VectorD(-200,0,-200) );

        //_ringRoad.Initialise( 7, -1, 10, 10 );
        //_ringRoad.Initialise( 10, -0.2, 50, 1 );
        /*_ringRoad.Initialise( 10, -0.05, 15, 1 );
        _ringRoad.setPosition( _crossRoads.getGPSLocation() + VectorD(-50,0,-100) );
        _ringRoad.setOrientation(0,0,0);*/

    //	_trainA.setPosition( _ringRoad.getGPSLocation() + VectorD(100,0,0) );
    //	_trainA.setOrientation(0,0,0);

        /*_londonTile.initialise();
        _runwaylites.initialiseSides();
        _runwaylites.initialise();
        _runwaylites2.initialise();

        _runwayscene.CurveScenery();
        _londonTile.CurveScenery();*/

    //	_towTruck.setPosition(GPSLocation(51.4648,-0.4719087,0) + VectorD(-10,0,0));
    //	_towTruck.setOrientation(0,0,0);
    //	_towBar.setPosition(GPSLocation(51.4648,-0.4719087,0)+ VectorD(-15,0,0));
    //	_towBar.setOrientation(0,0,0);

        /*_flatLifter.setPosition( GPSLocation(51.4648,-0.4719087,0) + VectorD(0,0,-200) );
        _flatLifter.initSpeedAndPos();*/

        //_londonTile.Attach(&_WorldSystem );
        //_towTruck.Attach( &_WorldSystem );
        //_towBar.Attach( &_WorldSystem );
    #if defined SATELLITE_RUNWAY
        //_runwayscene.Attach( &_WorldSystem );
    #endif
        //_heathrowTower.Attach( &_WorldSystem );
        //_runwaylites.Attach( &_WorldSystem );
        //_runwaylites2.Attach( &_WorldSystem );
        //_aircraftCarrier.Attach( &_WorldSystem );
        //_flatLifter.Attach( &_WorldSystem );
        //_crossRoads.Attach( &_WorldSystem );
        //_ringRoad.Attach( &_WorldSystem );

        //_trainA.Attach(&_WorldSystem );
        //_harrierJumpJet.Attach(&_WorldSystem );

    //#define __WATER__
    #if !defined _DEBUG
    #if defined __WATER__
        _waterTile.initialise();
        _waterTile.CurveScenery();
        _waterTile.Attach( &_WorldSystem );
    #endif
    #endif

        _towTruckSpring.setMass( 2000 );
        _towTruckSpring.setEquilibrium( 0.1f );
        _towTruckSpring.setMax( 0.75f);
        _towTruckSpring.setMu( 20000.0f );

        /*static_cast< ConstrainedSpring<0,TowTruckRigidBody<TowTruck>>*>( &_towTruck)
            ->setPartner<0,TowBarRigidBody<TowBar>,ConstrainedSpringForceGenerator>( VectorD(0, 0.47f, 3.69f ), &_towBar, VectorD(0, 0.56f, -3.09f), &_towTruckSpring );

        static_cast< ConstrainedSpring<1,TowTruckRigidBody<TowTruck>>*>( &_towTruck)
            ->setPartner<1,TowBarRigidBody<TowBar>,ConstrainedSpringForceGenerator>( VectorD(0, 0.47f, -3.69f ), &_towBar, VectorD(0, 0.56f, -3.09f), &_towTruckSpring);

        static_cast< WheelConstrainedSpring<0,BAAirbus320JSONRigidBody<AirbusAircaft>>*>( &_airbusAircraft )
            ->setPartner<2,TowBarRigidBody<TowBar>,ConstrainedSpringForceGenerator>( VectorD(0, 0.47f-0.47f, -12.30f ), &_towBar, VectorD(0, 0.47f, 2.6f), &_towTruckSpring);*/

        TextureLoader::loadTexture(_runway1, "images/myrunway1.png", QOpenGLTexture::Nearest);

        TextureLoader::loadTexture(_runway2, "images/myrunway2.png", QOpenGLTexture::Nearest);
        TextureLoader::loadTexture(_slopeGrass, "images/grass_slope.png");


        _powerSliderControl.setRange(0, 100);
        _powerSliderControl.setTickValue(5);
        _powerSliderControl.setRateValue(50);
        _powerSliderControl.setDimensions(OpenGLSliderControl::Orient_Vertical, 0.95, 0.5, 0.05, 0.7);
        _powerSliderControl.setVAlignment(OpenGLSliderControl::Align_Middle);
        _powerSliderControl.setHAlignment(OpenGLSliderControl::Align_High);
    }
    catch (std::string str)
    {
        qInfo( "Error :%s:", str.c_str());
        return false;
    }

    cleanup.dismiss();
    return true;
}

void QtSimulatorWindow::refreshActiveCamera(bool snap)
{
    if(SimulationTiming::config.mode)SimulationTiming::presentation.clear();
    releaseRelativeMouse();
    _airbusDisplays.invalidate();
    _flightEnvelope.reset();
    _performance.resetFrameHistory();
    releaseInstrumentOverlays();
    _mouseToggleBody = nullptr;
    _pendingMouseToggle = nullptr;
    _mouseNeutralBody = nullptr;
    auto* focus = _WorldSystem.focusedRigidBody();
    if (focus && focus->isUsingMouse() && activeMouseJoystickProfile())
    {
        if (relativeMouseSelected() && focus->getState() != JSONRigidBody::STATE::PLAYBACK)
        {
            // This profile may have changed while another aircraft had focus.
            focus->clearMouseFlightCommands();
            focus->setUsingMouse(false);
        }
        else
            _mouseNeutralBody = focus;
    }
    _WorldSystem.updateCameraView();
    auto* view = _WorldSystem.getCameraView();
    _camera.setRemoteViewPtr(view);
    if (snap || !isRunning() || !view->getSmoothMode() || _WorldSystem.isHandheldCamera())
    {
        _camera.fastForwardLocalView();
        ensureCameraAboveGround();
    }
    update();
}

void QtSimulatorWindow::ensureCameraAboveGround()
{
    HeightData data;
    _WorldSystem.getHeightFromPosition( _camera.localView()->getPosition(), data );
    float fMinHeight = _camera.inTraverseMode() ? 5.0f : 0.5f;

    if( data.Height() < fMinHeight )
    {
        GPSLocation loc = _camera.localView()->getPosition();
        loc._height = loc._height - data.Height() + fMinHeight;
        _camera.localView()->setPosition(loc);
    }
}

bool QtSimulatorWindow::loadAirportScene(Airport airport)
{
    Proving::lab={};
    stuntScene=nullptr;
    savedStuntView.reset();
    if (airport == Airport::LXGB && !initialiseGibraltarGraphics())
        return false;

    cancelPendingApproachResets();
    releaseRelativeMouse();
    stopDiagnosticRecording();
    if (_aerodynamicWindow)
        _aerodynamicWindow->clearSnapshot();
    releasePlaybackPanel();
    _camera.setRemoteViewPtr(nullptr);
    _renderer->unBindTexture();
    auto* previousOceanCarrier = _oceanCarrier;
    _oceanCarrier = nullptr;
    if (!_WorldSystem.onInitialise(airport))
    {
        // A failed terrain load leaves the previous scene owned by WorldSystem.
        _oceanCarrier = previousOceanCarrier;
        _camera.setRemoteViewPtr(_WorldSystem.getCameraView());
        if (_airport == Airport::EGLL)
            _gibraltarGraphics.reset();
        qWarning("Could not load terrain for %s", airport == Airport::LXGB ? "LXGB" : "EGLL");
        return false;
    }

    _renderer->releaseProgram();
    if (airport == Airport::EGLL)
        _gibraltarGraphics.reset();
    _flightEffects.clear();
    _flowFocus=nullptr;
    _flowLastRequest=-1;
    _shownFlow.reset();
    _flowView.reset();
    _trackerAircraft.clear();
    _sr22 = nullptr;
    _harrier = nullptr;
    _throttleDragBody = nullptr;
    _cockpitThrottleViewport = {};
    _cockpitView = false;
    _pfdBody = nullptr;
    _flightDirectorBody = nullptr;
    _pfdParameters = {};
    _ndParameters = {};
    _renderedPfdParameters.reset();
    _renderedNdParameters.reset();
    _renderedThrottle.reset();
    _renderedEngines = {};
    _renderedHighLift.reset();
    _renderedPistonInstruments.reset();
    _airbusDisplays.invalidate();
    _flightDirector = {};
    _flightDirectorFrameMs = 0;
    _airportIls[static_cast<int>(_airport)] = _ilsRunway;
    _nUVOffset = 0.0f;
    _oceanSeconds = 0.0;
    _brakesSelected = false;
    _gearLeverPressed = nullptr;
    _mouseToggleBody = nullptr;
    _mouseNeutralBody = nullptr;
    _pendingMouseToggle = nullptr;

    const bool gibraltar = airport == Airport::LXGB;
    _trackerAircraft.push_back(new BAAirbus320JSONRigidBody(gibraltar ? "BAA320:A320_LXGB" : "BAA320:A320_A_GIB"));
    _trackerAircraft.push_back(new BAAirbus380JSONRigidBody(gibraltar ? "BAA380:A380_LXGB" : "BAA380:A380_A_GIB"));
    for (auto* aircraft : _trackerAircraft)
        if (auto* airbus=dynamic_cast<TrackerAirbusRigidBody*>(aircraft))
            airbus->readFlightControlPreferences();
    for (auto* aircraft : _trackerAircraft)
        _WorldSystem.addJSONBody(aircraft);

    _harrier = new HarrierJSONRigidBody(gibraltar ? "Harrier:Harrier_A_GIB" : "Harrier:Harrier_EGLL");
    _WorldSystem.addJSONBody(_harrier);
    if (gibraltar)
    {
        auto* carrier = new AircraftCarrierJSONRigidBody("AircraftCarrier:Carrier_A_GIB", airport);
        _WorldSystem.addJSONBody(carrier);
        _oceanCarrier = carrier;
        _WorldSystem.addStaticJSONBody(new GibraltarTowerRigidBody);
    }
    else
    {
        auto cirMesh = std::make_unique<CircularRunwayMeshModel>();
        cirMesh->setTextureName("circular_runway_asphalt.png");
        cirMesh->Build(40, 1750, 180, 20, 50);

        auto cirBody = std::make_unique<CircularRunwayRigidBody>("cirrun");
        cirBody->setPosition(GPSLocation(51.441866, -0.465477));
        cirBody->setEuler(0, 0, 0);
        cirBody->setMass(100);
        cirBody->setMeshModel(cirMesh.release());
        _WorldSystem.addStaticJSONBody(cirBody.release());
        _WorldSystem.addStaticJSONBody(new HeathrowTowerRigidBody);
        _WorldSystem.addStaticJSONBody(new HeathrowRadarRigidBody);
    }

    _WorldSystem.addJSONBody(new AudiA8RigidBody);
    try
    {
        auto sr22 = std::make_unique<SR22RigidBody>(airport);
        _WorldSystem.addJSONBody(sr22.get());
        _sr22 = sr22.release();
    }
    catch (const std::exception& error)
    {
        qWarning("SR22 unavailable: %s", error.what());
    }
    catch (const std::string&)
    {
        qWarning("SR22 aerodynamic geometry could not be parsed");
    }

    _airport = airport;
    const auto previousIls = _airportIls[static_cast<int>(airport)];
    _ilsRunway = _WorldSystem.hasIlsApproach(previousIls) ? previousIls : IlsRunway::Off;
    _environment.weather().refreshForAirport();
    _cloudClock.invalidate();
    _WorldSystem.spawnAirportVehicles(airport);
    _WorldSystem.loadBodyRecorderedData();
    _WorldSystem.resetAirportCamera();
    _camera.setRemoteViewPtr(_WorldSystem.getCameraView());
    _camera.fastForwardLocalView();
    ensureCameraAboveGround();
    return true;
}

bool QtSimulatorWindow::switchAirport(Airport airport)
{
    if (benchmarkRunning())
        return false;
    if (airport == _airport)
        return true;
    stopDiagnosticRecording();
    if (!confirmDiscardUnsavedReplays())
        return false;
    const bool wasRunning = isRunning();
    setRunning(false);
    makeCurrent();
    const bool current = context() && QOpenGLContext::currentContext() == context();
    const bool loaded = current && loadAirportScene(airport);
    if (current)
        doneCurrent();
    else
        qWarning("Airport switch requires the simulator's OpenGL context");

    setRunning(wasRunning);
    if (loaded)
    {
        configureAtmosphere(atmosphere().field().settings());
        saveSettings();
    }
    else
        QMessageBox::warning(nullptr, QStringLiteral("Airport change"),
            QStringLiteral("Could not load %1. The current airport is still active.")
                .arg(airport == Airport::LXGB ? QStringLiteral("LXGB") : QStringLiteral("EGLL")));
    return loaded;
}

bool QtSimulatorWindow::confirmDiscardUnsavedReplays()
{
    const auto& vehicles = _WorldSystem.replayVehicles();
    if (std::none_of(vehicles.begin(), vehicles.end(), [](const auto* body) { return body->hasUnsavedReplay(); }))
        return true;
    return QMessageBox::warning(_aerodynamicWindow.get(), tr("Unsaved flight recording"),
        tr("A recording is still in memory. Cancel to keep it and use Save Replay As, or discard it to continue."),
        QMessageBox::Discard | QMessageBox::Cancel, QMessageBox::Cancel) == QMessageBox::Discard;
}

bool QtSimulatorWindow::canClose()
{
    if (benchmarkRunning())
    {
        cancelPerformanceBenchmark();
        return false;
    }
    if (benchmarkPackaging())
        return false;
    stopDiagnosticRecording();
    return confirmDiscardUnsavedReplays();
}

QString QtSimulatorWindow::loadReplayEntry(const ReplayLibrary::Entry& entry)
{
    if (benchmarkRunning())
        return tr("Cancel the performance benchmark before changing the replay.");
    if (!entry.native || _videoCapture || (_videoDialog && _videoDialog->isVisible()) ||
        (_aerodynamicWindow && _aerodynamicWindow->isRecording()))
        return tr("Finish the active recording or export before opening another replay.");
    if (!entry.airport.isEmpty() &&
        !switchAirport(entry.airport == QStringLiteral("LXGB") ? Airport::LXGB : Airport::EGLL))
        return tr("Could not switch to the replay airport.");

    auto* focus = _WorldSystem.focusedRigidBody();
    JSONRigidBody* target = nullptr;
    int best = 0;
    bool ambiguous = false;
    for (auto* body : _WorldSystem.replayVehicles())
    {
        if (!body->getShowState() || !body->getFlightRecorder().accepts(*entry.native))
            continue;
        const auto id = QString::fromStdString(body->getID());
        if (!entry.aircraft.isEmpty() && ReplayLibrary::aircraftCode(id) != entry.aircraft)
            continue;
        const int rank = id == entry.bodyId ? 3 : body == focus ? 2 : 1;
        if (rank > best)
        {
            best = rank;
            target = body;
            ambiguous = false;
        }
        else if (rank == best)
            ambiguous = true;
    }
    if (!target || ambiguous)
        return tr("Could not identify a compatible vehicle. Select the original vehicle and airport and try again.");
    if (target->hasUnsavedReplay() &&
        QMessageBox::warning(_aerodynamicWindow.get(), tr("Unsaved flight recording"),
            tr("This vehicle has a recording in memory. Cancel to save it first, or replace it with the selected replay."),
            QMessageBox::Discard | QMessageBox::Cancel, QMessageBox::Cancel) != QMessageBox::Discard)
        return tr("Kept the replay in memory.");
    if (!target->loadRecorder(entry.path.toStdString()))
        return tr("Could not load the recording. It may be damaged or incompatible with this vehicle.");

    cancelPendingApproachResets();
    releasePlaybackPanel();
    releaseRelativeMouse();
    if (focus && focus != target && focus->getState() == JSONRigidBody::STATE::PLAYBACK)
        focus->setState(JSONRigidBody::STATE::NORMAL);
    _WorldSystem.focusReplayVehicle(target);
    target->setState(JSONRigidBody::STATE::PLAYBACK);
    if (_aerodynamicWindow)
        _aerodynamicWindow->clearSnapshot();
    seekPlayback(*target, 0.0);
    return {};
}

void QtSimulatorWindow::onUnInitialise()
{
    QToolTip::hideText();
    // Join isolated trim work without applying its results during teardown.
    if (!_approachResets.empty())
    {
        qInfo("Draining %zu pending approach reset jobs", _approachResets.size());
        _approachResets.clear();
        qInfo("Pending approach reset jobs drained");
    }
    if (_videoDialog)
    {
        _videoDialog->abortForShutdown();
        _videoDialog.reset();
    }
    stopDiagnosticRecording();
    saveSettings();
    _aerodynamicWindow.reset();
    releaseGraphics();
}

void QtSimulatorWindow::releaseGraphics()
{
    _flowView.release();
    releaseRelativeMouse();
    _renderer->releaseProgram();
    _renderer->unBindTexture();
    _font.selectShader(nullptr);
    _camera.setRemoteViewPtr(nullptr);
    _trackerAircraft.clear();
    _sr22 = nullptr;
    _harrier = nullptr;
    _oceanCarrier = nullptr;
    _WorldSystem.unloadAirportScene();
    _gibraltarGraphics.reset();
    _environmentSky.release();
    _environmentClouds.release();
    _flightEffects.release();
    _shadowDepthMap1.destroy();
    _shadowTextureMap1.destroy();
    _fcuTexture.destroy();
    _cockpitPanelTexture.destroy();
    _airbusDisplays.release();
    _performance.release();
    _runway1.destroy();
    _runway2.destroy();
    _slopeGrass.destroy();
    _myFontTexture.texture().destroy();
    _simpleShaderProgram.reset();
    _shadowShaderProgram.reset();
    _simplePrimitiveShaderProgram.reset();
    _simpleColorPrimitiveShaderProgram.reset();
    _runwayLightsShader.reset();
    _aircraftLightsShader.reset();
    _fontShaderProgram.reset();
    _textureShaderProgram.reset();
}

void QtSimulatorWindow::commandLandingGear()
{
    if (!isRunning())
        return;
    auto* aircraft = dynamic_cast<TrackerAirbusRigidBody*>(_WorldSystem.focusedRigidBody());
    if (aircraft && !aircraft->toggleLandingGear())
        qInfo("Gear command unavailable on ground or during replay");
}

QRectF QtSimulatorWindow::landingGearPanelRect() const
{
    const QSizeF view = environmentViewport();
    const qreal scale = std::max(0.0, std::min({1.0, view.width() / 350.0, view.height() / 190.0}));
    const QSizeF size(gearPanelWidth * scale, gearPanelHeight * scale);
    return QRectF(QPointF(view.width() - size.width() - 8 * scale,
                          view.height() - size.height() - 8 * scale), size);
}

void QtSimulatorWindow::paintLandingGearPanel(QPainter& painter, TrackerAirbusRigidBody& aircraft) const
{
    const QRectF panel = landingGearPanelRect();
    const qreal scale = panel.width() / gearPanelWidth;
    if (scale <= 0.0)
        return;

    const LandingGearState state = aircraft.landingGearState();
    const bool enabled = isRunning() && aircraft.getState() != JSONRigidBody::STATE::PLAYBACK;
    const double travelled = state.commandedDown ? state.extension : 1.0 - state.extension;
    const double travelTime = travelled * AircraftLandingGear::travelSeconds;
    const bool amber = !state.upLocked() && !state.downLocked() && std::fmod(travelTime, 0.8) < 0.4;
    const QColor lamp = state.downLocked() ? QColor(77, 225, 124)
                      : amber ? QColor(255, 188, 65) : QColor(58, 68, 80);

    painter.save();
    painter.translate(panel.topLeft());
    painter.scale(scale, scale);
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(22, 32, 44, 232));
    painter.drawRoundedRect(QRectF(0, 0, gearPanelWidth, gearPanelHeight), 6, 6);

    QFont font = painter.font();
    font.setPixelSize(10);
    font.setWeight(QFont::DemiBold);
    painter.setFont(font);
    painter.setPen(QColor(235, 243, 251));
    painter.drawText(QRectF(8, 7, 94, 16), Qt::AlignCenter, QStringLiteral("LANDING GEAR"));

    const QString labels[] = {QStringLiteral("NOSE"), QStringLiteral("LEFT"), QStringLiteral("RIGHT")};
    for (int i = 0; i < 3; ++i)
    {
        const qreal x = 8 + i * 32;
        painter.setPen(Qt::NoPen);
        painter.setBrush(lamp);
        painter.drawEllipse(QPointF(x + 15, 37), 5, 5);
        painter.setPen(QColor(235, 243, 251));
        painter.drawText(QRectF(x, 49, 30, 16), Qt::AlignCenter, labels[i]);
    }

    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(12, 19, 28));
    painter.drawRoundedRect(gearLeverRect, 5, 5);
    painter.setPen(QColor(173, 189, 204));
    painter.drawText(QRectF(110, 9, 30, 17), Qt::AlignCenter, QStringLiteral("UP"));
    painter.drawText(QRectF(110, 52, 30, 17), Qt::AlignCenter, QStringLiteral("DOWN"));
    const qreal leverY = state.commandedDown ? 55 : 12;
    const QRectF handle(141, leverY, 7, 12);
    painter.setPen(Qt::NoPen);
    painter.setBrush(enabled ? QColor(79, 123, 184) : QColor(59, 76, 96));
    painter.drawRoundedRect(handle, 3, 3);
    painter.setPen(QColor(235, 243, 251));
    painter.drawLine(QPointF(handle.left() + 2, handle.center().y()),
                     QPointF(handle.right() - 2, handle.center().y()));
    painter.restore();
}

AerodynamicDiagnosticsWindow& QtSimulatorWindow::aerodynamicWindow()
{
    if (!_aerodynamicWindow)
    {
        _aerodynamicWindow = std::make_unique<AerodynamicDiagnosticsWindow>(*this,
            [this](const std::string& id) -> BAAirbus320JSONRigidBody* {
                if (id.empty())
                    return dynamic_cast<BAAirbus320JSONRigidBody*>(_WorldSystem.focusedRigidBody());
                for (auto* aircraft : _trackerAircraft)
                    if (aircraft->getID() == id)
                        return dynamic_cast<BAAirbus320JSONRigidBody*>(aircraft);
                return nullptr;
            },
            [this] { return _WorldSystem.focusedRigidBody(); },
            [this] { return _airport == Airport::LXGB ? QStringLiteral("LXGB") : QStringLiteral("EGLL"); },
            _diagnosticsDirectory, [this] { showVideoExport(); },
            [this](const auto& condition, const auto& point, bool ils) {
                return applyA320TrimSolution(condition, point, ils);
            }, [this](const auto& entry) { return loadReplayEntry(entry); },
            [this] { toggleMemoryReplay(); });
    }
    return *_aerodynamicWindow;
}

QString QtSimulatorWindow::applyA320TrimSolution(const A320TrimCondition& condition, const A320TrimPoint& point, bool useIls)
{
    auto* aircraft = dynamic_cast<BAAirbus320JSONRigidBody*>(_WorldSystem.focusedRigidBody());
    if (!aircraft || aircraft->getState() != JSONRigidBody::STATE::NORMAL || !aircraft->getShowState())
        return tr("Focus a live A320 and leave recording or playback before applying trim.");
    if (_videoCapture || (_aerodynamicWindow && _aerodynamicWindow->isRecording()))
        return tr("Finish video export or diagnostic recording before applying trim.");

    auto position = aircraft->getGPSLocation();
    position._height = static_cast<float>(condition.altitudeM);
    double heading = aircraft->getEuler().y;
    if (useIls)
    {
        const auto approach = _WorldSystem.ilsApproachAtAltitude(_ilsRunway, condition.altitudeM);
        if (!approach)
            return tr("The selected ILS has no suitable start at the test altitude.");
        position = approach->first;
        heading = approach->second;
    }
    if (!aircraft->initialiseTrimState(condition, point, position, heading))
        return tr("Could not apply trim at this position. Check the terrain clearance.");

    finishFlightPlacement(true);
    return {};
}

QString QtSimulatorWindow::applyFlightCalibration(const FlightCalibration::Result& result, bool useIls)
{
    if (benchmarkRunning())
        return tr("Cancel the performance benchmark before applying calibration.");
    auto* aircraft = _WorldSystem.focusedRigidBody();
    if (!aircraft || aircraft->getState() != JSONRigidBody::STATE::NORMAL || !aircraft->getShowState())
        return tr("Focus the corresponding live aircraft and leave recording or playback before applying trim.");
    if (_videoCapture || (_aerodynamicWindow && _aerodynamicWindow->isRecording()))
        return tr("Finish video export or diagnostic recording before applying trim.");

    auto position = aircraft->getGPSLocation();
    position._height = static_cast<float>(result.condition.altitudeM);
    double heading = aircraft->getEuler().y;
    if (useIls && result.input.test == A320TrimCase::Approach)
    {
        const auto approach = _WorldSystem.ilsApproachAtAltitude(_ilsRunway, result.condition.altitudeM);
        if (!approach)
            return tr("The selected ILS has no suitable start at the test altitude.");
        position = approach->first;
        heading = approach->second;
    }
    if (!FlightCalibration::apply(result, *aircraft, _WorldSystem, position, heading))
        return tr("Could not apply trim. Check the selected aircraft, result validity and terrain clearance.");
    finishFlightPlacement(true);
    return {};
}

void QtSimulatorWindow::finishFlightPlacement(bool pause)
{
    cancelPendingApproachResets();
    if (pause)
        setRunning(false);
    _pendingMouseToggle = nullptr;
    _throttleDragBody = nullptr;
    _flightDirector = {};
    _flightDirectorBody = nullptr;
    _pfdBody = nullptr;
    if (_aerodynamicWindow)
        _aerodynamicWindow->clearSnapshot();
    refreshActiveCamera(true);
    updateInstruments(0);
    resetTimer();
    update();
}

void QtSimulatorWindow::stopDiagnosticRecording()
{
    if (_aerodynamicWindow)
        _aerodynamicWindow->stopRecording();
}

void QtSimulatorWindow::toggleFlightRecording()
{
    if (!_videoCapture && !benchmarkRunning())
        aerodynamicWindow().toggleRecording(true);
}

void QtSimulatorWindow::toggleMemoryReplay()
{
    if (benchmarkRunning())
        return;
    auto* body = _WorldSystem.focusedRigidBody();
    if (_videoCapture || (_videoDialog && _videoDialog->isVisible()) ||
        (_aerodynamicWindow && _aerodynamicWindow->isRecording()) || !body ||
        !body->getFlightRecorder().hasRecording())
        return;

    cancelPendingApproachResets();
    releaseRelativeMouse();
    releasePlaybackPanel();
    if (body->getState() == JSONRigidBody::STATE::PLAYBACK)
    {
        body->setState(JSONRigidBody::STATE::NORMAL);
        _airbusDisplays.invalidate();
        _flightEffects.resetReplay();
        resetTimer();
        refreshActiveCamera(true);
        update();
    }
    else
    {
        body->setState(JSONRigidBody::STATE::PLAYBACK);
        seekPlayback(*body, 0.0);
    }
    if (_aerodynamicWindow)
        _aerodynamicWindow->clearSnapshot();
}

void QtSimulatorWindow::onKeyDown(QKeyEvent* e)
{
    const int key = e->key();
    if (key==SimulatorShortcuts::windTunnel && e->modifiers()==SimulatorShortcuts::windTunnelModifiers && !e->isAutoRepeat())
    {
        if (_flowMode==AeroFlow::Mode::Tunnel) setFlowMode(AeroFlow::Mode::Off);
        else
        {
            setFlowMode(AeroFlow::Mode::Tunnel);
            aerodynamicWindow().showWindTunnel();
        }
        return;
    }
    if (_flowMode==AeroFlow::Mode::Tunnel && key!=SimulatorShortcuts::diagnostics)
        return;
    if (benchmarkRunning() && key != SimulatorShortcuts::diagnostics)
        return;
    if (key==Qt::Key_Backspace && e->modifiers()==Qt::NoModifier && !e->isAutoRepeat())
    {
        if (auto* airbus=dynamic_cast<TrackerAirbusRigidBody*>(_WorldSystem.focusedRigidBody()))
            airbus->disconnectAutopilot("Keyboard disconnect");
        return;
    }
    if (key == SimulatorShortcuts::csvRecord)
    {
        if (e->isAutoRepeat())
            return;
        const auto modifiers = e->modifiers() &
            (Qt::ControlModifier | Qt::ShiftModifier | Qt::AltModifier | Qt::MetaModifier);
        if (modifiers == SimulatorShortcuts::csvModifier || modifiers == Qt::ShiftModifier)
            toggleFlightRecording();
        else if (modifiers == Qt::AltModifier)
            handleSimulatorAction(EnvironmentControls::Action::Playback);
        else if (modifiers == Qt::NoModifier)
        {
            releaseRelativeMouse();
            setRunning(!isRunning());
        }
        return;
    }
    if (key == SimulatorShortcuts::landingLights)
    {
        if (!e->isAutoRepeat())
        {
            _environment.toggleLandingLights();
            update();
        }
        return;
    }
    if (key == SimulatorShortcuts::diagnostics)
    {
        if (e->isAutoRepeat())
            return;
        aerodynamicWindow().showAndActivate();
        return;
    }
    if (key == SimulatorShortcuts::landingGear)
    {
        if (e->isAutoRepeat())
            return;
        if (e->modifiers().testFlag(Qt::ShiftModifier))
        {
            if (auto* airbus=dynamic_cast<TrackerAirbusRigidBody*>(_WorldSystem.focusedRigidBody());
                airbus && airbus->getState()!=JSONRigidBody::STATE::PLAYBACK)
                airbus->spoilerController().armed=!airbus->spoilerController().armed;
        }
        else
            commandLandingGear();
        update();
        return;
    }
    if (key == SimulatorShortcuts::livery)
    {
        auto* focus = _WorldSystem.focusedRigidBody();
        auto* airbus = dynamic_cast<TrackerAirbusRigidBody*>(focus);
        auto* exterior = airbus ? &airbus->exterior()
            : _sr22 && focus == _sr22 ? &_sr22->exterior()
            : _harrier && focus == _harrier ? &_harrier->exterior() : nullptr;
        if (!e->isAutoRepeat() && exterior)
        {
            if (e->modifiers().testFlag(Qt::ShiftModifier))
                exterior->cycleForcedLod();
            else
                exterior->cycleLivery();
            update();
        }
        return;
    }
    if (key == SimulatorShortcuts::ils)
    {
        if (!e->isAutoRepeat())
        {
            cancelPendingApproachResets();
            if (e->modifiers().testFlag(Qt::ShiftModifier))
                _ilsRunway = IlsRunway::Off;
            else
            {
                do
                {
                    _ilsRunway = static_cast<IlsRunway>((static_cast<int>(_ilsRunway) + 1) % static_cast<int>(IlsRunway::Count));
                } while (_ilsRunway != IlsRunway::Off && !_WorldSystem.hasIlsApproach(_ilsRunway));
            }
            _flightDirector = {};
            update();
        }
        return;
    }
    if (key == SimulatorShortcuts::resetApproach)
    {
        if (!e->isAutoRepeat())
            handleSimulatorAction(EnvironmentControls::Action::ResetApproach);
        return;
    }
    JSONRigidBody *pBody = _WorldSystem.focusedRigidBody();
    const bool bShiftPressed = e->modifiers().testFlag(Qt::ShiftModifier);

    if (key == Qt::Key_F5)
    {
        if (!e->isAutoRepeat())
            handleSimulatorAction(EnvironmentControls::Action::ResetPosition);
        return;
    }

    if(pBody)
    {
        if ((key==Qt::Key_F3 || key==Qt::Key_F4) && !e->isAutoRepeat())
        {
            if (key==Qt::Key_F3 && e->modifiers()==Qt::ControlModifier)
            {
                if (auto* airbus=dynamic_cast<TrackerAirbusRigidBody*>(pBody);
                    airbus && airbus->getState()!=JSONRigidBody::STATE::PLAYBACK)
                {
                    auto& controller=airbus->spoilerController();
                    controller.speedbrake=controller.speedbrake>0 ? 0 : 1;
                }
            }
            else if (!bShiftPressed)
                pBody->airSpoilerToggle(key==Qt::Key_F3);
            else if (auto* airbus=dynamic_cast<TrackerAirbusRigidBody*>(pBody))
                airbus->toggleSpoilers(key==Qt::Key_F3 ? AirbusSpoilers::Mode::Speedbrake : AirbusSpoilers::Mode::GroundDump);
        }

        if( key == Qt::Key_F1)
            pBody->airFlapIncr( -1 );

        if( key == Qt::Key_F2)
            pBody->airFlapIncr( 1 );

    }

    if( key == Qt::Key_F)
    {
        cancelPendingApproachResets();
        stopDiagnosticRecording();
        if (auto* audi = dynamic_cast<AudiA8RigidBody*>(pBody))
            if (audi->getState() != JSONRigidBody::STATE::PLAYBACK)
                audi->clearDriveInput();
        if (bShiftPressed)
            _WorldSystem.prevFocusedRigidBody();
        else
            _WorldSystem.nextFocusedRigidBody();
        refreshActiveCamera();
    }

    if( _WorldSystem.onSyncKeyPress())
        return;

    if( key == Qt::Key_P )
    {
        _bUserPolygonLineView = !_bUserPolygonLineView;
        update();
    }

    if( key == Qt::Key_D )
    {
        if( bShiftPressed)
            global_info = !global_info;
        else
            global_fg_debug = !global_fg_debug;
    }

    if( !isRunning() )
    {
        processInputsForCamera();
        ensureCameraAboveGround();

        update();
    }

    if( key == Qt::Key_F6 )
    {
        if( bShiftPressed )
            _WorldSystem.prevView();
        else
            _WorldSystem.nextView();
        refreshActiveCamera();
    }

    if( key == Qt::Key_F8 )
    {
        if( bShiftPressed )
        {
            global_force_lines_debug = (__global_force_lines_debug)((int)global_force_lines_debug-1);
            if( (int)global_force_lines_debug <= (int)__global_force_lines_debug::force_lines_begin )
                global_force_lines_debug = (__global_force_lines_debug)(int)(__global_force_lines_debug::force_lines_end-1);
        }
        else
        {
            global_force_lines_debug =(__global_force_lines_debug) ((int)global_force_lines_debug+1);
            if( (int)global_force_lines_debug >= (int)__global_force_lines_debug::force_lines_end )
                global_force_lines_debug = (__global_force_lines_debug)(int)(__global_force_lines_debug::force_lines_begin+1);
        }
    }
}

void QtSimulatorWindow::onUpdate()
{
    if (_videoCapture)
        return;
    const auto* mouseFocus = _WorldSystem.focusedRigidBody();
    if (_relativeMouseBody &&
        (!isRunning() || !isActive() || mouseFocus != _relativeMouseBody ||
         !_relativeMouseBody->getShowState() || _relativeMouseBody->getState() == JSONRigidBody::STATE::PLAYBACK))
        releaseRelativeMouse();
    updateRelativeMouseReference(); // Also catches window moves and monitor DPI changes.
    _performance.beginFrame(frameIntervalMilliseconds());
    float dt = frameTime();

    if (const double interval = frameIntervalMilliseconds(); interval > 0.0)
    {
        _frameIntervals[_nextFrameInterval] = interval;
        _nextFrameInterval = (_nextFrameInterval + 1) % _frameIntervals.size();
    }
    if (updateBenchmarkReplay(dt))
    {
        updateInstruments(dt);
        return;
    }
    using namespace SimulationTiming;
    const auto timing=SimulationTiming::config;
    auto* body=_WorldSystem.focusedRigidBody();
    const bool fixed=timing.mode && _flowMode!=AeroFlow::Mode::Tunnel &&
        body && body->getState()!=JSONRigidBody::STATE::PLAYBACK;
    auto& wheels=AudiPresentation::wheels;
    auto* audi=dynamic_cast<AudiA8RigidBody*>(body);
    if(audi && audi->getState()==JSONRigidBody::STATE::PLAYBACK)audi=nullptr;
    if(wheels.owner!=audi || _tickAirport!=_airport && timing.mode)wheels={};
    wheels.owner=audi;
    auto captureWheels=[&](bool before){
        if(!audi || audi!=_WorldSystem.focusedRigidBody())return;
        int i=0;
        for(const auto& entry:audi->forceGeneratorMap()){
            if(auto* wheel=dynamic_cast<WheelSpringForceGenerator*>(entry.second)){
                auto& s=wheel->spring();
                wheels.pairs[i++].capture(&s,AudiPresentation::pose(s),before);
                if(i==4)break;
            }
        }
    };
    if(timing.mode && (timedInput!=fixed || body!=_tickBody || _tickAirport!=_airport || _resetTiming)){
        // Explicit timeline discontinuity. Preserve a receipt for retired credit.
        live.retired+=_simulationClock.credit;
        live.leaves=0;
        _simulationClock=Clock(timing.hz);
        _tickBody=body;
        _tickAirport=_airport;
        _resetTiming=false;
        timedInput=fixed;
        presentation.clear();
        clearTimedKeys();
    }
    if(!fixed || !isRunning()){
        if(timing.mode)presentation.clear();
        captureWheels(true);
        updateInterval(dt);
        captureWheels(false);
        return;
    }
    auto pose=[&](){return Pose{PhysicsMath::toGL(body->position()),PhysicsMath::toGL(body->getOrientation())};};
    auto camera=[&](){
        const auto view=_camera.localView();
        const auto gps=view->getPosition();
        return Pose{PhysicsMath::toGL(gps.position()),PhysicsMath::toGL(gps.makeQOrientation(view->getOrientation().toDouble()))};
    };
    if(presentation.body==body && (glm::length(pose().x-presentation.vehicle.after.x)>1e-5 ||
        std::abs(glm::dot(pose().q,presentation.vehicle.after.q))<.999999))
        presentation.clear();
    QElapsedTimer timer;timer.start();
    auto& clock=_simulationClock;
    live.work=clock.advance(frameDurationNs,false,[&](qint64 tick,double h){
        consumeTimedKeys(tick);
        SuspensionStudy::Probe probe;
        probe.mode=timing.mode;
        SuspensionStudy::Scope observe(probe);
        RecordingScope samples;
        const auto a=pose(),c=camera();
        captureWheels(true);
        updateInterval(h);
        captureWheels(false);
        live.leaves+=probe.leaves;
        if(timing.interpolate && body==_WorldSystem.focusedRigidBody()){
            presentation.body=body;
            presentation.vehicle.publish(a,pose());
            presentation.camera.publish(c,camera());
        }
    });
    live.physicsMs=timer.nsecsElapsed()*1e-6;
    live.ticks=clock.ticks;live.debt=clock.due();live.wall=clock.elapsed;
    live.remainder=clock.credit%second;
    live.alpha=clock.alpha();live.frameMs=frameIntervalMilliseconds();
}

void QtSimulatorWindow::updateInterval(double seconds)
{
    const float dt=static_cast<float>(seconds);

    if (_flowMode==AeroFlow::Mode::Tunnel)
        return;
    JSONRigidBody *focus = _WorldSystem.focusedRigidBody();
    if (_flowMode==AeroFlow::Mode::Live) syncFlowRequest(focus);
    refreshAtmosphericWeather();
    if (_playbackPanelBody && (_playbackPanelBody != focus || focus->getState() != JSONRigidBody::STATE::PLAYBACK
        || !QGuiApplication::mouseButtons().testFlag(Qt::LeftButton)))
        releasePlaybackPanel();
    if (focus)
    {
        if( focus->getState() == JSONRigidBody::STATE::PLAYBACK)
            _powerSliderControl.setValue(focus->getPowerOutput(0));
        else
            _powerSliderControl.setValue(focus->getPower(0));
    }

    _powerSliderControl.update(dt);

    if (_airport == Airport::LXGB)
    {
        _nUVOffset += g_WaterFlow * dt;
        if (isRunning())
            _oceanSeconds = GibraltarOcean::advanceClock(_oceanSeconds, dt);
    }

    if(isActive())
        processInputsForCamera();

#ifdef WIN32

    if( isKeyDown(Qt::Key_C) )
        _WorldSystem.incrChaseAngle(-50*dt);

    if( isKeyDown(Qt::Key_V) )
        _WorldSystem.incrChaseAngle(50*dt);

    if( isKeyDown(Qt::Key_W) )
        _WorldSystem.incrChaseHeight(50*dt);

    if( isKeyDown(Qt::Key_S) )
        _WorldSystem.incrChaseHeight(-50*dt);

    if( isKeyDown(Qt::Key_Period) )
        _WorldSystem.incrChaseDistance(-50*dt);

    if( isKeyDown(Qt::Key_Comma) )
        _WorldSystem.incrChaseDistance(50*dt);
#endif

    if( isRunning() )
    {
        auto* focus = _WorldSystem.focusedRigidBody();
        const bool playback = focus && focus->getState() == JSONRigidBody::STATE::PLAYBACK;
        const bool acceptsA320Input = isActive() && focus && focus->getShowState() && !playback;
        for (auto* aircraft : _trackerAircraft)
            if (auto* a320 = dynamic_cast<BAAirbus320JSONRigidBody*>(aircraft);
                a320 && (a320 != focus || !acceptsA320Input))
                a320->clearManualPitchInput();
        if (_pendingMouseToggle != focus || playback)
            _pendingMouseToggle = nullptr;
        const bool toggleMouse = _pendingMouseToggle != nullptr;
        const bool disableMouse = toggleMouse && focus->isUsingMouse();
        if (toggleMouse && !disableMouse)
            focus->setUsingMouse(true);

        sampleMouseFlightInput();
        if (_hoverBenchmarkPilot && focus==_hoverBenchmarkPilot && isActive() && !playback)
        {
            _mouseFlightInput={};
            _mouseFlightInput.suppressed=false;
        }
        if (!playback)
        {
            // Keep the mouse input centred for a full update before disabling it.
            if (acceptsA320Input || !dynamic_cast<BAAirbus320JSONRigidBody*>(focus))
                _WorldSystem.onAsyncKeyPress(this, dt);
            if (focus && focus->getState() == JSONRigidBody::STATE::RECORDING && relativeMouseSelected())
            {
                const auto axes = _mouseFlightInput.suppressed ? MouseJoystickAxes{} : _mouseFlightInput.normalised;
                focus->sampleMouseJoystick(axes.roll, -axes.pitch, focus == _relativeMouseBody,
                                           QGuiApplication::mouseButtons().testFlag(Qt::LeftButton));
            }
            else if (focus && focus->getState() == JSONRigidBody::STATE::RECORDING)
            {
                const QRectF joystick = mouseJoystickRect();
                if (!joystick.isEmpty())
                {
                    const auto displacement = _mouseFlightInput.suppressed ? MouseJoystickAxes{} : _mouseFlightInput.displacement;
                    focus->sampleMouseJoystick(2.0 * displacement.roll / joystick.width(),
                                               -2.0 * displacement.pitch / joystick.height(),
                                               focus->isUsingMouse(),
                                               QGuiApplication::mouseButtons().testFlag(Qt::LeftButton));
                }
            }
        }
        if (_harrier && (focus!=_harrier || !isActive() || playback || !focus->getShowState()))
            _harrier->setReactionPilotInput({},false);
        QElapsedTimer physicsTimer;
        physicsTimer.start();
        _WorldSystem.update(seconds);
        _performance.recordPhysics(physicsTimer.nsecsElapsed() / 1.0e6);
        _flightEffects.updateLive(_WorldSystem, dt, _environment.weather().conditions(), _environment.effects());
        if (disableMouse)
        {
            focus->setUsingMouse(false);
            _mouseNeutralBody = nullptr;
        }
        _pendingMouseToggle = nullptr;
        _camera.setRemoteViewPtr(_WorldSystem.getCameraView());
        const bool handheld = _WorldSystem.isHandheldCamera();
        if (handheld && focus && !playback)
            _camera.sampleHandheldTarget(renderSeconds(), focus->getGPSLocation().position());
        _camera.onUpdate(dt, handheld);
        ensureCameraAboveGround();
    }
    else
    {
        if (_harrier)
        {
            _harrier->_engineFG.resetAssistance();
            _harrier->_engineFG.suspendHover();
        }
        sampleMouseFlightInput();
    }

    updateInstruments(dt);
}

void QtSimulatorWindow::updateInstruments(float dt)
{
    JSONRigidBody *pRigidBody = _WorldSystem.focusedRigidBody();
    _ndParameters = {};
    std::optional<FlightEnvelope::Reading> envelope;
    if( pRigidBody )
    {
        const Vector3D& euler = pRigidBody->getEuler();
        const Vector3D& pos = pRigidBody->position();
        const Vector3D& vel = pRigidBody->velocity();

        PfdParameters parameters;
        if (const auto* airbus=dynamic_cast<const TrackerAirbusRigidBody*>(pRigidBody);
            airbus && airbus->getState()!=JSONRigidBody::STATE::PLAYBACK)
        {
            using Notice=PfdParameters::FlightControlNotice;
            const auto& settings=airbus->flightControlSettings();
            const auto& diagnostics=airbus->flightControlDiagnostic();
            if (settings.law==AirbusFBW::Law::Direct)
                parameters.flightControlNotice=Notice::Direct;
            else if (diagnostics.flags & AirbusFBW::Alpha)
                parameters.flightControlNotice=Notice::Alpha;
            else if (airbus->autothrust().active() && airbus->autothrust().target>airbus->autothrust().envelopeTarget)
                parameters.flightControlNotice=Notice::Margin;
            else if (diagnostics.unload>.001)
                parameters.flightControlNotice=Notice::Unload;
            else if (diagnostics.phase!=AirbusFBW::Phase::Flight)
                parameters.flightControlNotice=Notice::Limited;
            else if (diagnostics.flags & AirbusFBW::OverspeedAdvisory)
                parameters.flightControlNotice=Notice::Overspeed;
            else
                parameters.flightControlNotice=diagnostics.alphaAvailable
                    ? Notice::AlphaAvailable : Notice::Normal;
        }
        parameters.pitchDegrees = -euler.x;
        parameters.bankDegrees = euler.z;
        parameters.headingDegrees = std::fmod(euler.y, 360.0);
        if (parameters.headingDegrees < 0)
            parameters.headingDegrees += 360.0;

        HeightData data;
        parameters.altitudeFeet = pRigidBody->Height() * 3.2808 - 2;

        const bool hasLocalSurface = parameters.altitudeFeet < 762.0 &&
            _WorldSystem.getHeightFromPosition(pRigidBody->getGPSLocation(), data);
        if (hasLocalSurface)
            parameters.altitudeFeet = data.Height() * 3.2808 - 2;

        // Historical BIN files have no wind channel. Keep their original
        // still-air air-data estimate independently of the current weather.
        const auto vWind = pRigidBody->instrumentWindWorld().value_or(Vector3D{});
        const double trueAirspeedKnots = (vel - vWind).Magnitude() * 3600.0 / 1000.0 / 1.60934 / 1.15;
        parameters.airspeedKnots = AirProperties::Airspeed(trueAirspeedKnots, pRigidBody->Height(), 0);
        if (auto* airbus = dynamic_cast<TrackerAirbusRigidBody*>(pRigidBody))
        {
            // Match the aerodynamic diagnostics' body-frame airflow convention.
            const auto air = airbus->toLocalFrame(vel - vWind);
            const double altitude = airbus->Height();
            const double soundSpeed = AirProperties::SpeedOfSound(altitude, 0);
            const double mach = air.Magnitude() / soundSpeed;
            const double pressure = AirProperties::Pressure(altitude);
            if (const auto cas = FlightEnvelope::calibratedKnots(mach, pressure))
            {
                parameters.airspeedKnots = *cas;
                const auto gear = airbus->landingGearState();
                const auto airborne = [&](std::initializer_list<AeroWheelSpringForceGenerator*> wheels) {
                    if (!gear.downLocked() || !hasLocalSurface || data.Height() >= 12.0)
                        return true;
                    // Sample wheel geometry rather than solver contact forces for replay.
                    return std::none_of(wheels.begin(), wheels.end(), [&](auto* wheel) {
                        HeightData ground;
                        const auto wheelPosition = airbus->toNonLocalTranslateFrame(
                            wheel->spring().separatorPosition(wheel->getContactPoint()));
                        return _WorldSystem.getHeightFromPosition(wheelPosition, ground) && ground.Height() <= 0.1;
                    });
                };
                const bool live = airbus->getState() != JSONRigidBody::STATE::PLAYBACK;
                const auto* previous = live && _pfdBody == airbus && _flightEnvelope ? &*_flightEnvelope : nullptr;
                const double aoa = -air.z > 0.0 ? RadiansToDegrees(std::atan2(-air.y, -air.z))
                                                : std::numeric_limits<double>::quiet_NaN();
                FlightEnvelope::State state{airbus->getMass(), mach, pressure, AirProperties::Density(altitude),
                    soundSpeed, aoa, 0, 0, 0, 0, !gear.upLocked(), true, false};
                if (auto* a320 = dynamic_cast<BAAirbus320JSONRigidBody*>(airbus))
                {
                    const auto highLift = a320->highLiftState();
                    // Legacy replay reconstruction can have slats only without a recorded lever.
                    state.lever = !highLift.available && highLift.configuration == 1 ? 1 : highLift.lever;
                    state.configuration = highLift.configuration;
                    state.flapDeg = highLift.flap;
                    state.slatDeg = highLift.slat;
                    state.airborne = airborne({&a320->_left_wheel, &a320->_right_wheel});
                    state.alphaAdvisory = alphaAdvisory(FlightEnvelope::Aircraft::A320);
                    envelope = A320FlightEnvelope::calculate(state, previous, dt);
                }
                else if (auto* a380 = dynamic_cast<BAAirbus380JSONRigidBody*>(airbus))
                {
                    // The engine availability flag and high-lift channels were added
                    // together in A380 v6. Older BINs do not supply surface positions.
                    if (live || a380->engineState(0, true).recorded)
                    {
                        const auto& highLift = a380->highLiftState();
                        state.lever = highLift.lever;
                        state.configuration = highLift.configuration;
                        state.flapDeg = highLift.flap;
                        state.slatDeg = highLift.slat;
                        state.airborne = airborne({&a380->_left_front_wheel, &a380->_right_front_wheel,
                                                  &a380->_left_back_wheel, &a380->_right_back_wheel});
                        state.alphaAdvisory = alphaAdvisory(FlightEnvelope::Aircraft::A380);
                        envelope = A380FlightEnvelope::calculate(state, previous, dt);
                    }
                }
                if (envelope)
                    parameters.speedEnvelope = envelope->tape;
            }
        }
        parameters.verticalSpeedFeetPerMinute = vel * pos.Unit() * 3.2808 * 60.0;
        if (pRigidBody->forceSample().valid && pRigidBody->getState() != JSONRigidBody::STATE::PLAYBACK)
        {
            constexpr double standardGravity = 9.80665;
            const double slip = -pRigidBody->forceSample().specificEnd.x / standardGravity;
            if (std::isfinite(slip))
            {
                const double target = std::clamp(slip, -0.3, 0.3);
                const double previous = _pfdBody == pRigidBody ? _pfdParameters.slipSkidG : 0.0;
                parameters.slipSkidG = previous + (target - previous) * -std::expm1(-std::max(dt, 0.0f) / 0.18);
            }
        }

        const Vector3D groundVelocity = QVRotate(~pRigidBody->getQGps(), vel);
        const double groundSpeed = groundVelocity.MagnitudeXZ() * 3600.0 / 1852.0;
        if (std::isfinite(groundSpeed) && std::isfinite(trueAirspeedKnots) && std::isfinite(parameters.headingDegrees))
        {
            _ndParameters.available = true;
            _ndParameters.airport = _airport;
            _ndParameters.headingDegrees = parameters.headingDegrees;
            if (const auto* jet=dynamic_cast<const TrackerAirbusRigidBody*>(pRigidBody);
                jet && jet->getState()!=JSONRigidBody::STATE::PLAYBACK) {
                const auto& selected=jet->fcu.targets;
                _ndParameters.selectedTrue=selected.value[selected.bearing()];
            }
            _ndParameters.groundSpeedKnots = groundSpeed;
            _ndParameters.trueAirspeedKnots = trueAirspeedKnots;
            const double track = GPSLocation::calcBearingXZ(Vector3D(), groundVelocity);
            _ndParameters.trackDegrees = std::fmod(track + 360.0, 360.0);
            const GPSLocation aircraft = pRigidBody->getGPSLocation();
            for (const auto& [east, west] : _WorldSystem.runwayEndpoints())
            {
                if (aircraft.distanceTo(east) > 40.0 * 1852.0)
                    continue;
                const auto from = aircraft.offSetTo(east);
                const auto to = aircraft.offSetTo(west);
                _ndParameters.heathrowRunways.emplace_back(from.x, from.z, to.x, to.z);
            }
            if (const auto extension = _WorldSystem.ilsApproachExtension(_ilsRunway))
            {
                const auto from = aircraft.offSetTo(extension->first);
                const auto to = aircraft.offSetTo(extension->second);
                _ndParameters.approachExtension = QLineF(from.x, from.z, to.x, to.z);
            }
        }

        if (std::isfinite(parameters.pitchDegrees) && std::isfinite(parameters.bankDegrees) &&
            std::isfinite(parameters.headingDegrees) && std::isfinite(parameters.altitudeFeet) &&
            std::isfinite(parameters.airspeedKnots) && std::isfinite(parameters.verticalSpeedFeetPerMinute))
        {
            if (_pfdBody == pRigidBody && dt > std::numeric_limits<float>::epsilon())
                parameters.accelerationKnotsPerSecond = (parameters.airspeedKnots - _pfdParameters.airspeedKnots) / dt;
            _pfdParameters = parameters;
            _pfdBody = pRigidBody;
        }
        else
        {
            _pfdBody = nullptr;
            envelope.reset();
        }
    }
    else
    {
        _pfdBody = nullptr;
    }
    _flightEnvelope = envelope;
}

void QtSimulatorWindow::RenderReflection()
{
    GLint drawFramebuffer, readFramebuffer;
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &drawFramebuffer);
    glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &readFramebuffer);
    GLint viewport[4];
    glGetIntegerv(GL_VIEWPORT, viewport);

    _openGLFrameBuffer.bind();
    _openGLFrameBuffer.attachDepthRenderBuffer(_gibraltarGraphics->reflectionDepth);
    _openGLFrameBuffer.attachColorTexture2D(0, _gibraltarGraphics->reflectionTexture.textureId());
    const auto restore = qScopeGuard([&] {
        _openGLFrameBuffer.attachColorTexture2D(0, 0);
        _openGLFrameBuffer.attachDepthRenderBuffer(0);
        glFunctions().glBindFramebuffer(GL_DRAW_FRAMEBUFFER, static_cast<GLuint>(drawFramebuffer));
        glFunctions().glBindFramebuffer(GL_READ_FRAMEBUFFER, static_cast<GLuint>(readFramebuffer));
        glViewport(viewport[0], viewport[1], viewport[2], viewport[3]);
    });

    if (_openGLFrameBuffer.checkFrameBufferStatusComplete() != GL_FRAMEBUFFER_COMPLETE)
    {
        qInfo("[%s,%d] - checkFrameBufferStatusComplete failed", __FUNCTION__, __LINE__ );
        postQuit();
        return;
    }

    GLenum drawbuffers[] = { GL_COLOR_ATTACHMENT0 };
    glFunctions().glDrawBuffers(1, drawbuffers);

    glViewport(0, 0, _gibraltarGraphics->reflectionTexture.width(), _gibraltarGraphics->reflectionTexture.height());

    glDisable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);

    const bool enhancedOcean = bool(_gibraltarGraphics->enhancedOceanShader);
    if (enhancedOcean)
    {
        GLfloat previousClear[4];
        glGetFloatv(GL_COLOR_CLEAR_VALUE, previousClear);
        glClearColor(0, 0, 0, 0);
        glClear(GL_DEPTH_BUFFER_BIT | GL_COLOR_BUFFER_BIT);
        glClearColor(previousClear[0], previousClear[1], previousClear[2], previousClear[3]);
    }
    else
        glClear(GL_DEPTH_BUFFER_BIT | GL_COLOR_BUFFER_BIT);

    OpenGLMatrixStack &view = OpenGLPipeline::Get(0).GetView();
    view.Push();
        view.LoadIdentity();
        OpenGLPipeline::Get(0).setViewZoom(_renderCameraView.getZoom());
        setupCameraOrientation();
        setupCameraPosition(true);

        _renderer->dt = renderStepSeconds();
        _renderer->camID = 0;
        auto& shader = *_gibraltarGraphics->reflectionShader;
        _renderer->useProgram(shader);
        shader.setUniformValue("oceanReflectionMask", static_cast<int>(enhancedOcean));
        sendAircraftSpotlights(shader);

        _renderer->fLightingFraction = _WorldSystem.getLightFraction();

        //_WorldSystem.RenderTerrain(true, false , _gibraltarGraphics->reflectionShader, 0, 0, _camera._location, renderStepSeconds());
        _WorldSystem.RenderModels(_renderer, false, 0, renderStepSeconds());
        _renderer->releaseProgram();

    view.Pop();

    glEnable(GL_BLEND);
}

void QtSimulatorWindow::RenderDepthTextures(int camID, QOpenGLTexture& shadowMap, QOpenGLTexture& colorMap, int offset, int size)
{
    OpenGLMatrixStack &view = OpenGLPipeline::Get(camID).GetView();

    const double halfSize = size * 0.5;
    const double lightDistance = ShadowReference::lightDistance(size);
    auto& projection = OpenGLPipeline::Get(camID).GetProjection();
    projection.LoadIdentity();
    projection.SetOrthographic(-halfSize, halfSize, -halfSize, halfSize, 1, 2 * lightDistance);

    Matrix4x4D cameraRotation;
    cameraRotation.LoadIdentity();
    cameraRotation.RotateView(_renderCameraView.getOrientation());
    const auto ahead = cameraRotation.Inverse() * Vector4D(0, 0, -offset, 0);
    const Vector3D center(ahead.x, ahead.y, ahead.z);
    const auto sun = _skyConditions.sunDirection.toDouble();
    const Vector3D up = std::abs(sun.y) > 0.98 ? Vector3D(0, 0, -1) : Vector3D(0, 1, 0);
    view.LoadIdentity();
    view.LookAt(center + sun * lightDistance, center, up);
    view.TranslateLocation(_renderCameraView.getPosition());

    // Snap a fixed airport reference in clip space to the light texture's texel grid.
    // Use the same SDK double-precision model/view path as the real geometry.
    auto& lightPipeline = OpenGLPipeline::Get(camID);
    auto& model = lightPipeline.GetModel();
    model.Push();
    model.TranslateLocation(_airport == Airport::LXGB
        ? GPSLocation(36.151473, -5.339665) : GPSLocation(51.464951, -0.434115));
    const auto clip = lightPipeline.GetMVP() * Vector4D(0, 0, 0, 1);
    model.Pop();
    if (std::abs(clip.w) > 1e-9)
    {
        projection.Top().m14 += ShadowReference::clipSnap(clip.x/clip.w, shadowMap.width());
        projection.Top().m24 += ShadowReference::clipSnap(clip.y/clip.w, shadowMap.height());
    }

    GLint viewport[4];
    glGetIntegerv(GL_VIEWPORT, viewport);

    // Keep shadow-map draws independent of outer scene raster state.
    GLint drawFramebuffer, readFramebuffer, activeTexture, depthFunction;
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &drawFramebuffer);
    glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &readFramebuffer);
    glGetIntegerv(GL_ACTIVE_TEXTURE, &activeTexture);
    glGetIntegerv(GL_DEPTH_FUNC, &depthFunction);
    GLboolean depthWrite, colourWrite[4];
    glGetBooleanv(GL_DEPTH_WRITEMASK, &depthWrite);
    glGetBooleanv(GL_COLOR_WRITEMASK, colourWrite);
    const bool cull = glIsEnabled(GL_CULL_FACE), blend = glIsEnabled(GL_BLEND);
    const bool depth = glIsEnabled(GL_DEPTH_TEST), scissor = glIsEnabled(GL_SCISSOR_TEST);
    const bool stencil = glIsEnabled(GL_STENCIL_TEST);
#ifdef WIN32
    GLint polygon[2];
    glGetIntegerv(GL_POLYGON_MODE, polygon);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
#endif
    const auto restore = qScopeGuard([&] {
        _openGLFrameBuffer.attachDepthTexture2D(0);
        _openGLFrameBuffer.attachColorTexture2D(0, 0);
        glFunctions().glBindFramebuffer(GL_DRAW_FRAMEBUFFER, static_cast<GLuint>(drawFramebuffer));
        glFunctions().glBindFramebuffer(GL_READ_FRAMEBUFFER, static_cast<GLuint>(readFramebuffer));
        glFunctions().glActiveTexture(static_cast<GLenum>(activeTexture));
        glViewport(viewport[0], viewport[1], viewport[2], viewport[3]);
        glDepthFunc(static_cast<GLenum>(depthFunction));
        glDepthMask(depthWrite);
        glColorMask(colourWrite[0], colourWrite[1], colourWrite[2], colourWrite[3]);
        const auto state = [](GLenum flag, bool enabled) { if (enabled) glEnable(flag); else glDisable(flag); };
        state(GL_CULL_FACE,cull); state(GL_BLEND,blend); state(GL_DEPTH_TEST,depth);
        state(GL_SCISSOR_TEST,scissor); state(GL_STENCIL_TEST,stencil);
#ifdef WIN32
        if (polygon[0] == polygon[1])
            glPolygonMode(GL_FRONT_AND_BACK, polygon[0]);
        else
        {
            glPolygonMode(GL_FRONT, polygon[0]);
            glPolygonMode(GL_BACK, polygon[1]);
        }
#endif
    });
    _openGLFrameBuffer.bind();
    _openGLFrameBuffer.attachDepthTexture2D(shadowMap.textureId());
    _openGLFrameBuffer.attachColorTexture2D(0, colorMap.textureId());

    if (_openGLFrameBuffer.checkFrameBufferStatusComplete() != GL_FRAMEBUFFER_COMPLETE)
    {
        qInfo("[%s,%d] - checkFrameBufferStatusComplete failed", __FUNCTION__, __LINE__ );
        postQuit();
        return;
    }

    glViewport(0, 0, shadowMap.width(), shadowMap.height());
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glDisable(GL_BLEND);
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_STENCIL_TEST);
    // Both sides cast: thin wings, tailplanes and gear must not vanish in the depth pass.
    glDisable(GL_CULL_FACE);
    glClear(GL_DEPTH_BUFFER_BIT | GL_COLOR_BUFFER_BIT);
    glFunctions().glActiveTexture(GL_TEXTURE0);

    _renderer->dt = renderStepSeconds();
    _renderer->camID = camID;
    _renderer->useProgram(*_simpleShaderProgram);
    _simpleShaderProgram->setUniformValue("texID", 0);
    _simpleShaderProgram->setUniformValue("useTex", 0);
    _renderer->fLightingFraction = _WorldSystem.getLightFraction();

    _WorldSystem.RenderModels(_renderer, false, 0, renderStepSeconds());
    _renderer->releaseProgram();
}

//Move to OpenGLPipeline
void QtSimulatorWindow::sendDataToShader(QOpenGLShaderProgram& progID, int slot, int width, int height)
{
    progID.setUniformValue("texID", 0);
    progID.setUniformValue("useTex", 1);
    progID.setUniformValue("debug", static_cast<int>(!_videoCapture && global_fg_debug));
    progID.setUniformValue("shadowMap1", slot);
    const auto setShadowMap = [&progID](const char* texel, const char* bias,
        const QOpenGLTexture& map, ShadowReference::Map spec) {
        progID.setUniformValue(texel, 1.f/map.width(), 1.f/map.height());
        progID.setUniformValue(bias, ShadowReference::bias(spec, map.width()));
    };
    setShadowMap("shadowTexel1", "shadowBias1", _shadowDepthMap1, ShadowReference::nearMap);

    if (_airport == Airport::LXGB)
    {
        progID.setUniformValue("dims", 1.0f / _gibraltarGraphics->shadowMap2.width(),
                               1.0f / _gibraltarGraphics->shadowMap2.height());
        setShadowMap("shadowTexel2", "shadowBias2", _gibraltarGraphics->shadowMap2, ShadowReference::middleMap);
        setShadowMap("shadowTexel3", "shadowBias3", _gibraltarGraphics->shadowMap3, ShadowReference::farMap);
        progID.setUniformValue("shadowMap2", slot + 1);
        progID.setUniformValue("shadowMap3", slot + 2);
        progID.setUniformValue("reflectionMap", slot + 3);
    }
    Vector4F eyeLightDirection = _WorldSystem.getEyeLightDirection();
    progID.setUniformValue("eyeLightDirection", eyeLightDirection.x, eyeLightDirection.y, eyeLightDirection.z);
    progID.setUniformValue("sunStrength", _skyConditions.sunStrength * (1.0f - 0.75f * _weatherVisibility.overcast));
    const auto tint = _skyConditions.brightness / 205.0f;
    progID.setUniformValue("environmentTint", tint.x, tint.y, tint.z);
    progID.setUniformValue("weatherVisibility", _weatherVisibility.rangeMetres);
    progID.setUniformValue("weatherFog", _weatherVisibility.fog);
    progID.setUniformValue("weatherHaze", _weatherVisibility.haze);
    progID.setUniformValue("weatherMist", _weatherVisibility.tint.x, _weatherVisibility.tint.y, _weatherVisibility.tint.z);
}

void QtSimulatorWindow::sendAircraftSpotlights(QOpenGLShaderProgram& shader)
{
    if (_environment.landingLightsOn())
    {
        for (auto* body : _trackerAircraft)
        {
            const auto lamps = body->exterior().landingSpotlights();
            if (!lamps || !body->getShowState())
                continue;

            auto& pipeline = OpenGLPipeline::Get(0);
            auto& model = pipeline.GetModel();
            model.Push();
            applyAircraftLightTransform(model, *body);
            const auto bodyToEye = pipeline.GetModelView();
            model.Pop();

            const float depthScale = _renderCameraView.getZoom();
            std::array<QVector4D, 2> origins, axes, cones;
            for (std::size_t i = 0; i < lamps->size(); ++i)
            {
                const auto& lamp = (*lamps)[i];
                const auto p = bodyToEye * Vector4D(lamp.position.x, lamp.position.y, lamp.position.z, 1);
                const auto axis = bodyToEye * Vector4D(lamp.direction.x, lamp.direction.y, lamp.direction.z, 0);
                const auto direction = Vector3D(axis.x, axis.y, axis.z * depthScale).Unit();
                origins[i] = QVector4D(p.x, p.y, p.z, lamp.rangeMetres);
                axes[i] = QVector4D(direction.x, direction.y, direction.z, std::cos(DegreesToRadians(lamp.outerDegrees)));
                cones[i] = QVector4D(std::cos(DegreesToRadians(lamp.innerDegrees)), lamp.intensity,
                                    1.0f / (lamp.falloffMetres * lamp.falloffMetres), 0);
            }
            const int count = static_cast<int>(lamps->size());
            shader.setUniformValue("aircraftSpotlightCount", count);
            shader.setUniformValueArray("aircraftSpotlightOriginRange[0]", origins.data(), count);
            shader.setUniformValueArray("aircraftSpotlightDirectionOuter[0]", axes.data(), count);
            shader.setUniformValueArray("aircraftSpotlightConeFalloff[0]", cones.data(), count);
            shader.setUniformValue("aircraftSpotlightEyeDepthScale", depthScale);
            // The renderer's material diffuse already includes the ambient light fraction.
            shader.setUniformValue("aircraftSpotlightMaterialScale", 1.0f / _WorldSystem.getLightFraction());
            shader.setUniformValue("weatherVisibility", _weatherVisibility.rangeMetres);
            return;
        }
    }
    shader.setUniformValue("aircraftSpotlightCount", 0);
}

void QtSimulatorWindow::RenderScene()
{
    const bool gibraltar = _airport == Airport::LXGB;
    auto* performance = _renderer->performance();
    if (gibraltar)
    {
        FramePerformance::Scope timing(performance, FramePerformance::Reflection);
        RenderReflection();
    }
    {
        FramePerformance::Scope timing(performance, FramePerformance::Shadows);
        RenderDepthTextures(1, _shadowDepthMap1, _shadowTextureMap1, ShadowReference::nearMap.centreAhead, ShadowReference::nearMap.widthMetres);
        if (gibraltar)
        {
            RenderDepthTextures(2, _gibraltarGraphics->shadowMap2, _gibraltarGraphics->shadowColor2, ShadowReference::middleMap.centreAhead, ShadowReference::middleMap.widthMetres);
            RenderDepthTextures(3, _gibraltarGraphics->shadowMap3, _gibraltarGraphics->shadowColor3, ShadowReference::farMap.centreAhead, ShadowReference::farMap.widthMetres);
        }
    }

    FramePerformance::Scope stateTiming(performance, FramePerformance::GlState);
    int width, height;
    GetScreenDims(width, height);

    constexpr int slot = 2;
    glFunctions().glActiveTexture(GL_TEXTURE0 + slot);
    _shadowDepthMap1.bind();
    if (performance)
        performance->recordTexture();

    if (gibraltar)
    {
        glFunctions().glActiveTexture(GL_TEXTURE0 + slot + 1);
        _gibraltarGraphics->shadowMap2.bind();
        glFunctions().glActiveTexture(GL_TEXTURE0 + slot + 2);
        _gibraltarGraphics->shadowMap3.bind();
        glFunctions().glActiveTexture(GL_TEXTURE0 + slot + 3);
        _gibraltarGraphics->reflectionTexture.bind();
        glFunctions().glActiveTexture(GL_TEXTURE0 + slot + 4);
        _gibraltarGraphics->normalMap.bind();
        glFunctions().glActiveTexture(GL_TEXTURE0 + slot + 5);
        _gibraltarGraphics->distortionMap.bind();
        if (performance)
            for (int i = 0; i < 5; ++i)
                performance->recordTexture();
    }
    glFunctions().glActiveTexture(GL_TEXTURE0);

    auto& shadowShader = gibraltar ? *_gibraltarGraphics->shadowShader : *_shadowShaderProgram;
    _renderer->dt = renderStepSeconds();
    _renderer->camID = 0;
    _renderer->useProgram(shadowShader);
    sendDataToShader(shadowShader, slot, width, height);
    sendAircraftSpotlights(shadowShader);
    _renderer->fLightingFraction = _WorldSystem.getLightFraction();

    stateTiming.finish();
    const unsigned int shadowCount = gibraltar ? 3 : 1;
    _WorldSystem.RenderTerrain(_renderer, true, false, shadowCount, _renderCameraView.getPosition());
    glEnable(GL_BLEND);

    const auto* focus = _WorldSystem.focusedRigidBody();

    const bool hideExterior = _WorldSystem.isCockpitCamera() &&
                              (dynamic_cast<const TrackerAirbusRigidBody*>(focus) ||
                               dynamic_cast<const SR22RigidBody*>(focus) ||
                               (_harrier && focus == _harrier && _harrier->exterior().hasModel()));

    _WorldSystem.RenderModels(_renderer, false, shadowCount,
                              renderStepSeconds(), hideExterior ? focus : nullptr, true);

    glDisable(GL_BLEND);

    if (gibraltar)
    {
        FramePerformance::Scope oceanSetup(performance, FramePerformance::Ocean);
        if (auto* enhanced = _gibraltarGraphics->enhancedOceanShader.get())
        {
            _renderer->useProgram(*enhanced);
            sendDataToShader(*enhanced, slot, width, height);
            const auto weather = renderWeather();
            const auto wind = GibraltarOcean::windTo(weather.windFrom);
            enhanced->setUniformValue("oceanSeconds", static_cast<float>(_oceanSeconds));
            enhanced->setUniformValue("oceanWindStrength", static_cast<float>(GibraltarOcean::strength(weather.windKnots)));
            enhanced->setUniformValue("oceanWindTo", static_cast<float>(wind.x), static_cast<float>(wind.y));
            enhanced->setUniformValue("oceanDaylight", _skyConditions.daylight);
            enhanced->setUniformValue("oceanTwilight", _skyConditions.twilight);
            enhanced->setUniformValue("oceanOvercast", _weatherVisibility.overcast);
            const auto moon = OpenGLPipeline::Get(0).GetNormal() * _skyConditions.moonDirection;
            enhanced->setUniformValue("oceanMoonEye", moon.x, moon.y, moon.z);
            const float moonAbove = std::clamp(_skyConditions.moonDirection.y * 5.f, 0.f, 1.f);
            enhanced->setUniformValue("oceanMoonStrength", moonAbove * (1.f-_skyConditions.daylight)
                                       * (1.f-0.8f*_weatherVisibility.overcast));
            GLint viewport[4];
            glGetIntegerv(GL_VIEWPORT, viewport);
            enhanced->setUniformValue("oceanViewport", float(viewport[0]), float(viewport[1]),
                                      float(viewport[2]), float(viewport[3]));
            enhanced->setUniformValue("oceanWakeStrength", 0.f);
            enhanced->setUniformValue("oceanCarrierDirection", 0.f, 1.f);
            if (_oceanCarrier)
            {
                const auto position = _oceanCarrier->getGPSLocation();
                const auto p = GibraltarOcean::metres(position._lat, position._lng);
                const auto velocity = QVRotate(~_oceanCarrier->getQGps(), _oceanCarrier->velocity());
                const auto speed = std::hypot(velocity.x, velocity.z);
                enhanced->setUniformValue("oceanCarrier", float(p.x), float(p.y));
                if (speed > 0.5)
                {
                    enhanced->setUniformValue("oceanCarrierDirection", float(velocity.x/speed), float(-velocity.z/speed));
                    enhanced->setUniformValue("oceanWakeStrength", float(GibraltarOcean::wakeStrength(speed)));
                }
            }
        }
        else
        {
            _renderer->useProgram(*_gibraltarGraphics->waterShader);
            sendDataToShader(*_gibraltarGraphics->waterShader, slot, width, height);
            _gibraltarGraphics->waterShader->setUniformValue("nUVOffset", _nUVOffset);
            _gibraltarGraphics->waterShader->setUniformValue("normalMap", slot + 4);
            _gibraltarGraphics->waterShader->setUniformValue("dudvMap", slot + 5);
        }
        oceanSetup.finish();
        _WorldSystem.RenderTerrain(_renderer, false, false, shadowCount, _renderCameraView.getPosition());
    }
    glEnable(GL_BLEND);

    for (int i = slot + (gibraltar ? 5 : 2); i >= 0; --i)
    {
        glFunctions().glActiveTexture(GL_TEXTURE0 + i);
        glBindTexture(GL_TEXTURE_2D, 0);
    }

    _renderer->useProgram(*_simplePrimitiveShaderProgram);

    if (!_videoCapture && (global_force_lines_debug == __global_force_lines_debug::force_lines_aero_force ||
        global_force_lines_debug == __global_force_lines_debug::force_lines_aero_force_and_wind_tunnel))
        _WorldSystem.RenderModelForceGenerators(_renderer);
}

bool QtSimulatorWindow::renderSceneFrame(int cx, int cy, int panelHeight, const QDateTime& utc)
{
    auto* performance = _renderer->performance();
    OpenGLPipeline& pipeline = OpenGLPipeline::Get(0);
    auto* cameraBody = _WorldSystem.focusedRigidBody();
    const auto* replay = cameraBody && cameraBody->getState() == JSONRigidBody::STATE::PLAYBACK
        ? &cameraBody->getFlightRecorder() : nullptr;
    const double presentationSeconds = renderSeconds();
    const double cameraSeconds = replay ? replay->timeSoFar() : presentationSeconds;
    _renderCameraView = _camera.renderView(_WorldSystem.isHandheldCamera(), cameraSeconds,
                                           presentationSeconds, replay, !_videoCapture);
    auto& views=SimulationTiming::presentation;
    const bool blend=SimulationTiming::config.interpolate && !replay && !_videoCapture &&
        isRunning() && views.body==cameraBody && views.camera.valid && views.vehicle.valid &&
        !_WorldSystem.isHandheldCamera();
    SimulationTiming::DrawScope renderOnly(blend?cameraBody:nullptr);
    AudiPresentation::Scope wheelDraw(replay || _videoCapture ? nullptr : cameraBody,
                                      blend ? SimulationTiming::live.alpha : 1.);
    if(blend){
        const auto p=views.camera.sample(SimulationTiming::live.alpha);
        const GPSLocation gps=PhysicsMath::sdk(p.x);
        _renderCameraView.setPosition(gps);
        _renderCameraView.setOrientation((-MathSupport<double>::MakeEuler(~gps.makeQOrientation()*PhysicsMath::sdk(p.q))).toFloat());
    }
    const int outsideHeight = cy - panelHeight;

    pipeline.Push();
    const auto restore = qScopeGuard([&pipeline] { pipeline.Pop(); });

    pipeline.GetView().LoadIdentity();
    pipeline.setViewZoom(_renderCameraView.getZoom());

    // Keep the full-window vertical framing when the cockpit panel reduces the viewport height.
    const int framingHeight = _videoCapture && _videoCapture->options.framing == ReplayVideoOptions::Framing::Native
        ? cy + _videoCapture->panelHeight : cy;
    const double aspect = static_cast<double>(cx) / outsideHeight;
    double verticalFov = std::min(70.0 * framingHeight / cx, _videoCapture ? 100.0 : 120.0);
    const bool cockpitCamera = _WorldSystem.isCockpitCamera();
    if (cockpitCamera && dynamic_cast<const AudiA8RigidBody*>(cameraBody))
    {
        const double halfHorizontal = DegreesToRadians(AudiA8RigidBody::driverHorizontalFovDegrees / 2.0);
        verticalFov = RadiansToDegrees(2.0 * std::atan(std::tan(halfHorizontal) / aspect));
    }
    pipeline.GetProjection().LoadIdentity();
    pipeline.GetProjection().SetPerspective(verticalFov, aspect, 0.1f, 1000000);
    glViewport(0, panelHeight, cx, outsideHeight);

    setupCameraOrientation();
    const auto effectView = pipeline.GetView().Top();
    {
        FramePerformance::Scope timing(performance, FramePerformance::Environment);
        updateEnvironment(utc);
    }
    const bool replayEffects = cameraBody && cameraBody->getState() == JSONRigidBody::STATE::PLAYBACK;
    if (replayEffects)
    {
        FramePerformance::Scope timing(performance, FramePerformance::ReplayEffects, false);
        _flightEffects.updateReplay(_WorldSystem, *cameraBody, renderWeather(),
            _environment.effects(), bool(_videoCapture));
    }
    else
        _flightEffects.resetReplay();
    glClearColor(80.0/255, 121.0/255, 168.0/255, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    {
        FramePerformance::Scope timing(performance, FramePerformance::Sky);
        OnRenderSkyBox();
    }

    OnInitPolyMode();
    setupCameraPosition();

    FramePerformance::Scope aircraftPreparation(performance, FramePerformance::AircraftPreparation);
    bool loadingAircraft = false;
    const auto prepareAircraft = [&](JSONRigidBody* body, TrackerAircraftExterior& exterior)
    {
        auto& model = pipeline.GetModel();
        model.Push();
        model.TranslateLocation(body->getGPSLocation());
        const auto clip = pipeline.GetMVP() * Vector4D(0, 0, 0, 1);
        model.Pop();
        // Project the aircraft diameter at the main camera's eye depth.
        const double focalPixels = 0.5 * outsideHeight * pipeline.GetProjection().Top().m22;
        exterior.prepare(exterior.projectionDiameter() * focalPixels / std::max(1.0, std::abs(clip.w)));
        loadingAircraft |= exterior.isLoading();
    };
    for (auto* body : _trackerAircraft)
        prepareAircraft(body, body->exterior());
    if (_sr22)
        prepareAircraft(_sr22, _sr22->exterior());
    if (_harrier)
        prepareAircraft(_harrier, _harrier->exterior());
    aircraftPreparation.finish();
    if (performance)
    {
        for (auto* body : _trackerAircraft)
            performance->recordLod(QString::fromStdString(body->exterior().diagnosticLabel(true)));
        if (_sr22)
            performance->recordLod(QString::fromStdString(_sr22->exterior().diagnosticLabel(true)));
        if (_harrier)
            performance->recordLod(QString::fromStdString(_harrier->exterior().diagnosticLabel(true)));
    }
    if (loadingAircraft)
    {
        if (_videoCapture)
            return false;
        if (!isRunning())
            QTimer::singleShot(16, this, [this] { update(); });
    }

    RenderScene();
    if ((_videoCapture && _videoCapture->options.flow) || (!_videoCapture && _flowMode==AeroFlow::Mode::Live))
        renderLiveFlow(cameraBody);

    FramePerformance::Scope lightingState(performance, FramePerformance::GlState);
    GLboolean writeDepth;

    glGetBooleanv(GL_DEPTH_WRITEMASK, &writeDepth);
    const bool blending = glIsEnabled(GL_BLEND);
    const bool testingDepth = glIsEnabled(GL_DEPTH_TEST);
    GLint sourceRgb, destinationRgb, sourceAlpha, destinationAlpha;
    glGetIntegerv(GL_BLEND_SRC_RGB, &sourceRgb);
    glGetIntegerv(GL_BLEND_DST_RGB, &destinationRgb);
    glGetIntegerv(GL_BLEND_SRC_ALPHA, &sourceAlpha);
    glGetIntegerv(GL_BLEND_DST_ALPHA, &destinationAlpha);
    glEnable(GL_BLEND);
    glFunctions().glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE, GL_ZERO, GL_ONE);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    lightingState.finish();
    FramePerformance::Scope lighting(performance, FramePerformance::Lighting);
    if (_environment.runwayLightsVisible())
    {
        _renderer->useProgram(*_runwayLightsShader);
        _runwayLightsShader->setUniformValue("weatherVisibility", _weatherVisibility.rangeMetres);
        _runwayLightsShader->setUniformValue("viewportSize", static_cast<float>(cx), static_cast<float>(outsideHeight));
        _WorldSystem.renderRunwayLights(*_renderer, _renderCameraView.getPosition(), qRound64(runwayLightSeconds() * 1000),
                                        _skyConditions.daylight);
    }
    _renderer->useProgram(*_aircraftLightsShader);
    _aircraftLightsShader->setUniformValue("weatherVisibility", _weatherVisibility.rangeMetres);
    const auto drawAircraftLights = [&](JSONRigidBody* body, TrackerAircraftExterior& exterior,
                                        const AircraftExteriorPose& pose)
    {
        if (cockpitCamera && body == cameraBody)
            return;
        auto& model = pipeline.GetModel();
        model.Push();
        applyAircraftLightTransform(model, *body);
        HeightData terrain;
        const double agl = _WorldSystem.getHeightFromPosition(body->getGPSLocation(), terrain)
            ? terrain.Height() : -1.0;
        exterior.renderLights(*_renderer, *_aircraftLightsShader, pose, cx, outsideHeight,
                              _skyConditions.daylight, agl,
                              body->toLocalFrame(body->position().Unit()),
                              _environment.landingLightsOn() && body->getShowState());
        model.Pop();
    };
    for (auto* body : _trackerAircraft)
        drawAircraftLights(body, body->exterior(), body->exteriorPose());
    if (_sr22)
        drawAircraftLights(_sr22, _sr22->exterior(), _sr22->exteriorPose());
    lighting.finish();
    {
        FramePerformance::Scope timing(performance, FramePerformance::Clouds);
        _environmentClouds.render(*_renderer);
    }
    {
        FramePerformance::Scope timing(performance, FramePerformance::Particles);
        _flightEffects.render(*_renderer, _renderCameraView.getPosition(), effectView,
                              pipeline.GetProjection().Top(), _skyConditions.daylight,
                              _weatherVisibility.rangeMetres, _environment.effects(), replayEffects);
    }
    glFunctions().glBlendFuncSeparate(sourceRgb, destinationRgb, sourceAlpha, destinationAlpha);
    OnInitPolyMode();
    glDepthMask(writeDepth);
    if (!testingDepth)
        glDisable(GL_DEPTH_TEST);
    if (!blending)
        glDisable(GL_BLEND);

    _renderer->releaseProgram();

    glViewport(0, 0, cx, cy);
    return true;
}

void QtSimulatorWindow::onRender()
{
    if (_videoCapture)
        return;
    int cx, cy;
    GetScreenDims(cx, cy);
    if (cx <= 0 || cy <= 0)
        return;
    if (_flowMode==AeroFlow::Mode::Tunnel)
    {
        _renderer->setPerformance(_performance.detailed() ? &_performance : nullptr);
        _performance.recordView(QStringLiteral("Wind Tunnel"),{cx,cy},{cx,cy},{},devicePixelRatio(),{},
                                redrawIntervalMilliseconds(),format().swapInterval());
        _performance.beginGpuFrame();
        if (_flowPreview.frame)
        {
            FramePerformance::Scope timing(_renderer->performance(),FramePerformance::AerodynamicFlow);
            _flowView.preview(*_renderer,*_flowPreview.frame,_flowAircraft,_flowPreview.exterior,_flowOptions,cx,cy);
            if (_flowView.previewLoading() || _flowOptions.animateTunnel)
                QTimer::singleShot(25,this,[this]{update();});
        }
        else
        {
            glClearColor(.038f,.062f,.087f,1);
            glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
        }
        _performance.endFrame();
        _renderer->setPerformance(nullptr);
        return;
    }
    _renderer->setPerformance(_performance.detailed() ? &_performance : nullptr);
    const auto frame = qScopeGuard([this] {
        _performance.endFrame();
        _renderer->setPerformance(nullptr);
    });
    _cockpitView = _WorldSystem.isCockpitCamera();
    _fcuRect={};
    _cockpitThrottleViewport = {};
    _cockpitInstrumentViewports = {};
    if (!_cockpitView)
        _throttleDragBody = nullptr;
    auto* focus = _WorldSystem.focusedRigidBody();
    auto* audi = dynamic_cast<AudiA8RigidBody*>(focus);
    const qreal ratio = devicePixelRatio();
    const bool instruments = instrumentOverlaysAvailable();
    const int panelHeight = _cockpitView ? (audi ? driverPanelHeight(cx, cy) : cy / 2) : 0;
    const QSize reflection = _airport == Airport::LXGB && _gibraltarGraphics
        ? QSize(_gibraltarGraphics->reflectionTexture.width(), _gibraltarGraphics->reflectionTexture.height()) : QSize();
    const auto depthSize = [](const QOpenGLTexture& map) { return QSize(map.width(), map.height()); };
    const std::array<QSize, 3> shadowSizes{depthSize(_shadowDepthMap1),
        _gibraltarGraphics ? depthSize(_gibraltarGraphics->shadowMap2) : QSize(),
        _gibraltarGraphics ? depthSize(_gibraltarGraphics->shadowMap3) : QSize()};
    static const char* cameraNames[] = {
        "Free", "Fixed external", "Cockpit", "Passenger", "Gear", "Chase", "Fixed chase", "Handheld"
    };
    _performance.recordView(QString::fromLatin1(cameraNames[_WorldSystem.curViewIdx()]),
                            QSize(cx, cy), QSize(cx, cy - panelHeight), reflection, ratio,
                            shadowSizes, redrawIntervalMilliseconds(), format().swapInterval());
    const auto utc = renderEnvironmentUtc();
    auto& pipeline = OpenGLPipeline::Get(0);
    pipeline.Push();
    auto* performance = _renderer->performance();
    _performance.beginGpuFrame();
    {
        FramePerformance::Scope timing(performance, FramePerformance::Scene);
        renderSceneFrame(cx, cy, panelHeight, utc);
    }
    if (performance)
    {
        const bool replay = focus && focus->getState() == JSONRigidBody::STATE::PLAYBACK;
        const auto& weather = _environment.weather();
        const auto& effects = _environment.effects();
        const auto overlays = visibleInstrumentOverlays();
        const QString settings = QStringLiteral(
            "sky=%1; utc=%2; sky_live=%3; visibility_m=%4; metar=%5; weather_profile=%6; cloud_opacity=%7;"
            " ocean=%8; runway_lights=%9; landing_lights=%10; smoke=%11; rubber=%12; contrails=%13;"
            " aircraft_shadows=%14; wireframe=%15; overlays=%16%17%18; display_hz=%19/%20/%21;"
            " zoom=%22; overcast=%23; cloud_base_ft=%24; cloud_coverage=%25; wind_kt=%26; wind_from=%27; shadow_debug=%28;"
            " environment_fixed=%29")
            .arg(_environment.preset(), utc.toString(Qt::ISODate))
            .arg(int(_environment.clock().isLive())).arg(_weatherVisibility.rangeMetres)
            .arg(int(weather.live)).arg(int(weather.profile)).arg(weather.opacity)
            .arg(!_gibraltarGraphics ? QStringLiteral("off") : _gibraltarGraphics->enhancedOceanShader
                ? QStringLiteral("enhanced") : QStringLiteral("fallback"))
            .arg(int(_environment.runwayLightsVisible())).arg(int(_environment.landingLightsOn()))
            .arg(int(effects.smoke)).arg(int(effects.rubber)).arg(int(effects.contrails))
            .arg(qEnvironmentVariable("FLIGHTSIM_AIRCRAFT_SHADOWS", QStringLiteral("default")))
            .arg(int(_bUserPolygonLineView)).arg(int(overlays[0])).arg(int(overlays[1])).arg(int(overlays[2]))
            .arg(instrumentRefreshRate(AirbusCockpitDisplays::Display::Pfd))
            .arg(instrumentRefreshRate(AirbusCockpitDisplays::Nd))
            .arg(instrumentRefreshRate(AirbusCockpitDisplays::Engine))
            .arg(_renderCameraView.getZoom()).arg(_weatherVisibility.overcast)
            .arg(weather.heightFeet).arg(weather.coverage).arg(weather.windKnots).arg(weather.windFrom)
            .arg(int(global_fg_debug)).arg(int(benchmarkRunning()));
        performance->recordContext(_airport == Airport::LXGB ? QStringLiteral("LXGB") : QStringLiteral("EGLL"),
            settings, replay ? std::optional<double>(focus->getFlightRecorder().timeSoFar()) : std::nullopt,
            replay && focus->playbackPaused(), replay ? focus->playbackSpeed() : 0.0);
    }
    if (_cockpitView && !audi)
    {
        FramePerformance::Scope timing(performance, FramePerformance::Cockpit);
        renderCockpitPanel(cx, cy, panelHeight);
    }
    if (_performance.capturing() && _cockpitView && dynamic_cast<const TrackerAirbusRigidBody*>(focus))
        for (int i = 0; i < 3; ++i)
        {
            const auto stats = instrumentStatistics(static_cast<AirbusCockpitDisplays::Display>(i));
            _performance.recordInstrumentCache(i, {stats.size, stats.hits, stats.misses});
        }

    FramePerformance::Scope ui(performance, FramePerformance::Ui);
    if (!global_info)
        renderAircraftLodDiagnostic();
    if( global_fg_debug )
    {
        RenderTexture(_shadowTextureMap1, 0, 1);

        if (_airport == Airport::LXGB)
        {
            RenderTexture(_gibraltarGraphics->shadowColor2, 1, 0);
            RenderTexture(_gibraltarGraphics->shadowColor3, 2, 0);
        }
    }

    pipeline.Pop();

    QOpenGLPaintDevice paintDevice(QSize(cx, cy));
    paintDevice.setDevicePixelRatio(ratio);
    QPainter painter(&paintDevice);
    const auto overlay = qScopeGuard([&] {
        if (instruments)
            paintInstrumentOverlays(painter, size(), ratio, true, visibleInstrumentOverlays());
    });
    if (_cockpitView && audi)
    {
        // The vehicle panel is painted with the other UI in the same batch.
        paintDriverPanel(painter, QRectF(0, (cy - panelHeight) / ratio, cx / ratio, panelHeight / ratio), *audi);
    }
    if (!_cockpitView)
        _powerSliderControl.paint(painter, devicePixelRatio());
    const bool brakesSelected = audi ? audi->getState() != JSONRigidBody::STATE::PLAYBACK && audi->brakesSelected()
                                     : _brakesSelected;
    _environment.paint(painter, environmentViewport(), utc, _airport, brakesSelected, global_info,
                       _aerodynamicWindow ? _aerodynamicWindow->toolbarStatus() : QString(),
                       _aerodynamicWindow && _aerodynamicWindow->isRecording(), instruments,
                       visibleInstrumentOverlays(), renderedFps());

    if (global_info)
        paintFlightInfo(painter, focus);
    if (_cockpitView)
    {
        if (auto* aircraft = dynamic_cast<TrackerAirbusRigidBody*>(focus))
            paintLandingGearPanel(painter, *aircraft);
    }
    if (!focus)
        return;

    paintPlaybackControls(painter, *focus);
    const bool playback = focus->getState() == JSONRigidBody::STATE::PLAYBACK;
    const auto& recorded = focus->recordedMouseJoystick();
    const auto profile = activeMouseJoystickProfile();
    if (profile && mouseFlightMode(*profile) == MouseFlightMode::RelativeMouse)
    {
        if (relativeMouseIndicatorVisible(*profile) && (!playback || recorded.available))
        {
            const bool enabled = playback ? recorded.enabled : focus == _relativeMouseBody;
            const auto settings = mouseJoystickSettings(*profile);
            const auto raw = playback ? MouseJoystickAxes{recorded.x, -recorded.y} : _mouseFlightInput.normalised;
            const auto command = playback ? settings.map(raw) : _mouseFlightInput.processed;
            const bool centred = enabled && std::abs(raw.roll) <= settings.deadzone &&
                std::abs(raw.pitch) <= settings.deadzone;
            paintMouseJoystick(painter, mouseJoystickRect(), enabled, command, centred,
                               relativeMouseSettings(*profile).showRawDisplacement ? std::optional{raw} : std::nullopt);
        }
        return;
    }
    if ((!_cockpitView && !profile) || (playback && !recorded.available))
        return;
    const bool enabled = playback ? recorded.enabled : focus->isUsingMouse() != (_pendingMouseToggle == focus);
    const auto axes = playback ? MouseJoystickAxes{recorded.x, -recorded.y}
                               : _mouseFlightInput.suppressed ? MouseJoystickAxes{} : _mouseFlightInput.normalised;
    paintMouseJoystick(painter, mouseJoystickRect(), enabled, axes,
                       enabled && !playback && _mouseNeutralBody == focus);
}

PlaybackPanel QtSimulatorWindow::playbackPanel() const
{
    const QSizeF viewport = environmentViewport();
    return PlaybackPanel(viewport, _environment.bottomEdge(viewport) + 8);
}

void QtSimulatorWindow::paintPlaybackControls(QPainter& painter, JSONRigidBody& body) const
{
    const auto& recorder = body.getFlightRecorder();
    if (body.getState() == JSONRigidBody::STATE::PLAYBACK)
    {
        playbackPanel().paint(painter, recorder.timeSoFar(), recorder.totalTime(),
                              !isRunning() || body.playbackPaused(), body.playbackSpeed());
    }
}

bool QtSimulatorWindow::pressPlaybackPanel(QPointF point)
{
    auto* body = _WorldSystem.focusedRigidBody();
    if (!body || body->getState() != JSONRigidBody::STATE::PLAYBACK)
        return false;

    const auto panel = playbackPanel();
    if (!panel.contains(point))
        return false;

    releasePlaybackPanel();
    _playbackPanelBody = body;
    const auto& recorder = body->getFlightRecorder();
    using Control = PlaybackPanel::Control;
    switch (panel.controlAt(point))
    {
    case Control::Timeline:
        _playbackPanelScrubbing = true;
        body->setPlaybackScrubbing(true);
        scrubPlayback(point);
        break;
    case Control::Start:
        seekPlayback(*body, 0.0);
        break;
    case Control::Back:
        seekPlayback(*body, recorder.timeSoFar() - 5.0);
        break;
    case Control::PlayPause:
        if (!isRunning())
        {
            body->setPlaybackPaused(false);
            setRunning(true);
        }
        else
        {
            body->setPlaybackPaused(!body->playbackPaused());
            resetTimer();
        }
        break;
    case Control::Forward:
        seekPlayback(*body, recorder.timeSoFar() + 5.0);
        break;
    case Control::End:
        body->setPlaybackPaused(true);
        seekPlayback(*body, recorder.totalTime());
        break;
    case Control::Speed:
    {
        QMenu menu;
        menu.setStyleSheet(QStringLiteral(
            "QMenu { background-color: #16202c; color: #ebf3fb; border: 1px solid #354b60; padding: 4px; }"
            "QMenu::item:selected { background-color: #1d3970; }"));
        constexpr double speeds[] = {0.25, 0.5, 1.0, 2.0, 4.0};
        for (double speed : speeds)
        {
            auto* item = menu.addAction(QString::number(speed) + QStringLiteral("\u00d7"));
            item->setData(speed);
            item->setCheckable(true);
            item->setChecked(speed == body->playbackSpeed());
        }
        menu.winId();
        menu.windowHandle()->setTransientParent(this);
        const auto* selected = menu.exec(mapToGlobal(panel.speedMenuAnchor().toPoint()));
        if (selected && body == _WorldSystem.focusedRigidBody() && body->getState() == JSONRigidBody::STATE::PLAYBACK)
            body->setPlaybackSpeed(selected->data().toDouble());
        releasePlaybackPanel();
        resetTimer();
        break;
    }
    case Control::Export:
        releasePlaybackPanel();
        showVideoExport();
        break;
    case Control::Exit:
        toggleMemoryReplay();
        break;
    case Control::None:
        break;
    }
    update();
    return true;
}

void QtSimulatorWindow::seekPlayback(JSONRigidBody& body, double seconds)
{
    if (!body.seekPlayback(seconds))
        return;
    if (_flowMode!=AeroFlow::Mode::Off || (_videoCapture && _videoCapture->options.flow)) _flowView.reset();
    _airbusDisplays.invalidate();

    _flightEffects.resetReplay();
    _WorldSystem.updateCameraView();
    _camera.setRemoteViewPtr(_WorldSystem.getCameraView());
    _camera.fastForwardLocalView();
    ensureCameraAboveGround();
    resetTimer();
    update();
}

void QtSimulatorWindow::scrubPlayback(QPointF point)
{
    if (!_playbackPanelScrubbing || _playbackPanelBody != _WorldSystem.focusedRigidBody())
        return;

    const auto panel = playbackPanel();
    seekPlayback(*_playbackPanelBody, panel.fractionAt(point) * _playbackPanelBody->getFlightRecorder().totalTime());
}

void QtSimulatorWindow::releasePlaybackPanel()
{
    if (_playbackPanelBody && _playbackPanelScrubbing)
        _playbackPanelBody->setPlaybackScrubbing(false);
    _playbackPanelBody = nullptr;
    _playbackPanelScrubbing = false;
}

void QtSimulatorWindow::RenderTransparentRectangle(int x, int y, int cx, int cy, float R, float G, float B, float A)
{
    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);

    OpenGLPainter painter(_renderer);
    painter.setFontRenderer(&_font);
    painter.selectPrimitiveShader(_simpleColorPrimitiveShaderProgram.get());

    OpenGLPipeline& p = OpenGLPipeline::Get(painter.renderer()->camID);
    int w, h;
    GetScreenDims(w, h);

    OpenGLPipeline::applyScreenProjection(p, 0, 0, w, h);

    painter.beginPrimitive();

    painter.setPrimitiveColor({R, G, B, A});
    painter.fillRect(x, y, cx, cy);

    painter.endPrimitive();

    glEnable(GL_DEPTH_TEST);
}

void QtSimulatorWindow::paintMouseJoystick(QPainter& painter, QRectF bounds, bool enabled,
                                            MouseJoystickAxes axes, bool highlightCentre,
                                            std::optional<MouseJoystickAxes> raw) const
{
    if (bounds.isEmpty())
        return;
    const QPointF centre = bounds.center();
    const auto markerAt = [&](MouseJoystickAxes input) {
        const double inset = raw ? 7.0 : 0.0;
        return centre + QPointF(std::clamp(input.roll, -1.0, 1.0) * std::max(0.0, bounds.width() / 2 - inset),
                                -std::clamp(input.pitch, -1.0, 1.0) * std::max(0.0, bounds.height() / 2 - inset));
    };
    const QPointF marker = enabled ? markerAt(axes) : centre;

    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setPen(QPen(enabled ? QColor(120, 214, 227, 105) : QColor(185, 205, 220, 64), 1.0));
    painter.setBrush(QColor(12, 23, 36, enabled ? 48 : 32));
    painter.drawRect(bounds);
    painter.setBrush(Qt::NoBrush);

    painter.setPen(QPen(QColor(204, 223, 235, 48), 1.0));
    painter.drawLine(QPointF(bounds.left(), centre.y()), QPointF(bounds.right(), centre.y()));
    painter.drawLine(QPointF(centre.x(), bounds.top()), QPointF(centre.x(), bounds.bottom()));
    constexpr int divisions = 5;
    for (int step = 1; step < divisions; ++step)
    {
        const qreal dx = bounds.width() * step / (2 * divisions);
        const qreal dy = bounds.height() * step / (2 * divisions);
        const qreal halfTick = step == 2 || step == 4 ? 4 : 2;
        for (int direction : {-1, 1})
        {
            const qreal x = centre.x() + direction * dx;
            const qreal y = centre.y() + direction * dy;
            painter.drawLine(QPointF(x, centre.y() - halfTick), QPointF(x, centre.y() + halfTick));
            painter.drawLine(QPointF(centre.x() - halfTick, y), QPointF(centre.x() + halfTick, y));
        }
    }

    painter.setPen(QPen(QColor(224, 241, 250, highlightCentre ? 180 : 70), 1.0));
    if (raw && highlightCentre)
        painter.setBrush(QColor(105, 218, 235, 45));
    const double centreRadius = raw ? 9.0 : 5.0;
    painter.drawEllipse(centre, centreRadius, centreRadius);
    if (raw && enabled)
    {
        const QColor amber(255, 188, 75, 240);
        const QColor cyan(105, 225, 247, 255);
        const QPointF rawMarker = markerAt(*raw);
        painter.setPen(QPen(amber, 1.6));
        painter.drawLine(centre, rawMarker);
        painter.setBrush(QColor(255, 188, 75, 64));
        painter.drawEllipse(rawMarker, 5.5, 5.5);
        painter.setPen(Qt::NoPen);
        painter.setBrush(cyan);
        painter.drawEllipse(marker, 2.8, 2.8);
    }
    else if (marker != centre)
    {
        const QColor cyan(105, 218, 235, 142);
        painter.setPen(QPen(cyan, 1.0));
        painter.drawLine(centre, marker);
        painter.setPen(Qt::NoPen);
        painter.setBrush(cyan);
        painter.drawEllipse(marker, 2, 2);
    }
    painter.restore();
}

int QtSimulatorWindow::driverPanelHeight(int width, int height)
{
    return std::min(height / 10, width / 8);
}

void QtSimulatorWindow::paintDriverPanel(QPainter& painter, const QRectF& bounds, AudiA8RigidBody& audi)
{
    if (bounds.height() < 12 || bounds.width() < 30)
        return;
    const auto state = audi.driverState();
    const bool replay = audi.getState() == JSONRigidBody::STATE::PLAYBACK;
    using Brake = AudiA8RigidBody::BrakeInput;
    const QString unavailable = QStringLiteral("—");
    const QString direction = state.groundSpeedMps < 0.2 ? tr("Stopped")
        : std::abs(state.forwardSpeedMps) < 0.1 ? tr("Lateral")
        : state.forwardSpeedMps > 0.0 ? tr("Forward") : tr("Reverse");
    const QString brake = replay ? unavailable
        : state.brake == Brake::Full ? tr("Full")
        : state.brake == Brake::Progressive ? tr("Progressive") : tr("Off");
    const std::array<QString, 5> labels{tr("SPEED"), tr("DIRECTION"), tr("STEERING"), tr("ACCELERATOR"), tr("BRAKE")};
    const std::array<QString, 5> values{
        tr("%1 mph").arg(qRound(state.groundSpeedMps * 2.23693629)), direction,
        tr("%1°").arg(state.steeringDegrees, 0, 'f', 1),
        replay ? unavailable : tr("%1%").arg(qRound(state.accelerator * 100.0)), brake};

    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    painter.fillRect(bounds, QColor(14, 22, 30));
    painter.fillRect(QRectF(bounds.topLeft(), QSizeF(bounds.width(), 1)), QColor(58, 78, 91));
    const qreal gap = std::clamp(bounds.height() * 0.10, 2.0, 12.0);
    const qreal cardWidth = std::min(160.0, (bounds.width() - (labels.size() + 1) * gap) / labels.size());
    const qreal cardHeight = std::min(72.0, bounds.height() - gap * 2);
    const qreal contentWidth = labels.size() * cardWidth + (labels.size() - 1) * gap;
    const qreal top = bounds.center().y() - cardHeight * 0.5;
    QFont font = painter.font();
    for (std::size_t i = 0; i < labels.size(); ++i)
    {
        const qreal left = bounds.center().x() - contentWidth * 0.5 + i * (cardWidth + gap);
        const QRectF card(left, top, cardWidth, cardHeight);
        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(26, 39, 50));
        painter.drawRoundedRect(card, 5, 5);
        const QRectF label(left, top, cardWidth, cardHeight * 0.48);
        const QRectF value(left, label.bottom(), cardWidth, cardHeight - label.height());
        font.setPixelSize(std::max(1, static_cast<int>(std::min({11.0, label.height() * 0.64, cardWidth / 8.0}))));
        font.setWeight(QFont::Medium);
        painter.setFont(font);
        painter.setPen(QColor(164, 189, 203));
        painter.drawText(label, Qt::AlignCenter, labels[i]);
        font.setPixelSize(std::max(1, static_cast<int>(std::min({25.0, value.height() * 0.8, cardWidth / 6.5}))));
        font.setWeight(QFont::DemiBold);
        painter.setFont(font);
        painter.setPen(i == 4 && !replay && state.brake != Brake::Off ? QColor(255, 190, 99) : QColor(118, 224, 245));
        painter.drawText(value, Qt::AlignCenter, values[i]);
    }
    painter.restore();
}

bool QtSimulatorWindow::instrumentOverlaysAvailable() const
{
    return !_videoCapture && _airbusDisplays.ready() && _WorldSystem.isCockpitCamera() &&
        dynamic_cast<const TrackerAirbusRigidBody*>(_WorldSystem.focusedRigidBody());
}

QRectF QtSimulatorWindow::instrumentOverlayArea(QSizeF viewport, bool interactive) const
{
    constexpr qreal margin = 10;
    qreal top = margin;
    if (interactive)
    {
        top += _environment.bottomEdge(environmentViewport());
        const auto* focus = _WorldSystem.focusedRigidBody();
        if (focus && focus->getState() == JSONRigidBody::STATE::PLAYBACK)
            top = std::max(top, playbackPanel().bounds().bottom() + margin);
    }
    return QRectF(margin, top, viewport.width() - 2 * margin, viewport.height() - top - margin);
}

bool QtSimulatorWindow::mouseOverInstrumentControls(QPointF point) const
{
    if (!instrumentOverlaysAvailable())
        return false;
    if (EnvironmentControls::overInstrumentButton(environmentViewport(), point))
        return true;
    const auto area = instrumentOverlayArea(size(), true);
    const QPoint pixels = framebufferPoint(point);
    for (int i = 0; i < 3; ++i)
        if (_cockpitInstrumentViewports[i].contains(pixels) ||
            _instrumentOverlays[i].blocksMouse(point, area))
            return true;
    return false;
}

bool QtSimulatorWindow::releaseInstrumentOverlays()
{
    bool handled = false;
    for (auto& instrument : _instrumentOverlays)
        handled |= instrument.release();
    return handled;
}

void QtSimulatorWindow::raiseInstrumentOverlay(int index)
{
    const auto position = std::find(_instrumentOverlayOrder.begin(), _instrumentOverlayOrder.end(), index);
    std::rotate(position, position + 1, _instrumentOverlayOrder.end());
}

std::array<bool, 3> QtSimulatorWindow::visibleInstrumentOverlays() const
{
    return {_instrumentOverlays[0].visible(), _instrumentOverlays[1].visible(), _instrumentOverlays[2].visible()};
}

void QtSimulatorWindow::resetInstrumentLayout()
{
    if (benchmarkRunning())
        return;
    if (_videoCapture)
        return;
    for (auto& instrument : _instrumentOverlays)
        instrument.reset();
    _instrumentOverlayOrder = {0, 1, 2};
    update();
}

AirbusCockpitDisplays& QtSimulatorWindow::cockpitDisplays()
{
    return _videoCapture && _videoCapture->displays ? *_videoCapture->displays : _airbusDisplays;
}

bool QtSimulatorWindow::paintInstrumentOverlays(QPainter& painter, QSizeF viewport, qreal pixelRatio, bool interactive,
                                                const std::array<bool, 3>& visible)
{
    auto& displays = cockpitDisplays();
    if (!displays.ready() || std::none_of(visible.begin(), visible.end(), [](bool shown) { return shown; }))
        return false;
    const auto area = instrumentOverlayArea(viewport, interactive);
    std::array<std::pair<QOpenGLTexture*, QRect>, 3> quads{};
    std::array<QRect, 3> bounds{};
    for (int order = 0; order < 3; ++order)
    {
        const int index = _instrumentOverlayOrder[order];
        if (!visible[index])
            continue;
        const auto& instrument = _instrumentOverlays[index];
        const auto rect = instrument.displayRect(area);
        if (rect.isEmpty())
            continue;
        bounds[order] = instrument.bounds(area).toAlignedRect();
        quads[order] = {&displays.texture(static_cast<AirbusCockpitDisplays::Display>(index)),
                       QRectF(rect.topLeft() * pixelRatio, rect.size() * pixelRatio).toAlignedRect()};
    }
    if (std::none_of(quads.begin(), quads.end(), [](const auto& quad) { return quad.first != nullptr; }))
        return false;
    painter.beginNativePainting();
    {
        FramePerformance::Scope timing(_renderer->performance(), FramePerformance::InstrumentOverlays);
        renderCockpitTextures({quads[0], quads[1], quads[2]});
    }
    painter.endNativePainting();
    for (int order = 0; order < 3; ++order)
    {
        if (bounds[order].isEmpty())
            continue;
        painter.save();
        for (int above = order + 1; above < 3; ++above)
            if (bounds[order].intersects(bounds[above]))
                painter.setClipRegion(QRegion(bounds[order]) - QRegion(bounds[above]), Qt::IntersectClip);
        _instrumentOverlays[_instrumentOverlayOrder[order]].paintChrome(painter, area);
        painter.restore();
    }
    return true;
}

void QtSimulatorWindow::renderCockpitPanel(int width, int height, int panelHeight)
{
    auto* focus = _WorldSystem.focusedRigidBody();
    if (panelHeight < 4 || width < 8 || dynamic_cast<const AudiA8RigidBody*>(focus))
        return;

    const int margin = std::max(1, panelHeight / 36);
    const auto mouseProfile = activeMouseJoystickProfile();
    const bool showJoystick = mouseProfile && (mouseFlightMode(*mouseProfile) == MouseFlightMode::VirtualJoystick ||
                                                (!_videoCapture && relativeMouseIndicatorVisible(*mouseProfile)));
    const int rightSpace = showJoystick
        ? sidestickAreaWidth(width, panelHeight) : 0;
    const bool hasFcu=dynamic_cast<const TrackerAirbusRigidBody*>(focus);
    const int strip=hasFcu ? std::clamp(panelHeight/7,48,92) : 0;
    const double scale = std::min((width - rightSpace - 2 * margin) / static_cast<double>(cockpitPanelWidth),
                                  (panelHeight - (hasFcu ? strip+margin : 2*margin)) / static_cast<double>(displaySize));
    if (scale <= 0)
        return;

    FramePerformance::Scope instrumentUpdate(_renderer->performance(), FramePerformance::InstrumentUpdate);
    auto pfdParameters = _pfdParameters;
    pfdParameters.ils.runway = _ilsRunway;
    if (_ilsRunway != IlsRunway::Off && focus)
    {
        const auto groundVelocity = QVRotate(~focus->getQGps(), focus->velocity());
        pfdParameters.ils = _WorldSystem.ilsGuidance(_ilsRunway, focus->getGPSLocation(), groundVelocity);
    }
    const qint64 frameMs = qRound64(renderSeconds() * 1000);
    const qint64 elapsedMs = frameMs - _flightDirectorFrameMs;
    if (focus != _flightDirectorBody || elapsedMs < 0 || elapsedMs > 300)
        _flightDirector = {};
    if (focus != _flightDirectorBody)
        cockpitDisplays().invalidate();
    _flightDirectorFrameMs = frameMs;
    _flightDirectorBody = focus;
    const double directorStep = _videoCapture ? _videoCapture->step : elapsedMs * 0.001;
    _flightDirector.update(pfdParameters.ils, pfdParameters.bankDegrees, directorStep);
    pfdParameters.flightDirector = _flightDirector;
    if (const auto* jet=dynamic_cast<const TrackerAirbusRigidBody*>(focus)) {
        QElapsedTimer clock;
        if (_performance.capturing() && _fcuTimings.size()<10000) clock.start();
        AirbusFCU::present(pfdParameters,*jet);
        if (clock.isValid()) _fcuTimings.push_back({clock.nsecsElapsed()});
    }
    const auto roundPower = [](float value)
    {
        return std::isfinite(value) ? qRound(std::clamp(value, -100.0f, 100.0f)) : 0;
    };
    ThrottleQuadrantParameters throttle;
    EngineDisplayParameters engines;
    std::optional<HighLiftDisplayReading> highLift;
    if (focus)
    {
        throttle.available = true;
        throttle.output = roundPower(focus->getPowerOutput(0));
        throttle.command = focus->getState() == JSONRigidBody::STATE::PLAYBACK ?
            throttle.output : roundPower(focus->getPower(0));
    }
    if (const auto* a320 = dynamic_cast<const BAAirbus320JSONRigidBody*>(focus))
    {
        engines.emplace();
        const auto state = a320->highLiftState();
        highLift = HighLiftDisplayReading{state.configuration, qRound(state.flap * 10),
            qRound(state.slat * 10), qRound(state.targetFlap() * 10), qRound(state.targetSlat() * 10),
            state.moving()};
        const bool playback = focus->getState() == JSONRigidBody::STATE::PLAYBACK;
        for (int index = 0; index < 2; ++index)
        {
            const auto spool = a320->engineState(index == 0, playback);
            auto& engine = engines->values[index];
            engine.n1Tenths = qRound(spool.n1 * 10);
            engine.n2Tenths = qRound(spool.n2 * 10);
            if (!playback || spool.recorded)
                engine.commandedN1Tenths = qRound(spool.commandedN1 * 10);
            if (playback && spool.recorded && index == 1)
                throttle.command = qRound(spool.throttlePercent);
        }
    }
    else if (const auto* a380 = dynamic_cast<const BAAirbus380JSONRigidBody*>(focus))
    {
        engines.emplace();
        engines->layout = EngineDisplaySet::Layout::AirbusFour;
        const bool playback = focus->getState() == JSONRigidBody::STATE::PLAYBACK;
        for (int index = 0; index < 4; ++index)
        {
            const auto spool = a380->engineState(index, playback);
            auto& engine = engines->values[index];
            engine.available = !playback || spool.recorded;
            engine.n1Tenths = qRound(spool.n1 * 10);
            engine.n2Tenths = qRound(spool.n2 * 10);
            engine.n3Tenths = qRound(spool.n3 * 10);
            if (engine.available)
                engine.commandedN1Tenths = qRound(spool.commandedN1 * 10);
            if (playback && spool.recorded && index == 0)
                throttle.command = qRound(spool.throttlePercent);
        }
        if (engines->values[0].available)
        {
            const auto& state = a380->highLiftState();
            const auto f = a380->targetFlap(state.configuration), s = a380->targetSlat(state.configuration);
            highLift = HighLiftDisplayReading{state.configuration, qRound(state.flap * 10),
                qRound(state.slat * 10), qRound(f * 10), qRound(s * 10), state.flap != f || state.slat != s};
        }
    }
    else if (const auto* harrier = dynamic_cast<const HarrierJSONRigidBody*>(focus))
    {
        engines.emplace();
        engines->layout = EngineDisplaySet::Layout::Pegasus;
        const bool playback = focus->getState() == JSONRigidBody::STATE::PLAYBACK;
        const auto spool = harrier->engineState(playback);
        auto& engine = engines->values[0];
        engine.available = !playback || spool.recorded;
        engine.n1Tenths = qRound(spool.n1 * 10);
        engine.n2Tenths = qRound(spool.n2 * 10);
        if (engine.available)
            engine.commandedN1Tenths = qRound(spool.commandedN1 * 10);
        if (playback && spool.recorded)
            throttle.command = qRound(spool.throttlePercent);
        engines->nozzleTenths = qRound(harrier->nozzleDegrees(playback) * 10);
        if (!playback)
        {
            const auto& feeder=harrier->_engineFG;
            const auto& hover=feeder.hoverState();
            using HarrierHover::Mode;
            using HarrierHover::Status;
            if (feeder.hoverSettings.mode!=Mode::Off || hover.drivingThrottle)
            {
                const auto mode=hover.activeMode;
                const auto caption=mode==Mode::VerticalSpeed?tr("V/S HOLD"):
                    mode==Mode::Altitude?tr("ALT HOLD"):mode==Mode::Hover?tr("HOVER"):
                    mode==Mode::Landing?tr("VERT LAND"):hover.status==Status::Touchdown?tr("TOUCHDOWN"):
                    hover.status==Status::Manual?tr("OVERRIDE"):tr("HOVER ARMED");
                engines->assistance=caption+(hover.drivingThrottle?tr(" · AUTO THR"):tr(" · MANUAL"));
                engines->assistanceLimited=hover.status!=Status::Active;
                if (hover.status==Status::Limited)
                    engines->assistance+=tr(" · LIMITED");
            }
            else if (feeder.transitionEnabled)
            {
                const auto& transition=feeder.transitionState();
                engines->assistance=transition.engagement>0. ?
                    QString::fromLatin1(HarrierTransition::modeLabel(transition.mode)) :
                    tr("TRANS ARMED · MANUAL");
                engines->assistanceLimited=transition.limited;
                if (transition.limited)
                    engines->assistance+=tr(" · LIMITED");
            }
            else if (feeder.reactionState().assistance.blend>0.)
                engines->assistance=feeder.assistanceMode==HarrierAssistance::Mode::Attitude?
                    tr("ATT HOLD · MANUAL"):tr("RATE · MANUAL");
        }
        highLift = HighLiftDisplayReading{engine.available ? harrier->flapDetent() : -1,
            qRound(harrier->flapDegrees() * 10), 0, 0, 0, false};
    }

    if (const auto* jet=dynamic_cast<const TrackerAirbusRigidBody*>(focus); jet && engines)
    {
        const auto& at=jet->autothrust();
        if (jet->getState()==JSONRigidBody::STATE::PLAYBACK)
            engines->assistance=tr("REPLAY    A/THR N/A");
        else
        {
            if (at.active())
            {
                throttle.command=qRound(at.pilot);
                throttle.automatic=qRound(at.command);
            }
            engines->assistance=tr("LEVER %1%    A/THR %2%3    CMD %4%").arg(throttle.command)
                .arg(at.label(),at.limit()).arg(qRound(focus->getPower(0)));
            engines->assistanceLimited=at.high || at.low || at.constrained;
        }
    }
    std::optional<SR22CockpitParameters> pistonInstruments;
    if (_sr22 && focus == _sr22)
        pistonInstruments = SR22CockpitParameters{
            std::isfinite(_sr22->rpm()) ? qRound(_sr22->rpm()) : -1,
            std::isfinite(_sr22->flapDegrees()) ? qRound(_sr22->flapDegrees()) : -1,
            _sr22->flapDetent(focus->getState() == JSONRigidBody::STATE::PLAYBACK),
            _pfdBody == focus, _airport, focus->getState()==JSONRigidBody::STATE::PLAYBACK ? std::nullopt :
                std::optional<double>(std::round(_sr22->manualTrim()*10.)/10.)};

    auto& displays = cockpitDisplays();
    const bool useCachedDisplays = displays.ready() && dynamic_cast<const TrackerAirbusRigidBody*>(focus);
    if (useCachedDisplays)
    {
        // Resize only after a drag finishes. Growing to a bucket keeps later window resizes cheap.
        if (std::none_of(_instrumentOverlays.begin(), _instrumentOverlays.end(), [](const auto& instrument) { return instrument.interacting(); }))
        {
            const bool interactive = !_videoCapture;
            const qreal ratio = interactive ? devicePixelRatio() : 1.0;
            const qreal embeddedSide = (displaySize - 2 * cockpitDisplayBezel) * scale;
            const auto visible = interactive ? visibleInstrumentOverlays() : _videoCapture->options.instrumentOverlays;
            const auto area = instrumentOverlayArea(QSizeF(width / ratio, height / ratio), interactive);
            for (int i = 0; i < 3; ++i)
            {
                const qreal enlarged = visible[i]
                    ? _instrumentOverlays[i].displayRect(area).width() * ratio : 0.0;
                displays.ensureSide(static_cast<AirbusCockpitDisplays::Display>(i), std::max(embeddedSide, enlarged));
            }
        }
        const auto timings = displays.refresh(renderSeconds(), pfdParameters, _ndParameters, engines, highLift, throttle);
        if (!_videoCapture)
            for (int index = 0; index < 3; ++index)
                _performance.recordInstrument(index, timings[index]);
    }
    else if (!_renderedPfdParameters || !(*_renderedPfdParameters == pfdParameters) ||
        !_renderedNdParameters || !(*_renderedNdParameters == _ndParameters) ||
        _renderedPistonInstruments != pistonInstruments || _renderedEngines != engines || _renderedHighLift != highLift || !_renderedThrottle || !(*_renderedThrottle == throttle))
    {
        {
            QPainter painter(&_cockpitPanelImage);
            // The top of the quad samples OpenGL texture coordinate v = 1.
            painter.translate(0, _cockpitPanelImage.height());
            painter.scale(1, -1);
            painter.fillRect(_cockpitPanelImage.rect(), QColor(20, 24, 27));

            if (pistonInstruments)
            {
                SR22CockpitRenderer::render(painter, QRectF(0, 0, cockpitPanelWidth, displaySize),
                                            pfdParameters, _ndParameters, *pistonInstruments, throttle);
            }
            else
            {
                constexpr int bezel = cockpitDisplayBezel;
                constexpr int aperture = displaySize - 2 * bezel;
                const QRectF pfd(bezel, bezel, aperture, aperture);
                const QRectF nd(displaySize + bezel, bezel, aperture, aperture);
                const QRectF ewd(2 * displaySize + bezel, bezel, aperture, aperture);
                QElapsedTimer instrument;
                instrument.start();
                PfdRenderer::render(painter, pfd, pfdParameters);
                if (!_videoCapture)
                    _performance.recordInstrument(0, instrument.nsecsElapsed() / 1.0e6);
                instrument.restart();
                NavigationDisplayRenderer::render(painter, nd, _ndParameters);
                if (!_videoCapture)
                    _performance.recordInstrument(1, instrument.nsecsElapsed() / 1.0e6);
                instrument.restart();
                EngineDisplayRenderer::render(painter, ewd, engines, highLift);
                if (!_videoCapture)
                    _performance.recordInstrument(2, instrument.nsecsElapsed() / 1.0e6);
                ThrottleQuadrantRenderer::render(painter, throttleDesignViewport, throttle);
                painter.setPen(QPen(QColor(58, 67, 72), 2));
                painter.setBrush(Qt::NoBrush);
                painter.drawRect(pfd);
                painter.drawRect(nd);
                painter.drawRect(ewd);
            }
        }

        _cockpitPanelTexture.setData(0, QOpenGLTexture::RGBA, QOpenGLTexture::UInt8,
                                     _cockpitPanelImage.constBits());
        _renderedPfdParameters = pfdParameters;
        _renderedNdParameters = _ndParameters;
        _renderedEngines = engines;
        _renderedHighLift = highLift;
        _renderedPistonInstruments = pistonInstruments;
        _renderedThrottle = throttle;
    }

    instrumentUpdate.finish();

    const int top = height - panelHeight;
    auto& pipeline = OpenGLPipeline::Get(_renderer->camID);
    pipeline.Push();
    RenderTransparentRectangle(0, top, width, panelHeight, 20 / 255.0f, 24 / 255.0f, 27 / 255.0f, 1.0f);
    RenderTransparentRectangle(0, top, width, 2, 58 / 255.0f, 67 / 255.0f, 72 / 255.0f, 1.0f);
    pipeline.Pop();

    const int textureWidth = qRound(cockpitPanelWidth * scale);
    const int textureHeight = qRound(displaySize * scale);
    const QRect panel(width - rightSpace - margin - textureWidth, top + strip + (panelHeight - strip - textureHeight) / 2,
                      textureWidth, textureHeight);
    if (hasFcu) renderFcu(QRect(margin,top+2,width-rightSpace-2*margin,strip-3));
    _cockpitThrottleViewport = QRectF(
        panel.x() + throttleDesignViewport.x() * panel.width() / cockpitPanelWidth, panel.y(),
        throttleDesignViewport.width() * panel.width() / cockpitPanelWidth, panel.height());
    if (useCachedDisplays)
    {
        std::array<QRect, 3> screens;
        for (int index = 0; index < 3; ++index)
            screens[index] = QRectF(panel.x() + (index * displaySize + cockpitDisplayBezel) * scale,
                panel.y() + cockpitDisplayBezel * scale, (displaySize - 2 * cockpitDisplayBezel) * scale,
                (displaySize - 2 * cockpitDisplayBezel) * scale).toAlignedRect();
        if (!_videoCapture)
            _cockpitInstrumentViewports = screens;
        renderCockpitTextures({{&displays.texture(AirbusCockpitDisplays::Pfd), screens[0]},
            {&displays.texture(AirbusCockpitDisplays::Nd), screens[1]},
            {&displays.texture(AirbusCockpitDisplays::Engine), screens[2]},
            {&displays.texture(AirbusCockpitDisplays::Throttle), _cockpitThrottleViewport.toAlignedRect()}});
    }
    else
        renderTextureInRect(_cockpitPanelTexture, panel, 1.0f);
}

void QtSimulatorWindow::renderCockpitTextures(std::initializer_list<std::pair<QOpenGLTexture*, QRect>> quads)
{
    int width, height;
    GetScreenDims(width, height);
    const bool depthTest = glIsEnabled(GL_DEPTH_TEST);
    const bool cullFace = glIsEnabled(GL_CULL_FACE);
    glDisable(GL_CULL_FACE);
    glDisable(GL_BLEND);

    _renderer->useProgram(*_textureShaderProgram);
    _renderer->progId().setUniformValue("texID", 0);
    OpenGLTextureRenderer2D renderer(_renderer);
    renderer.onSize(0, 0, width, height);
    renderer.beginRender();
    QOpenGLTexture* lastTexture = nullptr;
    for (const auto& [texture, bounds] : quads)
    {
        if (!texture)
            continue;
        texture->bind(0);
        renderer.render(bounds.x(), bounds.y(), bounds.width(), bounds.height());
        lastTexture = texture;
    }
    if (lastTexture)
        lastTexture->release(0);
    renderer.endRender();
    _renderer->releaseProgram();
    if (depthTest)
        glEnable(GL_DEPTH_TEST);
    if (cullFace)
        glEnable(GL_CULL_FACE);
}

void QtSimulatorWindow::RenderTexture(QOpenGLTexture& texID, float U, float V, float heightFraction)
{
    int sw, sh;
    GetScreenDims(sw, sh);
    if (sw <= 0 || sh <= 0)
        return;

    const int size = std::min(static_cast<int>(heightFraction * sh), sw);
    renderTextureInRect(texID, QRect(static_cast<int>(sw * U - size / 2.0f),
        static_cast<int>(sh * V - size / 2.0f), size, size), 0.5f);
}

void QtSimulatorWindow::renderTextureInRect(QOpenGLTexture& texture, const QRect& bounds, float opacity)
{
    int sw, sh;
    GetScreenDims(sw, sh);
    const bool depthTest = glIsEnabled(GL_DEPTH_TEST);
    glEnable(GL_BLEND);

    _renderer->useProgram(*_fontShaderProgram);
    _renderer->progId().setUniformValue("texID", 0);
    _renderer->progId().setUniformValue("textColor", 1, 1, 1, opacity);

    OpenGLTextureRenderer2D r(_renderer);
    r.onSize(0, 0, sw, sh);
    r.beginRender();
    texture.bind();
    r.render(bounds.x(), bounds.y(), bounds.width(), bounds.height());
    r.endRender();

    if (depthTest)
        glEnable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    texture.release();
    _renderer->releaseProgram();
}

double QtSimulatorWindow::renderedFps() const
{
    double total = 0.0;
    int frames = 0;
    for (const double interval : _frameIntervals)
        if (interval > 0.0)
        {
            total += interval;
            ++frames;
        }
    return frames ? 1000.0 * frames / total : 0.0;
}

std::string QtSimulatorWindow::aircraftLodDiagnostic()
{
    auto* focus = _WorldSystem.focusedRigidBody();
    auto* airbus = dynamic_cast<TrackerAirbusRigidBody*>(focus);
    auto* exterior = airbus ? &airbus->exterior()
        : _sr22 && focus == _sr22 ? &_sr22->exterior()
        : _harrier && focus == _harrier ? &_harrier->exterior() : nullptr;
    return exterior ? exterior->diagnosticLabel() : std::string();
}

void QtSimulatorWindow::renderAircraftLodDiagnostic()
{
    const auto label = aircraftLodDiagnostic();
    if (label.empty())
        return;

    int width, height;
    GetScreenDims(width, height);
    auto& pipeline = OpenGLPipeline::Get(0);
    pipeline.Push();
    OpenGLPipeline::applyScreenProjection(pipeline, 0, 0, width, height);
    _renderer->camID = 0;
    _font.selectFont(&_myFontTexture);
    _font.setColor(Vector4F(1, 1, 1, 1));
    const bool wasBlending = glIsEnabled(GL_BLEND);
    glEnable(GL_BLEND);
    _font.beginRender();
    _font.renderText(15, 54, label.c_str());
    _font.endRender();
    if (!wasBlending)
        glDisable(GL_BLEND);
    pipeline.Pop();
}

void QtSimulatorWindow::paintFlightInfo(QPainter& painter, JSONRigidBody* focus)
{
    constexpr qreal margin = 10, gap = 8, padding = 12;
    constexpr qreal headerHeight = 49, tileHeight = 46, rowHeight = 21;
    const auto viewport = environmentViewport();
    qreal top = _videoCapture ? gap : _environment.bottomEdge(viewport) + gap;
    // Reserve the middle of the screen for the mouse joystick and playback.
    qreal panelWidth = std::min(368.0, viewport.width() * 0.4 - 2 * margin);
    const auto state = focus ? focus->getState() : JSONRigidBody::STATE::NORMAL;
    if (!_videoCapture && state == JSONRigidBody::STATE::PLAYBACK)
    {
        const auto replay = playbackPanel().bounds();
        if (!replay.isEmpty() && replay.left() < margin + panelWidth + gap)
        {
            const qreal besideReplay = replay.left() - margin - gap;
            if (besideReplay >= 210)
                panelWidth = besideReplay;
            else
                top = replay.bottom() + gap;
        }
    }
    const qreal availableHeight = viewport.height() - top - margin;
    if (panelWidth < 142 || availableHeight < headerHeight)
        return;

    const QColor primary(234, 242, 250), secondary(166, 188, 206);
    const QColor cyan(112, 223, 239), border(90, 119, 143, 150);
    QString stateLabel = QStringLiteral("RUNNING");
    QColor stateColor(120, 229, 176);
    if (!_videoCapture && (!isRunning() || (state == JSONRigidBody::STATE::PLAYBACK && focus->playbackPaused())))
    {
        stateLabel = QStringLiteral("PAUSED");
        stateColor = QColor(246, 191, 111);
    }
    else if (state == JSONRigidBody::STATE::RECORDING)
    {
        stateLabel = QStringLiteral("REC");
        stateColor = QColor(255, 130, 142);
    }
    else if (state == JSONRigidBody::STATE::PLAYBACK)
    {
        stateLabel = QStringLiteral("REPLAY");
        stateColor = cyan;
    }

    const auto number = [](double value, int places = 1) {
        return std::isfinite(value) ? QString::number(value, 'f', places) : QStringLiteral("—");
    };
    const auto coordinates = [&number](const GPSLocation& gps) {
        return QStringLiteral("%1° %2  %3° %4").arg(
            number(std::abs(gps._lat), 5), gps._lat < 0 ? QStringLiteral("S") : QStringLiteral("N"),
            number(std::abs(gps._lng), 5), gps._lng < 0 ? QStringLiteral("W") : QStringLiteral("E"));
    };
    const auto xyz = [&number](const auto& v) {
        return QStringLiteral("%1 / %2 / %3").arg(number(v.x, 2), number(v.y, 2), number(v.z, 2));
    };

    struct Entry { QString label, value; };
    const QString unavailable = QStringLiteral("—");
    const auto camera = _renderCameraView.getPosition();
    const auto position = focus ? focus->getGPSLocation() : GPSLocation();
    const double fps = renderedFps();
    QString load = unavailable;
    if (focus && state != JSONRigidBody::STATE::PLAYBACK && focus->forceSample().valid)
        load = number(focus->forceSample().specificEnd.y / ForceMeasurement::g0, 2);
    const std::array<Entry, 4> metrics{{
        {QStringLiteral("SPEED · KT"), focus ? number(MS_TO_KTS(focus->velocity().Magnitude()), 0) : unavailable},
        {QStringLiteral("ALTITUDE · M"), focus ? number(position._height, 0) : unavailable},
        {QStringLiteral("NZ AVG · G"), load},
        {QStringLiteral("FPS"), !_videoCapture && fps > 0.0 ? number(fps, 1) : unavailable},
    }};

    const int columns = panelWidth >= 285 ? 4 : 2;
    const int metricRows = std::clamp(static_cast<int>((availableHeight - headerHeight - gap) / tileHeight),
                                      0, static_cast<int>(metrics.size()) / columns);
    const qreal detailsTop = headerHeight + (metricRows > 0 ? metricRows * tileHeight + gap : 0);
    const int detailCapacity = std::max(0, static_cast<int>((availableHeight - detailsTop - padding) / rowHeight));
    std::vector<Entry> details;
    if (detailCapacity > 0)
    {
        const auto lod = aircraftLodDiagnostic();
        if (!lod.empty())
            details.push_back({QStringLiteral("Model LOD"), QString::fromStdString(lod)});
        if (focus)
            details.push_back({QStringLiteral("Position"), coordinates(position)});
        details.push_back({QStringLiteral("Camera GPS"), coordinates(camera)});
        details.push_back({QStringLiteral("Camera alt. (m)"), number(camera._height)});
        if (focus)
            details.push_back({QStringLiteral("View distance (m)"), number(position.distanceTo(camera))});
        HeightData terrain;
        const bool hasSurface = _WorldSystem.getHeightFromPosition(camera, terrain);
        if (hasSurface)
            details.push_back({QStringLiteral("Clearance (m)"), number(terrain.Height())});
        details.push_back({QStringLiteral("Camera P/H/R (°)"), xyz(_renderCameraView.getOrientation())});
        if (focus)
        {
            details.push_back({QStringLiteral("Velocity XYZ (m/s)"), xyz(focus->velocity())});
            details.push_back({QStringLiteral("Rates XYZ (rad/s)"), xyz(focus->angularVelocity())});
            details.push_back({QStringLiteral("CG XYZ (m)"), xyz(focus->cg())});
        }
        if (hasSurface && detailCapacity > static_cast<int>(details.size()))
            details.push_back({QStringLiteral("Surface P/H/R (°)"), xyz(-MathSupport<float>::MakeEuler(terrain.qNormal()))});
        if (detailCapacity > static_cast<int>(details.size()))
        {
            const auto format = context()->format();
            details.push_back({QStringLiteral("OpenGL"), QStringLiteral("%1.%2").arg(format.majorVersion()).arg(format.minorVersion())});
        }
    }
    const int detailCount = std::min(detailCapacity, static_cast<int>(details.size()));
    const qreal panelHeight = detailsTop + (detailCount > 0 ? detailCount * rowHeight + padding : 0);

    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    painter.translate(margin, top);
    painter.setPen(QPen(border, 1));
    painter.setBrush(QColor(15, 24, 36, 235));
    painter.drawRoundedRect(QRectF(0.5, 0.5, panelWidth - 1, panelHeight - 1), 9, 9);

    QFont labelFont = painter.font();
    labelFont.setPixelSize(11);
    QFont titleFont = labelFont;
    titleFont.setPixelSize(16);
    titleFont.setBold(true);
    QFont valueFont = QFontDatabase::systemFont(QFontDatabase::FixedFont);
    valueFont.setPixelSize(11);
    const auto text = [&](const QRectF& bounds, const QString& value, const QFont& font,
                          const QColor& color, Qt::Alignment alignment = Qt::AlignLeft) {
        painter.setFont(font);
        painter.setPen(color);
        const auto fitted = QFontMetricsF(font).elidedText(value, Qt::ElideRight, bounds.width());
        painter.drawText(bounds, alignment | Qt::AlignVCenter, fitted);
    };

    const qreal badgeWidth = QFontMetricsF(labelFont).horizontalAdvance(stateLabel) + 16;
    const QRectF badge(panelWidth - padding - badgeWidth, 11, badgeWidth, 19);
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(stateColor.red(), stateColor.green(), stateColor.blue(), 35));
    painter.drawRoundedRect(badge, 5, 5);
    text(badge, stateLabel, labelFont, stateColor, Qt::AlignHCenter);
    text(QRectF(padding, 8, badge.left() - padding - gap, 22),
         focus ? QString::fromStdString(focus->getID()) : QStringLiteral("Flight info"), titleFont, primary);

    QString view = QString::fromStdString(_WorldSystem.getCameraDescription());
    if (const auto separator = view.lastIndexOf(QLatin1Char(':')); separator >= 0)
        view = view.mid(separator + 1);
    text(QRectF(padding, 29, panelWidth - 2 * padding, 16),
         QStringLiteral("%1  ·  Zoom %2×").arg(view, number(_renderCameraView.getZoom(), 2)), labelFont, secondary);

    if (metricRows > 0)
    {
        const qreal cellWidth = (panelWidth - 2 * padding - (columns - 1) * 5) / columns;
        QFont metricFont = valueFont;
        metricFont.setPixelSize(19);
        QFont tileLabel = labelFont;
        tileLabel.setPixelSize(10);
        for (int i = 0; i < metricRows * columns; ++i)
        {
            const qreal x = padding + (i % columns) * (cellWidth + 5);
            const qreal y = headerHeight + (i / columns) * tileHeight;
            painter.setPen(Qt::NoPen);
            painter.setBrush(QColor(30, 48, 64, 215));
            painter.drawRoundedRect(QRectF(x, y, cellWidth, tileHeight - 4), 5, 5);
            text(QRectF(x + 6, y + 3, cellWidth - 12, 14), metrics[i].label, tileLabel, secondary);
            text(QRectF(x + 6, y + 17, cellWidth - 12, 23), metrics[i].value, metricFont, cyan);
        }
    }
    if (detailCount > 0)
    {
        painter.setPen(QPen(border, 1));
        painter.drawLine(QPointF(padding, detailsTop), QPointF(panelWidth - padding, detailsTop));
        const qreal labelWidth = std::clamp(panelWidth * 0.29, 56.0, 112.0);
        for (int i = 0; i < detailCount; ++i)
        {
            const qreal y = detailsTop + 4 + i * rowHeight;
            if (i % 2 != 0)
                painter.fillRect(QRectF(padding, y, panelWidth - 2 * padding, rowHeight), QColor(37, 53, 69, 105));
            const auto& entry = details[i];
            text(QRectF(padding + 4, y, labelWidth - 4, rowHeight), entry.label, labelFont, secondary);
            text(QRectF(padding + labelWidth + 6, y, panelWidth - 2 * padding - labelWidth - 10, rowHeight),
                 entry.value, valueFont, primary, Qt::AlignRight);
        }
    }
    painter.restore();
}

void QtSimulatorWindow::setupCameraOrientation()
{
    OpenGLMatrixStack & mat = OpenGLPipeline::Get(0).GetView();
    mat.Rotate(_renderCameraView.getOrientation());
}

void QtSimulatorWindow::setupCameraPosition(bool bReflection)
{
    OpenGLMatrixStack & mv = OpenGLPipeline::Get(0).GetView();

    GPSLocation pos = _renderCameraView.getPosition();

    if (bReflection)
    {
        mv.Translate(0, pos._height, 0);
        mv.Scale(1, -1, 1);
        mv.Translate(0, -pos._height, 0);
    }

    mv.TranslateLocation(pos);
}

void QtSimulatorWindow::processInputsForCamera()
{
#ifdef WIN32
    bool bShiftOn = isKeyDown(Qt::Key_Shift);
    bool bControlOn = isKeyDown(Qt::Key_Control);

    float jump = (bShiftOn ? 100 : 2);

    if (bControlOn)
        jump /= 10;

    if( isKeyDown(Qt::Key_Left))
        _camera.incrOrientation(0, 0,  -(bShiftOn ? 5 : 0.5));

    if( isKeyDown(Qt::Key_Right))
        _camera.incrOrientation(0, 0, (bShiftOn ? 5 : 0.5));

    if( isKeyDown(Qt::Key_Up))
        _camera.incrOrientation((bShiftOn ? 5 : 0.5), 0, 0);

    if( isKeyDown(Qt::Key_Down))
        _camera.incrOrientation(- (bShiftOn ? 5 : 0.5), 0, 0);

    if( isKeyDown(Qt::Key_Z) || isKeyDown(Qt::Key_X))
    {
        int iFactor = isKeyDown(Qt::Key_Z) ? -1 : 1;
        _camera.incrOrientation(0, iFactor * (bShiftOn ? jump / 10 : (bControlOn ? jump * 20 : jump)),0);
    }

    if( isKeyDown(Qt::Key_Q))
        _camera.moveForwards(jump);

    if( isKeyDown(Qt::Key_A))
        _camera.moveForwards(-jump);

    if( isKeyDown(Qt::Key_C))
        _camera.moveForwards(jump * 2, -90);

    if( isKeyDown(Qt::Key_V))
        _camera.moveForwards(jump * 2, 90);

    if( isKeyDown(Qt::Key_W))
        _camera.moveUp(jump/4);

    if( isKeyDown(Qt::Key_S))
        _camera.moveUp(-jump/4);

    if( isKeyDown(Qt::Key_Space))
        _camera.setZOrientation(0.0f);

    if (isKeyDown(Qt::Key_Minus) )
        _camera.incrZoom( -0.1f);

    if (isKeyDown(Qt::Key_Plus) || isKeyDown(Qt::Key_Equal))
        _camera.incrZoom( 0.1f);
#endif
}

void QtSimulatorWindow::saveSettings()
{
    if (QCoreApplication::arguments().contains("--circle")) return;
    const auto filename = QStringLiteral("lastpos.json");
    QJsonObject mouseProfiles;
    for (std::size_t i = 0; i < _mouseJoystickProfiles.size(); ++i)
    {
        const auto& mouse = _mouseJoystickProfiles[i];
        const auto& layout = _mouseJoystickLayouts[i];
        const auto& relative = _relativeMouseSettings[i];
        mouseProfiles.insert(QString::fromLatin1(mouseJoystickProfileNames[i]), QJsonObject{
            {QStringLiteral("Deadzone"), mouse.deadzone},
            {QStringLiteral("RollSensitivity"), mouse.rollSensitivity},
            {QStringLiteral("PitchSensitivity"), mouse.pitchSensitivity},
            {QStringLiteral("RollExpo"), mouse.rollExpo},
            {QStringLiteral("PitchExpo"), mouse.pitchExpo},
            {QStringLiteral("TravelGain"), mouse.travelGain},
            {QStringLiteral("Mode"), _mouseFlightModes[i] == MouseFlightMode::VirtualJoystick
                ? QStringLiteral("virtual") : QStringLiteral("relative")},
            {QStringLiteral("RelativeIndicator"), _relativeMouseIndicators[i]},
            {QStringLiteral("RelativeFeedback"), QJsonObject{
                {QStringLiteral("ShowRawDisplacement"), relative.showRawDisplacement},
                {QStringLiteral("RollSpring"), relative.rollSpring},
                {QStringLiteral("PitchSpring"), relative.pitchSpring},
                {QStringLiteral("InactivityDelay"), relative.inactivityDelay},
                {QStringLiteral("RollTimeConstant"), relative.rollTimeConstant},
                {QStringLiteral("PitchTimeConstant"), relative.pitchTimeConstant}}},
            {QStringLiteral("Layout"), QJsonObject{
                {QStringLiteral("X"), layout.x}, {QStringLiteral("Y"), layout.y},
                {QStringLiteral("Width"), layout.width}, {QStringLiteral("Height"), layout.height}}}});
    }
    QJsonObject instruments;
    for (int i = 0; i < 3; ++i)
        instruments.insert(airbusInstrumentKeys[i], _instrumentOverlays[i].save());
    QJsonObject state{
        {QStringLiteral("Airport"), _airport == Airport::LXGB ? QStringLiteral("LXGB") : QStringLiteral("EGLL")},
        {QStringLiteral("UserPolyLineView"), _bUserPolygonLineView},
        {QStringLiteral("IsRunning"), isRunning()},
        {QStringLiteral("ApproachResetDistanceNm"), _approachResetDistanceNm},
        {QStringLiteral("IlsRunway"), static_cast<int>(_ilsRunway)},
        {QStringLiteral("IlsRunwayEGLL"), static_cast<int>(_airport == Airport::EGLL ? _ilsRunway : _airportIls[0])},
        {QStringLiteral("IlsRunwayLXGB"), static_cast<int>(_airport == Airport::LXGB ? _ilsRunway : _airportIls[1])},
        {QStringLiteral("Environment"), _environment.save()},
        {QStringLiteral("AtmosphericWind"), Atmosphere::settingsJson(atmosphere().field().settings())},
        {QStringLiteral("MouseJoystickProfiles"), mouseProfiles},
        {QStringLiteral("InstrumentOverlays"), instruments},
        {QStringLiteral("A320InstrumentRates"), _airbusDisplays.save()},
        {QStringLiteral("A320AlphaAdvisory"), _a320AlphaAdvisory},
        {QStringLiteral("A380AlphaAdvisory"), _a380AlphaAdvisory},
        {QStringLiteral("DiagnosticsDirectory"), _aerodynamicWindow ? _aerodynamicWindow->csvDirectory() : _diagnosticsDirectory},
        {QStringLiteral("global_fg_debug"), global_fg_debug},
        {QStringLiteral("global_info"), global_info},
        {QStringLiteral("global_force_lines_debug"), static_cast<int>(global_force_lines_debug)}
    };
    _WorldSystem.persistWriteState(state);

    QSaveFile file(filename);
    const auto data = QJsonDocument(state).toJson(QJsonDocument::Indented);
    if (!file.open(QIODevice::WriteOnly) || file.write(data) != data.size() || !file.commit())
        qWarning("Could not save simulator settings: %s", qPrintable(file.errorString()));
}

QJsonObject QtSimulatorWindow::readSettings()
{
    if (QCoreApplication::arguments().contains("--circle")) return {};
    const auto filename = QStringLiteral("lastpos.json");
    QFile file(filename);
    if (!file.open(QIODevice::ReadOnly))
        return {};

    const auto data = file.readAll();
    if (data.trimmed().isEmpty())
        return {};

    QJsonParseError error;
    const auto document = QJsonDocument::fromJson(data, &error);
    if (!document.isObject())
    {
        if (error.error == QJsonParseError::NoError)
            qWarning("Could not read simulator settings: expected a JSON object");
        else
            qWarning("Could not read simulator settings: %s", qPrintable(error.errorString()));
        return {};
    }

    return document.object();
}

void QtSimulatorWindow::restoreSettings(const QJsonObject& state)
{
    const auto instruments = state.value(QStringLiteral("InstrumentOverlays")).toObject();
    _instrumentOverlays[0].restore(state.value(QStringLiteral("PfdOverlay")).toObject());
    for (int i = 0; i < 3; ++i)
        _instrumentOverlays[i].restore(instruments.value(airbusInstrumentKeys[i]).toObject());
    _airbusDisplays.restore(state.value(QStringLiteral("A320InstrumentRates")).toObject());
    _a320AlphaAdvisory = state.value(QStringLiteral("A320AlphaAdvisory")).toBool(false);
    _a380AlphaAdvisory = state.value(QStringLiteral("A380AlphaAdvisory")).toBool(false);
    _bUserPolygonLineView = state.value(QStringLiteral("UserPolyLineView")).toBool(_bUserPolygonLineView);
    setRunning(state.value(QStringLiteral("IsRunning")).toBool(isRunning()));
    const double distance = state.value(QStringLiteral("ApproachResetDistanceNm")).toDouble(WorldSystem::defaultApproachDistanceNm);
    _approachResetDistanceNm = std::clamp(distance, WorldSystem::minimumApproachDistanceNm, WorldSystem::maximumApproachDistanceNm);
    const int oldIls = state.value(QStringLiteral("IlsRunway")).toInt(static_cast<int>(IlsRunway::Off));
    _airportIls[0] = static_cast<IlsRunway>(state.value(QStringLiteral("IlsRunwayEGLL"))
        .toInt(_airport == Airport::EGLL ? oldIls : 0));
    _airportIls[1] = static_cast<IlsRunway>(state.value(QStringLiteral("IlsRunwayLXGB"))
        .toInt(_airport == Airport::LXGB ? oldIls : 0));
    const auto savedIls = _airportIls[static_cast<int>(_airport)];
    _ilsRunway = _WorldSystem.hasIlsApproach(savedIls) ? savedIls : IlsRunway::Off;
    global_fg_debug = state.value(QStringLiteral("global_fg_debug")).toBool(global_fg_debug);
    global_info = state.value(QStringLiteral("global_info")).toBool(global_info);
    const int forceLines = state.value(QStringLiteral("global_force_lines_debug")).toInt(-1);
    if (forceLines >= force_lines_begin && forceLines < force_lines_end)
        global_force_lines_debug = static_cast<__global_force_lines_debug>(forceLines);

    _environment.restore(state.value(QStringLiteral("Environment")).toObject());
    configureAtmosphere(Atmosphere::settingsFromJson(state.value(QStringLiteral("AtmosphericWind")).toObject()));
    const auto legacyMouse = state.value(QStringLiteral("MouseJoystick")).toObject();
    const auto mouseProfiles = state.value(QStringLiteral("MouseJoystickProfiles")).toObject();
    for (std::size_t i = 0; i < _mouseJoystickProfiles.size(); ++i)
    {
        const auto profile = static_cast<MouseJoystickProfile>(i);
        const auto defaults = MouseJoystickSettings::defaultsFor(profile);
        const auto mouse = mouseProfiles.value(QString::fromLatin1(mouseJoystickProfileNames[i])).toObject();
        _mouseFlightModes[i] = mouse.value(QStringLiteral("Mode")).toString() == QStringLiteral("virtual")
            ? MouseFlightMode::VirtualJoystick : MouseFlightMode::RelativeMouse;
        _relativeMouseIndicators[i] = mouse.value(QStringLiteral("RelativeIndicator")).toBool(true);
        const auto relative = mouse.value(QStringLiteral("RelativeFeedback")).toObject();
        const RelativeMouseSettings relativeDefaults;
        _relativeMouseSettings[i] = RelativeMouseSettings{
            relative.value(QStringLiteral("ShowRawDisplacement")).toBool(relativeDefaults.showRawDisplacement),
            relative.value(QStringLiteral("RollSpring")).toBool(relativeDefaults.rollSpring),
            relative.value(QStringLiteral("PitchSpring")).toBool(relativeDefaults.pitchSpring),
            relative.value(QStringLiteral("InactivityDelay")).toDouble(relativeDefaults.inactivityDelay),
            relative.value(QStringLiteral("RollTimeConstant")).toDouble(relativeDefaults.rollTimeConstant),
            relative.value(QStringLiteral("PitchTimeConstant")).toDouble(relativeDefaults.pitchTimeConstant)}.bounded();
        const auto legacyExpo = legacyMouse.value(QStringLiteral("Exponential"));
        const auto setting = [&mouse, &legacyMouse](const QString& key, double fallback) {
            return mouse.value(key).toDouble(legacyMouse.value(key).toDouble(fallback));
        };
        _mouseJoystickProfiles[i] = MouseJoystickSettings{
            setting(QStringLiteral("Deadzone"), defaults.deadzone),
            setting(QStringLiteral("RollSensitivity"), defaults.rollSensitivity),
            setting(QStringLiteral("PitchSensitivity"), defaults.pitchSensitivity),
            mouse.value(QStringLiteral("RollExpo")).toDouble(legacyExpo.toDouble(defaults.rollExpo)),
            mouse.value(QStringLiteral("PitchExpo")).toDouble(legacyExpo.toDouble(defaults.pitchExpo)),
            mouse.value(QStringLiteral("TravelGain")).toDouble(defaults.travelGain)}.bounded();
        const auto layout = mouse.value(QStringLiteral("Layout")).toObject();
        const auto defaultLayout = MouseJoystickLayout::defaultsFor(profile);
        _mouseJoystickLayouts[i] = MouseJoystickLayout{
            layout.value(QStringLiteral("X")).toDouble(defaultLayout.x),
            layout.value(QStringLiteral("Y")).toDouble(defaultLayout.y),
            layout.value(QStringLiteral("Width")).toDouble(defaultLayout.width),
            layout.value(QStringLiteral("Height")).toDouble(defaultLayout.height)}.bounded();
    }
    _diagnosticsDirectory = state.value(QStringLiteral("DiagnosticsDirectory")).toString();
}

void QtSimulatorWindow::OnInitPolyMode()
{
#ifdef WIN32
    if( !_videoCapture && _bUserPolygonLineView )
        glPolygonMode(GL_FRONT_AND_BACK, GL_LINE );
    else
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL );
#endif
}

QRectF QtSimulatorWindow::mouseJoystickRect() const
{
    const qreal ratio = devicePixelRatio();
    int framebufferWidth, framebufferHeight;
    GetScreenDims(framebufferWidth, framebufferHeight);
    const auto profile = activeMouseJoystickProfile();
    if (!profile)
        return QRectF(width() * 0.4, framebufferHeight / (2 * ratio) - height() * 0.1,
                      width() * 0.2, height() * 0.2);

    const auto area = _WorldSystem.isCockpitCamera() ? sidestickArea(framebufferWidth, framebufferHeight, ratio)
        : QRectF(width() * 0.68, height() * 0.60, width() * 0.20, height() * 0.34);
    return joystickLayoutIn(area, mouseJoystickLayout(*profile));
}

std::optional<MouseJoystickProfile> QtSimulatorWindow::activeMouseJoystickProfile() const
{
    const auto* body = _WorldSystem.focusedRigidBody();
    if (dynamic_cast<const BAAirbus320JSONRigidBody*>(body))
        return MouseJoystickProfile::A320;
    if (dynamic_cast<const BAAirbus380JSONRigidBody*>(body))
        return MouseJoystickProfile::A380;
    if (dynamic_cast<const SR22RigidBody*>(body))
        return MouseJoystickProfile::SR22;
    if (dynamic_cast<const HarrierJSONRigidBody*>(body))
        return MouseJoystickProfile::Harrier;
    return std::nullopt;
}

MouseJoystickSettings QtSimulatorWindow::mouseJoystickSettings(MouseJoystickProfile profile) const
{
    return _mouseJoystickProfiles[static_cast<std::size_t>(profile)];
}

void QtSimulatorWindow::setInstrumentRefreshRate(AirbusCockpitDisplays::Display display, int hz)
{
    if (_videoCapture || benchmarkRunning())
        return;
    _airbusDisplays.setRefreshRate(display, hz);
    update();
}

std::optional<FlightEnvelope::Aircraft> QtSimulatorWindow::flightEnvelopeAircraft() const
{
    const auto* body = _WorldSystem.focusedRigidBody();
    if (dynamic_cast<const BAAirbus320JSONRigidBody*>(body))
        return FlightEnvelope::Aircraft::A320;
    if (dynamic_cast<const BAAirbus380JSONRigidBody*>(body))
        return FlightEnvelope::Aircraft::A380;
    return std::nullopt;
}

bool QtSimulatorWindow::alphaAdvisory(FlightEnvelope::Aircraft aircraft) const
{
    return aircraft == FlightEnvelope::Aircraft::A380 ? _a380AlphaAdvisory : _a320AlphaAdvisory;
}

void QtSimulatorWindow::setAlphaAdvisory(FlightEnvelope::Aircraft aircraft, bool enabled)
{
    if (_videoCapture || benchmarkRunning())
        return;
    (aircraft == FlightEnvelope::Aircraft::A380 ? _a380AlphaAdvisory : _a320AlphaAdvisory) = enabled;
    updateInstruments(0);
    update();
}

void QtSimulatorWindow::setMouseJoystickSettings(MouseJoystickProfile profile, MouseJoystickSettings settings)
{
    _mouseJoystickProfiles[static_cast<std::size_t>(profile)] = settings.bounded();
    update();
}

MouseJoystickLayout QtSimulatorWindow::mouseJoystickLayout(MouseJoystickProfile profile) const
{
    return _mouseJoystickLayouts[static_cast<std::size_t>(profile)];
}

void QtSimulatorWindow::setMouseJoystickLayout(MouseJoystickProfile profile, MouseJoystickLayout layout)
{
    if (benchmarkRunning())
        return;
    _mouseJoystickLayouts[static_cast<std::size_t>(profile)] = layout.bounded();
    if (activeMouseJoystickProfile() == profile)
    {
        if (mouseFlightMode(profile) == MouseFlightMode::VirtualJoystick)
        {
            _mouseToggleBody = nullptr;
            holdSidestickAtNeutral();
        }
        else
            updateRelativeMouseReference();
    }
    update();
}

MouseFlightMode QtSimulatorWindow::mouseFlightMode(MouseJoystickProfile profile) const
{
    return _mouseFlightModes[static_cast<std::size_t>(profile)];
}

void QtSimulatorWindow::setMouseFlightMode(MouseJoystickProfile profile, MouseFlightMode mode)
{
    if (benchmarkRunning())
        return;
    auto& selected = _mouseFlightModes[static_cast<std::size_t>(profile)];
    if (selected == mode)
        return;
    if (activeMouseJoystickProfile() == profile)
    {
        releaseRelativeMouse();
        auto* focus = _WorldSystem.focusedRigidBody();
        if (focus->isUsingMouse() && focus->getState() != JSONRigidBody::STATE::PLAYBACK)
            focus->clearMouseFlightCommands();
        focus->setUsingMouse(false);
        _mouseToggleBody = nullptr;
        _pendingMouseToggle = nullptr;
        _mouseNeutralBody = nullptr;
        _mouseFlightInput = {};
    }
    selected = mode;
    update();
}

bool QtSimulatorWindow::relativeMouseSelected() const
{
    const auto profile = activeMouseJoystickProfile();
    return profile && mouseFlightMode(*profile) == MouseFlightMode::RelativeMouse;
}

bool QtSimulatorWindow::relativeMouseIndicatorVisible(MouseJoystickProfile profile) const
{
    return _relativeMouseIndicators[static_cast<std::size_t>(profile)];
}

RelativeMouseSettings QtSimulatorWindow::relativeMouseSettings(MouseJoystickProfile profile) const
{
    return _relativeMouseSettings[static_cast<std::size_t>(profile)];
}

void QtSimulatorWindow::setRelativeMouseSettings(MouseJoystickProfile profile, RelativeMouseSettings settings)
{
    if (benchmarkRunning())
        return;
    _relativeMouseSettings[static_cast<std::size_t>(profile)] = settings.bounded();
    if (_relativeMouseBody && activeMouseJoystickProfile() == profile)
    {
        _relativeMouseIdleClock.start();
        _relativeMouseSpringAge = 0.0;
    }
    update();
}

void QtSimulatorWindow::setRelativeMouseIndicatorVisible(MouseJoystickProfile profile, bool visible)
{
    if (benchmarkRunning())
        return;
    _relativeMouseIndicators[static_cast<std::size_t>(profile)] = visible;
    update();
}

bool QtSimulatorWindow::aircraftMouseCanToggleAt(QPointF point) const
{
    const auto profile = activeMouseJoystickProfile();
    if (!profile || !isActive() || _videoCapture ||
        (mouseFlightMode(*profile) == MouseFlightMode::RelativeMouse && !relativeMouseIndicatorVisible(*profile)))
        return false;
    auto* body = _WorldSystem.focusedRigidBody();
    return body->getShowState() && body->getState() != JSONRigidBody::STATE::PLAYBACK &&
        mouseJoystickRect().contains(point) && !mouseOverInstrumentControls(point) &&
        !_cockpitThrottleViewport.contains(framebufferPoint(point));
}

void QtSimulatorWindow::setVirtualMouseControl(JSONRigidBody& body, bool enabled)
{
    body.clearMouseFlightCommands();
    body.setUsingMouse(enabled);
    // A click at the edge arms the control at zero. Pick up the fixed crosshair
    // before sending deflection so the click itself never produces a command.
    _mouseNeutralBody = enabled ? &body : nullptr;
    _mouseFlightInput = {};
}

std::optional<QRect> QtSimulatorWindow::relativeMouseScreenClip() const
{
    const auto bounds = mouseJoystickRect();
    if (bounds.isEmpty())
        return std::nullopt;

    // Scale in client space before asking Windows for the native screen coordinates.
    // A global Qt position cannot simply be multiplied by this window's DPI ratio.
    const QPoint local = framebufferPoint(bounds.center());
    POINT screen{local.x(), local.y()};
    if (!ClientToScreen(reinterpret_cast<HWND>(winId()), &screen))
        return std::nullopt;
    return QRect(screen.x, screen.y, 1, 1);
}

void QtSimulatorWindow::updateRelativeMouseReference()
{
    if (!_relativeMouseBody)
        return;
    const auto clip = relativeMouseScreenClip();
    if (clip && *clip == _relativeMouseClip)
        return;

    // Only move the clip while it still belongs to this capture.
    RECT current{};
    const auto owned = nativeCursorClip(_relativeMouseClip);
    if (clip && GetClipCursor(&current) && EqualRect(&current, &owned))
    {
        const auto target = nativeCursorClip(*clip);
        if (ClipCursor(&target))
        {
            _relativeMouseClip = *clip;
            if (SetCursorPos(target.left, target.top))
                return;
        }
    }
    releaseRelativeMouse();
}

void QtSimulatorWindow::engageRelativeMouse(JSONRigidBody& body)
{
    const auto clip = relativeMouseScreenClip();
    RECT previousClip{};
    if (!clip || !GetClipCursor(&previousClip))
        return;
    const RAWINPUTDEVICE mouse{0x01, 0x02, 0, reinterpret_cast<HWND>(winId())};
    if (!RegisterRawInputDevices(&mouse, 1, sizeof(mouse)))
    {
        QToolTip::showText(QCursor::pos(), tr("Could not capture raw mouse input."));
        return;
    }
    const auto target = nativeCursorClip(*clip);
    if (!ClipCursor(&target))
    {
        const RAWINPUTDEVICE remove{0x01, 0x02, RIDEV_REMOVE, nullptr};
        RegisterRawInputDevices(&remove, 1, sizeof(remove));
        QToolTip::showText(QCursor::pos(), tr("Could not confine the mouse pointer."));
        return;
    }

    _relativeMouseClip = *clip;
    _previousCursorClip = QRect(previousClip.left, previousClip.top,
                               previousClip.right - previousClip.left, previousClip.bottom - previousClip.top);
    _previousRelativeCursor = cursor();
    setCursor(Qt::BlankCursor);
    _mouseNeutralBody = nullptr;
    body.setUsingMouse(true);
    _relativeMouseBody = &body;
    centreRelativeMouse();
    // This warp can post a Qt move event. Flight input comes from relative WM_INPUT only.
    if (!SetCursorPos(target.left, target.top))
    {
        releaseRelativeMouse();
        QToolTip::showText(QCursor::pos(), tr("Could not centre the mouse pointer."));
    }
}

void QtSimulatorWindow::releaseRelativeMouse()
{
    _relativeMousePressed = nullptr;
    auto* body = std::exchange(_relativeMouseBody, nullptr);
    if (!body)
        return;

    _relativeMouseCounts = {};
    _mouseFlightInput = {};
    _relativeMouseIdleClock.invalidate();
    _relativeMouseSpringAge = 0.0;
    if (body->getState() != JSONRigidBody::STATE::PLAYBACK)
        body->clearMouseFlightCommands();
    body->setUsingMouse(false);

    const RAWINPUTDEVICE remove{0x01, 0x02, RIDEV_REMOVE, nullptr};
    RegisterRawInputDevices(&remove, 1, sizeof(remove));
    RECT current{};
    const auto owned = nativeCursorClip(_relativeMouseClip);
    if (GetClipCursor(&current) && EqualRect(&current, &owned))
    {
        const auto& previous = _previousCursorClip;
        const QRect desktop(GetSystemMetrics(SM_XVIRTUALSCREEN), GetSystemMetrics(SM_YVIRTUALSCREEN),
                            GetSystemMetrics(SM_CXVIRTUALSCREEN), GetSystemMetrics(SM_CYVIRTUALSCREEN));
        const auto restore = nativeCursorClip(previous);
        ClipCursor(previous == desktop ? nullptr : &restore);
    }
    setCursor(_previousRelativeCursor);
}

bool QtSimulatorWindow::handleEscape()
{
    if (_flowMode==AeroFlow::Mode::Tunnel)
    {
        setFlowMode(AeroFlow::Mode::Off);
        return true;
    }
    if (benchmarkRunning())
    {
        cancelPerformanceBenchmark();
        return true;
    }
    if (_relativeMouseBody || _relativeMousePressed)
    {
        _consumeMouseControlRelease = _relativeMousePressed != nullptr;
        releaseRelativeMouse();
    }
    else
    {
        auto* focus = _WorldSystem.focusedRigidBody();
        if (!focus || !activeMouseJoystickProfile() || relativeMouseSelected() ||
            focus->getState() == JSONRigidBody::STATE::PLAYBACK ||
            (!focus->isUsingMouse() && _mouseToggleBody != focus))
            return false;
        _consumeMouseControlRelease = _mouseToggleBody == focus;
        _mouseToggleBody = nullptr;
        setVirtualMouseControl(*focus, false);
    }
    update();
    return true;
}

void QtSimulatorWindow::centreRelativeMouse()
{
    _relativeMouseCounts = {};
    _mouseFlightInput = {};
    _relativeMouseIdleClock.start();
    _relativeMouseSpringAge = 0.0;
    _relativeMouseBody->clearMouseFlightCommands();
}

void QtSimulatorWindow::advanceRelativeMouseSpring()
{
    const auto profile = activeMouseJoystickProfile();
    if (!profile || !_relativeMouseIdleClock.isValid())
        return;
    const auto settings = relativeMouseSettings(*profile);
    if (!settings.rollSpring && !settings.pitchSpring)
        return;
    const double idleSeconds = _relativeMouseIdleClock.nsecsElapsed() / 1.0e9;
    settings.decay(_relativeMouseCounts, _relativeMouseSpringAge, idleSeconds);
    _relativeMouseSpringAge = idleSeconds;
}

bool QtSimulatorWindow::nativeEvent(const QByteArray& eventType, void* message, qintptr* result)
{
    if (_relativeMouseBody && eventType == QByteArrayLiteral("windows_generic_MSG"))
    {
        const auto* event = static_cast<const MSG*>(message);
        if (event->message == WM_INPUT && GET_RAWINPUT_CODE_WPARAM(event->wParam) == RIM_INPUT)
        {
            RAWINPUT input{};
            UINT size = sizeof(input);
            const auto bytes = GetRawInputData(reinterpret_cast<HRAWINPUT>(event->lParam), RID_INPUT,
                                               &input, &size, sizeof(RAWINPUTHEADER));
            if (bytes != UINT(-1) && bytes >= sizeof(RAWINPUTHEADER) + sizeof(RAWMOUSE) &&
                input.header.dwType == RIM_TYPEMOUSE &&
                !(input.data.mouse.usFlags & MOUSE_MOVE_ABSOLUTE) &&
                (input.data.mouse.lLastX || input.data.mouse.lLastY))
            {
                // Account for any idle time before this event, then apply the
                // new movement directly. Button-only packets do not restart idle time.
                advanceRelativeMouseSpring();
                _relativeMouseIdleClock.start();
                _relativeMouseSpringAge = 0.0;
                _relativeMouseCounts.roll = std::clamp(_relativeMouseCounts.roll + input.data.mouse.lLastX,
                                                       -relativeMouseFullTravel, relativeMouseFullTravel);
                _relativeMouseCounts.pitch = std::clamp(_relativeMouseCounts.pitch - input.data.mouse.lLastY,
                                                        -relativeMouseFullTravel, relativeMouseFullTravel);
            }
        }
    }
    // Leave WM_INPUT to the platform's normal dispatch and cleanup.
    return QtGameLoop::nativeEvent(eventType, message, result);
}

void QtSimulatorWindow::holdSidestickAtNeutral()
{
    const auto profile = activeMouseJoystickProfile();
    if (profile && mouseFlightMode(*profile) == MouseFlightMode::VirtualJoystick)
    {
        auto* aircraft = _WorldSystem.focusedRigidBody();
        if (aircraft->isUsingMouse() && aircraft->getState() != JSONRigidBody::STATE::PLAYBACK)
            _mouseNeutralBody = aircraft;
    }
}

void QtSimulatorWindow::sampleMouseFlightInput()
{
    _mouseFlightInput = {};
    if (const auto profile = activeMouseJoystickProfile(); profile && mouseFlightMode(*profile) == MouseFlightMode::RelativeMouse)
    {
        if (_relativeMouseBody && isRunning() && isActive() && _relativeMouseBody == _WorldSystem.focusedRigidBody())
        {
            advanceRelativeMouseSpring();
            _mouseFlightInput.displacement = _relativeMouseCounts;
            _mouseFlightInput.normalised = {_relativeMouseCounts.roll / relativeMouseFullTravel,
                                           _relativeMouseCounts.pitch / relativeMouseFullTravel};
            _mouseFlightInput.processed = mouseJoystickSettings(*profile).map(_mouseFlightInput.normalised);
            _mouseFlightInput.suppressed = false;
        }
        return;
    }
    const auto bounds = mouseJoystickRect();
    if (bounds.isEmpty())
        return;

    const auto cursor = mapFromGlobal(QPointF(QCursor::pos()));
    auto* focus = _WorldSystem.focusedRigidBody();
    const auto delta = cursor - bounds.center();
    _mouseFlightInput.displacement = {delta.x(), -delta.y()};
    _mouseFlightInput.normalised = {std::clamp(2.0 * delta.x() / bounds.width(), -1.0, 1.0),
                                   std::clamp(-2.0 * delta.y() / bounds.height(), -1.0, 1.0)};
    if (_mouseNeutralBody && (_mouseNeutralBody != focus || !focus->isUsingMouse() ||
                              focus->getState() == JSONRigidBody::STATE::PLAYBACK))
        _mouseNeutralBody = nullptr;
    _mouseFlightInput.suppressed = !isRunning() || !isActive() || mouseControlNeutral() ||
        !QRectF(0, 0, width(), height()).contains(cursor) || !focus ||
        !focus->isUsingMouse() || !focus->getShowState() || focus->getState() == JSONRigidBody::STATE::PLAYBACK;
    if (_mouseNeutralBody && isRunning() && isActive() && !_mouseToggleBody && !_pendingMouseToggle &&
        !_throttleDragBody && !_gearLeverPressed &&
        !mouseOverInstrumentControls(cursor))
    {
        if (const auto profile = activeMouseJoystickProfile())
        {
            const double deadzone = mouseJoystickSettings(*profile).deadzone;
            // A half logical pixel permits rearming even when the exact centre falls between cursor pixels.
            if (std::abs(delta.x()) <= std::max(0.5, bounds.width() * deadzone / 2) &&
                std::abs(delta.y()) <= std::max(0.5, bounds.height() * deadzone / 2))
                _mouseNeutralBody = nullptr;
        }
    }
    if (_mouseFlightInput.suppressed)
        return;
    if (const auto profile = activeMouseJoystickProfile())
        _mouseFlightInput.processed = mouseJoystickSettings(*profile).map(_mouseFlightInput.normalised);
}

void QtSimulatorWindow::GetMousePos(int& x, int& y) const
{
    if (!activeMouseJoystickProfile())
    {
        QtGameLoop::GetMousePos(x, y);
        return;
    }
    // The existing steering consumers expect offsets from the full framebuffer midpoint.
    GetScreenDims(x, y);
    const auto displacement = _mouseFlightInput.suppressed ? MouseJoystickAxes{} : _mouseFlightInput.displacement;
    const double scale = relativeMouseSelected() ? 1.0 : devicePixelRatio();
    x = x / 2 + qRound(displacement.roll * scale);
    y = y / 2 - qRound(displacement.pitch * scale);
}

bool QtSimulatorWindow::mouseControlNeutral() const
{
    if (_playbackPanelBody || _mouseToggleBody || _pendingMouseToggle ||
        (_mouseNeutralBody && _mouseNeutralBody == _WorldSystem.focusedRigidBody()))
        return true;
    if (mouseOverInstrumentControls(mapFromGlobal(QCursor::pos())))
        return true;
    // The car uses its own steering and acceleration mapping.
    return dynamic_cast<const AudiA8RigidBody*>(_WorldSystem.focusedRigidBody()) &&
        AudiA8RigidBody::mouseNeutralRegion(mapFromGlobal(QCursor::pos()) - QPoint(width() / 2, height() / 2));
}

QSizeF QtSimulatorWindow::environmentViewport() const
{
    if (_videoCapture && _videoViewport.isValid())
        return QSizeF(_videoViewport.width(), _videoViewport.height() - _videoCapture->panelHeight);
    if (_cockpitView && dynamic_cast<const AudiA8RigidBody*>(_WorldSystem.focusedRigidBody()))
        return QSizeF(width(), height() - driverPanelHeight(qRound(width() * devicePixelRatio()),
                                                            qRound(height() * devicePixelRatio())) / devicePixelRatio());
    return QSizeF(width(), _cockpitView ? height() * 0.5 : height());
}

void QtSimulatorWindow::configureAtmosphere(const Atmosphere::Settings& settings)
{
    auto& weather = _WorldSystem.atmosphere();
    const auto origin = _airport == Airport::LXGB ? GPSLocation(36.1512,-5.3497) : GPSLocation(51.4706,-0.4619);
    weather.field().configure(settings, origin, weather.seconds());
}

Atmosphere::Settings QtSimulatorWindow::manualWxWind() const
{
    const auto& wx = _environment.weather();
    Atmosphere::Settings settings;
    settings.source = Atmosphere::Source::Manual;
    settings.layerCount = 1;
    settings.layers[0].velocity = Atmosphere::fromMeteorological(wx.windFrom,wx.windKnots);
    return settings;
}

void QtSimulatorWindow::refreshAtmosphericWeather()
{
    auto& wx = _environment.weather();
    auto* focus = _WorldSystem.focusedRigidBody();
    const auto fallback = _airport == Airport::LXGB ? GPSLocation(36.1512,-5.3497) : GPSLocation(51.4706,-0.4619);
    auto& weather = _WorldSystem.atmosphere();
    const bool metar = weather.field().settings().source == Atmosphere::Source::Metar;
    wx.update(environmentalReference(focus ? focus->getGPSLocation() : fallback), metar);
    if (metar && (!focus || focus->getState()!=JSONRigidBody::STATE::PLAYBACK))
        weather.field().setSurfaceReport(wx.surfaceWind(), weather.seconds());
}

void QtSimulatorWindow::updateEnvironment(const QDateTime& utc)
{
    const auto* focus = _WorldSystem.focusedRigidBody();
    const JSONRigidBody* aircraft = dynamic_cast<const TrackerAirbusRigidBody*>(focus);
    if (!aircraft)
        aircraft = dynamic_cast<const HarrierJSONRigidBody*>(focus);
    if (!aircraft)
        aircraft = dynamic_cast<const SR22RigidBody*>(focus);
    if (!aircraft && !_trackerAircraft.empty())
        aircraft = _trackerAircraft.front();
    const auto position = environmentalReference(aircraft ? aircraft->getGPSLocation() : GPSLocation(51.47, -0.4543));
    _skyConditions = calculateSky(utc, position._lat, position._lng);
    auto& weather = _environment.weather();
    double elapsed = renderStepSeconds();
    if (benchmarkRunning())
        elapsed = 0.0;
    else if (!_videoCapture)
    {
        elapsed = _cloudClock.isValid() ? _cloudClock.nsecsElapsed() / 1.0e9 : 0.0;
        _cloudClock.start();
    }
    auto cloudWeather = renderWeather();
    if (!benchmarkRunning() && !_videoCapture && atmosphere().hasWind() && !cloudWeather.layers.empty())
    {
        const GPSLocation cloud(position,cloudWeather.layers.front().baseMetres);
        const auto cloudWind=Atmosphere::toGeographic(cloud.position(),
            atmosphere().field().meanWindWorld(cloud.position(),atmosphere().seconds()));
        cloudWeather.windKnots=float(cloudWind.MagnitudeXZ()/Atmosphere::metresPerSecondPerKnot);
        cloudWeather.windFrom=float(std::fmod(RadiansToDegrees(std::atan2(-cloudWind.x,cloudWind.z))+360.,360.));
        cloudWeather.variableWind=false;
    }
    _weatherVisibility = _environmentClouds.prepare(OpenGLPipeline::Get(0), _renderCameraView.getPosition(),
                                                    position, cloudWeather,
                                                    _skyConditions, _videoCapture ? _videoCapture->cloudOpacity : weather.opacity, elapsed);

    // Astronomy is evaluated at the aircraft. Express its directions in the
    // camera's tangent basis for both the sky shader and the shadow camera.
    Matrix4x4D tangent;
    tangent.LoadIdentity();
    tangent.ApplyViewMatrix(_renderCameraView.getPosition(), true);
    tangent.ApplyModelMatrix(position, true);
    const auto reorient = [&tangent](const Vector3F& direction) {
        const auto rotated = tangent * Vector4D(direction.x, direction.y, direction.z, 0);
        return Vector3F(rotated.x, rotated.y, rotated.z).Unit();
    };
    _skyConditions.sunDirection = reorient(_skyConditions.sunDirection);
    _skyConditions.moonDirection = reorient(_skyConditions.moonDirection);
    _WorldSystem.setLightDirection(_skyConditions.sunDirection);
    _WorldSystem.setLightFraction(0.28f + 0.62f * _skyConditions.daylight);
}

void QtSimulatorWindow::OnRenderSkyBox()
{
    _renderer->camID = 0;
    const bool culling = glIsEnabled(GL_CULL_FACE);
    glDisable(GL_CULL_FACE);
    glDepthMask(GL_FALSE);
    _environmentSky.render(*_renderer, OpenGLPipeline::Get(0), _environment.preset(), _skyConditions, _weatherVisibility);
    glDepthMask(GL_TRUE);
    if (culling)
        glEnable(GL_CULL_FACE);
}

void QtSimulatorWindow::setFlowMode(AeroFlow::Mode mode)
{
    if (mode==_flowMode || _videoCapture || benchmarkRunning())
        return;
    if (_flowMode==AeroFlow::Mode::Tunnel)
        setRunning(_flowWasRunning);
    if (mode==AeroFlow::Mode::Tunnel)
    {
        _flowWasRunning=isRunning();
        releaseRelativeMouse();
        releaseInstrumentOverlays();
        setRunning(false);
    }
    if (_flowFocus)
        _flowFocus->clearFlowFrame();
    _flowFocus=nullptr;
    _flowLastRequest=-1;
    _shownFlow.reset();
    _flowMode=mode;
    _flowView.reset();
    update();
}

bool QtSimulatorWindow::selectStudyFlight(int aircraft,int profile)
{
    auto* jet=dynamic_cast<TrackerAirbusRigidBody*>(_WorldSystem.focusedRigidBody());
    auto state=copyFlowCondition();
    if (!jet || !state || int(state->aircraft)!=aircraft || profile<0 || profile>3 ||
        jet->getState()==JSONRigidBody::STATE::PLAYBACK || (aircraft==1 && profile>1)) return false;
    jet->selectAeroStudy(static_cast<TrackerAirbusRigidBody::AeroStudy>(profile));
    return true;
}

void QtSimulatorWindow::setFlowOptions(const AeroFlow::Options& options)
{
    _flowOptions=options;
    _flowView.reset();
    update();
}

void QtSimulatorWindow::setTunnelPreview(AeroFlow::Aircraft aircraft,const AeroFlow::TunnelResult& result)
{
    _flowAircraft=aircraft;
    _panelHit=-1;
    _flowPreview=result;
    _flowView.reset();
    update();
}

std::optional<AeroFlow::Condition> QtSimulatorWindow::copyFlowCondition()
{
    if (auto* body=_WorldSystem.focusedRigidBody()) return AeroFlow::conditionFromAircraft(*body);
    return {};
}

void QtSimulatorWindow::syncFlowRequest(JSONRigidBody* focus)
{
    if (_flowFocus!=focus)
    {
        if (_flowFocus) _flowFocus->clearFlowFrame();
        _flowFocus=focus;
        _flowLastRequest=-1;
        _flowView.reset();
    }
    if (!focus || focus->getState()==JSONRigidBody::STATE::PLAYBACK || !activeMouseJoystickProfile())
        return;
    const double now=atmosphere().seconds();
    if (_flowLastRequest<0 || now-_flowLastRequest>=.99/AeroFlow::updateRate(_flowOptions.quality))
    {
        focus->requestFlowFrame();
        _flowLastRequest=now;
    }
}

void QtSimulatorWindow::renderLiveFlow(JSONRigidBody* body)
{
    if (!body) return;
    std::optional<AeroFlow::Aircraft> aircraft;
    if (dynamic_cast<BAAirbus320JSONRigidBody*>(body)) aircraft=AeroFlow::Aircraft::A320;
    else if (dynamic_cast<BAAirbus380JSONRigidBody*>(body)) aircraft=AeroFlow::Aircraft::A380;
    else if (dynamic_cast<SR22RigidBody*>(body)) aircraft=AeroFlow::Aircraft::SR22;
    else if (dynamic_cast<HarrierJSONRigidBody*>(body)) aircraft=AeroFlow::Aircraft::Harrier;
    if (!aircraft) { _shownFlow.reset(); return; }
    const bool replay=body->getState()==JSONRigidBody::STATE::PLAYBACK;
    const auto captured=replay ? nullptr : body->flowFrame();
    _shownFlow=captured ? captured : AeroFlow::ambientFrame(*body,atmosphere());
    auto options=_flowOptions;
    if (replay)
        options.layers&=AeroFlow::Streams|AeroFlow::Particles|AeroFlow::Axes;
    FramePerformance::Scope timing(_renderer->performance(),FramePerformance::AerodynamicFlow);
    _flowView.draw(*_renderer,*_shownFlow,*aircraft,options,false);
}
