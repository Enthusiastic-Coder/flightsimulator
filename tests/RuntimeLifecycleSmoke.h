#pragma once

#include "AerodynamicDiagnosticsWindow.h"
#include "SimulatorShortcuts.h"
#include "TrackerAirbusRigidBody.h"

#include <QApplication>
#include <QElapsedTimer>
#include <QKeyEvent>
#include <QTabWidget>
#include <QTimer>
#include <algorithm>
#include <cstdio>

// Optional onscreen regression. Send the normal application shortcuts and let
// Qt drive rendering, diagnostics and the ordinary close event.
inline int runRuntimeLifecycleSmoke(QtSimulatorWindow& simulator, const QString& vehicle, const QString& tab)
{
    QElapsedTimer clock;
    clock.start();
    QTimer frames;
    quint64 openedAt = 0;
    qint64 closingAt = 0;
    bool success = false;
    const auto press = [&](Qt::Key key) {
        QKeyEvent down(QEvent::KeyPress, key, Qt::NoModifier);
        QApplication::sendEvent(&simulator, &down);
        QKeyEvent up(QEvent::KeyRelease, key, Qt::NoModifier);
        QApplication::sendEvent(&simulator, &up);
    };
    QObject::connect(&frames, &QTimer::timeout, &simulator, [&] {
        const auto frame = simulator.performanceSample().id;
        if (closingAt)
            return;
        if (clock.elapsed() > 60000)
        {
            std::fprintf(stderr, "Runtime smoke timed out\n");
            closingAt = clock.elapsed();
            simulator.close();
            return;
        }
        if (frame < 3)
            return;
        if (!openedAt)
        {
            const auto selected = [&]() {
                const auto profile = simulator.activeMouseJoystickProfile();
                if (!profile) return QStringLiteral("Audi");
                switch (*profile)
                {
                case MouseJoystickProfile::A320: return QStringLiteral("A320");
                case MouseJoystickProfile::A380: return QStringLiteral("A380");
                case MouseJoystickProfile::SR22: return QStringLiteral("SR22");
                case MouseJoystickProfile::Harrier: return QStringLiteral("Harrier");
                }
                return QString();
            };
            for (int step = 0; step < 5 && selected() != vehicle; ++step)
                press(Qt::Key_F);
            if (selected() != vehicle)
            {
                std::fprintf(stderr, "Could not select requested vehicle\n");
                closingAt = clock.elapsed();
                simulator.close();
                return;
            }
            if (tab != QStringLiteral("Closed") && tab != QStringLiteral("PendingReset"))
            {
                press(SimulatorShortcuts::diagnostics);
                AerodynamicDiagnosticsWindow* diagnostics = nullptr;
                for (auto* widget : QApplication::topLevelWidgets())
                    if (auto* candidate = dynamic_cast<AerodynamicDiagnosticsWindow*>(widget); candidate && candidate->isVisible())
                        diagnostics = candidate;
                if (!diagnostics)
                {
                    std::fprintf(stderr, "F11 did not open diagnostics\n");
                    closingAt = clock.elapsed();
                    simulator.close();
                    return;
                }
                auto* tabs = diagnostics->findChild<QTabWidget*>();
                int index = 0;
                while (tabs && index < tabs->count() && tabs->tabText(index) != tab)
                    ++index;
                if (!tabs || index == tabs->count())
                {
                    std::fprintf(stderr, "Diagnostics tab unavailable\n");
                    closingAt = clock.elapsed();
                    simulator.close();
                    return;
                }
                tabs->setCurrentIndex(index);
            }
            openedAt = frame;
            return;
        }
        if (frame < openedAt + 8)
            return;
        if (tab == QStringLiteral("PendingReset"))
            press(SimulatorShortcuts::resetApproach);
        success = true;
        closingAt = clock.elapsed();
        std::printf("Runtime close requested vehicle=%s diagnostics=%s frames=%llu\n",
                    qPrintable(vehicle), qPrintable(tab), static_cast<unsigned long long>(frame));
        std::fflush(stdout);
        simulator.close();
    });
    frames.start(100);
    const bool result = simulator.run(QStringLiteral("Flight Simulator Runtime Test"));
    std::printf("Runtime event loop exited shutdown_ms=%lld\n",
                static_cast<long long>(clock.elapsed() - closingAt));
    return success && result ? 0 : 1;
}

inline int runRuntimeApproachSmoke(QtSimulatorWindow& simulator, const QString& airportName)
{
    // The actual Qt window handles F7 and mouse input. Physics is paused so
    // readback captures the applied placement before the next integration step.
    const auto airport = airportName == QStringLiteral("LXGB") ? Airport::LXGB : Airport::EGLL;
    const auto east = airport == Airport::LXGB ? IlsRunway::R09 : IlsRunway::R09R;
    const auto west = airport == Airport::LXGB ? IlsRunway::R27 : IlsRunway::R27L;
    QTimer timer;
    QElapsedTimer elapsed;
    elapsed.start();
    int passed = 0, failed = 0;
    constexpr int cases = 8;
    int index = 0;
    bool prepared = false, waiting = false, cancelled = false;
    GPSLocation cancellationPosition;
    JSONRigidBody* body = nullptr;
    std::optional<WorldSystem::ApproachStart> expected;
    std::vector<std::pair<JSONRigidBody*, GPSLocation>> otherPositions;
    const auto key = [&](Qt::Key code) {
        QKeyEvent press(QEvent::KeyPress, code, Qt::NoModifier);
        QApplication::sendEvent(&simulator, &press);
        QKeyEvent release(QEvent::KeyRelease, code, Qt::NoModifier);
        QApplication::sendEvent(&simulator, &release);
    };
    QObject::connect(&timer, &QTimer::timeout, &simulator, [&] {
        if (!prepared)
        {
            if (simulator.performanceSample().id < 3)
            {
                if (elapsed.elapsed() > 60000) simulator.close();
                return;
            }
            prepared = true;
            if (!simulator.switchAirport(airport))
            {
                simulator.close();
                return;
            }
            simulator.setRunning(false);
        }
        if (waiting)
        {
            if (!simulator._approachResets.empty())
                return;
            waiting = false;
            if (qEnvironmentVariableIsSet("FLIGHT_TEST_REJECT_INERTIA")){
                const auto inertia=body->inertiaMatrix(), cache=body->inverseInertia();
                const auto cg=body->cg();
                const double mass=body->getMass();
                const Vector3D probe(1,2,3);
                if(body->setMassProperties(mass+1,{},inertia*0.) || (body->cg()-cg).Magnitude()!=0 ||
                   mass!=body->getMass() || (cache*probe-body->inverseInertia()*probe).Magnitude()!=0 ||
                   !body->setMassProperties(mass,cg,inertia)){
                    ++failed;simulator.close();return;
                }
                std::fprintf(stderr,"Approach inertia guard passed %s\n",body->getID().c_str());
            }
            const auto position = body->getGPSLocation();
            const auto velocity = body->velocity();
            const double error = expected ? position.offSetTo(expected->position).Magnitude() : -1.;
            const double rate = body->angularVelocity().Magnitude();
            const bool otherUnchanged = std::all_of(otherPositions.begin(), otherPositions.end(), [](const auto& entry) {
                return entry.first->getGPSLocation().offSetTo(entry.second).Magnitude() < 1.e-4;
            });
            const bool ok = error >= 0. && error < 1. && rate < 1.e-6 && velocity.Magnitude() > 35. && otherUnchanged;
            std::printf("%s,%s,%s,%d,%s,%.6f,%.6f,%.6f,%d,%d\n", qPrintable(airportName), body->getID().c_str(),
                index % 2 ? "Toolbar" : "F7", static_cast<int>(simulator._ilsRunway),
                index % 2 ? "Normal-if-Airbus" : "Direct-if-Airbus", error, velocity.Magnitude(),
                rate, int(otherUnchanged), int(ok));
            std::fflush(stdout);
            ok ? ++passed : ++failed;
            ++index;
        }
        if (index == cases)
        {
            if (!cancelled)
            {
                for (int attempt = 0; attempt < 5 && simulator.activeMouseJoystickProfile() != MouseJoystickProfile::A320; ++attempt)
                    key(Qt::Key_F);
                body = simulator._WorldSystem.focusedRigidBody();
                cancellationPosition = body->getGPSLocation();
                key(SimulatorShortcuts::resetApproach);
                key(SimulatorShortcuts::resetApproach); // Same-aircraft duplicate before polling.
                key(SimulatorShortcuts::ils); // Runway change invalidates the queued result.
                cancelled = true;
                return;
            }
            if (!simulator._approachResets.empty())
                return;
            const bool unchanged = body->getGPSLocation().offSetTo(cancellationPosition).Magnitude() < 1.e-4;
            std::printf("%s,%s,DuplicateAndRunwayCancel,%d,n/a,0,0,0,1,%d\n",
                        qPrintable(airportName),body->getID().c_str(),static_cast<int>(simulator._ilsRunway),int(unchanged));
            if (!unchanged)
                ++failed;
            simulator.close();
            return;
        }
        const auto wanted = static_cast<MouseJoystickProfile>(index / 2);
        for (int attempt = 0; attempt < 5 && simulator.activeMouseJoystickProfile() != wanted; ++attempt)
            key(Qt::Key_F);
        body = simulator._WorldSystem.focusedRigidBody();
        if (!body || simulator.activeMouseJoystickProfile() != wanted)
        {
            ++failed;
            ++index;
            return;
        }
        if (auto* airbus = dynamic_cast<TrackerAirbusRigidBody*>(body))
        {
            auto settings = airbus->flightControlSettings();
            settings.law = index % 2 ? AirbusFBW::Law::Normal : AirbusFBW::Law::Direct;
            airbus->setFlightControlSettings(settings);
        }
        const auto runway = index % 2 ? west : east;
        simulator._ilsRunway = runway;
        expected = simulator._WorldSystem.ilsApproachStart(runway, simulator._approachResetDistanceNm);
        otherPositions.clear();
        for (auto* other : simulator._WorldSystem.replayVehicles())
            if (other != body)
                otherPositions.emplace_back(other, other->getGPSLocation());
        if (index % 2)
        {
            const auto view = simulator.environmentViewport();
            const double width = view.width() * .4 - 16.;
            const int columns = width >= 88 * 7 ? 7 : 4;
            const double span = columns * 88. - 4.;
            const double scale = std::clamp(std::min(width / span, (view.height()-16.) / (26 * ((7+columns-1)/columns) + 23.)), .01, 1.);
            const QPointF point(view.width() - 8. - span * scale + 130. * scale, 8. + 37.5 * scale);
            const auto screen = simulator.mapToGlobal(point.toPoint());
            QMouseEvent down(QEvent::MouseButtonPress, point, screen, Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
            QApplication::sendEvent(&simulator, &down);
            QMouseEvent up(QEvent::MouseButtonRelease, point, screen, Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
            QApplication::sendEvent(&simulator, &up);
        }
        else
        {
            key(SimulatorShortcuts::resetApproach);
        }
        waiting = true;
    });
    timer.start(100);
    const bool result = simulator.run(QStringLiteral("Flight Simulator Approach Test"));
    return result && passed == cases && failed == 0 ? 0 : 1;
}
