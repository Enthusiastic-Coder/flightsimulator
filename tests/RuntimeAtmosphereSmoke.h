#pragma once

#include "AerodynamicDiagnosticsWindow.h"
#include "AirProperties.h"
#include "ReplayLibrary.h"
#include "SimulatorShortcuts.h"

#include <QApplication>
#include <QDir>
#include <QElapsedTimer>
#include <QFileInfo>
#include <QKeyEvent>
#include <QTabWidget>
#include <QTimer>
#include <cstdio>

// Exercise the production event loop, recorder and offscreen capture. Numeric
// calibration uses the separate, fixed-timestep atmosphere batch.
inline int runRuntimeAtmosphereSmoke(QtSimulatorWindow& sim, const QString& directory, const QString& seed,
                                    const QStringList& legacyPaths)
{
    QDir out(directory);
    if (!out.exists())
        return 2;
    QElapsedTimer clock;
    clock.start();
    QTimer poll;
    JSONRigidBody* body=nullptr;
    int state=0, variant=0, imageIndex=0, cameraIndex=0;
    qint64 phaseStart=0;
    bool pass=false;
    double pausedClock=0, recordedWindMax=0;
    QString path=out.filePath("RuntimeWind.bin");
    QString failure;
    ReplayVideoOptions capture;
    capture.size={960,540};
    capture.fps=15;
    capture.start=1.;
    capture.end=3.;
    const auto setWind=[&](int index) {
        Atmosphere::Settings settings;
        settings.source=Atmosphere::Source::Manual;
        settings.layerCount=1;
        const auto heading=body->getEuler().y;
        if (index<3)
        {
            const double offset=index==0 ? 0. : index==1 ? 180. : 90.;
            settings.layers[0].velocity=Atmosphere::fromMeteorological(std::fmod(heading+offset+720.,360.),18.);
        }
        else
        {
            settings.gust={{0,4,0},.35,2.,0.};
            settings.turbulenceRms=.7;
            settings.seed=72431;
        }
        sim.configureAtmosphere(settings);
    };
    const auto fail=[&](const QString& error) {
        failure=error;
        poll.stop();
        if (imageIndex>0) sim.endVideoCapture();
        if (body && body->getState()==JSONRigidBody::STATE::RECORDING)
            body->setState(JSONRigidBody::STATE::NORMAL);
        if (body && body->hasUnsavedReplay())
        {
            QString saveError;
            ReplayLibrary::save(*body,out.filePath("IncompleteRuntimeWind.bin"),"EGLL",{},&saveError);
        }
        sim.close();
    };
    QObject::connect(&poll,&QTimer::timeout,&sim,[&] {
        if (clock.elapsed()>120000) { fail(QStringLiteral("Runtime smoke timed out")); return; }
        if (sim.performanceSample().id<4) return;
        if (state==0)
        {
            if (const auto error=sim.loadReplayEntry(ReplayLibrary::inspect(seed));!error.isEmpty()) { fail(error); return; }
            body=sim._WorldSystem.focusedRigidBody();
            sim.seekPlayback(*body,0);
            body->setState(JSONRigidBody::STATE::NORMAL);
            body->setUsingMouse(false);
            setWind(0);
            body->startRecording();
            auto& f11=sim.aerodynamicWindow();
            QKeyEvent key(QEvent::KeyPress,SimulatorShortcuts::diagnostics,Qt::NoModifier);
            QApplication::sendEvent(&sim,&key);
            if (auto* tabs=f11.findChild<QTabWidget*>())
                for (int i=0;i<tabs->count();++i)
                    if (tabs->tabText(i)==QStringLiteral("Atmosphere")) tabs->setCurrentIndex(i);
            sim.requestActivate();
            sim.setRunning(true);
            phaseStart=clock.elapsed();
            state=1;
            return;
        }
        if (state==1)
        {
            if (clock.elapsed()-phaseStart < (variant<3 ? 1600 : 3200)) return;
            const auto wind=body->instrumentWindWorld();
            if (!wind || wind->Magnitude()<.1) { fail(QStringLiteral("No runtime wind sample")); return; }
            const auto ground=body->velocity();
            std::printf("LIVE variant=%d TAS=%.8f groundspeed=%.8f wind=%.8f\n",variant,
                (ground-*wind).Magnitude(),QVRotate(~body->getQGps(),ground).MagnitudeXZ(),wind->Magnitude());
            if (variant==2)
                sim.aerodynamicWindow().grab().save(out.filePath("F11Atmosphere.png"));
            if (++variant<4)
            {
                setWind(variant);
                phaseStart=clock.elapsed();
                return;
            }
            sim.setRunning(false);
            pausedClock=sim.atmosphere().seconds();
            phaseStart=clock.elapsed();
            state=2;
            return;
        }
        if (state==2)
        {
            if (clock.elapsed()-phaseStart<450) return;
            if (sim.atmosphere().seconds()!=pausedClock) { fail(QStringLiteral("Wind advanced during pause")); return; }
            body->setState(JSONRigidBody::STATE::NORMAL);
            QString error;
            if (!ReplayLibrary::save(*body,path,"EGLL",{},&error)) { fail(error); return; }
            for (const auto& legacy:legacyPaths)
            {
                const auto entry=ReplayLibrary::inspect(legacy);
                if (!entry.native || entry.native->version>=8) { fail(QStringLiteral("Legacy fixture invalid: ")+legacy); return; }
                const auto loadError=sim.loadReplayEntry(entry);
                if (!loadError.isEmpty()) { fail(loadError+QStringLiteral(" ")+legacy); return; }
                body=sim._WorldSystem.focusedRigidBody();
                if (body->instrumentWindWorld()) { fail(QStringLiteral("Legacy replay reported wind")); return; }
                std::printf("LEGACY v%u %s %s\n",entry.native->version,qPrintable(entry.aircraft),qPrintable(QFileInfo(legacy).fileName()));
            }
            const auto loaded=sim.loadReplayEntry(ReplayLibrary::inspect(path));
            if (!loaded.isEmpty()) { fail(loaded); return; }
            body=sim._WorldSystem.focusedRigidBody();
            for (double t:{0.,3.,.5,5.})
            {
                sim.seekPlayback(*body,t);
                const auto wind=body->instrumentWindWorld();
                if (!wind) { fail(QStringLiteral("Recorded wind missing after seek")); return; }
                recordedWindMax=std::max(recordedWindMax,wind->Magnitude());
                std::printf("SEEK seconds=%.3f wind_mag=%.8f atmosphere_seconds=%.8f\n",
                    t,wind->Magnitude(),body->recordedAtmosphereSeconds());
            }
            sim.aerodynamicWindow().hide();
            state=3;
            return;
        }
        if (state==3)
        {
            capture.camera=cameraIndex==0 ? WorldSystem::CameraMode::Cockpit : WorldSystem::CameraMode::Chase;
            capture.cockpit=cameraIndex==0;
            const auto error=sim.beginVideoCapture(capture);
            if (!error.isEmpty()) { fail(error); return; }
            const auto prefix=cameraIndex==0 ? QStringLiteral("CockpitFrames") : QStringLiteral("ExteriorFrames");
            out.mkpath(prefix);
            imageIndex=0;
            state=4;
            return;
        }
        QString error;
        const auto time=capture.start+double(imageIndex)/capture.fps;
        const auto img=sim.captureVideoFrame(time,capture.camera,error);
        if (!error.isEmpty()) { sim.endVideoCapture(); imageIndex=0; fail(error); return; }
        if (img.isNull()) return;
        const auto folder=cameraIndex==0 ? "CockpitFrames" : "ExteriorFrames";
        const auto file=out.filePath(QStringLiteral("%1/%2.png").arg(folder).arg(imageIndex,4,10,QChar('0')));
        if (!img.save(file)) { sim.endVideoCapture(); imageIndex=0; fail(QStringLiteral("Could not save capture frame")); return; }
        if (++imageIndex<30) return;
        sim.endVideoCapture();
        imageIndex=0;
        if (++cameraIndex<2) { state=3; return; }
        std::printf("Video frames saved for both cameras. Recorded maximum inspected wind %.8f m/s.\n",recordedWindMax);
        pass=true;
        poll.stop();
        sim.close();
    });
    poll.start(40);
    const bool ok=sim.run(QStringLiteral("Atmosphere runtime verification"));
    if (!pass)
        std::fprintf(stderr,"Runtime atmosphere: %s\n",qPrintable(failure));
    return ok && pass ? 0 : 2;
}
