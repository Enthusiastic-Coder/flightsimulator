#pragma once
#include "../SuspensionClock.h"
#include "../PresentationPose.h"
#include "../ImpactExperiment.h"
#include "../PhysicsMath.h"

#include "AerodynamicDiagnosticsWindow.h"
#include "ReplayLibrary.h"
#include "../StuntRoad.h"
#include "HarrierRigidBody.h"
#include "SR22RigidBody.h"
#include "AudiA8RigidBody.h"
#include "BA380RigidBody.h"
#include "AircraftWheelStaticSupport.h"
#include "CircularTelemetry.h"
#include "GroundExperiment.h"
#include "WheelLedger.h"
#include "WheelDynamicsLedger.h"
#include "../StaticSupport.h"
#include "../BrakeStudy.h"
#include "../IntegratedContact.h"
#include "StepImpulseAudit.h"
#include <QCheckBox>
#include "TrackerAirbusRigidBody.h"
#include "A320DynamicValidation.h"
#include "ReplayVideoExportDialog.h"

#include <QComboBox>
#include <QCheckBox>
#include <QDir>
#include <QElapsedTimer>
#include <QDoubleSpinBox>
#include <QSpinBox>
#include <QFile>
#include <QRegularExpression>
#include <QPushButton>
#include <QLabel>
#include <QKeyEvent>
#include <QLineEdit>
#include "AirbusAvionics.h"
#include <QPainter>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QScrollArea>
#include <QSettings>
#include <QStandardPaths>
#include <QTabWidget>
#include <QTableWidget>
#include <QTextStream>
#include <QTimer>

inline int runRuntimeFlowSmoke(QtSimulatorWindow& sim,const QString& directory,const QStringList& recordings)
{
    const QDir output(directory);
    if (recordings.size()<4 || !QDir().mkpath(output.absolutePath())) return 2;
    if(recordings.contains("--stunt")){
#include "RuntimeStunt.inl"
    }
    if (recordings.contains("--circle")) {
#include "RuntimeCircle.inl"
    }
    if (recordings.contains("--measure-live"))
    {
#include "RuntimeForceMeasurement.inl"
    }
    QFile file(output.filePath("VisualVerification.csv"));
    if (!file.open(QIODevice::WriteOnly|QIODevice::NewOnly|QIODevice::Text)) return 2;
    QTextStream csv(&file);
    QFile replayFile(output.filePath("ReplayCompatibility.csv"));
    if (!replayFile.open(QIODevice::WriteOnly|QIODevice::NewOnly|QIODevice::Text)) return 2;
    QTextStream replay(&replayFile);
    replay<<"version,aircraft,ambient_available,panel_count,status\n";
    csv<<"aircraft,test,result,panel_count,vertices,queries,integration_ms,snapshot_and_force_ms\n";
    constexpr const char* names[]={"A320","A380","SR22","Harrier"};
    using namespace AeroFlow;
    const bool screenshotsOnly=recordings.contains(QStringLiteral("--ui-only"));
    const bool harrierStage1=recordings.contains(QStringLiteral("--harrier-stage1"));
    const bool harrierStage2=recordings.contains(QStringLiteral("--harrier-stage2-visual"));
    const bool harrierStage3=recordings.contains(QStringLiteral("--harrier-stage3-visual"));
    const bool harrierStage4=recordings.contains(QStringLiteral("--harrier-stage4-visual"));
    const bool harrierStage5=recordings.contains(QStringLiteral("--harrier-stage5-visual"));
    const bool harrierStage6=recordings.contains(QStringLiteral("--harrier-stage6-visual"));
    const bool harrierStage7=recordings.contains(QStringLiteral("--harrier-stage7-visual"));
    const bool hoverUiRecheck=harrierStage7 && recordings.contains(QStringLiteral("--hover-ui-recheck"));
    const bool stage8Visual=recordings.contains(QStringLiteral("--harrier-stage8-visual"));
    const bool harrierParking=recordings.contains(QStringLiteral("--harrier-stage9-parking"));
    const bool harrierLanding=recordings.contains(QStringLiteral("--harrier-stage9-landing"));
    const bool stage8LiveAfter=recordings.contains(QStringLiteral("--harrier-stage8-live-after"));
    const bool stage8LiveBenchmark=stage8LiveAfter || recordings.contains(QStringLiteral("--harrier-stage8-live-before"));
    const bool stage7LiveBenchmark=stage8LiveBenchmark || recordings.contains(QStringLiteral("--harrier-stage7-live-benchmark"));
    const bool stage7Heathrow=harrierStage7 && recordings.contains(QStringLiteral("--heathrow"));
    const bool harrierBenchmark=recordings.contains(QStringLiteral("--harrier-stage6-benchmark"));
    const QString harrierRecording=output.filePath(QStringLiteral("HarrierStage1Live.bin"));
    const char* harrierProbes[]={"Clean","Approach","PoleBefore","Pole","PoleAfter","HighPositive","HighNegative",
                                 "VerySlow","VerticalNozzle","LowLift","NearPeak","StabilatorUp","StabilatorDown",
                                 "CentredCG","AileronLeft","AileronRight","RudderLeft","RudderRight","BetaPlus","BetaMinus",
                                 "RollRate","YawRate","CruiseTrimControls","ApproachTrimControls"};
    const char* propulsionProbes[]{"Nozzle00","Nozzle15","Nozzle30","Nozzle45","Nozzle60","Nozzle75",
                                  "Nozzle90","Nozzle100","NozzleCentredCG"};
    int harrierProbe=0;
    QTimer timer;
    QElapsedTimer elapsed;
    elapsed.start();
    int orbitIndex=0;
    bool orbitSaved=true;
    quint64 orbitFrame=0;
    qint64 phaseStart=0;
    int aircraft=harrierStage1 || harrierBenchmark || stage7LiveBenchmark || harrierParking ? 3 : 0;
    int phase=0, variant=0, videoIndex=0, legacy=4;
    bool passed=true, ended=false, capturing=false, draining=false;
    QJsonObject initialPfdPlacement;
    bool harrierTouchdownSeen=false;
    QFile landingFile(output.filePath("LiveLandingTelemetry.csv"));
    QTextStream landingTrace(&landingFile);
    QString videoError;
    QString mp4Path;
    QMap<QString,QVariant> videoPreferences;
    bool savedVideoPreferences=false;
    JSONRigidBody* body=nullptr;
    GPSLocation liveBenchmarkPosition;
    AeroFlow::Options options;
    options.estimated=true;
    options.layers=Streams|Particles|LocalVectors|Panels|Lift|Drag|Wake|Thrust|Axes;
    const auto report=[&](const char* test,bool ok)
    {
        const auto frame=sim.displayedFlowFrame();
        const auto& stat=sim.flowStatistics();
        csv<<names[std::min(aircraft,3)]<<','<<test<<','<<(ok?"PASS":"FAIL")<<','<<(frame?frame->panels.size():0)
           <<','<<stat.vertices<<','<<stat.queries<<','<<stat.integrationMs<<','<<(frame?frame->sampleMs:0)<<'\n';
        csv.flush();
        passed&=ok;
    };
    const auto next=[&](int p) { phase=p; phaseStart=elapsed.elapsed(); sim.update(); };
    const auto shot=[&](const QString& tag)
    {
        const auto image=sim.grabFramebuffer();
        return !image.isNull() && image.save(output.filePath(QString::fromLatin1(names[aircraft])+tag+".png"));
    };
    QObject::connect(&timer,&QTimer::timeout,&sim,[&]
    {
        if (elapsed.elapsed()>420000)
        {
            sim.endVideoCapture();
            report("runtime_timeout",false);
            timer.stop(); sim.close(); return;
        }
        if (sim.performanceSample().id<2) { sim.update(); return; }
        const auto age=elapsed.elapsed()-phaseStart;
        const bool apTest=recordings.contains("--ap-a320") || recordings.contains("--ap-a380");
        if (apTest && (phase==0 || phase>=100))
        {
#include "RuntimeAutopilot.inl"
            return;
        }
        if (harrierParking)
        {
            const auto airport=recordings.contains(QStringLiteral("--heathrow"))?Airport::EGLL:Airport::LXGB;
            if (phase==0)
            {
                sim.setRunning(false);
                const bool loaded=sim.switchAirport(airport) && sim._harrier;
                report("parking_airport_loaded",loaded);
                if (!loaded) { timer.stop(); sim.close(); return; }
                auto& jet=*sim._harrier;
                const auto spawn=sim._WorldSystem.groundSpawn(jet,airport);
                QFile result(output.filePath("ParkingPlacementTests.csv"));
                if (result.open(QIODevice::WriteOnly|QIODevice::Text))
                {
                    QTextStream stream(&result);
                    using Status=WorldSystem::GroundSpawn::Status;
                    const char* state=spawn.status==Status::Ready?"Ready":spawn.status==Status::Occupied?"Occupied":
                        spawn.status==Status::Unavailable?"Unavailable":"Unsupported";
                    stream<<"airport,status,visible,lat,lng,alt_m,pitch,heading,bank,blocker\n"
                          <<(airport==Airport::EGLL?"EGLL":"LXGB")<<','<<state<<','<<jet.getShowState()<<','
                          <<QString::number(spawn.position._lat,'g',14)<<','<<QString::number(spawn.position._lng,'g',14)<<','
                          <<spawn.position._height<<','<<spawn.attitude.x<<','<<spawn.attitude.y<<','<<spawn.attitude.z<<','
                          <<QString::fromStdString(spawn.blockingObject)<<'\n';
                }
                const bool visible=jet.getShowState();
                const bool selected=sim._WorldSystem.focusReplayVehicle(&jet);
                report("harrier_visible_on_load",visible);
                report("harrier_selected_for_parking",selected);
                const bool ready=spawn.status==WorldSystem::GroundSpawn::Status::Ready;
                report("park_fit_ready",ready);
                if (!ready || !selected) { ended=true; timer.stop(); sim.close(); return; }
                if (auto* other=sim._sr22)
                {
                    const auto saved=other->getGPSLocation();
                    other->setWorldFrame();
                    other->setPosition(spawn.position);
                    other->GSRigidBody::update(0.);
                    const auto occupied=sim._WorldSystem.groundSpawn(jet,airport);
                    other->setPosition(saved);
                    other->GSRigidBody::update(0.);
                    report("occupied_stand_rejected",occupied.status==WorldSystem::GroundSpawn::Status::Occupied &&
                           occupied.blockingObject==other->getID());
                }
                sim._WorldSystem.selectCamera(WorldSystem::CameraMode::Chase);
                sim.refreshActiveCamera(true);
                jet.setWorldFrame();
                jet.setPosition(GPSLocation(spawn.position,spawn.position._height+4));
                jet.GSRigidBody::update(0.);
                QKeyEvent press(QEvent::KeyPress,Qt::Key_F5,Qt::NoModifier);
                QKeyEvent release(QEvent::KeyRelease,Qt::Key_F5,Qt::NoModifier);
                QCoreApplication::sendEvent(&sim,&press);
                QCoreApplication::sendEvent(&sim,&release);
                report("f5_resets_to_park_fit",spawn.position.offSetTo(jet.getGPSLocation()).Magnitude()<.1);
                sim.setRunning(true);
                next(90);
            }
            else if (phase==90 && age>3500)
            {
                report("park_ground_loads",sim._harrier->hoverGroundState().contacts>=3);
                report("parking_screenshot",shot("_Parked"));
                auto& f11=sim.aerodynamicWindow();
                f11.showAndActivate();
                for (auto* tabs:f11.findChildren<QTabWidget*>())
                    for (int i=0;i<tabs->count();++i)
                        if (tabs->tabText(i)==QStringLiteral("Ground Physics")) tabs->setCurrentIndex(i);
                auto* wheelTable=f11.findChild<QTableWidget*>("groundPhysicsWheels");
                report("F11_harrier_ground_rows",wheelTable && wheelTable->isVisible() &&
                       f11.grab().save(output.filePath("Harrier_F11_Ground.png")));
                if (harrierLanding)
                {
                    auto& jet=*sim._harrier;
                    auto* effect=f11.findChild<QCheckBox*>("harrierWingGroundEffect");
                    if (effect) effect->setChecked(true);
                    report("F11_optional_wing_ground_effect",jet.wingGroundEffectEnabled());
                    if (effect) effect->setChecked(false);
                    f11.hide();
                    const auto park=sim._WorldSystem.groundSpawn(jet,airport);
                    const GPSLocation start(park.position,park.position._height+5.f);
                    jet.reset();
                    jet.setMass(8000.);
                    jet.setWorldFrame();
                    jet.setForce({}); jet.setTorque({});
                    jet.setPosition(start);
                    jet.setOrientation(start.makeQOrientation()*MathSupport<double>::MakeQHeading(park.attitude.y));
                    jet.setVelocity({});
                    jet.setAngularVelocity(0,0,0);
                    jet.GSRigidBody::update(0.);
                    jet.setPower(82);
                    jet.commandLiveNozzleDegrees(90);
                    for (auto* nozzle:{&jet._leftEngineFrontBleed,&jet._rightEngineFrontBleed,
                                       &jet._leftEngineBackBleed,&jet._rightEngineBackBleed})
                        nozzle->setPitch(-90);
                    jet._engineFG.initialiseFlightSpools(jet);
                    jet._engineFG.resetAssistance();
                    jet._engineFG.resetHover();
                    jet._engineFG.transitionEnabled=false;
                    jet._engineFG.manageReactionBudget=true;
                    jet._engineFG.hoverSettings.mode=HarrierHover::Mode::Landing;
                    jet._engineFG.hoverSettings.descentSpeed=.5;
                    jet._engineFG.hoverSettings.landingArmed=true;
                    jet._engineFG.assistanceMode=HarrierAssistance::Mode::Attitude;
                    sim.refreshActiveCamera(true);
                    sim.requestActivate();
                    // Refresh releases relative capture. The runtime driver
                    // supplies a neutral pilot only after that camera change.
                    jet.setUsingMouse(true);
                    sim._hoverBenchmarkPilot=&jet;
                    jet.startRecording();
                    if (landingFile.open(QIODevice::WriteOnly|QIODevice::NewOnly|QIODevice::Text))
                        landingTrace<<"wall_ms,active_window,status,clearance_m,surface_valid,contacts,vertical_mps,"
                                     "tas_mps,nozzle_deg,throttle_pct,vertical_thrust_margin_n,mass_kg\n";
                    next(91);
                    return;
                }
                ended=true; timer.stop(); sim.close();
            }
            else if (phase==91)
            {
                auto& jet=*sim._harrier;
                const auto state=jet.hoverGroundState();
                const auto& hover=jet._engineFG.hoverState();
                if (landingFile.isOpen())
                    landingTrace<<age<<','<<sim.isActive()<<','<<int(hover.status)<<','<<state.clearance<<','
                                <<state.valid<<','<<state.contacts<<','<<hover.verticalSpeed<<','
                                <<jet.relativeAirflow(sim._WorldSystem.getWeather(),jet.cg()).Magnitude()<<','
                                <<jet.nozzleDegrees()<<','<<hover.throttle<<','<<hover.maximumMargin<<','
                                <<jet.getMass()<<'\n';
                harrierTouchdownSeen|=hover.status==HarrierHover::Status::Touchdown;
                const bool supported=harrierTouchdownSeen && state.contacts>=3 &&
                    jet.velocityBody().Magnitude()<.3;
                const bool inputTimedOut=age>=5000 && hover.status==HarrierHover::Status::WaitingInput;
                if ((!supported || age<10000) && age<75000 && !inputTimedOut) return;
                sim._hoverBenchmarkPilot=nullptr;
                if (landingFile.isOpen()) { landingTrace.flush(); landingFile.close(); }
                report("live_vertical_landing_touchdown_latch",harrierTouchdownSeen);
                report("live_vertical_landing_supported",supported);
                report("live_vertical_landing_screenshot",shot("_Landing"));
                jet.setState(JSONRigidBody::STATE::NORMAL);
                QString failure;
                const auto path=output.filePath("Harrier_Stage9Landing.bin");
                const bool saved=ReplayLibrary::save(jet,path,
                    airport==Airport::EGLL?QStringLiteral("EGLL"):QStringLiteral("LXGB"),{},&failure);
                report("live_vertical_landing_bin",saved);
                if (!failure.isEmpty()) qWarning("%s",qPrintable(failure));
                sim.setVirtualMouseControl(jet,false);
                if (saved)
                {
                    const auto entry=ReplayLibrary::inspect(path);
                    const auto error=sim.loadReplayEntry(entry);
                    auto* played=sim._WorldSystem.focusedRigidBody();
                    const bool reopened=error.isEmpty() && entry.native && played &&
                        played->getState()==JSONRigidBody::STATE::PLAYBACK;
                    report("landing_replay_reopened",reopened);
                    if (reopened)
                    {
                        sim.seekPlayback(*played,2.);
                        sim.seekPlayback(*played,.5);
                        report("landing_replay_back_seek",shot("_LandingReplay"));
                        replay<<entry.native->version<<",Harrier,"<<(entry.native->version>=8)<<",0,PASS\n";
                        replay.flush();
                    }
                }
                ended=true; timer.stop(); sim.close();
            }
            return;
        }
        if (phase==0)
        {
            auto& f11=sim.aerodynamicWindow();
            f11.showWindTunnel();
            auto* mode=f11.findChild<QComboBox*>("aeroFlowMode");
            auto* choice=f11.findChild<QComboBox*>("aeroFlowAircraft");
            auto* evaluate=f11.findChild<QPushButton*>("aeroFlowEvaluate");
            if (!mode || !choice || !evaluate) { report("F11_widgets",false); timer.stop(); sim.close(); return; }
            mode->setCurrentIndex(int(Mode::Tunnel));
            choice->setCurrentIndex(aircraft);
            evaluate->click();
            auto condition=Condition{};
            condition.aircraft=Aircraft(aircraft);
            condition.alpha=5; condition.beta=4; condition.throttle=55; condition.nozzle=35;
            condition.configuration=aircraft<2?4:1;
            condition.gearDown=aircraft<2;
            condition.wind=15; condition.from=90; condition.gust=5; condition.turbulence=.5; condition.seconds=3;
            condition.independentAilerons=aircraft==1;
            condition.ailerons={1,2,3,-1,-2,-3};
            Tunnel tunnel;
            if (harrierStage1)
            {
                constexpr double alpha[]={4,7,-80.6851,-80.68492844,-80.6847,75,-75,-80.68,0,-6,6,4,4};
                constexpr double speed[]={95,80,2.88465734,2.88465734,2.88465734,30,30,.01,0,95,80,95,95};
                condition.alpha=harrierProbe<13?alpha[harrierProbe]:4.;
                condition.speed=harrierProbe<13?speed[harrierProbe]:100.;
                condition.height=300;
                condition.beta=condition.wind=condition.gust=condition.turbulence=0;
                condition.configuration=(harrierProbe==0 || harrierProbe>=9)?0:harrierProbe==1?1:2;
                condition.nozzle=(harrierProbe<=1 || harrierProbe>=9)?0:90;
                condition.elevator=harrierProbe==11?8:harrierProbe==12?-8:0;
                if (harrierProbe==13) condition.cgPreset=-1;
                if (harrierProbe==14 || harrierProbe==15) condition.aileron=harrierProbe==14?-5:5;
                if (harrierProbe==16 || harrierProbe==17) condition.rudder=harrierProbe==16?-10:10;
                if (harrierProbe==18 || harrierProbe==19) condition.beta=harrierProbe==18?5:-5;
                if (harrierProbe==20) condition.rates.z=-.1;
                if (harrierProbe==21) condition.rates.y=-.1;
                if (harrierProbe>=22)
                {
                    const auto inputs=qEnvironmentVariable(harrierProbe==22?"FLIGHTSIM_TEST_HARRIER_CRUISE":
                                                                           "FLIGHTSIM_TEST_HARRIER_APPROACH").split(',');
                    if (inputs.size()==6)
                    {
                        condition.alpha=inputs[0].toDouble(); condition.elevator=inputs[1].toDouble();
                        condition.throttle=inputs[2].toDouble(); condition.beta=inputs[3].toDouble();
                        condition.aileron=inputs[4].toDouble(); condition.rudder=inputs[5].toDouble();
                    }
                    condition.height=harrierProbe==22?1500:1000;
                    condition.speed=harrierProbe==22?100:90;
                    condition.configuration=harrierProbe==22?0:1;
                }
                if (!harrierStage4 && harrierProbe>=2 && harrierProbe<=4)
                {
                    const auto sample=tunnel.evaluate(condition);
                    if (sample.frame && sample.frame->panels.size()>21)
                    {
                        const auto& panel=sample.frame->panels[21];
                        const double incidence=DegreesToRadians(alpha[harrierProbe]);
                        const auto direction=(panel.chord*std::cos(incidence)-panel.normal*std::sin(incidence)).Unit();
                        condition.alpha=RadiansToDegrees(std::atan2(-direction.y,-direction.z));
                        condition.beta=RadiansToDegrees(std::asin(std::clamp(direction.x,-1.,1.)));
                    }
                }
                options.layers=LocalVectors|Panels|Lift|ProfileDrag|Resultant|Moments|Thrust|Axes;
                if (harrierStage2) options.layers|=Wake|Normals|AeroTotal;
                if (harrierStage4)
                {
                    constexpr double angles[]{0,15,30,45,60,75,90,100,90};
                    condition.nozzle=angles[harrierProbe];
                    condition.speed=harrierProbe<2?100:0;
                    condition.alpha=harrierProbe<2?5:0;
                    condition.beta=0;
                    condition.throttle=79.70742;
                    condition.configuration=harrierProbe>=6?2:0;
                    condition.cgPreset=harrierProbe==8?-1:0;
                    options.layers=Thrust|Axes|NozzleResultant|NozzleComponents|NozzleMoments;
                    if (harrierStage5)
                    {
                        condition.harrierReaction=true;
                        condition.elevator=harrierProbe==6?0:-6;
                        condition.aileron=harrierProbe==6?0:2;
                        condition.rudder=harrierProbe==6?0:5;
                        if (harrierProbe==6) condition.rates={.06,-.06,.06};
                        options.layers|=ReactionThrust;
                    }
                }
                options.aggregate=false;
                options.arrowScale=1;
            }
            const auto result=tunnel.evaluate(condition);
            sim.setTunnelPreview(condition.aircraft,result);
            if (harrierStage1)
            {
                auto* alpha=f11.findChild<QDoubleSpinBox*>("aeroFlowAlpha");
                auto* beta=f11.findChild<QDoubleSpinBox*>("aeroFlowBeta");
                auto* speed=f11.findChild<QDoubleSpinBox*>("aeroFlowSpeed");
                auto* altitude=f11.findChild<QDoubleSpinBox*>("aeroFlowAltitude");
                auto* nozzle=f11.findChild<QDoubleSpinBox*>("aeroFlowNozzle");
                auto* elevator=f11.findChild<QDoubleSpinBox*>("aeroFlowElevator");
                auto* config=f11.findChild<QComboBox*>("aeroFlowConfiguration");
                auto* panel=f11.findChild<QSpinBox*>("aeroFlowPanelId");
                if (alpha && beta && speed && altitude && nozzle && config && panel)
                {
                    alpha->setValue(condition.alpha);
                    beta->setValue(condition.beta);
                    speed->setValue(condition.speed);
                    altitude->setValue(condition.height);
                    nozzle->setValue(condition.nozzle);
                    if (elevator) elevator->setValue(condition.elevator);
                    if (harrierStage3 || harrierStage4)
                    {
                        const auto set=[&](const char* name,double value) {
                            auto* field=f11.findChild<QDoubleSpinBox*>(name);
                            if (field) field->setValue(value);
                            return field!=nullptr;
                        };
                        const bool controls=set("aeroFlowAileron",condition.aileron) &&
                            set("aeroFlowRudder",condition.rudder) && set("aeroFlowThrottle",condition.throttle) &&
                            set("aeroFlowYawRate",condition.rates.y) && set("aeroFlowRollRate",condition.rates.z);
                        auto* cg=f11.findChild<QComboBox*>("aeroFlowCg");
                        if (cg) cg->setCurrentIndex(condition.cgPreset==-1?1:0);
                        report("F11_lateral_controls",controls && cg);
                        if (harrierStage5)
                        {
                            auto* reaction=f11.findChild<QCheckBox*>("aeroFlowHarrierReaction");
                            if (reaction) reaction->setChecked(true);
                            report("F11_reaction_wind_tunnel_control",reaction && reaction->isChecked());
                        }
                    }
                    config->setCurrentIndex(condition.configuration);
                    evaluate->click();
                    panel->setValue(21);
                }
                report("F11_panel_widgets",alpha && beta && speed && altitude && nozzle && config && panel && panel->value()==21);
                if (!harrierStage4 && harrierProbe>=2 && harrierProbe<=4)
                {
                    constexpr double expected[]={-80.6851,-80.68492844,-80.6847};
                    report("F11_pole_local_incidence",result.frame && result.frame->panels.size()>21 &&
                        std::abs(result.frame->panels[21].aoa-expected[harrierProbe-2])<1.e-5);
                }
            }
            if (recordings.contains("--geometry") && aircraft<3)
            {
                auto* wing=f11.findChild<QDoubleSpinBox*>("studyWing");
                auto* solve=f11.findChild<QPushButton*>("aeroSolveTrim");
                auto* speed=f11.findChild<QDoubleSpinBox*>("aeroFlowSpeed");
                if (wing && solve && speed)
                {
                    if (auto* resetBalance=f11.findChild<QCheckBox*>("tunnelBalance"))
                        resetBalance->setChecked(false);
                    speed->setValue(aircraft==2?65:150);
                    wing->setValue(-2);
                    solve->click();
                    const auto before=sim._flowPreview.frame;
                    wing->setValue(0);
                    solve->click();
                    const auto after=sim._flowPreview.frame;
                    report("F11_trim_and_rollback",before && after && before!=after &&
                           after->totalForce.Magnitude()<(aircraft==2?100:5000));
                    auto* study=f11.findChild<QComboBox*>("tunnelStudy");
                    auto* six=f11.findChild<QCheckBox*>("tunnelBalance");
                    auto* mesh=f11.findChild<QComboBox*>("tunnelMesh");
                    if (study && six && mesh)
                    {
                        study->setCurrentIndex(study->count()-1);
                        mesh->setCurrentIndex(1);
                        six->setChecked(true);
                        solve->click();
                        report("six_axis_ui",sim._flowPreview.frame && after!=sim._flowPreview.frame);
                    }
                    f11.grab().save(output.filePath(QString::fromLatin1(names[aircraft])+"_Controls.png"));
                }
                else report("F11_trim_widgets",false);
                options.meshMode=1;
                options.layers=Panels|Normals|Lift|Drag|Wake|Thrust|Axes|Particles;
                sim.flowView(0);
            }
            options.animateTunnel=!harrierStage1;
            sim.setFlowOptions(options);
            report("F11_isolated_mode_and_configured_frame",sim.flowMode()==Mode::Tunnel && bool(result.frame));
            if (harrierStage4)
            {
                const auto resolved=result.frame ? std::count_if(result.frame->loads.begin(),result.frame->loads.end(),
                    [](const Load& l) { return l.resolvedNozzle; }) : 0;
                const auto cg=result.frame ? result.frame->cg.x : 1.;
                report("F11_four_main_nozzles_pose_and_cg",resolved==4 &&
                       std::abs(result.exterior.nozzleAngle-condition.nozzle)<1.e-5 &&
                       std::isfinite(cg) && (condition.cgPreset ? std::abs(cg)<1.e-8 : cg<-.02));
                if (harrierStage5)
                {
                    Vector3D moment;
                    if (result.frame)
                        for (const auto& jet:result.frame->reactionLoads) moment+=jet.moment;
                    report("wind_tunnel_reaction_wrench",result.frame && result.frame->hasReactionLoads &&
                           ((condition.nozzle==0 || condition.speed>=50) ? moment.Magnitude()<1.e-8 : moment.Magnitude()>1) &&
                           (harrierProbe!=6 || moment*condition.rates<0));
                }
            }
            const auto prefix=QString::fromLatin1(names[aircraft]);
            const auto f11Suffix=harrierStage1 ? "_F11_"+QString::fromLatin1(
                harrierStage4?propulsionProbes[harrierProbe]:harrierProbes[harrierProbe]) : "_F11";
            f11.grab().save(output.filePath(prefix+f11Suffix+".png"));
            f11.hide();
            next(1);
        }
        else if (phase==171)
        {
            if (orbitIndex%18==0)
            {
                auto display=sim._flowOptions;
                display.meshMode=1+orbitIndex/18;
                display.orthographic=orbitIndex>=36;
                sim.setFlowOptions(display);
            }
            sim._flowView.orbit(2.,.12);
            orbitFrame=sim.performanceSample().id;
            next(172);
        }
        else if (phase==172)
        {
            if (sim.performanceSample().id==orbitFrame) { sim.update(); return; }
            const auto image=sim.grabFramebuffer();
            orbitSaved &= image.save(output.filePath(QString::fromLatin1(names[aircraft])+
                QString("_orbit%1.jpg").arg(orbitIndex,3,10,QChar('0'))),"JPG",90);
            if (orbitIndex%18==0)
            {
                int hit=-1;
                for (int y=20;y<80 && hit<0;++y)
                    for (int x=10;x<90 && hit<0;++x)
                        hit=sim._flowView.pick(*sim._flowPreview.frame,x*.01,y*.01);
                report("projected_panel_hit",hit>=0);
                sim.selectFlowPanel(hit);
            }
            if (++orbitIndex<72) next(171);
            else { report("orbit_capture",orbitSaved); next(173); }
        }
        else if ((phase==1 && age>3500) || phase==173)
        {
            if (phase==173) { /* continue with the reference condition */ }
            else if (harrierStage1)
            {
                const char* probe=harrierStage4?propulsionProbes[harrierProbe]:harrierProbes[harrierProbe];
                report(probe,sim.flowStatistics().vertices>30 && shot("_"+QString::fromLatin1(probe)));
                if (++harrierProbe<(hoverUiRecheck?1:harrierStage4?int(std::size(propulsionProbes)):
                                    harrierStage3?int(std::size(harrierProbes)):harrierStage2?13:9)) { next(0); return; }
            }
            else report("tunnel_layers_rendered",sim.flowStatistics().vertices>30 && shot("_Tunnel"));
            if (recordings.contains("--orbit") && sim._flowPreview.frame && orbitIndex<72)
            {
                orbitSaved=true;
                next(171);
                return;
            }
            orbitIndex=0;
            if (screenshotsOnly)
            {
                Condition baseline;
                baseline.aircraft=Aircraft(aircraft);
                baseline.speed=aircraft==2?60:95;
                baseline.alpha=5;
                baseline.throttle=aircraft==2?0:25;
                Tunnel tunnel;
                if (recordings.contains("--geometry") && aircraft<3)
                {
                    baseline.configuration=aircraft==2?2:5;
                    baseline.gearDown=true;
                    baseline.height=500;
                    baseline.speed=aircraft==2?46:aircraft==1?76:72;
                    baseline.mass=aircraft==2?1400:aircraft==1?350000:55000;
                    baseline.pathDeg=-3;
                    report("approach_trim",tunnel.solveCondition(baseline).isEmpty());
                    options.layers=Panels|Normals|Axes|Thrust;
                    sim.setFlowOptions(options);
                    sim.flowView(3);
                }
                const auto result=tunnel.evaluate(baseline);
                sim.setTunnelPreview(baseline.aircraft,result);
                report("reference_condition_frame",bool(result.frame));
                next(8);
                return;
            }
            sim.setFlowMode(Mode::Off);
            const auto error=sim.loadReplayEntry(ReplayLibrary::inspect(recordings[aircraft]));
            if (!error.isEmpty())
            {
                qWarning("%s",qPrintable(error));
                report("load_replay",false);
                timer.stop(); sim.close(); return;
            }
            body=sim._WorldSystem.focusedRigidBody();
            sim.seekPlayback(*body,1);
            body->setState(JSONRigidBody::STATE::NORMAL);
            if (stage7Heathrow)
            {
                const bool loaded=sim.switchAirport(Airport::EGLL) && sim._harrier &&
                                  sim._WorldSystem.focusReplayVehicle(sim._harrier);
                report("heathrow_harrier_selection",loaded);
                if (!loaded) { timer.stop(); sim.close(); return; }
                body=sim._harrier;
                const GPSLocation start(51.4706,-0.4619,300.f);
                body->setShowState(true);
                body->setWorldFrame();
                body->setPosition(start);
                body->setOrientation(start.makeQOrientation());
                body->setVelocity({});
                body->GSRigidBody::update(0);
                body->setPower(80);
                report("heathrow_airborne_fixture_position",body->getGPSLocation().offSetTo(start).Magnitude()<1.);
            }
            sim._WorldSystem.selectCamera(WorldSystem::CameraMode::Chase);
            sim.refreshActiveCamera(true);
            if (stage7LiveBenchmark)
            {
                sim.aerodynamicWindow().hide();
                liveBenchmarkPosition=GPSLocation(body->getGPSLocation(),300.f);
                sim._WorldSystem.selectCamera(WorldSystem::CameraMode::Cockpit);
                sim.refreshActiveCamera(true);
                sim.requestActivate();
                sim.setGpuPerformanceEnabled(true);
                next(15);
                return;
            }
            sim.setFlowMode(Mode::Live);
            if (harrierStage1) body->startRecording();
            if (harrierStage4)
            {
                auto& f11=sim.aerodynamicWindow();
                auto* jet=dynamic_cast<HarrierJSONRigidBody*>(body);
                if (jet)
                {
                    const double before=jet->nozzleDegrees();
                    QKeyEvent down(QEvent::KeyPress,Qt::Key_7,Qt::NoModifier);
                    QKeyEvent up(QEvent::KeyRelease,Qt::Key_7,Qt::NoModifier);
                    QCoreApplication::sendEvent(&sim,&down);
                    QCoreApplication::sendEvent(&sim,&up);
                    report("keyboard_nozzle_70_command",std::abs(jet->commandedNozzleDegrees()-70)<1.e-5 &&
                           std::abs(jet->nozzleDegrees()-before)<1.e-5);
                }
                for (auto* tabs:f11.findChildren<QTabWidget*>())
                    for (int i=0;i<tabs->count();++i)
                        if (tabs->tabText(i)==QStringLiteral("Engines")) tabs->setCurrentIndex(i);
                f11.showAndActivate();
                auto* controls=f11.findChild<QDoubleSpinBox*>("harrierNozzleCommand");
                auto* apply=f11.findChild<QPushButton*>("harrierNozzleApply");
                bool commanded=false;
                if (controls && apply && jet)
                {
                    const double before=jet->nozzleDegrees();
                    controls->setValue(60);
                    apply->click();
                    commanded=std::abs(jet->commandedNozzleDegrees()-60)<1.e-5 &&
                              jet->nozzleDegrees()==before;
                }
                if (!commanded && jet)
                    qWarning("Harrier F11 command check: target %.3f actual %.3f state %d button enabled %d",
                        jet->commandedNozzleDegrees(),jet->nozzleDegrees(),int(jet->getState()),apply && apply->isEnabled());
                report("F11_live_nozzle_command_respects_actuator",commanded);
            }
            sim.setRunning(true);
            next(2);
        }
        else if (phase==8 && age>1200)
        {
            report("reference_condition_screenshot",shot("_TunnelReference"));
            sim.setFlowMode(Mode::Off);
            if (++aircraft<(recordings.contains("--geometry")?3:4)) next(0);
            else { ended=true; timer.stop(); sim.close(); }
            return;
        }
        else if (phase==2 && age>2400)
        {
            const auto frame=sim.displayedFlowFrame();
            report("live_panel_capture_and_render",frame && !frame->recorded && frame->panels.size()>10 && shot("_Live"));
            if (harrierStage4)
            {
                auto& f11=sim.aerodynamicWindow();
                const auto* table=f11.findChild<QTableWidget*>("harrierNozzleForces");
                const auto* status=f11.findChild<QLabel*>("harrierPropulsionStatus");
                auto* jet=dynamic_cast<HarrierJSONRigidBody*>(body);
                report("F11_live_nozzle_angle_and_loads",jet && status && table && table->rowCount()==4 &&
                        table->item(3,2) && table->item(3,2)->text()!=QStringLiteral("—") &&
                        std::abs(jet->nozzleDegrees()-60)<1.e-4 &&
                        std::abs(jet->exteriorPose().nozzleAngle-jet->nozzleDegrees())<1.e-5 &&
                        f11.grab().save(output.filePath("Harrier_F11_Propulsion.png")));
                f11.hide();
            }
            if (harrierStage5)
            {
                auto& f11=sim.aerodynamicWindow();
                const auto* table=f11.findChild<QTableWidget*>("harrierReactionForces");
                const auto* status=f11.findChild<QLabel*>("harrierReactionStatus");
                report("F11_reaction_readout",table && table->rowCount()==5 && table->item(4,4) && status &&
                       status->text().contains(QStringLiteral("Neutral-input damping")));
                if (auto* jet=dynamic_cast<HarrierJSONRigidBody*>(body))
                {
                    const auto oldInput=sim._mouseFlightInput;
                    const bool oldMode=jet->isUsingMouse();
                    jet->setUsingMouse(true);
                    sim._mouseFlightInput.suppressed=false;
                    sim._mouseFlightInput.processed={.35,-.25};
                    jet->onAsyncKeyPress(&sim,0.f);
                    advanceIsolatedFlightStep(*jet,0.);
                    const auto pilot=jet->_engineFG.reactionState().pilot;
                    report("scripted_mouse_reaction_route",std::abs(pilot.x-.25)<1.e-6 && std::abs(pilot.z-.35)<1.e-6);
                    sim._mouseFlightInput.suppressed=true;
                    jet->onAsyncKeyPress(&sim,0.f);
                    advanceIsolatedFlightStep(*jet,0.);
                    report("suppressed_mouse_reaction_inhibited",!jet->_engineFG.reactionState().enabled);
                    if (harrierStage6)
                    {
                        auto* modes=f11.findChild<QComboBox*>("harrierAssistanceMode");
                        auto* manage=f11.findChild<QCheckBox*>("harrierThrustManagement");
                        auto* reset=f11.findChild<QPushButton*>("harrierAssistanceReset");
                        report("F11_assistance_controls",modes && manage && reset && modes->currentIndex()==0);
                        if (modes && manage && reset)
                        {
                            using HarrierAssistance::Mode;
                            modes->setCurrentIndex(int(Mode::Rate));
                            report("F11_rate_mode_selected",jet->_engineFG.assistanceMode==Mode::Rate);
                            modes->setCurrentIndex(int(Mode::Attitude));
                            manage->setChecked(true);
                            reset->click();
                            jet->setWorldFrame();
                            jet->setVelocity({});
                            jet->setAngularVelocity(0,0,0);
                            jet->GSRigidBody::update(0);
                            sim._mouseFlightInput.suppressed=false;
                            sim._mouseFlightInput.processed={};
                            jet->onAsyncKeyPress(&sim,0.f);
                            advanceIsolatedFlightStep(*jet,1./60.);
                            const auto captured=jet->_engineFG.reactionState().assistance;
                            report("mouse_neutral_attitude_capture",captured.captured && captured.error.Magnitude()<.01 &&
                                   captured.managementBlend>0 && jet->_engineFG.assistanceMode==Mode::Attitude);
                            sim._mouseFlightInput.processed={.35,-.25};
                            jet->onAsyncKeyPress(&sim,0.f);
                            advanceIsolatedFlightStep(*jet,1./60.);
                            const auto active=jet->_engineFG.reactionState().assistance;
                            report("mouse_attitude_manual_takeover",active.commandedRate.x>0 &&
                                   active.commandedRate.z<0 && active.neutral.x==0 && active.neutral.z==0);
                            sim._mouseFlightInput.processed={};
                            jet->onAsyncKeyPress(&sim,0.f);
                            advanceIsolatedFlightStep(*jet,1./60.);
                            report("mouse_attitude_reference_recapture",
                                   std::abs(jet->_engineFG.reactionState().assistance.error.x)<1.e-9);
                            f11.show();
                            auto* assistance=f11.findChild<QLabel*>("harrierAssistanceStatus");
                            for (auto* scroll:f11.findChildren<QScrollArea*>())
                                if (assistance && scroll->isVisible() && scroll->isAncestorOf(modes))
                                    scroll->ensureWidgetVisible(assistance);
                            report("F11_assistance_screenshot",assistance &&
                                   assistance->text().contains(QStringLiteral("Vertical support")) &&
                                   f11.grab().save(output.filePath("Harrier_F11_Assistance.png")));
                            QFocusEvent focusLost(QEvent::FocusOut);
                            QCoreApplication::sendEvent(&sim,&focusLost);
                            sim._mouseFlightInput.suppressed=true;
                            jet->onAsyncKeyPress(&sim,0.f);
                            advanceIsolatedFlightStep(*jet,1./60.);
                            report("focus_loss_resets_assistance",!jet->_engineFG.reactionState().assistance.captured &&
                                   !jet->_engineFG.reactionState().enabled);
                            f11.hide();
                        }
                    }
                    if (harrierStage7)
                    {
                        auto* modes=f11.findChild<QComboBox*>("harrierAssistanceMode");
                        auto* target=f11.findChild<QDoubleSpinBox*>("harrierVerticalTarget");
                        auto* landing=f11.findChild<QCheckBox*>("harrierLandingArmed");
                        auto* cancel=f11.findChild<QPushButton*>("harrierCancelLanding");
                        const bool widgets=modes && modes->count()==7 && target && landing && cancel;
                        report("F11_hover_controls",widgets);
                        if (widgets)
                        {
                            using HarrierHover::Mode;
                            using HarrierHover::Status;
                            jet->commandLiveNozzleDegrees(90);
                            advanceIsolatedFlightStep(*jet,.5);
                            jet->setWorldFrame();
                            jet->setVelocity({});
                            jet->setAngularVelocity(0,0,0);
                            jet->GSRigidBody::update(0);
                            const auto step=[&](MouseJoystickAxes axes={}) {
                                sim._mouseFlightInput.suppressed=false;
                                sim._mouseFlightInput.processed=axes;
                                jet->onAsyncKeyPress(&sim,0.f);
                                advanceIsolatedFlightStep(*jet,1./60.);
                                return jet->_engineFG.hoverState();
                            };
                            modes->setCurrentIndex(3);
                            target->setValue(.5);
                            const auto vs=step();
                            report("F11_vertical_speed_hold",vs.activeMode==Mode::VerticalSpeed &&
                                vs.drivingThrottle && vs.verticalDemand==.5);
                            modes->setCurrentIndex(4);
                            const auto altitude=step();
                            report("F11_altitude_capture",altitude.altitudeCaptured && altitude.activeMode==Mode::Altitude);
                            modes->setCurrentIndex(5);
                            const auto hold=step();
                            report("F11_hover_position_capture",hold.activeMode==Mode::Hover &&
                                hold.positionCaptured && hold.attitudeCommand);
                            const auto moving=step({.4,-.3});
                            report("F11_hover_mouse_movement",moving.attitudeCommand && !moving.positionCaptured &&
                                moving.velocityDemand.Magnitude()>.001);
                            const auto centred=step();
                            report("F11_hover_recentred",centred.positionCaptured);
                            jet->setPower(jet->getPower(0)>50. ? 25. : 80.);
                            report("F11_hover_manual_throttle",step().status==Status::Manual);
                            modes->setCurrentIndex(6);
                            landing->setChecked(true);
                            const auto land=step();
                            report("F11_vertical_landing_armed",land.activeMode==Mode::Landing &&
                                   land.verticalDemand<0 && land.ground.valid);
                            f11.show();
                            auto* reading=f11.findChild<QLabel*>("harrierHoverStatus");
                            QCoreApplication::sendPostedEvents(nullptr,QEvent::LayoutRequest);
                            for (auto* scroll:f11.findChildren<QScrollArea*>())
                                if (reading && scroll->isVisible() && scroll->isAncestorOf(modes))
                                    scroll->ensureWidgetVisible(reading);
                            report("F11_hover_screenshot",reading && reading->text().contains(QStringLiteral("Automatic")) &&
                                f11.grab().save(output.filePath("Harrier_F11_Hover.png")));
                            cancel->click();
                            report("F11_vertical_landing_cancel",step().activeMode==Mode::Off);
                            f11.hide();
                        }
                    }
                    if (stage8Visual)
                    {
                        auto* toggle=f11.findChild<QCheckBox*>("harrierTransitionEnabled");
                        auto* reading=f11.findChild<QLabel*>("harrierTransitionStatus");
                        auto* modes=f11.findChild<QComboBox*>("harrierAssistanceMode");
                        report("F11_transition_disarmed",toggle && !toggle->isChecked() && modes);
                        if (toggle && reading && modes)
                        {
                            modes->setCurrentIndex(0);
                            toggle->setChecked(true);
                            jet->setPower(90);
                            jet->commandLiveNozzleDegrees(65);
                            sim._mouseFlightInput.suppressed=false;
                            sim._mouseFlightInput.processed={.2,-.14};
                            for (int n=0;n<33;++n)
                            {
                                jet->onAsyncKeyPress(&sim,0.f);
                                advanceIsolatedFlightStep(*jet,1./60.);
                            }
                            report("F11_transition_mouse_authority",jet->_engineFG.transitionState().engagement>.99 &&
                                   jet->_engineFG.transitionState().requested.Magnitude()>0);
                            f11.showAndActivate();
                            QCoreApplication::sendPostedEvents(nullptr,QEvent::LayoutRequest);
                            for (auto* scroll:f11.findChildren<QScrollArea*>())
                                if (scroll->isVisible() && scroll->isAncestorOf(toggle))
                                    scroll->ensureWidgetVisible(reading);
                            report("F11_transition_screenshot",reading->text().contains(QStringLiteral("authority")) &&
                                   f11.grab().save(output.filePath("Harrier_F11_Transition.png")));
                            f11.hide();
                        }
                    }
                    sim._mouseFlightInput=oldInput;
                    jet->setUsingMouse(oldMode);
                }
            }
            QString path=recordings[aircraft];
            if (harrierStage1)
            {
                body->setState(JSONRigidBody::STATE::NORMAL);
                QString failure;
                const bool saved=ReplayLibrary::save(*body,harrierRecording,
                    sim._airport==Airport::LXGB?QStringLiteral("LXGB"):QStringLiteral("EGLL"),{},&failure);
                report("native_live_recording_save",saved);
                if (!saved) { qWarning("%s",qPrintable(failure)); timer.stop(); sim.close(); return; }
                path=harrierRecording;
            }
            const auto error=sim.loadReplayEntry(ReplayLibrary::inspect(path));
            if (!error.isEmpty())
            {
                qWarning("%s",qPrintable(error));
                report("reopen_replay",false);
                timer.stop(); sim.close(); return;
            }
            body=sim._WorldSystem.focusedRigidBody();
            sim.setRunning(false);
            sim.seekPlayback(*body,1);
            variant=0;
            next(3);
        }
        else if (phase==3 && age>700)
        {
            const auto frame=sim.displayedFlowFrame();
            const auto meta=ReplayLibrary::inspect(harrierStage1?harrierRecording:recordings[aircraft]);
            const bool replayValid=meta.native && frame && frame->recorded && frame->panels.empty() &&
                                   (meta.native->version<8 || frame->ambientAvailable);
            report("replay_forward_backward_seek",replayValid);
            replay<<(meta.native?meta.native->version:0)<<','<<names[aircraft]<<','<<(frame && frame->ambientAvailable)<<','
                  <<(frame?frame->panels.size():0)<<','<<(replayValid?"PASS":"FAIL")<<'\n';
            replay.flush();
            sim.seekPlayback(*body,2);
            sim.seekPlayback(*body,1);
            if (harrierStage1)
            {
                auto* jet=dynamic_cast<HarrierJSONRigidBody*>(body);
                if (harrierStage6 && jet)
                {
                    jet->setReactionPilotInput({1,1,1},true);
                    const auto& controller=jet->_engineFG.reactionState().assistance;
                    report("replay_assistance_inactive",!controller.captured && controller.blend==0.);
                }
                if (harrierStage7 && jet)
                    report("replay_hover_inactive",jet->_engineFG.hoverState().activeMode==HarrierHover::Mode::Off &&
                        !jet->_engineFG.hoverState().drivingThrottle);
                if (stage8Visual && jet)
                {
                    jet->setReactionPilotInput({1,1,1},true);
                    report("replay_transition_inactive",jet->_engineFG.transitionState().engagement==0. &&
                           !jet->_engineFG.reactionState().enabled);
                }
                report("replay_nozzle_pose",jet && std::abs(jet->exteriorPose().nozzleAngle-jet->nozzleDegrees(true))<1.e-5 &&
                    shot("_ReplayExterior"));
                sim._WorldSystem.selectCamera(WorldSystem::CameraMode::Cockpit);
                sim.refreshActiveCamera(true);
                next(9);
                return;
            }
            ReplayVideoOptions capture;
            capture.start=1; capture.end=2; capture.fps=15; capture.size={960,540};
            capture.camera=WorldSystem::CameraMode::Chase;
            capture.flow=true;
            videoIndex=0;
            videoError=sim.beginVideoCapture(capture);
            next(5);
        }
        else if (phase==9 && age>500)
        {
            report("replay_cockpit_render",shot("_Cockpit"));
            sim._WorldSystem.selectCamera(WorldSystem::CameraMode::Chase);
            sim.refreshActiveCamera(true);
            variant=0;
            static_cast<HarrierJSONRigidBody*>(body)->exterior().cycleForcedLod();
            next(10);
        }
        else if (phase==10)
        {
            auto& exterior=static_cast<HarrierJSONRigidBody*>(body)->exterior();
            const auto label=QString::fromStdString(exterior.diagnosticLabel(true));
            const bool ready=label.contains(QStringLiteral("LOD %1  FORCED").arg(variant)) && !label.contains("LOADING");
            if (!ready && age<12000) { sim.update(); return; }
            const auto lodName=QStringLiteral("_LOD%1").arg(variant);
            report(qPrintable(lodName),ready && shot(lodName));
            exterior.cycleForcedLod();
            if (++variant<6) { next(10); return; }
            if (harrierStage2)
            {
                ReplayVideoOptions capture;
                capture.start=.5;capture.end=1.5;capture.fps=15;capture.size={960,540};
                capture.camera=WorldSystem::CameraMode::Chase;
                videoError=sim.beginVideoCapture(capture);
                next(11);
                return;
            }
            ended=true; timer.stop(); sim.close(); return;
        }
        else if (phase==11)
        {
            QImage frame;
            if (videoError.isEmpty()) frame=sim.captureVideoFrame(1.0,WorldSystem::CameraMode::Chase,videoError);
            if (frame.isNull() && videoError.isEmpty() && age<30000) return;
            sim.endVideoCapture();
            report("offscreen_replay_frame",videoError.isEmpty() && !frame.isNull() &&
                   frame.save(output.filePath(QStringLiteral("HarrierStage2Offscreen.png"))));
            if (harrierStage5)
            {
                QSettings settings(QStringLiteral("FlightSimulator"),QStringLiteral("ReplayVideo"));
                for (const auto& key:settings.allKeys()) videoPreferences.insert(key,settings.value(key));
                savedVideoPreferences=true;
                variant=0;
                next(12);
                return;
            }
            ended=true; timer.stop(); sim.close(); return;
        }
        else if (phase==12)
        {
            sim.showVideoExport();
            auto* dialog=sim._videoDialog.get();
            if (!dialog) { report("mp4_export_dialog",false); next(14); return; }
            auto* camera=dialog->findChild<QComboBox*>("replayVideoCamera");
            auto* size=dialog->findChild<QComboBox*>("replayVideoResolution");
            auto* width=dialog->findChild<QSpinBox*>("replayVideoWidth");
            auto* height=dialog->findChild<QSpinBox*>("replayVideoHeight");
            auto* fps=dialog->findChild<QComboBox*>("replayVideoRate");
            auto* encoder=dialog->findChild<QComboBox*>("replayVideoEncoder");
            auto* start=dialog->findChild<QDoubleSpinBox*>("replayVideoStart");
            auto* stop=dialog->findChild<QDoubleSpinBox*>("replayVideoEnd");
            auto* destination=dialog->findChild<QLineEdit*>("replayVideoDestination");
            auto* ffmpeg=dialog->findChild<QLineEdit*>("replayVideoFFmpeg");
            auto* cockpit=dialog->findChild<QCheckBox*>("replayVideoCockpit");
            auto* encode=dialog->findChild<QPushButton*>("primary");
            if (!(camera&&size&&width&&height&&fps&&encoder&&start&&stop&&destination&&ffmpeg&&encode))
            { report("mp4_export_controls",false); next(14); return; }
            camera->setCurrentIndex(int(variant==0?WorldSystem::CameraMode::Cockpit:WorldSystem::CameraMode::Chase));
            size->setCurrentIndex(size->count()-1);
            width->setValue(960);
            height->setValue(540);
            fps->setCurrentIndex(fps->findData(24));
            encoder->setCurrentIndex(encoder->findData(QStringLiteral("libx264")));
            const double clip=recordings.contains("--impact-clip") ? 45.7 : recordings.contains("--go-clip") ? 15. : recordings.contains("--withdrawal-clip") ? 78. : .4;
            stop->setValue(clip+1.);
            start->setValue(clip);
            mp4Path=output.filePath(QString::fromLatin1(names[aircraft])+(variant==0?"_Cockpit.mp4":"_Exterior.mp4"));
            destination->setText(mp4Path);
            emit destination->textEdited(mp4Path);
            ffmpeg->setText(QStandardPaths::findExecutable(QStringLiteral("ffmpeg")));
            if (cockpit) cockpit->setChecked(variant==0);
            encode->click();
            next(13);
        }
        else if (phase==13)
        {
            const bool saved=QFileInfo(mp4Path).size()>0;
            if (!saved && age<45000) return;
            report(variant==0?"cockpit_mp4_export":"exterior_mp4_export",saved);
            if (auto* dialog=sim._videoDialog.get())
            {
                if (!saved)
                    if (auto* label=dialog->findChild<QLabel*>("replayVideoStatus"))
                        qWarning("%s",qPrintable(label->text()));
                dialog->reject();
            }
            if (++variant<2) { next(12); return; }
            next(14);
        }
        else if (phase==14)
        {
            ended=true; timer.stop(); sim.close(); return;
        }
        else if (phase==15)
        {
            auto& jet=*static_cast<HarrierJSONRigidBody*>(body);
            const int condition=stage8LiveBenchmark?variant%3:2;
            const double speed=condition==0?100.:condition==1?35.:0.;
            const float nozzle=condition==0?0.f:condition==1?65.f:90.f;
            jet.setWorldFrame();
            jet.setPosition(liveBenchmarkPosition);
            jet.setOrientation(liveBenchmarkPosition.makeQOrientation());
            jet.setForce({}); jet.setTorque({});
            jet.setVelocity(QVRotate(liveBenchmarkPosition.makeQOrientation(),Vector3D(0,0,-speed)));
            jet.setAngularVelocity(0,0,0);
            jet.GSRigidBody::update(0);
            jet.setPower(stage8LiveBenchmark?(condition==0?68:87):82);
            jet.commandLiveNozzleDegrees(nozzle);
            for (auto* nozzle:{&jet._leftEngineFrontBleed,&jet._rightEngineFrontBleed,
                               &jet._leftEngineBackBleed,&jet._rightEngineBackBleed})
                nozzle->setPitch(-jet.commandedNozzleDegrees());
            jet._engineFG.initialiseFlightSpools(jet);
            jet._engineFG.resetAssistance();
            jet._engineFG.resetHover();
            jet._engineFG.transitionEnabled=stage8LiveAfter;
            jet._engineFG.assistanceMode=stage8LiveBenchmark && condition!=2?
                HarrierAssistance::Mode::Stage5:HarrierAssistance::Mode::Attitude;
            jet._engineFG.manageReactionBudget=!stage8LiveBenchmark || condition==2;
            jet._engineFG.hoverSettings={};
            if (stage8LiveBenchmark?condition==2:variant%2!=0)
                jet._engineFG.hoverSettings.mode=HarrierHover::Mode::Hover;
            sim.requestActivate();
            sim.setRunning(true);
            jet.setUsingMouse(true);
            sim._hoverBenchmarkPilot=&jet;
            next(16);
        }
        else if (phase==16 && age>1000)
        {
            const auto& feeder=static_cast<HarrierJSONRigidBody*>(body)->_engineFG;
            const bool hover=stage8LiveBenchmark?variant%3==2:variant%2!=0;
            if (!feeder.reactionState().enabled)
                qWarning("Live benchmark variant %d input inactive (window %d, shown %d, pilot mouse %d, neutral %d)",
                         variant,sim.isActive(),body->getShowState(),body->isUsingMouse(),sim.mouseControlNeutral());
            report("live_benchmark_control_active",feeder.reactionState().enabled &&
                   (!stage8LiveAfter || feeder.transitionState().engagement>.99) &&
                   (!hover || feeder.hoverState().activeMode==HarrierHover::Mode::Hover));
            sim.performanceCapture().startCapture();
            next(17);
        }
        else if (phase==17 && age>3000)
        {
            sim.performanceCapture().drainCapture();
            next(18);
        }
        else if (phase==18 && (!sim.performanceCapture().captureGpuPending() || age>1800))
        {
            QString error;
            const auto path=output.filePath(QString("Harrier_LivePerformance_%1.csv").arg(variant));
            const auto frames=sim.performanceCapture().takeCapture();
            const auto& feeder=static_cast<HarrierJSONRigidBody*>(body)->_engineFG;
            const bool hover=stage8LiveBenchmark?variant%3==2:variant%2!=0;
            report("live_benchmark_capture",frames.size()>8 && FramePerformance::saveCapture(frames,path,error) &&
                   feeder.reactionState().enabled &&
                   (!hover || feeder.hoverState().activeMode==HarrierHover::Mode::Hover));
            if (hover)
                report("live_hover_cockpit_screenshot",shot("_HoverCockpit_"+QString::number(variant)));
            if (++variant<(stage8LiveBenchmark?9:4)) next(15);
            else
            {
                sim._hoverBenchmarkPilot=nullptr;
                sim.setVirtualMouseControl(*body,false);
                next(14);
            }
        }
        else if (phase==5)
        {
            QImage image;
            if (videoError.isEmpty()) image=sim.captureVideoFrame(1.15+videoIndex/15.,WorldSystem::CameraMode::Chase,videoError);
            if (image.isNull() && videoError.isEmpty() && age<45000) return;
            if (!image.isNull())
            {
                const auto prefix=QString::fromLatin1(names[aircraft])+"_Offscreen";
                if (!image.save(output.filePath(prefix+QString("_%1.png").arg(videoIndex,2,10,QChar('0')))))
                    videoError=QStringLiteral("Could not save the offscreen frame.");
                if (++videoIndex<10 && videoError.isEmpty()) return;
            }
            sim.endVideoCapture();
            if (!videoError.isEmpty()) qWarning("%s",qPrintable(videoError));
            report("offscreen_replay_frame_with_option",videoError.isEmpty() && videoIndex==10);
            sim.setGpuPerformanceEnabled(true);
            next(4);
        }
        else if (phase==4 && !capturing && !draining)
        {
            const auto setting=harrierBenchmark ? 0 : variant%7;
            const bool moving=harrierBenchmark ? variant%2!=0 : variant>=7;
            options.layers=setting==1?Lift|Drag|Thrust:setting==5?Particles:setting==6?Streams|Particles|Axes:Streams;
            options.quality=setting==2?Quality::Low:setting==4?Quality::High:Quality::Medium;
            options.animateTunnel=false;
            sim.setFlowMode(setting==0?Mode::Off:Mode::Live);
            sim.setFlowOptions(options);
            sim._WorldSystem.selectCamera(moving?WorldSystem::CameraMode::Cockpit:WorldSystem::CameraMode::Chase);
            sim.refreshActiveCamera(true);
            sim.seekPlayback(*body,1);
            body->setPlaybackSpeed(1);
            body->setPlaybackPaused(true);
            sim.setRunning(true);
            next(6);
        }
        else if (phase==6 && age>800)
        {
            body->setPlaybackPaused(harrierBenchmark ? variant%2==0 : variant<7);
            sim.performanceCapture().startCapture();
            capturing=true;
            next(4);
        }
        else if (phase==4 && capturing && age>2000)
        {
            sim.performanceCapture().drainCapture();
            capturing=false; draining=true;
            phaseStart=elapsed.elapsed();
        }
        else if (phase==4 && draining && (!sim.performanceCapture().captureGpuPending() || age>1800))
        {
            QString error;
            const auto path=output.filePath(QString::fromLatin1(names[aircraft])+QString("_Performance_%1.csv").arg(variant));
            const auto frames=sim.performanceCapture().takeCapture();
            report("performance_capture",frames.size()>5 && FramePerformance::saveCapture(frames,path,error));
            draining=false;
            if (++variant<(harrierBenchmark?6:14)) return;
            sim.setFlowMode(Mode::Off);
            if (harrierBenchmark) { next(14); return; }
            if (++aircraft<4) { next(0); return; }
            next(7);
        }
        else if (phase==7)
        {
            if (legacy>=recordings.size())
            {
                ended=true; timer.stop(); sim.close(); return;
            }
            const auto entry=ReplayLibrary::inspect(recordings[legacy++]);
            const auto error=sim.loadReplayEntry(entry);
            body=sim._WorldSystem.focusedRigidBody();
            const bool good=error.isEmpty() && entry.native && entry.native->version<8;
            if (good) sim.seekPlayback(*body,.5);
            const auto frame=good ? ambientFrame(*body,sim.atmosphere()) : nullptr;
            const bool withheld=frame && frame->recorded && !frame->ambientAvailable && frame->panels.empty();
            replay<<(entry.native?entry.native->version:0)<<','<<entry.aircraft<<','<<(frame && frame->ambientAvailable)<<','
                  <<(frame?frame->panels.size():0)<<','<<(withheld?"PASS":"FAIL")<<'\n';
            replay.flush();
            passed&=withheld;
        }
        if (!sim.isRunning()) sim.update();
    });
    timer.start(70);
    const bool ran=sim.run(QStringLiteral("Aerodynamic flow runtime verification"));
    if (savedVideoPreferences)
    {
        QSettings settings(QStringLiteral("FlightSimulator"),QStringLiteral("ReplayVideo"));
        for (const auto& key:settings.allKeys())
            if (!videoPreferences.contains(key)) settings.remove(key);
        for (auto i=videoPreferences.cbegin();i!=videoPreferences.cend();++i)
            settings.setValue(i.key(),i.value());
    }
    return ran && ended && passed ? 0 : 1;
}
