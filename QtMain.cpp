#include "stdafx.h"
#include "SuspensionClock.h"
#include "ImpactExperiment.h"
#include "QtSimulatorWindow.h"
#include "FlightCalibration.h"
#include "VirtualWindTunnelTests.h"
#include <QApplication>
#include <QCoreApplication>
#include <QString>
#include "tests/RuntimeLifecycleSmoke.h"
#include "tests/RuntimeAtmosphereSmoke.h"
#include "tests/RuntimeFlowSmoke.h"
#include <cstring>
#include "tests/ForceMeasurementTest.inl"
#include "tests/StructuralContactTest.inl"
#include "tests/CoupledImpactTest.inl"
#include "tests/CircularTest.inl"
#include "tests/TyreTest.inl"
#include "tests/WheelDynamicsTest.inl"
#include "tests/StaticSupportTest.inl"
#include "tests/BrakeStudyTest.inl"
#include "tests/ABSFixture.inl"
#include "tests/RotationFixture.inl"
#include "RotationPanel.h"
#include "tests/MathPolicy.inl"
#include "tests/ProductionPhysics.inl"
#include "PhysicsKernel.h"
#include "SimulationTiming.h"
#include "tests/IntegratedContactTest.inl"
#include "tests/ComplianceFixture.inl"
#include "tests/ContactPlatformTest.inl"
#include "tests/MechanicalTravelTest.inl"
#include "tests/TimingFixture.inl"
#include "tests/CorrectionFixture.inl"
int testStuntRoad();

int main(int argc, char *argv[])
{
    if(argc>2 && !std::strncmp(argv[1],"--k3a-",6)){
        const std::string option(argv[1]+6);
        if(!std::strcmp(argv[argc-2],"--autothrust-contact") && !std::strcmp(argv[argc-3],"--stop-B3")){
            ImpactExperiment::block=option=="block" || option=="shuffle";
            ImpactExperiment::shuffle=option=="shuffle";
            ImpactExperiment::bounded=option=="limit";
            if(!ImpactExperiment::block && !ImpactExperiment::bounded)return 2;
        }else if(!std::strcmp(argv[argc-1],"--tick-park")){
            StaticSupport::inspect=true;
            StaticSupport::accelerated=option=="relax";
            if(!StaticSupport::accelerated && option!="capture")return 2;
        }else return 2;
        for(int i=1;i<argc;++i)argv[i]=argv[i+1];
        --argc;
    }
    if(argc>=3 && !std::strcmp(argv[1],"--monitor-limits")){
        PhysicsMath::monitor=true;
        std::atexit(PhysicsMath::summary);
        for(int i=1;i<argc;++i)argv[i]=argv[i+1];
        --argc;
    }
    if(argc>1 && !std::strncmp(argv[1],"--timing=",9)){
        if(!SimulationTiming::parse(argv[1]+9,SimulationTiming::config))return 2;
        for(int i=1;i<argc;++i)argv[i]=argv[i+1];
        --argc;
        if(argc>1 && !std::strncmp(argv[1],"--timing=",9))return 2;
    }
    int profile=PhysicsMath::production;
    const bool explicitProfile=argc>1 && !std::strncmp(argv[1],"--physics=",10);
    if(explicitProfile){
        if(std::strlen(argv[1])!=12 || argv[1][10]!='K' || argv[1][11]<'0' || argv[1][11]>'5')return 2;
        profile=argv[1][11]-'0';
        for(int i=1;i<argc;++i)argv[i]=argv[i+1];
        --argc;
        if(argc>1 && (!std::strncmp(argv[1],"--physics=",10) || !std::strncmp(argv[1],"--math=",7) ))return 2;
    }
    PhysicsMath::select(profile);
    if(argc>=3 && !std::strncmp(argv[1],"--math=M",8)){
        int id=argv[1][8]-'0';
        if(id<0 || id>2 || argv[1][9] || std::strncmp(argv[2],"--",2))return 2;
        PhysicsMath::selected=-1;
        PhysicsMath::backend=PhysicsMath::Backend(id);
        for(int i=1;i<argc;++i)argv[i]=argv[i+1];
        --argc;
    }
    if(argc==2 && !std::strcmp(argv[1],"--production-test"))return ProductionPhysics::check();
    if(argc==2 && !std::strcmp(argv[1],"--production-cost"))return ProductionPhysics::cost();
    if(argc==2 && !std::strcmp(argv[1],"--math-test"))return PhysicsMath::audit(false);
    if(argc==2 && !std::strcmp(argv[1],"--matrix-probe"))return PhysicsMath::audit(true);
    if(argc==2 && !std::strcmp(argv[1],"--rotation-math"))return RotationStudy::Comparison::audit();
    if(argc==2 && !std::strcmp(argv[1],"--rotation-bench"))return RotationStudy::Comparison::bench();
    if(argc==3 && !std::strcmp(argv[1],"--rotation-glm"))return RotationStudy::batch(argv[2],false,true);
    if(argc==3 && !std::strcmp(argv[1],"--rotation-film")){
        QApplication app(argc,argv);
        return RotationStudy::film(QDir(app.arguments().at(2)));
    }
    if(argc==2 && !std::strcmp(argv[1],"--rotation-test"))return RotationStudy::checks();
    if(argc==3 && (!std::strcmp(argv[1],"--rotation-plan") || !std::strcmp(argv[1],"--rotation-cost")))
        return RotationStudy::batch(argv[2],!std::strcmp(argv[1],"--rotation-cost"));
    if((argc==6 || argc==7) && !std::strncmp(argv[1],"--leaf-hz=",10) &&
       !std::strncmp(argv[argc-3],"--stop-B",8) && !std::strcmp(argv[argc-2],"--autothrust-contact")){
        int hz=std::atoi(argv[1]+10);
        if(hz!=180 && hz!=240 && hz!=360 && hz!=480 && hz!=960)return 2;
        ImpactExperiment::leafRate=hz;
        for(int i=1;i<argc;++i)argv[i]=argv[i+1];
        --argc;
    }
    if((argc==6 || (argc==7 && !std::strcmp(argv[2],"--impact-mass=62500") &&
                       !std::strncmp(argv[4],"--stop-B",8))) &&
       !std::strncmp(argv[1],"--impact-rate=",14) &&
       !std::strncmp(argv[argc-4],"--study-spin=",13) && !std::strncmp(argv[argc-3],"--stop-",7) &&
       !std::strcmp(argv[argc-2],"--autothrust-contact")){
        int hz=std::atoi(argv[1]+14);
        if(hz!=180 && hz!=240 && hz!=360 && hz!=480 && hz!=960)return 2;
        ImpactExperiment::rate=hz;
        for(int i=1;i<argc;++i)argv[i]=argv[i+1];
        --argc;
    }
    if(argc==6 && !std::strncmp(argv[1],"--impact-mass=",14) &&
       !std::strncmp(argv[2],"--study-spin=",13) && !std::strncmp(argv[3],"--stop-",7) &&
       !std::strcmp(argv[4],"--autothrust-contact")){
        int kg=std::atoi(argv[1]+14);
        if(kg!=300000 && kg!=500000 && kg!=62500 && kg!=42800)return 2;
        ImpactExperiment::mass=kg;
        for(int i=1;i<argc;++i)argv[i]=argv[i+1];
        --argc;
    }
    if(argc>=3 && !std::strncmp(argv[1],"--study-spin=",13)){
        const int id=argv[1][13]-'0';
        if(id<0 || id>7 || argv[1][14] || std::strncmp(argv[2],"--",2) ||
           (explicitProfile && id!=RotationStudy::method))return 2;
        RotationStudy::method=id;
        RotationStudy::singleImpact=!std::strncmp(argv[2],"--stop-",7);
        for(int i=1;i<argc;++i)argv[i]=argv[i+1];
        --argc;
    }
    if(argc==2 && !std::strcmp(argv[1],"--abs-test"))return ABSFixture::test(false);
    if(argc==2 && !std::strcmp(argv[1],"--abs-cost"))return ABSFixture::test(true);
    if(argc==2 && !std::strcmp(argv[1],"--abs-dyno"))return ABSFixture::dynamometer();
    if(argc==2 && !std::strcmp(argv[1],"--check-Compliance"))return ComplianceFixture::check();
    if(argc==2 && !std::strcmp(argv[1],"--check-LoadPath"))return ComplianceFixture::path();
    if(argc==2 && !std::strcmp(argv[1],"--check-FixedSchedule"))return timingFixture(1);
    if(argc==2 && !std::strcmp(argv[1],"--check-Presentation"))return timingFixture(2);
    if(argc==2 && !std::strcmp(argv[1],"--check-SpringClosure"))return timingFixture(3);
    if(argc==2 && !std::strcmp(argv[1],"--clock-test"))return SuspensionStudy::check();
    if(argc==2 && (!std::strcmp(argv[1],"--platform-test") || !std::strcmp(argv[1],"--platform-cost"))){
        try{return ContactLab::validation(!std::strcmp(argv[1],"--platform-cost"));}
        catch(const std::exception& e){std::fprintf(stderr,"platform: %s\n",e.what());return 1;}
    }
    if(argc==2 && !std::strcmp(argv[1],"--travel-test"))return TravelFixture::run(false);
    if(argc==2 && !std::strcmp(argv[1],"--travel-cost"))return TravelFixture::run(true);
    if(argc==2 && !std::strcmp(argv[1],"--spring-test"))return JointFixture::parkingCheck();
    if(argc==2 && !std::strcmp(argv[1],"--spring-block"))return JointFixture::matrix(false,false,true);
    if(argc==2 && !std::strcmp(argv[1],"--spring-reverse"))return JointFixture::matrix(true,false,true);
    if(argc==2 && !std::strcmp(argv[1],"--check-discrete"))return CorrectionFixture::check();
    if(argc==2 && !std::strcmp(argv[1],"--check-coupling"))return CorrectionFixture::coupling();
    if(argc==2 && !std::strcmp(argv[1],"--rig-block"))return JointFixture::matrix(false,false,false,3);
    if(argc==2 && !std::strcmp(argv[1],"--rig-mid"))return JointFixture::matrix(false,false,false,4);
    if(argc==2 && !std::strcmp(argv[1],"--rig-reverse"))return JointFixture::matrix(true,false,false,4);
    if(argc==2 && !std::strcmp(argv[1],"--rig-shuffle"))return JointFixture::matrix(false,false,false,5);
    if(argc==2 && !std::strcmp(argv[1],"--rig-cost"))return JointFixture::matrix(false,true,false,4);
    if(argc==2 && !std::strcmp(argv[1],"--joint-test"))return JointFixture::check();
    if(argc==2 && !std::strcmp(argv[1],"--joint-matrix"))return JointFixture::matrix(false,false);
    if(argc==2 && !std::strcmp(argv[1],"--joint-reverse"))return JointFixture::matrix(true,false);
    if(argc==2 && !std::strcmp(argv[1],"--joint-cost"))return JointFixture::matrix(false,true);
    if (argc==2 && !std::strcmp(argv[1],"--impact-test")) return testCoupledImpact(false);
    if (argc==2 && !std::strcmp(argv[1],"--impact-cost")) return testCoupledImpact(true);
    if(argc==2 && !std::strcmp(argv[1],"--brake-study-test"))return testBrakeStudy();
    if(argc==2 && !std::strcmp(argv[1],"--stunt-test"))return testStuntRoad();
    if(argc==2 && !std::strcmp(argv[1],"--static-support-test"))return testStaticSupport();
    if(argc==2 && !std::strcmp(argv[1],"--wheel-dynamics-test"))return testWheelDynamics();
    if(argc==2 && !std::strcmp(argv[1],"--tyre-test"))return testTyre();
    if (argc==2 && std::strcmp(argv[1],"--circular-test")==0) return testCircular();
    if (argc==2 && std::strcmp(argv[1],"--structural-contact-test")==0)
        return testStructuralContact();
    if (argc==4 && !std::strcmp(argv[2],"--autothrust-contact"))
    {
        using namespace StructuralContact;
        if(!std::strncmp(argv[1],"--stop-X",8)){
            if(!RotationStudy::singleImpact || PhysicsMath::active()!=PhysicsMath::Backend::GLM ||
               std::strlen(argv[1])!=10 || argv[1][8]<'1' || argv[1][8]>'8' ||
               !std::strchr("0345",argv[1][9]))return 2;
            ImpactExperiment::forkMethod=argv[1][8]-'0';
            ImpactExperiment::forkSpin=argv[1][9]-'0';
            study=Study::Reference;
        }
        if (!std::strcmp(argv[1],"--stop-fork") && RotationStudy::singleImpact){
            study=Study::Audit;ImpactExperiment::mass=-1;
        }
        if (!std::strcmp(argv[1],"--stop-B0") || !std::strcmp(argv[1],"--stop-B1") ||
            !std::strcmp(argv[1],"--stop-B2") || !std::strcmp(argv[1],"--stop-B2R") ||
            !std::strcmp(argv[1],"--stop-B0K") || !std::strcmp(argv[1],"--stop-B3") ||
            !std::strcmp(argv[1],"--stop-B3R") || !std::strcmp(argv[1],"--stop-B4")){
            if(PhysicsMath::active()!=PhysicsMath::Backend::GLM || !RotationStudy::singleImpact)return 2;
            study=Study::Joint;ImpactExperiment::mode=3;
            ImpactExperiment::bottom=argv[1][8]-'0';
            ImpactExperiment::compareCompliance=argv[1][9]=='K';
            ImpactExperiment::reverse=argv[1][9]=='R';
        }
        if (!std::strcmp(argv[1],"--stop-L2")){study=Study::Joint;ImpactExperiment::mode=2;}
        if (!std::strcmp(argv[1],"--stop-L3") || !std::strcmp(argv[1],"--stop-L3R")){
            if(PhysicsMath::active()!=PhysicsMath::Backend::GLM || !RotationStudy::singleImpact)return 2;
            study=Study::Joint;ImpactExperiment::mode=3;
            ImpactExperiment::reverse=argv[1][9]=='R';
        }
        if (!std::strcmp(argv[1],"--stop-A")) study=Study::Reference;
        if (!std::strcmp(argv[1],"--stop-C")) study=Study::Effective;
        if (!std::strcmp(argv[1],"--stop-H")) study=Study::Relaxed;
        if (!std::strcmp(argv[1],"--stop-R")) study=Study::Audit;
        if (!std::strcmp(argv[1],"--stop-K")) study=Study::Combined;
        if (!std::strcmp(argv[1],"--stop-D")) study=Study::Split;
        if (!std::strcmp(argv[1],"--stop-J")) study=Study::Joint;
        if (!std::strcmp(argv[1],"--stop-S")) study=Study::Compliant;
        if (!std::strcmp(argv[1],"--stop-P")) study=Study::Recovery;
        if (study!=Study::Off) { --argc; argv[1]=argv[2]; argv[2]=argv[3]; argv[3]=nullptr; }
    }
    if (argc==2 && std::strcmp(argv[1],"--leaf-sensor-test")==0)
        return testLeafSensor();
    if (argc==2 && std::strcmp(argv[1],"--force-measurement-test")==0)
        return testForceMeasurement();
    if (argc==4 && QString::fromLocal8Bit(argv[2]).startsWith("--autothrust-"))
    {
        using namespace ForceMeasurement;
        const auto mode=QString::fromLocal8Bit(argv[1]);
        if (mode=="--measure-leaf") comparison=Feedback::LeafMean;
        else if (mode=="--measure-sensor") comparison=Feedback::Sensor;
        else if (mode=="--measure-branch") comparison=Feedback::Branch;
        else if (mode=="--measure-end") comparison=Feedback::IntervalEnd;
        else if (mode=="--measure-start") comparison=Feedback::IntervalStart;
        else if (mode!="--measure-legacy") return 19;
        trace=true;
        argv[1]=argv[2]; argv[2]=argv[3]; argv[3]=nullptr;
        --argc;
    }
    if (argc==2 && std::strcmp(argv[1],"--autothrust-test")==0)
        return FlightCalibration::testAutothrust();
    if (argc==3 && QString::fromLocal8Bit(argv[1]).startsWith("--autothrust-"))
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runAutothrust(app.arguments().at(2),app.arguments().at(1).mid(13));
    }
    if (argc==2 && std::strcmp(argv[1],"--guidance-test")==0)
        return FlightCalibration::testGuidance();
    if (argc==3 && std::strcmp(argv[1],"--guidance-energy")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runGuidance(app.arguments().at(2),FlightCalibration::GuidanceSuite::Energy);
    }
    if (argc==3 && (std::strcmp(argv[1],"--autopilot-stage2")==0 ||
                    std::strcmp(argv[1],"--guidance-probe")==0 || std::strcmp(argv[1],"--guidance-performance")==0))
    {
        QCoreApplication app(argc,argv);
        using Suite=FlightCalibration::GuidanceSuite;
        const auto command=app.arguments().at(1);
        return FlightCalibration::runGuidance(app.arguments().at(2),command=="--guidance-probe" ? Suite::Probe :
            command=="--guidance-performance" ? Suite::Performance : Suite::Matrix);
    }
    if ((argc==2 || argc==3) && std::strcmp(argv[1],"--autopilot-test")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::testAutopilotStage1(app.arguments().value(2));
    }
    if (argc==3 && std::strcmp(argv[1],"--autopilot-stage1")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runAutopilotStage1(app.arguments().at(2));
    }
    if (argc==2 && std::strcmp(argv[1],"--harrier-stage9-effect-test")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::testHarrierStage9GroundEffect();
    }
    if (argc==3 && std::strcmp(argv[1],"--harrier-stage9-effect-sweep")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runHarrierStage9GroundEffect(app.arguments().at(2));
    }
    if (argc==2 && std::strcmp(argv[1],"--harrier-stage9-ground-test")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::testHarrierStage9Ground();
    }
    if (argc==3 && (std::strcmp(argv[1],"--harrier-stage9")==0 ||
                   std::strcmp(argv[1],"--harrier-stage9-effect-on")==0))
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runHarrierStage9(app.arguments().at(2),std::strcmp(argv[1],"--harrier-stage9-effect-on")==0);
    }
    if (argc==2 && std::strcmp(argv[1],"--harrier-stage8b-handover-test")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::testHarrierStage8BHandover();
    }
    if (argc==3 && std::strcmp(argv[1],"--harrier-stage8b")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runHarrierStage8B(app.arguments().at(2));
    }
    if (argc==3 && std::strcmp(argv[1],"--harrier-stage8-timing")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::timeHarrierTransition(app.arguments().at(2));
    }
    if (argc==2 && std::strcmp(argv[1],"--harrier-transition-test")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::testHarrierTransition();
    }
    if (argc==3 && (std::strcmp(argv[1],"--harrier-stage8")==0 ||
                   std::strcmp(argv[1],"--harrier-stage8-baseline")==0))
    {
        const bool enabled=std::strcmp(argv[1],"--harrier-stage8")==0;
        QCoreApplication app(argc,argv);
        return FlightCalibration::runHarrierStage8(app.arguments().at(2),enabled);
    }
    if (argc==2 && std::strcmp(argv[1],"--harrier-hover-test")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::testHarrierHover();
    }
    if (argc==3 && std::strcmp(argv[1],"--harrier-stage7")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runHarrierStage7(app.arguments().at(2));
    }
    if (argc==3 && std::strcmp(argv[1],"--harrier-hover-authority")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runHarrierHoverAuthority(app.arguments().at(2));
    }
    if (argc==2 && std::strcmp(argv[1],"--harrier-assistance-test")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::testHarrierAssistance();
    }
    if (argc==3 && std::strcmp(argv[1],"--harrier-stage6")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runHarrierStage6(app.arguments().at(2));
    }
    if (argc==2 && std::strcmp(argv[1],"--harrier-reaction-test")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::testHarrierReactionControl();
    }
    if (argc==3 && std::strcmp(argv[1],"--harrier-stage5")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runHarrierStage5(app.arguments().at(2));
    }
    if (argc==2 && std::strcmp(argv[1],"--harrier-propulsion-test")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::testHarrierPropulsion();
    }
    if (argc==3 && std::strcmp(argv[1],"--harrier-stage4")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runHarrierStage4(app.arguments().at(2));
    }
    if (argc==2 && std::strcmp(argv[1],"--harrier-lateral-test")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::testHarrierLateralEquilibrium();
    }
    if (argc==3 && std::strcmp(argv[1],"--harrier-stage3")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runHarrierStage3(app.arguments().at(2));
    }
    if (argc==2 && std::strcmp(argv[1],"--harrier-profile-drag-test")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runHarrierProfileDragTest();
    }
    if (argc==2 && std::strcmp(argv[1],"--harrier-conventional-test")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::testHarrierConventionalAerodynamics();
    }
    if (argc==3 && std::strcmp(argv[1],"--harrier-stage2")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runHarrierStage2(app.arguments().at(2));
    }
    if (argc==3 && std::strcmp(argv[1],"--harrier-stage1")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runHarrierStage1(app.arguments().at(2));
    }
    if (argc==3 && !std::strcmp(argv[1],"--geometry-study"))
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::geometryStudy(app.arguments().at(2));
    }
    if (argc>=2 && std::strcmp(argv[1],"--wind-tunnel-test")==0)
    {
        QCoreApplication app(argc,argv);
        return runVirtualWindTunnelTests(argc==3?app.arguments().at(2):QString());
    }

    if (argc==3 && std::strcmp(argv[1],"--a380-flare-response")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runA380FlareResponse(app.arguments().at(2));
    }
    if (argc==3 && std::strcmp(argv[1],"--a380-aileron-calibration")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runA380AileronCalibration(app.arguments().at(2));
    }
    if (argc==3 && (std::strcmp(argv[1],"--airbus-trim-phases")==0 ||
                    std::strcmp(argv[1],"--airbus-flare-validation")==0))
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runAirbusTrimPhases(app.arguments().at(2),std::strcmp(argv[1],"--airbus-flare-validation")==0);
    }
    if (argc==3 && std::strcmp(argv[1],"--airbus-automatic-trim")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runAirbusAutomaticPitchTrim(app.arguments().at(2));
    }
    if (argc==3 && (std::strcmp(argv[1],"--airbus-flight-controls")==0 ||
                    std::strcmp(argv[1],"--airbus-fbw-refinement")==0))
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runAirbusFlightControlBatch(app.arguments().at(2),std::strcmp(argv[1],"--airbus-fbw-refinement")==0);
    }
    if (argc == 3 && std::strcmp(argv[1], "--airbus-alpha-sweep") == 0)
    {
        QCoreApplication app(argc, argv);
        return FlightCalibration::runAirbusAlphaSweep(app.arguments().at(2));
    }
    const bool groundTest = argc==2 && std::strcmp(argv[1],"--ground-physics-test")==0;
    const bool groundLegacy = argc==3 && std::strcmp(argv[1],"--ground-calibration-legacy")==0;
    if (groundTest || groundLegacy || (argc==3 && std::strcmp(argv[1],"--ground-calibration")==0))
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runGroundCalibration(groundTest ? QString() : app.arguments().at(2),
                                                       groundLegacy,groundTest);
    }
    if ((argc==3 && std::strcmp(argv[1],"--mass-properties-batch")==0) ||
        (argc==2 && std::strcmp(argv[1],"--mass-properties-test")==0))
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runMassPropertiesBatch(argc==3 ? app.arguments().at(2) : QString(),argc==2);
    }
    if (argc==3 && std::strcmp(argv[1],"--sr22-calibration")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runSR22Calibration(app.arguments().at(2));
    }
    if (argc==3 && std::strcmp(argv[1],"--sr22-equilibrium-followup")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runSR22EquilibriumFollowup(app.arguments().at(2));
    }
    if (argc==3 && std::strcmp(argv[1],"--airbus-spoiler-scheduling")==0)
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runAirbusSpoilerScheduling(app.arguments().at(2));
    }
    if (argc==3 && (std::strcmp(argv[1],"--airbus-spoiler-calibration")==0 ||
                    std::strcmp(argv[1],"--airbus-spoiler-legacy")==0))
    {
        const bool legacy=std::strcmp(argv[1],"--airbus-spoiler-legacy")==0;
        QCoreApplication app(argc,argv);
        return FlightCalibration::runAirbusSpoilerBatch(app.arguments().at(2),legacy);
    }
    if (argc==3 && (std::strcmp(argv[1],"--a320-longitudinal-disturbances")==0 ||
                    std::strcmp(argv[1],"--a320-longitudinal-legacy-hinges")==0))
    {
        const bool legacy=std::strcmp(argv[1],"--a320-longitudinal-legacy-hinges")==0;
        QCoreApplication app(argc,argv);
        return FlightCalibration::runA320LongitudinalDisturbances(app.arguments().at(2),legacy);
    }
    if (argc==3 && (std::strcmp(argv[1],"--a320-lateral-calibration")==0 ||
                    std::strcmp(argv[1],"--a320-lateral-probes")==0 ||
                    std::strcmp(argv[1],"--a320-lateral-neutral-only")==0))
    {
        const bool probesOnly=std::strcmp(argv[1],"--a320-lateral-calibration")!=0;
        const bool neutralOnly=std::strcmp(argv[1],"--a320-lateral-neutral-only")==0;
        QCoreApplication app(argc,argv);
        return FlightCalibration::runA320LateralBatch(app.arguments().at(2),probesOnly,neutralOnly);
    }
    if (argc >= 3 && std::strcmp(argv[1], "--a380-lateral-calibration") == 0)
    {
        QCoreApplication app(argc, argv);
        return FlightCalibration::runA380LateralBatch(app.arguments().at(2), app.arguments().mid(3));
    }
    if (argc == 3 && (std::strcmp(argv[1], "--a380-gear-calibration") == 0 ||
                      std::strcmp(argv[1], "--a380-gear-sensitivity") == 0))
    {
        const bool sensitivityOnly=std::strcmp(argv[1], "--a380-gear-sensitivity") == 0;
        QCoreApplication app(argc, argv);
        return FlightCalibration::runA380GearBatch(app.arguments().at(2),sensitivityOnly);
    }
    if (argc == 3 && (std::strcmp(argv[1], "--a380-highlift-calibration") == 0 ||
                      std::strcmp(argv[1], "--a380-highlift-baseline") == 0))
    {
        const bool baseline = std::strcmp(argv[1], "--a380-highlift-baseline") == 0;
        QCoreApplication app(argc, argv);
        return FlightCalibration::runA380HighLiftBatch(app.arguments().at(2), baseline);
    }
    if (argc == 3 && (std::strcmp(argv[1], "--a380-stage2-calibration") == 0 ||
                      std::strcmp(argv[1], "--a380-stage2-sensitivity") == 0))
    {
        const bool sensitivityOnly = std::strcmp(argv[1], "--a380-stage2-sensitivity") == 0;
        QCoreApplication app(argc, argv);
        return FlightCalibration::runA380Stage2Batch(app.arguments().at(2), sensitivityOnly);
    }
    if (argc == 3 && std::strcmp(argv[1], "--a380-clean-calibration") == 0)
    {
        QCoreApplication app(argc, argv);
        return FlightCalibration::runA380CleanBatch(app.arguments().at(2));
    }
    if (argc == 3 && (std::strcmp(argv[1], "--a320-gear-calibration") == 0 ||
                      std::strcmp(argv[1], "--a320-gear-sensitivity") == 0))
    {
        const bool sensitivityOnly = std::strcmp(argv[1], "--a320-gear-sensitivity") == 0;
        QCoreApplication app(argc, argv);
        return FlightCalibration::runA320GearDragBatch(app.arguments().at(2), sensitivityOnly);
    }
    if (argc == 3 && std::strcmp(argv[1], "--calibration-batch") == 0)
    {
        QCoreApplication app(argc, argv);
        return FlightCalibration::runValidationBatch(app.arguments().at(2));
    }
    if ((argc==2 && std::strcmp(argv[1],"--atmosphere-test")==0) ||
        (argc==3 && std::strcmp(argv[1],"--atmosphere-validation")==0))
    {
        QCoreApplication app(argc,argv);
        return FlightCalibration::runAtmosphereValidation(argc==3 ? app.arguments().at(2):QString(),argc==2);
    }
    const auto timing=SimulationTiming::config;
    std::fprintf(stderr,"Startup K%d M%d R%d double T%d Hz=%d interpolation=%d\n",
        PhysicsMath::selected,int(PhysicsMath::backend),RotationStudy::method,timing.mode,timing.hz,int(timing.interpolate));
    QApplication::setAttribute(Qt::AA_UseDesktopOpenGL);
    QApplication app(argc, argv);
    QtSimulatorWindow win;
    if (argc>=7 && std::strcmp(argv[1],"--runtime-flow-test")==0)
        return runRuntimeFlowSmoke(win,app.arguments().at(2),app.arguments().mid(3));
    if (argc >= 4 && std::strcmp(argv[1],"--runtime-atmosphere-test")==0)
        return runRuntimeAtmosphereSmoke(win,app.arguments().at(2),app.arguments().at(3),app.arguments().mid(4));
    if (argc == 3 && std::strcmp(argv[1], "--runtime-approach-test") == 0)
        return runRuntimeApproachSmoke(win, app.arguments().at(2));
    if (argc == 4 && std::strcmp(argv[1], "--runtime-lifecycle-test") == 0)
        return runRuntimeLifecycleSmoke(win, app.arguments().at(2), app.arguments().at(3));
    return win.run("Flight Simulator") ? 0 : 1;
}
