#include "MouseJoystickInput.h"
#include "FlightEnvelopeSpeeds.h"

namespace
{
enum class FBWExercise { Pulse, Reversal, AftRamp, ForwardRecovery, IdleDeceleration, ManualTrim };
struct FBWTest
{
    QString name;
    AirbusFBW::Axes input{};
    double pulse=0, duration=14, bank=0, beta=0, pitch=0, speedScale=1;
    int hz=60;
    bool yawOff=false, switchLaw=false, spoilers=false;
    double inertiaScale=1, cgShift=0;
    bool coordinationOff=false, protectionsOff=false;
    double pitchRate=0;
    int flapIncrement=0;
    bool powerStep=false;
    FBWExercise exercise=FBWExercise::Pulse;
    bool alphaOff=false, isolatedYaw=false, mouse=false, record=false, detailed=false;
    double speedbrake=0;
    std::optional<double> initialAlpha;
    bool trimTelemetry=false, automaticTrim=false, switchTrim=false, gearCycle=false;
    double initialTrimOffset=0;
    double throttleStep=0;
    bool aileronTelemetry=false, independentAilerons=false;
    bool apTrace=false, engage=false, cycle=false, lawLoss=false, manualTrim=false;
    Vector3D disturbance, wind, gust;
    double turbulence=0;
    double gammaOffset=0, powerOffset=0;
    bool robustTrace=false;
    int protectionStudy=-1;
    std::optional<double> startHeight;
    bool thrustTrace=false, energyTrace=false, airStart=false, delayedWind=false, tickTrace=false;
    int windSeed=1701;
    AirbusAT::Options options;
    ValidationTable* stepTimes=nullptr;
    std::function<void(TrackerAirbusRigidBody&,double)> guidanceScript;
};

void flyFBWTest(const QDir& raw, ValidationTable& summary, const ValidationCase& reference,
    const FlightCalibration::Result& result, FBWTest test, bool normal)
{
    using namespace AirbusFBW;
    const auto name=reference.id+(normal ? "_Normal_" : "_Direct_")+test.name;
    auto aircraft=create(reference.input.aircraft);
    if (!result.trim.converged || !result.sample || !aircraft || !aircraft->ready())
    {
        summary.row({name,"Skipped","No converged trim or isolated geometry"});
        return;
    }
    if (test.name.contains("TailDropStudy"))
    {
        const auto wings=aircraft->geometry();
        for (int i=0;i<4;++i)
        {
            const double angle=qEnvironmentVariable(i<2?"FS_4GC_WING":"FS_4GC_TAIL").toDouble();
            if (std::abs(angle)<=4) const_cast<AeroForceGenerator*>(wings[i])->incidenceStudyDeg=angle;
        }
    }
    auto& body=aircraft->body();
    auto& tracker=dynamic_cast<TrackerAirbusRigidBody&>(body);
    if (test.aileronTelemetry)
        aircraft->captureSections(true);
    const auto& p=tracker.flightControlParameters();
    const auto& trim=result.sample->point;
    auto condition=result.condition;
    if (test.startHeight) condition.altitudeM=*test.startHeight;
    condition.flightPathDeg+=test.gammaOffset;
    GPSLocation origin(testOrigin,static_cast<float>(condition.altitudeM));
    const auto profileBeforeReset=tracker.aeroStudy();
    body.reset();
    if (profileBeforeReset!=TrackerAirbusRigidBody::AeroStudy::Original)
        tracker.selectAeroStudy(profileBeforeReset);
    else if (test.name.contains("TailDropStudy"))
    {
        const auto surfaces=aircraft->geometry();
        for (int i=0;i<2;++i)
        {
            double angle=qEnvironmentVariable("FS_4GC_WING").toDouble();
            if (std::abs(angle)<=4) const_cast<AeroForceGenerator*>(surfaces[i])->incidenceStudyDeg=angle;
        }
    }
    setPose(body,condition,trim,origin,0,{},{test.beta,{test.pitchRate*radians,0,0}});
    if (!aircraft->configure(condition,std::max(0.,trim.throttlePercent+test.powerOffset)))
    {
        summary.row({name,"Failed","Initialisation rejected"});
        return;
    }
    auto base=solutionControls(reference.input.aircraft,trim);
    base.trim+=test.initialTrimOffset;
    const auto surfaces=aircraft->surfaces();
    const auto useNativeA320Pitch=[&] {
        if (test.trimTelemetry && reference.input.aircraft==Aircraft::A320)
            for (auto* surface:{surfaces.trimL,surfaces.trimR,surfaces.elevatorL,surfaces.elevatorR})
                tracker.hydraulics().clearDeflection(surface);
    };
    aircraft->applyControls(base,true);
    useNativeA320Pitch();
    if (test.inertiaScale!=1)
        body.setInertiaMatrix(body.inertiaMatrix()*test.inertiaScale);
    if (test.cgShift!=0)
        body.setCG(body.cg()+Vector3D(0,0,test.cgShift));
    if (test.initialAlpha)
    {
        const auto pitch=*test.initialAlpha+condition.flightPathDeg;
        const double alpha=*test.initialAlpha*radians;
        const auto right=std::sin(test.beta*radians)*condition.tasMps;
        const auto along=std::cos(test.beta*radians)*condition.tasMps;
        const Vector3D local(right,-std::sin(alpha)*along,-std::cos(alpha)*along);
        const auto attitude=origin.makeQOrientation()*MathSupport<double>::MakeQ(pitch,0,-test.bank);
        body.setOrientation(attitude);
        body.setVelocity(QVRotate(attitude,local));
    }
    else if (test.pitch || test.bank)
        body.setOrientation(origin.makeQOrientation()*MathSupport<double>::MakeQ(trim.pitchDeg+test.pitch,0,-test.bank));
    if (test.speedScale!=1)
        body.setVelocity(body.velocity()*test.speedScale);
    body.GSRigidBody::update(0);
    aircraft->step(0);
    Settings settings;
    settings.law=normal && !test.switchLaw ? Law::Normal : Law::Direct;
    settings.yaw=!test.yawOff;
    settings.coordination=(test.isolatedYaw || !test.yawOff) && !test.coordinationOff;
    settings.alpha=!test.alphaOff;
    if (test.protectionStudy>=0) settings.recovery=test.protectionStudy==1;
    settings.sustained=test.protectionStudy==2;
    settings.handover=test.protectionStudy==3;
    settings.automaticTrim=test.automaticTrim;
    settings.independentAilerons=test.independentAilerons;
    if (test.protectionsOff)
        settings.alpha=settings.bank=settings.load=settings.pitch=false;
    tracker.setFlightControlSettings(settings);
    tracker.thrustOptions=test.options;
    if (test.airStart) body.setVelocity(body.velocity()+QVRotate(origin.makeQOrientation(),test.wind));
    if (test.apTrace)
    {
        Atmosphere::Settings field;
        field.source=Atmosphere::Source::Manual;
        field.layerCount=1;
        field.layers[0]={0,test.delayedWind ? Vector3D{} : test.wind};
        if (test.thrustTrace && test.name=="Profile")
        {
            field.layerCount=2;
            field.layers[0]={condition.altitudeM-50,{2,0,0}};
            field.layers[1]={condition.altitudeM+70,{8,0,4}};
        }
        field.gust={test.gust,4.,4.,0.};
        field.turbulenceRms=test.turbulence;
        field.seed=test.windSeed;
        aircraft->testAtmosphere().field().configure(field,origin,0);
    }
    tracker.setSpoilerSchedulingActive(test.spoilers);
    tracker.spoilerController().rollEnabled=test.spoilers;
    tracker.spoilerController().speedbrake=test.speedbrake;
    if (test.record)
    {
        body.getFlightRecorder().reset();
        body.getFlightRecorder().recordInitialSample();
    }
    QString header=QStringLiteral("seconds,law,phase,flags,blend,raw_pitch,raw_roll,raw_yaw,"
        "nz_demand,nz_measured,nz_filtered,roll_demand_degps,bank_target_deg,yaw_demand_degps,"
        "pitch_deg,bank_deg,heading_deg,alpha_deg,beta_deg,q_degps,p_degps,r_degps,"
        "tas_mps,ias_proxy_mps,altitude_m,vertical_mps,gamma_deg,"
        "elevator_target_deg,left_aileron_target_deg,rudder_target_deg,elevator_actual_deg,"
        "left_aileron_actual_deg,right_aileron_actual_deg,rudder_actual_deg,stabiliser_deg,"
        "Fx_N,Fy_N,Fz_N,Mx_Nm,My_Nm,Mz_Nm,limiter_Nm,alpha_prot_deg,alpha_max_deg,vmax_kt,"
        "pitch_gain,roll_gain,yaw_gain,pitch_P,pitch_I,pitch_D,roll_P,roll_I,roll_feedforward,antiwindup,wow,"
        "mass_kg,dynamic_pressure_Pa,configuration,flap_deg,slat_deg,gear_extended,side_g,roll_inertia_kgm2,"
        "pitch_inertia_kgm2,yaw_inertia_kgm2,thrust_N,roll_spoilers_enabled");
    if (test.detailed)
    {
        header+=",processed_pitch,processed_roll,processed_yaw,solver_nz_g,controller_valid,"
            "remaining_elevator_deg,remaining_aileron_deg,remaining_rudder_deg,scheduler_roll,"
            "wing_roll_Nm,other_roll_Nm,alpha_threshold_crossed,"
            "pilot_roll_demand_degps,pilot_nz,protected_nz,bank_compensation,alpha_weight,"
            "position_axes,rate_axes,antiwindup_axes,pitch_priority,load_sample_valid,"
            "yaw_rate_term_deg,yaw_beta_term_deg,yaw_coordination_term_deg";
        for (std::size_t i=0;i<tracker.spoilerCount();++i)
            header+=QStringLiteral(",spoiler_%1_target_deg,spoiler_%1_actual_deg").arg(i+1);
    }
    if (test.trimTelemetry)
        header+=",auto_setting,auto_status,ths_target_L_deg,ths_target_R_deg,ths_actual_R_deg,"
                "auto_elevator_filtered_deg,auto_ths_rate_degps,auto_persistence_s,auto_nose_up_blocked,"
                "auto_travel_limit,terrain_clearance_m,elevator_actual_R_deg,cg_X_m,cg_Y_m,cg_Z_m";
    if (test.trimTelemetry)
        for (int i=1;i<=(reference.input.aircraft==Aircraft::A320 ? 2 : 4);++i)
            header+=QStringLiteral(",engine_%1_throttle_pct,engine_%1_N1_pct,engine_%1_N2_pct,engine_%1_thrust_N").arg(i);
    if (test.aileronTelemetry)
    {
        header+=",aileron_schedule_active,right_aileron_target_deg,left_schedule_limit_deg,right_schedule_limit_deg,"
                "left_weight,right_weight,left_saturated,right_saturated,virtual_aileron_command_deg";
        for (const auto name:{"li","lm","lo","ri","rm","ro"})
            header+=QStringLiteral(",%1_target_deg,%1_actual_deg,%1_rate_degps,%1_limit_deg,%1_weight,%1_roll_Nm,%1_force_N")
                .arg(QString::fromLatin1(name));
    }
    if (test.apTrace)
        header+=",ap_state,ap_active,ap_requested,ap_limited,manual_override,ap_reason,ref_pitch_deg,ref_bank_deg,"
                "ap_delta_g,ap_bank_deg,ap_blend";
    if (test.guidanceScript)
        header+=",lateral,vertical,armed,heading_true,track_true,gs_mps,alt_m,vs_mps,direction_deg,error_deg,"
                "target_alt_m,selected_vs_mps,vs_ref_mps,lat_limit,vert_limit,lat_reason,vert_reason";
    if (test.thrustTrace)
        header+=",at_mode,at_reason,cas_kt,mach,vls_kt,at_selected,at_target_kt,ref_kt,lever_pct,request_pct,effective_pct,"
                "accel_mps2,i_pp,frozen,high,low,bounded,available_N,kinetic_Jkg,potential_Jkg,power_Wkg,clearance_m,n3_pct";
    if (test.energyTrace)
        header+=",sensor_valid,alpha_valid,ap_q_ok,ap_tas_ok,sensor_q_Pa,energy_state,high_s,idle_s,relief_mps,vs_limited,filtered_kt,reversals,"
                "engine1_Mx,engine2_Mx,engine3_Mx,engine4_Mx,wing_Mx,tail_Mx,other_Mx,wing_lift_N,wing_drag_N,tail_y_N,"
                "wake_left_y,wake_right_y,prop_along_N,aero_along_N,N1_3,N1_4";
    if (test.robustTrace) header+=",anticipatory,releasing,roughness,filter_weight,feedback_weight";
    if (test.protectionStudy>=0)
        header+=",alpha_rate_degps,recovery_deg,before_limit_deg,down_remaining_deg,up_remaining_deg";
    if (settings.handover) header+=",unload_g,energy_eligible,contact_lock,extra_margin_kt,bounded_kt,damping";
    if (settings.sustained) header+=",unload_g,energy_eligible";
    // Deterministic prefix replay keeps controller, engine, weather and sensor caches intact.
    const bool replayBranch=ForceMeasurement::trace && settings.handover && qEnvironmentVariableIsSet("FS_4GB_MODE");
    const auto incoming=ForceMeasurement::comparison;
    const int variant=qEnvironmentVariableIntValue("FS_4GB_MODE");
    const double branchTime=qEnvironmentVariable("FS_4GB_AT","12").toDouble();
    const bool swapSensor=qEnvironmentVariableIsSet("FS_4GB_SWAP");
    ForceMeasurementTrace measurement;
    if (ForceMeasurement::trace) measurement.header(header,false);
    if (replayBranch) header+=",study,delta_I_deg";
    ValidationTable telemetry(raw,name,header.toLatin1().constData());
    double peakP=0,peakQ=0,peakR=0,peakBank=0,maxBeta=0,lastTime=0,peakNz=0,peakAlpha=0;

    if (test.detailed)
        peakAlpha=-std::numeric_limits<double>::infinity();
    double previousElevator=base.elevator, maxElevatorStep=0;
    struct RestoreComparison {
        ForceMeasurement::Feedback saved;
        ~RestoreComparison() { ForceMeasurement::comparison=saved; }
    } restoreComparison{incoming};
    unsigned flags=0, guards=0;
    const double dt=1.0/test.hz;
    QString status="Completed", detail;
    for (int frame=0;frame<=test.duration*test.hz;++frame)
    {
        const auto time=frame*dt;
        if (test.robustTrace && test.name.startsWith("Noise") && (frame==20*test.hz || frame==85*test.hz))
        {
            Atmosphere::Settings field;
            field.source=Atmosphere::Source::Manual;
            field.layerCount=1;
            field.seed=2026;
            const bool disturbed=frame==20*test.hz;
            field.turbulenceRms=disturbed ? .45 : 0;
            field.layers[0]={0,{0,0,disturbed && test.name=="NoiseLoss" ? -6. : 0.}};
            aircraft->testAtmosphere().field().configure(field,origin,0);
        }
        if (test.delayedWind && frame>=20*test.hz && frame<=25*test.hz)
        {
            Atmosphere::Settings field;
            field.source=Atmosphere::Source::Manual;
            field.layerCount=1;
            field.seed=test.windSeed;
            field.layers[0]={0,test.wind*((time-20.)/5.)};
            aircraft->testAtmosphere().field().configure(field,origin,0);
        }
        if (frame==2*test.hz)
        {
            if (test.flapIncrement)
                body.airFlapIncr(test.flapIncrement);
            if (test.powerStep)
                body.setPower(std::min(100.0,trim.throttlePercent+15));
            if (test.throttleStep)
                body.setPower(std::clamp(trim.throttlePercent+test.throttleStep,0.,100.));
        }
        if (test.gearCycle && (frame==2*test.hz || frame==24*test.hz))
            tracker.toggleLandingGear();
        if (test.switchLaw && normal && (frame==2*test.hz || frame==8*test.hz))
        {
            settings.law=settings.law==Law::Direct ? Law::Normal : Law::Direct;
            tracker.setFlightControlSettings(settings);
        }
        if (test.switchTrim && (frame==10*test.hz || frame==18*test.hz))
        {
            settings.automaticTrim=!settings.automaticTrim;
            tracker.setFlightControlSettings(settings);
        }
        const bool active=time>=2 && time<2+test.pulse;
        Axes input=active ? test.input : Axes{};
        switch (test.exercise)
        {
        case FBWExercise::Reversal:
            if (active && time>=2+test.pulse/2)
                input.roll=-input.roll;
            break;
        case FBWExercise::AftRamp:
            input.pitch*=std::clamp((time-2)/6.,0.,1.);
            break;
        case FBWExercise::ForwardRecovery:
            if (time>=6 && time<11) input.pitch=-.6;
            break;
        case FBWExercise::IdleDeceleration:
            if (frame==2*test.hz) body.setPower(0);
            if (time>=15 && time<21) input.pitch=-.45;
            if (frame==18*test.hz) body.setPower(std::min(100.0,trim.throttlePercent+20));
            break;
        case FBWExercise::ManualTrim:
            if (test.trimTelemetry)
            {
                const int direction=time>=3 && time<3.5 ? 1 : (time>=9 && time<9.5 ? -1 : 0);
                FlightCalibrationAccess::requestManualTrim(tracker,direction,dt);
            }
            else if (frame==3*test.hz || frame==9*test.hz)
            {
                const auto selected=static_cast<float>(base.trim+(frame==3*test.hz ? .5 : 0.));
                tracker.hydraulics().setDeflection(surfaces.trimL,selected,0);
                tracker.hydraulics().setDeflection(surfaces.trimR,selected,0);
            }
            break;
        case FBWExercise::Pulse:
            break;
        }
        auto processed=input;
        if (test.mouse)
        {
            const auto mouseProfile=reference.input.aircraft==Aircraft::A320 ?
                MouseJoystickProfile::A320 : MouseJoystickProfile::A380;
            const auto mapped=MouseJoystickSettings::defaultsFor(mouseProfile).map({input.roll,input.pitch});
            processed.pitch=mapped.pitch;
            processed.roll=mapped.roll;
        }
        if (test.apTrace)
        {
            if ((test.engage && frame==test.hz) || (test.cycle && frame==8*test.hz))
                tracker.requestAutopilot();
            if (test.cycle && (frame==5*test.hz || frame==12*test.hz))
                tracker.disconnectAutopilot("Explicit disconnect");
            if (test.lawLoss && frame==5*test.hz)
            {
                settings.law=Law::Direct;
                tracker.setFlightControlSettings(settings);
            }
            if (test.manualTrim && frame==5*test.hz)
                FlightCalibrationAccess::requestManualTrim(tracker,1,dt);
            // External test disturbance only. Guidance never writes body state.
            if (frame==4*test.hz && test.disturbance.Magnitude()>0)
            {
                const auto rates=body.angularVelocity()+test.disturbance*radians;
                body.setAngularVelocity(rates.x,rates.y,rates.z);
            }
        }
        // Explicit scripted pilot branches, separate from hands-off cases.
        if (test.name.startsWith("TailPilot"))
        {
            const double start=test.name=="TailPilotEarly" ? 19. : 70.;
            if (time>=start && time<start+2) input.pitch=processed.pitch=-1.;
        }
        if (test.name.startsWith("TailDropStick") && time>=62 && time<64)
            input.pitch=processed.pitch=test.name.endsWith("Aft") ? 1. : -1.;
        if (test.name=="TailTrim" && time>=70 && time<72)
            FlightCalibrationAccess::requestManualTrim(tracker,1,dt);
        if (test.guidanceScript && test.name.startsWith("Takeover"))
        {
            processed.roll=time<4 ? .002 : time<8 ? .04 : time<9 ? .22 : 0;
            input.roll=processed.roll;
        }
        if (replayBranch && frame==std::lround(branchTime*test.hz))
        {
            auto config=tracker.flightControlSettings();
            config.study=static_cast<RecoveryStudy>(std::clamp(variant,0,11));
            tracker.setFlightControlSettings(config);
            if (swapSensor)
                ForceMeasurement::comparison=incoming==ForceMeasurement::Feedback::Legacy ?
                    ForceMeasurement::Feedback::LeafMean : ForceMeasurement::Feedback::Legacy;
        }
        if (test.guidanceScript && frame%test.hz==0)
            test.guidanceScript(tracker,time);
        tracker.setFlightControlPilot({input,processed,{}});
        const auto law=tracker.flightControlSettings().law==Law::Normal;
        if (!law && !(normal && test.switchLaw && frame>=8*test.hz))
        {
            aircraft->applyControls({base.trim,base.elevator-processed.pitch*p.elevatorTravel,
                base.aileron+processed.roll*p.aileronTravel,base.rudder+processed.yaw*p.rudderTravel},false);
            useNativeA320Pitch();
        }
        const auto started=test.stepTimes ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
        if (ForceMeasurement::trace) measurement.before(tracker);
        aircraft->step(frame ? dt : 0);
        if (test.stepTimes && frame>2*test.hz)
        {
            const double us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-started).count();
            test.stepTimes->row({name,decimal(time),decimal(us)});
        }
        const auto& s=aircraft->snapshot();
        if (!finite(s.total.force) || !finite(s.total.moment) || !finite(body.getEuler()) ||
            !finite(body.angularVelocity()) || !std::isfinite(s.tas) || !std::isfinite(s.altitude))
        {
            status="Numerically failed"; detail="Nonfinite state"; break;
        }
        if (s.altitude<=30 || load(s,ForceGroup::Ground).wrench.force.Magnitude()>1 ||
            s.tas<10 || s.mach>=1 || s.altitude>20000)
        {
            status="Terminated";
            detail=!test.detailed ? "Existing airspeed, Mach, altitude or contact guard" :
                s.altitude<=30 ? "30 m ground clearance guard" :
                load(s,ForceGroup::Ground).wrench.force.Magnitude()>1 ? "Ground contact" :
                s.tas<10 ? "Minimum speed guard" : s.mach>=1 ? "Mach guard" : "Altitude guard";
            ++guards;
            break;
        }
        const auto& d=tracker.flightControlDiagnostic();
        const auto& m=tracker.flightControlMeasurements();
        const auto rate=body.angularVelocity();
        const double q=RadiansToDegrees(rate.x), roll=RadiansToDegrees(-rate.z), yaw=RadiansToDegrees(-rate.y);
        const double nz=law && m.valid ? m.nz : -(load(s,ForceGroup::Gravity).wrench.force.y-s.total.force.y)/(body.getMass()*9.80665);
        peakP=std::max(peakP,std::abs(roll));
        peakQ=std::max(peakQ,std::abs(q));
        peakR=std::max(peakR,std::abs(yaw));
        peakBank=std::max(peakBank,std::abs(s.attitudeDeg.y));
        maxBeta=std::max(maxBeta,std::abs(s.sideslip));
        peakNz=std::max(peakNz,nz);
        peakAlpha=std::max(peakAlpha,s.aoa);
        flags|=d.flags;
        lastTime=time;
        const auto elevator=surfaces.elevatorL->getDeflection();
        maxElevatorStep=std::max(maxElevatorStep,std::abs(elevator-previousElevator));
        previousElevator=elevator;
        if (test.record && frame) aircraft->record(dt);
        if (test.guidanceScript && !test.tickTrace && frame%(test.hz/10) && frame>4*test.hz && !test.stepTimes) continue;
        if (!test.apTrace && frame%(test.hz/20) && !(test.detailed && frame<=3)) continue;
        QStringList row{decimal(time),law ? "Normal" : "Direct",QString::number(int(d.phase)),QString::number(d.flags)};
        const auto nativePitch=test.trimTelemetry ? body.flightControlDeflections() : std::nullopt;
        numbers(row,{d.blend,input.pitch,input.roll,input.yaw,d.nzDemand,nz,d.nzFiltered,d.rollDemand,d.bankTarget,d.yawDemand,
            s.attitudeDeg.x,s.attitudeDeg.y,s.attitudeDeg.z,s.aoa,s.sideslip,q,roll,yaw,s.tas,s.ias,s.altitude,
            s.verticalSpeedMps,s.flightPathDeg,nativePitch ? nativePitch->commanded.pitch :
                tracker.hydraulics().getDeflection(surfaces.elevatorL),
            tracker.hydraulics().getDeflection(surfaces.aileronL),tracker.hydraulics().getDeflection(surfaces.rudder),
            elevator,surfaces.aileronL->getDeflection(),surfaces.aileronR->getDeflection(),surfaces.rudder->getDeflection(),
            surfaces.trimL->getDeflection()});
        vectorFields(row,s.total.force);
        vectorFields(row,s.total.moment);
        numbers(row,{s.integrationAdjustment.moment.Magnitude(),m.alphaProt,m.alphaMax,m.vmax,d.pitchScale,d.rollScale,d.yawScale,
            d.proportional.pitch,d.integral.pitch,d.damping.pitch,d.proportional.roll,d.integral.roll,d.damping.roll,
            d.antiWindup ? 1. : 0.,d.wow ? 1. : 0.,s.mass,s.dynamicPressure,
            double(s.flapConfiguration),s.flap.value_or(0),s.slat.value_or(0),s.gearExtension,m.lateralG,
            m.rollInertia,m.pitchInertia,m.yawInertia,propulsion(s).Magnitude(),test.spoilers ? 1. : 0.});
        if (test.detailed)
        {
            const auto solverNz=(s.total.force.y-load(s,ForceGroup::Gravity).wrench.force.y)/(body.getMass()*9.80665);
            const auto wingRoll=-load(s,ForceGroup::LeftWing).wrench.moment.z-load(s,ForceGroup::RightWing).wrench.moment.z;
            numbers(row,{processed.pitch,processed.roll,processed.yaw,solverNz,m.valid ? 1. : 0.,
                p.elevatorTravel-std::abs(elevator),p.aileronTravel-std::abs(surfaces.aileronL->getDeflection()),
                p.rudderTravel-std::abs(surfaces.rudder->getDeflection()),tracker.spoilerController().rollDemand(),
                wingRoll,-s.total.moment.z-wingRoll,m.envelope && s.aoa>=m.alphaProt ? 1. : 0.,
                d.pilotRollDemand,d.requestedNz,d.protectedNz,d.bankCompensation,d.alphaWeight,double(d.positionAxes),
                double(d.rateAxes),double(d.antiWindupAxes),double(d.pitchPriority),d.loadMeasured ? 1. : 0.,
                d.yawRateTerm,d.yawBetaTerm,d.yawCoordinationTerm});
            for (std::size_t i=0;i<tracker.spoilerCount();++i)
                numbers(row,{tracker.spoilerTarget(i),tracker.spoilerAngle(i)});
        }
        if (test.trimTelemetry)
        {
            const auto& a=tracker.automaticTrimDiagnostic();
            row<<QString::number(settings.automaticTrim)<<QString::fromLatin1(AirbusAutoTrim::statusName(a.status));
            numbers(row,{a.targetL,a.targetR,surfaces.trimR->getDeflection(),a.filtered,a.rate,a.persistence,
                a.noseUpBlocked ? 1. : 0.,a.atLimit ? 1. : 0.,a.clearance,surfaces.elevatorR->getDeflection()});
            vectorFields(row,s.cg);
            for (const auto& engine:aircraft->engines())
                numbers(row,{engine.throttle,engine.n1.value_or(0),engine.n2.value_or(0),engine.thrust});
        }
        if (test.aileronTelemetry)
        {
            auto& a380=static_cast<BAAirbus380JSONRigidBody&>(tracker);
            const auto scheduled=a380.aileronScheduleLimits();
            const double left=tracker.hydraulics().getDeflection(surfaces.aileronL);
            const double right=tracker.hydraulics().getDeflection(surfaces.aileronR);
            const double virtualDemand=d.command.roll;
            const double magnitude=std::abs(virtualDemand);
            numbers(row,{double(a380.aileronScheduleActive()),right,scheduled.left,scheduled.right,
                magnitude>1.e-6 ? std::abs(left)/magnitude : 0.,magnitude>1.e-6 ? std::abs(right)/magnitude : 0.,
                double(std::abs(left)>=scheduled.left-1.e-5),double(std::abs(right)>=scheduled.right-1.e-5),virtualDemand});
            const auto independent=a380.aileronStates();
            for (std::size_t i=0;i<independent.size();++i)
            {
                const auto& control=independent[i];
                Vector3D force;
                double moment=0;
                const auto& panels=a380.aileron(i)->panels();
                for (const auto& sample:aircraft->sections())
                    if (std::find(panels.begin(),panels.end(),sample.panel)!=panels.end())
                    {
                        force+=sample.force;
                        moment-=sample.armMoment.z+sample.intrinsic.z;
                    }
                numbers(row,{control.target,control.actual,control.rate,control.limit,control.weight,moment,force.Magnitude()});
            }
        }
        if (test.apTrace)
        {
            const auto& ap=tracker.autopilot();
            row<<ap.status()<<QString::number(int(ap.active()))<<QString::number(int(ap.requested()))
               <<QString::number(int(ap.limited))<<QString::number(int(ap.overrideByPilot))<<ap.reason;
            numbers(row,{ap.reference.pitch,ap.reference.bank,ap.demand.deltaNz,ap.demand.bankTarget,ap.blend});
        }
        if (test.guidanceScript)
        {
            const auto& g=tracker.autopilot().path;
            row<<g.lateralLabel()<<g.verticalLabel()<<QString::number(int(g.armed));
            numbers(row,{g.nav.heading,g.nav.track,g.nav.groundSpeed,g.nav.altitude,g.nav.climb,g.direction,g.error,
                         g.altitude,g.speed,g.speedReference,double(g.lateralLimit),double(g.verticalLimit)});
            row<<g.lateralReason<<g.verticalReason;
        }
        if (test.thrustTrace)
        {
            const auto& a=tracker.autothrust();
            const auto& m=tracker.thrustSample();
            const auto v=body.velocity().Magnitude();
            row<<a.label()<<a.reason;
            numbers(row,{m.cas,m.mach,m.vls,a.selected,a.target,a.reference,
                a.active()?a.pilot:tracker.getPower(0),a.request,tracker.getPower(0),a.acceleration,a.integral,
                double(a.frozen),double(a.high),double(a.low),double(a.constrained),m.available,
                .5*v*v,9.80665*body.Height(),a.power,m.clearance,tracker.thrustEngine(0).n3});
        }
        if (test.energyTrace)
        {
            const auto& a=tracker.autothrust();
            const auto& l=load(s,ForceGroup::LeftWing);
            const auto& r=load(s,ForceGroup::RightWing);
            const auto& lt=load(s,ForceGroup::LeftTail);
            const auto& rt=load(s,ForceGroup::RightTail);
            const double wing=l.wrench.moment.x+r.wrench.moment.x;
            const double tail=lt.wrench.moment.x+rt.wrench.moment.x;
            numbers(row,{double(m.valid),double(m.alphaEnvelope),double(m.qbar>=1800),double(m.tas>=38),m.qbar,
                double(a.energy),a.maxSeconds,a.idleSeconds,a.relief,double(tracker.autopilot().path.energyLimited),
                a.filteredCas,double(a.reversals)});
            double engines=0;
            Vector3D thrust{};
            for (const auto& e:s.calibrationEngineWrenches)
            {
                engines+=e.moment.x;
                thrust+=e.force;
                row<<decimal(e.moment.x);
            }
            const auto along=pathAlong(s);
            numbers(row,{wing,tail,s.total.moment.x-wing-tail-engines,l.lift+r.lift,l.drag+r.drag,
                lt.wrench.force.y+rt.wrench.force.y,lt.wakeSum.y/std::max(.001,lt.area),rt.wakeSum.y/std::max(.001,rt.area),
                thrust*along,(s.total.force-thrust-load(s,ForceGroup::Gravity).wrench.force)*along});
            for (int i=2;i<4;++i) row<<(test.independentAilerons ? decimal(tracker.thrustEngine(i).n1) : QString());
        }
        if (test.robustTrace)
        {
            const auto& a=tracker.autothrust();
            numbers(row,{double(a.anticipatory),double(a.releasing),a.roughness,a.turbulenceWeight,a.feedbackWeight});
        }
        if (test.protectionStudy>=0)
            numbers(row,{d.alphaRate,d.recovery,d.normalElevatorDemand,p.elevatorTravel-elevator,p.elevatorTravel+elevator});
        if (test.protectionStudy==3) {
            const auto& at=tracker.autothrust();
            numbers(row,{d.unload,double(d.energyEligible),double(d.contactLock),at.extraMargin,at.envelopeTarget,at.damping});
        }
        if (test.protectionStudy==2) numbers(row,{d.unload,double(d.energyEligible)});
        if (ForceMeasurement::trace) measurement.append(row,tracker,nullptr);
        if (replayBranch) numbers(row,{double(tracker.flightControlSettings().study),d.integralCorrection});
        telemetry.row(row);
    }
    telemetry.finish();
    QString fixture;
    if (test.record)
    {
        const auto path=raw.filePath(name+".bin");
        fixture="Native fixture save or read-back failed";
        if (ReplayLibrary::save(body,path,QStringLiteral("LXGB")))
        {
            auto destination=create(reference.input.aircraft);
            auto& reader=destination->body().getFlightRecorder();
            const auto info=DataRecorder::inspect(path);
            if (info && reader.accepts(*info) && reader.load(path.toStdString()) && reader.seek(info->duration))
            {
                const auto expected=body.getFlightRecorder().worldPositionAt(info->duration);
                const auto actual=reader.worldPositionAt(info->duration);
                if (expected && actual && (*expected-*actual).Magnitude()<1e-6)
                {
                    fixture="Native fixture saved and verified";
                    if (test.trimTelemetry || test.aileronTelemetry)
                    {
                        auto& replay=spoilerAirframe(*destination);
                        replay.setFlightControlSettings(settings);
                        replay.setState(JSONRigidBody::STATE::PLAYBACK);
                        auto& source=body.getFlightRecorder();
                        const auto recorded=destination->surfaces();
                        for (const auto t:{0.,info->duration*.5,info->duration,info->duration*.25})
                        {
                            const bool sought=source.seek(t) && replay.seekPlayback(t,true);
                            replay.onBeforeUpdate(dt);
                            bool anglesMatch=true;
                            if (test.aileronTelemetry)
                            {
                                auto& original=static_cast<BAAirbus380JSONRigidBody&>(tracker);
                                auto& reopened=static_cast<BAAirbus380JSONRigidBody&>(replay);
                                for (std::size_t i=0;i<6;++i)
                                    anglesMatch &= original.aileron(i)->getDeflection()==reopened.aileron(i)->getDeflection();
                                anglesMatch &= info->version>=7 && reopened.aileronStates()[0].independentRecording;
                            }
                            if (!sought || replay.autothrust().requested() || replay.autopilot().requested() || replay.automaticTrimDiagnostic().status!=AirbusAutoTrim::Status::Replay ||
                                recorded.trimL->getDeflection()!=surfaces.trimL->getDeflection() ||
                                recorded.trimR->getDeflection()!=surfaces.trimR->getDeflection() ||
                                recorded.elevatorL->getDeflection()!=surfaces.elevatorL->getDeflection() ||
                                recorded.elevatorR->getDeflection()!=surfaces.elevatorR->getDeflection() ||
                                !anglesMatch || (test.aileronTelemetry &&
                                    (recorded.aileronL->getDeflection()!=surfaces.aileronL->getDeflection() ||
                                     recorded.aileronR->getDeflection()!=surfaces.aileronR->getDeflection() ||
                                     static_cast<BAAirbus380JSONRigidBody&>(replay).aileronScheduleActive())))
                                fixture="Native control-surface read-back failed";
                        }
                    }
                }
            }
        }
    }
    QStringList row{name,status,detail};
    numbers(row,{lastTime,peakP,peakQ,peakR,peakBank,maxBeta,peakNz,peakAlpha,maxElevatorStep,double(flags),double(guards)});
    if (test.detailed) row<<fixture;
    summary.row(row);
}

void flightControlParameters(const QDir& folder)
{
    ValidationTable table(folder,"FlightControlParameters",
        "aircraft,reference_mass_kg,pitch_inertia_kgm2,roll_inertia_kgm2,yaw_inertia_kgm2,max_roll_rate_degps,"
        "bank_hold_deg,bank_max_deg,nose_up_deg,nose_down_deg,pitch_P,pitch_I,pitch_D,roll_P,roll_I,"
         "clean_roll_feedforward,flap_roll_feedforward,yaw_D,elevator_deg,aileron_deg,rudder_deg,slew_degps,"
        "approach_yaw_rate_scale,approach_beta_scale,approach_coordination_scale");
    for (const auto& p:{&AirbusFBW::a320,&AirbusFBW::a380})
    {
        QStringList row{p==&AirbusFBW::a320 ? "A320" : "A380"};
        numbers(row,{p->mass,p->pitchInertia,p->rollInertia,p->yawInertia,p->rollRate,p->bankHold,
            p->bankLimit,p->noseUp,p->noseDown,p->pitchP,p->pitchI,p->pitchD,p->rollP,p->rollI,
            p->rollDampingClean,p->rollDampingFlap,p->yawD,p->elevatorTravel,p->aileronTravel,p->rudderTravel,p->surfaceRate,
            p->approachYawRateScale,p->approachBetaScale,p->approachCoordinationScale});
        table.row(row);
    }
    table.finish();
}

void measureFlightControlCost(const QDir& folder)
{
    using namespace AirbusFBW;
    ValidationTable table(folder,"ControllerPerformance","aircraft,case,mean_us,median_us,p95_us,max_us,samples,checksum");
    constexpr int batches=200, batchSize=1000;
    for (const auto& p:{&AirbusFBW::a320,&AirbusFBW::a380})
        for (const bool readDiagnostics:{false,true})
        {
            const Settings settings{Law::Normal};
            State s;
            s.valid=true; s.tas=150; s.cas=260; s.qbar=9000; s.mass=p->mass;
            s.rollInertia=p->rollInertia; s.pitchInertia=p->pitchInertia; s.yawInertia=p->yawInertia;
            Computer controller;
            Pilot input;
            std::vector<double> samples;
            samples.reserve(batches);
            double checksum=0,sum=0;
            for (int sample=0;sample<batches;++sample)
            {
                const auto begin=std::chrono::steady_clock::now();
                for (int i=0;i<batchSize;++i)
                {
                    s.nz=1+.22*(i%41-20)/20;
                    input.processed.roll=.25*(i%37-18)/18;
                    const auto command=controller.update(1./60,input,s,*p,settings);
                    s.actual=command;
                    checksum+=command.roll+command.pitch;
                    if (readDiagnostics)
                        checksum+=controller.diagnostics().nzDemand+controller.diagnostics().flags;
                }
                const auto elapsed=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-begin).count()/batchSize;
                samples.push_back(elapsed);
                sum+=elapsed;
            }
            std::sort(samples.begin(),samples.end());
            QStringList row{p==&AirbusFBW::a320 ? "A320" : "A380",readDiagnostics ? "Read measured controller state" : "Controller only"};
            numbers(row,{sum/batches,samples[batches/2],samples[batches*95/100],samples.back(),double(batches*batchSize),checksum});
            table.row(row);
        }
    table.finish();
}
void fixedFBWAuthority(const ValidationCase& reference,const Result& result,ValidationTable& table)
{
    if (!result.sample || !result.trim.converged) return;
    auto aircraft=create(reference.input.aircraft);
    if (!aircraft || !aircraft->ready()) return;
    const auto type=reference.input.aircraft;
    auto& tracker=spoilerAirframe(*aircraft);
    Evaluation eval(type,*aircraft);
    const auto& c=result.condition;
    const auto& point=result.sample->point;
    const auto base=solutionControls(type,point);
    const auto& schedule=type==Aircraft::A380 ? AirbusSpoilers::a380Schedule : AirbusSpoilers::a320Schedule;
    const auto travel=tracker.flightControlParameters().aileronTravel;
    for (const double rate:{-15.,0.,15.})
    {
        const Perturbation perturbation{0,{0,0,-rate*radians}};
        const auto neutral=eval.sample(c,point,base,perturbation,true);
        if (!neutral) continue;
        const auto rollOf=[](const auto& sample) {return -sample.loads.total.moment.z;};
        for (const auto demand:{-1.,-.5,-.25,.25,.5,1.})
        {
            auto controls=base;
            controls.aileron=demand*travel;
            setSpoilerTest(*aircraft,AirbusSpoilers::Mode::Speedbrake,0);
            const auto aileron=eval.sample(c,point,controls,perturbation,true);
            if (!aileron) continue;
            AirbusSpoilers::Controller allocation(schedule);
            allocation.setRollDemand(demand);
            const auto sound=AirProperties::SpeedOfSound(c.altitudeM,0);
            const auto ias=AirProperties::Airspeed(c.tasMps/knot,c.altitudeM,0);
            const auto fractions=allocation.update({{},c.tasMps/knot,ias,c.tasMps/sound,
                point.throttlePercent/100.,c.configuration==4,c.configuration==5},1./60);
            for (std::size_t g=0;g<tracker.spoilerCount();++g)
                FlightCalibrationAccess::setSpoilerTest(tracker,g,fractions[g],true);
            const auto combined=eval.sample(c,point,controls,perturbation,true);
            if (combined)
            {
                QStringList row{reference.id};
                numbers(row,{c.massKg,c.tasMps,combined->loads.dynamicPressure,c.flapDeg,c.slatDeg,
                    rate,demand,controls.aileron,rollOf(*neutral),rollOf(*aileron)-rollOf(*neutral),
                    rollOf(*combined)-rollOf(*aileron),rollOf(*combined),aircraft->inertia().z});
                table.row(row);
            }
            setSpoilerTest(*aircraft,AirbusSpoilers::Mode::Speedbrake,0);
        }
    }
}

std::optional<FlightEnvelope::Reading> auditFBWAlpha(const ValidationCase& reference,
    const Result& result,ValidationTable& table)
{
    if (!result.sample || !result.trim.converged) return {};
    auto aircraft=create(reference.input.aircraft);
    if (!aircraft || !aircraft->ready()) return {};
    aircraft->captureSections(true);
    Evaluation eval(reference.input.aircraft,*aircraft);
    const auto& c=result.condition;
    const auto& point=result.sample->point;
    const auto sound=AirProperties::SpeedOfSound(c.altitudeM,0);
    const auto& config=profile(reference.input.aircraft).configurations[c.configuration];
    const FlightEnvelope::State state{c.massKg,c.tasMps/sound,AirProperties::Pressure(c.altitudeM),
        AirProperties::Density(c.altitudeM),sound,point.aoaDeg,config.lever,c.configuration,
        c.flapDeg,c.slatDeg,c.gearDown,true,false};
    const auto envelope=reference.input.aircraft==Aircraft::A380 ?
        A380FlightEnvelope::calculate(state) : A320FlightEnvelope::calculate(state);
    if (!envelope) return {};
    double bestLift=-1, bestAlpha=0, minSection=0,maxSection=0;
    const auto controls=solutionControls(reference.input.aircraft,point);
    for (int halfDegrees=-8;halfDegrees<=52;++halfDegrees)
    {
        auto probe=point;
        probe.aoaDeg=halfDegrees*.5;
        probe.pitchDeg=probe.aoaDeg+c.flightPathDeg;
        const auto sample=eval.sample(c,probe,controls,{},true);
        if (!sample || sample->cl<=bestLift) continue;
        bestLift=sample->cl;
        bestAlpha=probe.aoaDeg;
        minSection=std::numeric_limits<double>::infinity();
        maxSection=-minSection;
        for (const auto& section : aircraft->sections())
            if (section.group==ForceGroup::LeftWing || section.group==ForceGroup::RightWing)
            {
                minSection=std::min(minSection,section.aoa);
                maxSection=std::max(maxSection,section.aoa);
            }
    }
    QStringList row{reference.id};
    numbers(row,{c.altitudeM,c.massKg,state.mach,c.flapDeg,c.slatDeg,point.aoaDeg,
        envelope->alphaProtDeg,envelope->alphaMaxDeg,bestAlpha,bestLift,minSection,maxSection});
    table.row(row);
    return envelope;
}

void runFBWRefinement(const QDir& output,const QDir& raw)
{
    ValidationTable summary(output,"TestManifest","test,status,detail,seconds,peak_roll_rate_degps,"
        "peak_pitch_rate_degps,peak_yaw_rate_degps,peak_bank_deg,peak_abs_beta_deg,peak_nz_g,peak_alpha_deg,"
        "max_actual_elevator_step_deg,flags,guard_count,native_fixture");
    ValidationTable moments(output,"ControlMomentBreakdown","reference,mass_kg,tas_mps,q_Pa,flaps_deg,slats_deg,"
        "body_roll_rate_degps,scheduler_demand,aileron_deg,baseline_roll_Nm,increment_aileron_Nm,"
        "increment_spoiler_at_fixed_aileron_Nm,combined_roll_Nm,roll_inertia_kgm2");
    ValidationTable thresholds(output,"AlphaThresholdAudit","reference,altitude_m,mass_kg,mach,flap_deg,slat_deg,trim_body_alpha_deg,"
        "alpha_prot_body_deg,alpha_max_body_deg,sampled_peak_body_deg,sampled_peak_CL,wing_section_alpha_min_deg,wing_section_alpha_max_deg");
    for (const auto type : {Aircraft::A320,Aircraft::A380})
    {
        const auto refs=lateralReferences(type);
        for (std::size_t i=0;i<refs.size();++i)
        {
            const auto& reference=refs[i];
            const auto result=run(reference.input,true,false);
            auto execute=[&](FBWTest test,const ValidationCase& ref,const Result& equilibrium) {
                test.detailed=true;
                flyFBWTest(raw,summary,ref,equilibrium,test,true);
            };
            const auto nominal=[&](FBWTest test){execute(test,reference,result);};
            fixedFBWAuthority(reference,result,moments);
            const auto envelope=auditFBWAlpha(reference,result,thresholds);
            for (const int direction:{-1,1})
            {
                for (const int percent:{0,10,25,50,75,100})
                {
                    if (!percent && direction<0) continue;
                    for (bool pitch:{false,true})
                    {
                        const auto input=direction*percent/100.;
                        const AirbusFBW::Axes axes=pitch ? AirbusFBW::Axes{input,0,0} : AirbusFBW::Axes{0,input,0};
                        FBWTest test{QStringLiteral("Mouse%1_%2").arg(pitch ? "Pitch" : "Roll").arg(direction*percent),axes,3,11};
                        test.mouse=true;
                        test.spoilers=!pitch;
                        nominal(test);
                    }
                }
                for (const bool assist:{false,true})
                {
                    FBWTest roll{QStringLiteral("SustainedRoll_%1_%2").arg(direction).arg(assist),{0,double(direction),0},6,15};
                    roll.spoilers=assist;
                    nominal(roll);
                    if (assist && i<4)
                    {
                        roll.name=QStringLiteral("CombinedSpeedbrake_%1").arg(direction);
                        roll.speedbrake=.35;
                        nominal(roll);
                    }
                }
            }
            FBWTest reversal{"RollReversal",{0,1,0},8,19};
            reversal.exercise=FBWExercise::Reversal;
            reversal.spoilers=true;
            reversal.record=i==2 || i==3;
            nominal(reversal);
            FBWTest trim{"ManualTrimInteraction",{},0,18};
            trim.exercise=FBWExercise::ManualTrim;
            nominal(trim);
            if (i>=4 || !envelope) continue;
            for (int yawMode=0;yawMode<4;++yawMode)
                for (int direction:{-1,1})
                {
                    FBWTest yaw{QStringLiteral("YawIsolation_%1_%2").arg(yawMode).arg(direction),{},0,25,0,direction*4.};
                    yaw.yawOff=!(yawMode&1);
                    yaw.coordinationOff=!(yawMode&2);
                    yaw.isolatedYaw=true;
                    nominal(yaw);
                    yaw.name=QStringLiteral("BankedYawIsolation_%1_%2").arg(yawMode).arg(direction);
                    yaw.bank=direction*25.;
                    nominal(yaw);
                }
            auto high=reference;
            high.id+="_CLEARANCE";
            // Cruise already provides ample clearance. Approach uses the
            // same IAS proxy and configuration at a separately re-trimmed altitude.
            high.input.altitudeFt=std::max(6500.,high.input.altitudeFt);
            const auto elevated=run(high.input,true,false);
            const auto highEnvelope=auditFBWAlpha(high,elevated,thresholds);
            for (const auto bank:{-75.,-67.,-45.,-33.,-20.,0.,20.,33.,45.,67.,75.})
            {
                FBWTest capture{QStringLiteral("BankCapture_%1").arg(bank),{},0,28,bank};
                capture.spoilers=true;
                execute(capture,high,elevated);
            }
            if (highEnvelope && highEnvelope->alphaMaxDeg > highEnvelope->alphaProtDeg)
                for (const bool alpha:{false,true})
                {
                    const auto suffix=alpha ? "_On" : "_Off";
                    for (int variant=0;variant<8;++variant)
                    {
                        static const char* names[]{"AlphaAftRamp","AlphaSustained","AlphaNearThreshold",
                            "AlphaBeyondThreshold","AlphaForwardRecovery","AlphaBankPriority","LowEnergyRecovery","AlphaAboveMax"};
                        FBWTest test{QString::fromLatin1(names[variant])+suffix,{.95,0,0},11,29};
                        test.alphaOff=!alpha;
                        test.spoilers=true;
                        if (variant==0) test.exercise=FBWExercise::AftRamp;
                        if (variant>=2 && variant<=5)
                            test.initialAlpha=highEnvelope->alphaProtDeg+(variant==2 ? -.4 : 1.0);
                        if (variant==4) test.exercise=FBWExercise::ForwardRecovery;
                        if (variant==5) { test.bank=60; test.input.roll=.7; }
                        if (variant==6)
                        {
                            test.exercise=FBWExercise::IdleDeceleration;
                            test.duration=33;
                            test.initialAlpha=highEnvelope->alphaProtDeg-.5;
                            test.speedScale=.78;
                            test.input.pitch=.35;
                        }
                        if (variant==7)
                            test.initialAlpha=highEnvelope->alphaMaxDeg+.4;
                        test.record=alpha && variant==4 && i==3;
                        execute(test,high,elevated);
                    }
                }
            if (i==0 && type==Aircraft::A380)
                nominal({"ForcedLoadDisturbance",{1,0,0},4,18,0,0,8,1.02});
        }
    }
    summary.finish();
    moments.finish();
    thresholds.finish();
}
}

int FlightCalibration::runAirbusFlightControlBatch(const QString& directory,bool refinement)
{
    try
    {
        const QDir output(directory);
        if (!QDir().mkpath(output.filePath("Telemetry"))) return 2;
        const QDir raw(output.filePath("Telemetry"));
        flightControlParameters(output);
        measureFlightControlCost(output);
        if (refinement)
        {
            runFBWRefinement(output,raw);
            return 0;
        }
        ValidationTable summary(output,"TestManifest","test,status,detail,seconds,peak_roll_rate_degps,"
            "peak_pitch_rate_degps,peak_yaw_rate_degps,peak_bank_deg,peak_abs_beta_deg,peak_nz_g,peak_alpha_deg,"
            "max_actual_elevator_step_deg,flags,guard_count");
        for (const auto type : {Aircraft::A320,Aircraft::A380})
        {
            const auto cases=lateralReferences(type);
            for (std::size_t i=0;i<cases.size();++i)
            {
                const auto& reference=cases[i];
                const auto result=run(reference.input,true,false);
                const bool cruise=reference.input.test==A320TrimCase::Cruise;
                if (i>=4)
                {
                    for (const bool normal:{false,true})
                        for (const auto& test:std::array{FBWTest{"Undisturbed",{},0,45},
                            FBWTest{"Pitch25",{.25,0,0},2,18},FBWTest{"Roll50",{0,.5,0},3,18}})
                            flyFBWTest(raw,summary,reference,result,test,normal);
                    continue;
                }
                std::vector<FBWTest> tests{
                    {"Undisturbed",{},0,cruise ? 180. : 60.},
                    {"Bank20",{},0,22,20},
                    {"Bank20NoCoordination",{},0,22,20,0,0,1,60,false,false,false,1,0,true}, {"Bank45",{},0,22,45}, {"Bank70",{0,1,0},4,20,70},
                    {"Sideslip",{},0,25,0,4}, {"YawDamperOff",{},0,25,0,4,0,1,60,true},
                    {"YawPulse",{0,0,.5},1,20}, {"YawPulseLeft",{0,0,-.5},1,20},
                    {"AlphaLowSpeed",{.75,0,0},2,15,0,0,4,.92},
                    {"NoseDown",{},0,15,0,0,-8},
                    {"AcceleratedAlpha",{1,0,0},4,18,0,0,8,1.02},
                    {"AcceleratedAlphaNoProtection",{1,0,0},4,18,0,0,8,1.02,60,false,false,false,1,0,false,true},
                    {"Overspeed",{},0,10,0,0,0,cruise ? 1.11 : 1.45},
                    {"SustainedPitch",{.30,0,0},8,22},
                    {"LoadDemand",{1,0,0},6,20},
                    {"PitchLimit",{1,0,0},3,15,0,0,28},
                    {"LowSpeed",{},0,12,0,0,0,.45}, {"ModeSwitch",{.1,.1,0},7,18,0,0,0,1,60,false,true},
                    {"Roll120Hz",{0,.5,0},3,16,0,0,0,1,120},
                    {"Roll240Hz",{0,.5,0},3,16,0,0,0,1,240},
                    {"RollWithSpoilers",{0,.75,0},3,16,0,0,0,1,60,false,false,true},
                    {"RollNoSpoilers",{0,.75,0},3,16},
                    {"InertiaMinus20",{.25,.25,0},3,16,0,0,0,1,60,false,false,false,.8},
                    {"InertiaPlus20",{.25,.25,0},3,16,0,0,0,1,60,false,false,false,1.2},
                    {"CgForward",{.25,.25,0},3,16,0,0,0,1,60,false,false,false,1,-.12},
                    {"CgAft",{.25,.25,0},3,16,0,0,0,1,60,false,false,false,1,.12}
                };
                FBWTest pitchRate{"PitchRateDisturbance",{},0,25};
                pitchRate.pitchRate=3;
                tests.push_back(pitchRate);
                FBWTest power{"PowerStep",{},0,25};
                power.powerStep=true;
                tests.push_back(power);
                if (!cruise)
                {
                    FBWTest flap{"FlapTransition",{},0,22};
                    flap.flapIncrement=reference.input.configuration==5 ? -1 : 1;
                    tests.push_back(flap);
                }
                for (int percent : {-100,-75,-50,-25,-10,10,25,50,75,100})
                {
                    const auto suffix=QString::number(percent);
                    tests.push_back({"Pitch"+suffix,{percent/100.,0,0},2,16});
                    tests.push_back({"Roll"+suffix,{0,percent/100.,0},3,16});
                }
                for (bool normal : {false,true})
                    for (const auto& test:tests)
                        flyFBWTest(raw,summary,reference,result,test,normal);
            }
        }
        summary.finish();
        const QDir ground(output.filePath("Ground"));
        if (!QDir().mkpath(ground.absolutePath())) return 2;
        ValidationTable groundTests(ground,"GroundTransition","test,aircraft,scenario,status,fixture,"
            "mass_kg,rate_hz,start_mps,sink_mps,final_mps,minimum_mps,travel_m,contact_s,unload_s,stop_s,"
            "max_normal_N,max_stroke_m,final_altitude_m");
        ValidationTable geometry(ground,"GroundGeometry","aircraft,leg,x_m,y_m,z_m,unloaded_x_m,unloaded_y_m,"
            "unloaded_z_m,radius_m,stroke_m,stiffness_Npm,inertia_kgm2,mu,rolling_resistance,brake_scale");
        ValidationTable performance(ground,"GroundPerformance","test,samples,median_us,p95_us,p99_us");
        for (const auto type:{Aircraft::A320,Aircraft::A380})
        {
            for (auto test:groundCases(type))
            {
                if (test.hz!=60 || (test.name!="Takeoff" && test.name!="Touchdown" &&
                    test.name!="Touchdown_go_around" && test.name!="Rejected_takeoff"))
                    continue;
                test.normalLaw=true;
                groundProbe(type,test,ground,false,groundTests,geometry,performance);
            }
        }
        groundTests.finish();
        geometry.finish();
        performance.finish();
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Airbus flight control calibration: %s\n",error.what());
        return 2;
    }
}

int FlightCalibration::runAirbusAlphaSweep(const QString& directory)
{
    try
    {
        const QDir output(directory);
        if (!QDir().mkpath(output.absolutePath()))
            return 2;
        ValidationTable table(output, "AlphaThresholdSweep",
            "aircraft,mach,altitude_m,mass_kg,configuration,flap_deg,slat_deg,tail_trim_deg,"
            "body_aoa_deg,CL,CD,Cm,wing_section_min_deg,wing_section_max_deg,status");
        for (const auto type : {Aircraft::A320, Aircraft::A380})
        {
            auto model = create(type);
            if (!model || !model->ready())
                return 2;
            Evaluation evaluator(type, *model);
            model->captureSections(true);
            const bool a320 = type == Aircraft::A320;
            const auto& configs = profile(type).configurations;
            const double upperMach = a320 ? .82 : .89;
            std::vector<double> flaps, slats;
            for (const auto& config : configs)
            {
                if (flaps.empty() || flaps.back() != config.flap) flaps.push_back(config.flap);
                if (slats.empty() || slats.back() != config.slat) slats.push_back(config.slat);
            }
            // Include midpoints independently. Slats and flaps have different slew rates.
            const auto withMidpoints = [](const std::vector<double>& angles) {
                std::vector<double> positions;
                for (std::size_t i = 0; i < angles.size(); ++i)
                {
                    if (i) positions.push_back((angles[i-1] + angles[i]) / 2.);
                    positions.push_back(angles[i]);
                }
                return positions;
            };
            for (const double mach : {.10, .15, .20, .25, .30, .40, .60, .78, upperMach})
            {
                for (double flap : withMidpoints(flaps))
                for (double slat : withMidpoints(slats))
                {
                    if (mach > .40 && (flap != 0 || slat != 0))
                        continue;
                    int detent = 0;
                    while (detent < 5 && (flap > configs[detent].flap || slat > configs[detent].slat))
                        ++detent;
                    const bool authored = flap == configs[detent].flap && slat == configs[detent].slat;
                    for (const int bound : {0, 1})
                    {
                        if (bound && !authored)
                            continue;
                        A320TrimCondition c;
                        c.massKg = a320 ? (bound ? 62500. : 42800.) : (bound ? 500000. : 400000.);
                        c.altitudeM = mach >= .60 ? 11582.4 : mach >= .40 ? 3048. : 1981.2;
                        c.mach = mach;
                        c.tasMps = mach * AirProperties::SpeedOfSound(c.altitudeM, 0);
                        c.iasKnots = AirProperties::Airspeed(c.tasMps / knot, c.altitudeM, 0);
                        c.configuration = detent;
                        c.flapDeg = flap;
                        c.slatDeg = slat;
                        c.gearDown = detent >= 4 && mach <= .30;
                        Controls commands;
                        commands.trim = bound ? -2. : 0.;
                        A320TrimPoint point;
                        point.trimDeg = commands.trim;
                        point.throttlePercent = mach >= .60 ? 55. : 30.;
                        for (int angle = -80; angle <= 100; ++angle)
                        {
                            point.pitchDeg = point.aoaDeg = angle * .25;
                            const auto sample = evaluator.sample(c, point, commands, {}, true);
                            QStringList row{QString::fromLatin1(a320 ? "A320" : "A380")};
                            numbers(row, {mach, c.altitudeM, c.massKg, double(detent),
                                          c.flapDeg, c.slatDeg, commands.trim, point.aoaDeg});
                            if (sample)
                            {
                                double minimum = std::numeric_limits<double>::infinity();
                                double maximum = -minimum;
                                for (const auto& section : model->sections())
                                    if (section.group == ForceGroup::LeftWing || section.group == ForceGroup::RightWing)
                                    {
                                        minimum = std::min(minimum, section.aoa);
                                        maximum = std::max(maximum, section.aoa);
                                    }
                                numbers(row, {sample->cl, sample->cd, sample->cm, minimum, maximum});
                                row << QStringLiteral("sampled");
                            }
                            else
                            {
                                row << QString() << QString() << QString() << QString() << QString()
                                    << evaluator.rejection;
                            }
                            table.row(row);
                        }
                    }
                }
            }
        }
        table.finish();
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr, "Airbus alpha sweep: %s\n", error.what());
        return 2;
    }
}

int FlightCalibration::runAirbusAutomaticPitchTrim(const QString& directory)
{
    try
    {
        const QDir output(directory);
        if (!QDir().mkpath(output.filePath("Telemetry")))
            return 2;
        const QDir raw(output.filePath("Telemetry"));
        ValidationTable summary(output,"TestManifest","test,status,detail,seconds,peak_roll_rate_degps,"
            "peak_pitch_rate_degps,peak_yaw_rate_degps,peak_bank_deg,peak_abs_beta_deg,peak_nz_g,peak_alpha_deg,"
            "max_actual_elevator_step_deg,flags,guard_count,native_fixture");
        ValidationTable signs(output,"ControllerSignValidation","reference,control,offset_deg,"
            "baseline_pitch_Nm,perturbed_pitch_Nm,derivative_Nm_per_deg,status");
        ValidationTable parameters(output,"AutomaticTrimParameters","aircraft,gain_per_s,rate_degps,"
            "filter_s,persistence_s,deadband_deg,nose_up_sign,elevator_to_ths_sign,travel_deg");
        bool validSigns=true;
        for (const auto type:{Aircraft::A320,Aircraft::A380})
        {
            auto aircraft=create(type);
            if (!aircraft || !aircraft->ready())
                return 2;
            const auto& p=spoilerAirframe(*aircraft).automaticTrimParameters();
            QStringList parameterRow{type==Aircraft::A320 ? "A320" : "A380"};
            numbers(parameterRow,{p.gain,p.rate,p.filterTime,p.persistence,p.deadband,p.noseUpSign,p.transferSign,p.travel});
            parameters.row(parameterRow);
            Evaluation eval(type,*aircraft);
            auto references=lateralReferences(type);
            if (type==Aircraft::A320)
            {
                auto intermediate=references[3];
                intermediate.id="A320_REF_CONF1";
                intermediate.input.configuration=1;
                intermediate.input.speed=150;
                references.push_back(intermediate);
                intermediate.id="A320_REF_CONF1F";
                intermediate.input.configuration=2;
                references.push_back(intermediate);
            }
            else
            {
                references.push_back(highLiftApproach(300000,140,4,"A380_LIGHT_140_CONF3"));
                references.push_back(highLiftApproach(350000,160,5,"A380_MEDIUM_160_FULL"));
            }
            for (std::size_t i=0;i<references.size();++i)
            {
                const auto& reference=references[i];
                const auto result=run(reference.input,true,false);
                if (!result.trim.converged || !result.sample)
                {
                    signs.row({reference.id,"Both","","","","","Reference unavailable"});
                    if (i<4)
                        validSigns=false;
                    summary.row({reference.id,"Skipped","No converged reference trim"});
                    continue;
                }
                const auto& point=result.sample->point;
                const auto base=solutionControls(type,point);
                const auto neutral=eval.sample(result.condition,point,base,{},true);
                for (const double offset:{-.5,.5})
                    for (const bool ths:{false,true})
                    {
                        auto adjusted=base;
                        (ths ? adjusted.trim : adjusted.elevator)+=offset;
                        const auto perturbed=eval.sample(result.condition,point,adjusted,{},true);
                        QStringList row{reference.id,ths ? "THS" : "Elevator"};
                        if (neutral && perturbed)
                        {
                            const double n=neutral->loads.total.moment.x;
                            const double m=perturbed->loads.total.moment.x;
                            const double slope=(m-n)/offset;
                            const bool pass=slope*p.noseUpSign*(ths ? 1 : p.transferSign)>0;
                            validSigns &= pass;
                            numbers(row,{offset,n,m,slope});
                            row<<(pass ? "Passed" : "Wrong sign");
                        }
                        else
                        {
                            row<<decimal(offset)<<""<<""<<""<<"Sample unavailable";
                            validSigns=false;
                        }
                        signs.row(row);
                    }
                const auto exercise=[&](FBWTest test,bool enabled,bool normal=true) {
                    test.automaticTrim=enabled;
                    test.trimTelemetry=true;
                    test.detailed=true;
                    test.name+=enabled ? "_AutoOn" : "_AutoOff";
                    flyFBWTest(raw,summary,reference,result,test,normal);
                };
                if (i<4)
                    for (const bool enabled:{false,true})
                    {
                        FBWTest held{"TrimTransfer",{},0,i<2 ? 60. : 35.};
                        held.initialTrimOffset=i%2 ? 1. : -1.;
                        held.record=enabled && (i==1 || i==3);
                        exercise(held,enabled);
                        exercise({"ElevatorPulse",{.17,0,0},.6,20},enabled);
                    }
                for (const bool enabled:{false,true})
                {
                    exercise({"Balanced",{},0,i<2 ? 45. : 26.},enabled);
                    if (i==0 && type==Aircraft::A380)
                        exercise({"ForcedLoadDisturbance",{1,0,0},4,18,0,0,8,1.02},enabled);
                }
                if (i!=1 && i!=2)
                    continue;
                FBWTest switching{"ModeTransition",{},0,34};
                switching.initialTrimOffset=-1.5;
                switching.switchTrim=true;
                exercise(switching,true);
                switching.name="LawTransition";
                switching.switchTrim=false;
                switching.switchLaw=true;
                exercise(switching,true);
                FBWTest manual{"ManualOverride",{},0,32};
                manual.initialTrimOffset=-2.;
                manual.exercise=FBWExercise::ManualTrim;
                manual.switchTrim=true;
                exercise(manual,true);
                for (const bool enabled:{false,true})
                {
                    exercise({"DirectReference",{.1,0,0},.4,12},enabled,false);
                    FBWTest load{"ForcedLoadDisturbance",{1,0,0},4,18,0,0,8,1.02};
                    exercise(load,enabled);
                    FBWTest alpha{"HighAlphaRecovery",{.8,0,0},5,20};
                    alpha.initialAlpha=point.aoaDeg+6;
                    alpha.exercise=FBWExercise::ForwardRecovery;
                    exercise(alpha,enabled);
                    if (i==2)
                    {
                        FBWTest config{"ConfigurationAndPower",{},0,25};
                        config.flapIncrement=1;
                        config.powerStep=true;
                        exercise(config,enabled);
                        FBWTest gear{"GearCycle",{},0,44};
                        gear.gearCycle=true;
                        exercise(gear,enabled);
                        FBWTest idle{"IdleThrust",{},0,30};
                        idle.throttleStep=-100;
                        exercise(idle,enabled);
                    }
                    exercise({"SustainedAft",{.12,0,0},14,35},enabled);
                    exercise({"SustainedForward",{-.12,0,0},14,35},enabled);
                    exercise({"LeftTurn",{0,-.5,0},2,26},enabled);
                    exercise({"RightTurn",{0,.5,0},2,26},enabled);
                    FBWTest cg{"AftCG",{},0,30};
                    cg.cgShift=.25;
                    exercise(cg,enabled);
                }
            }
        }
        parameters.finish();
        summary.finish();
        signs.finish();
        return validSigns ? 0 : 3;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Airbus automatic pitch trim: %s\n",error.what());
        return 2;
    }
}
