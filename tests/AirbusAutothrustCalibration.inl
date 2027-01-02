int FlightCalibration::testAutothrust()
{
    using namespace AirbusAT;
    for (bool wide:{false,true})
    for (int hz:{30,60,120,240})
    {
        AirbusAT::Sample s{200,.5,70000,60000,150000,60000,140,320,3000,13000,2500,true,true,false,true};
        if (wide)
        {
            Controller margin;
            auto m=s;
            m.vmax=143; m.cas=138; m.unload=.02; m.recovery=true;
            margin.select(false,135,35);
            for (int i=0;i<12*hz;++i) margin.update(1./hz,m,true);
            if (margin.state().selected!=135 || margin.state().envelopeTarget!=140 ||
                margin.state().target<=140 || margin.state().target>143) return 61;
            m.cas=143; m.unload=0;
            for (int i=0;i<65*hz;++i) {
                const auto previous=margin.state().extraMargin;
                margin.update(1./hz,m,true);
                if (previous-margin.state().extraMargin>.16/hz) return 62;
            }
            if (margin.state().extraMargin || margin.state().target!=140) return 63;
            margin.disconnect("Manual throttle");
            if (margin.state().requested() || margin.state().extraMargin) return 64;
        }
        Controller c;
        auto step=[&](){return c.update(1./hz,s,wide);};
        c.select(false,300,45);
        if (c.update(0,s,wide)!=45 || step()!=45) return 1;
        for (int i=0;i<hz*60;++i) if (!(step()<=100 && c.state().command>=0)) return 2;
        if (c.state().energy!=1) return 12;
        if (!c.state().high || !c.state().frozen) return 3;
        c.select(true,.2,100);
        if (step()<99 || !c.state().constrained) return 4;
        for (int i=0;i<hz*180;++i) step();
        if (c.state().energy!=-1) return 13;
        if (!c.state().low || !c.state().frozen) return 5;
        c.disconnect("Manual");
        if (c.state().requested() || c.state().integral) return 6;
        for (int i=0;i<8;++i)
        {
            auto m=s;
            if (!i) m.airborne=false;
            if (i==1) m.clearance=15;
            if (i==2) m.flare=true;
            if (i==3) m.available=0;
            if (i==4) m.mach=NAN;
            if (i==5) m.cas=INFINITY;
            if (i==6) m.normal=false;
            if (i==7) m.pressure=0;
            c.select(false,{},45);
            if (c.update(.01,m,wide)!=45 || c.state().requested()) return 7;
            if (step()!=45 || c.state().active()) return 8;
        }
        c.select(false,205,50);
        if (step()!=50) return 10;
        c.select(true,.6,50);
        const auto previous=step();
        if (std::abs(previous-50)>14./hz+.0001) return 11;
        c.select(true,NAN,50);
        if (c.state().requested()) return 9;
        c.select(false,240,100);
        s.pathSpeed=8;
        const Options options{true,true};
        for (int i=0;i<hz*2;++i) c.update(1./hz,s,wide,options);
        if (c.state().energy || c.state().relief) return 14;
        for (int i=0;i<hz*4;++i) c.update(1./hz,s,wide,options);
        if (c.state().energy!=1 || c.state().relief<=0) return 15;
        s.pathBound=1.5;
        c.update(1./hz,s,wide,options);
        if (c.state().relief>1.5) return 18;
        s.pathSpeed.reset();
        s.vls=245;
        c.update(1./hz,s,wide,options);
        if (c.state().relief || c.state().target!=245 || c.state().selected!=240) return 16;
        c.disconnect("Takeover");
        if (step()!=c.state().command || c.state().active() || c.state().energy) return 17;
    }
    for (double mach:{.81999,.82,.820005,.82002,.82007})
    {
        FlightEnvelope::State sample{42800,mach,21000,.32,295,2,0,0,0,0,false,true,false};
        FlightEnvelope::Reading reading;
        FlightEnvelope::setAlphaEnvelope(FlightEnvelope::Aircraft::A320,sample,reading,70,nullptr,0);
        if (bool(reading.sampledPeakAlphaDeg)!=(mach<=.82001)) return 20;
    }
    AirbusAT::Sample sample{110,.18,95000,42800,160000,30000,105,180,300,3200,290,true,true,false,true};
    sample.pathSpeed=0;
    sample.tas=57;
    sample.climb=-3;
    Controller test;
    test.select(false,110,15);
    auto tick=[&] { test.update(1./60,sample,false,{true,true,0.,true}); };
    for (int i=0;i<360;++i) tick();
    if (!test.state().pressureBound || test.state().selected!=110 || !test.state().anticipatory || test.state().relief<3.9) return 21;
    sample.climb=0;
    // Four metres per second at the low-margin 0.10 m/s² release rate.
    for (int i=0;i<60*40;++i) tick();
    if (test.state().relief!=0) return 22;
    sample.pathSpeed.reset();
    tick();
    if (test.state().pressureBound || test.state().target!=110) return 23;
    return 0;
}

#include "AirbusFCUTests.inl"
#include "AirbusRecoverySweep.inl"

int FlightCalibration::runAutothrust(const QString& directory,QString suite)
{
    using L=AirbusAP::Lateral;
    using V=AirbusAP::Vertical;
    if (suite=="tail-sweep") return longitudinalSweep(directory);
    if (suite=="effectiveness")
    {
        QDir out(directory);
        if (!QDir().mkpath(directory)) return 20;
        ValidationTable data(out,"ElevatorEffectiveness",
            "case_id,tas_mps,alpha_deg,trim_deg,power_pct,elevator_deg,lift_N,drag_N,tail_Nm,engine_Nm,total_Nm,accel_rad_s2,delta_from_zero_Nm");
        for (auto type:{Aircraft::A320,Aircraft::A380})
        {
            const auto ref=lateralReferences(type)[2];
            const auto result=run(ref.input,true,false);
            if (!result.sample || !result.trim.converged) return 21;
            auto aircraft=create(type);
            Evaluation eval(type,*aircraft);
            auto condition=result.condition;
            auto point=result.sample->point;
            const auto base=solutionControls(type,point);
            for (double speed:{40.,46.,52.,65.,80.})
            for (double alpha:{7.,11.5,12.55,17.75})
            for (double trim:{-3.57,0.,base.trim})
            for (double power:{0.,50.,100.})
            {
                condition.tasMps=speed;
                point.aoaDeg=alpha;
                point.pitchDeg=alpha+condition.flightPathDeg;
                point.throttlePercent=power;
                double neutral=0;
                for (double elevator:{0.,-35.,-15.,6.78,14.13,20.,25.,30.,35.})
                {
                    auto controls=base;
                    controls.trim=trim;
                    controls.elevator=elevator;
                    auto sample=eval.sample(condition,point,controls,{},true);
                    if (!sample) return 22;
                    const auto& s=sample->loads;
                    double engines=0;
                    for (const auto& engine:s.calibrationEngineWrenches) engines+=engine.moment.x;
                    const double total=s.total.moment.x;
                    if (!elevator) neutral=total;
                    QStringList row{ref.id};
                    numbers(row,{speed,alpha,trim,power,elevator,sample->point.liftN,sample->point.dragN,
                        load(s,ForceGroup::LeftTail).wrench.moment.x+load(s,ForceGroup::RightTail).wrench.moment.x,
                        engines,total,total/result.inertiaDiagonal.x,total-neutral});
                    data.row(row);
                }
            }
        }
        return 0;
    }
    if (suite=="fcu-check") return checkFcu();
    const bool cockpit=suite=="fcu";
    const bool sensor=suite=="feedback";
    const bool probe=sensor || suite=="probe", perf=suite=="perf";
    const bool devices=suite=="devices";
    const bool bankTest=suite=="bank";
    const bool contact=suite=="contact" || suite=="impact";
    const bool phasesD=suite=="phases-d";
    const bool matched=suite=="match-a" || suite=="match-c" || suite=="match-d";
    const bool replayStudy=suite=="withdrawal";
    const bool stageD=replayStudy || suite=="handover" || suite=="sustained-d" || suite=="match-d";
    const bool extended4=replayStudy || matched || suite=="sustained-d" || suite=="sustained-a" || suite=="sustained-b" || suite=="sustained-c";
    const bool stageC=stageD || suite=="match-c" || suite=="recovery" || suite=="sustained-c";
    const bool study4=stageC || extended4 || suite=="protection-on" || suite=="protection-off";
    const bool candidate=suite=="candidate", comparison=suite=="sensitivity", robust=study4 || suite=="robust";
    const bool extended=robust || candidate || comparison || suite=="attenuation";
    const bool authority=suite=="authority";
    const bool baseline=authority || suite=="original", refined=suite=="refined", combined=extended || suite=="energy";
    const bool study=bankTest || baseline || refined || combined || suite=="diagnose";
    if (!contact && !phasesD && !cockpit && !study && !devices && !probe && !perf && suite!="phases" && suite!="phases-c" && suite!="matrix") return 19;
    try
    {
        QDir out(directory);
        if (!QDir().mkpath(out.filePath("Telemetry"))) return 20;
        QDir raw(out.filePath("Telemetry"));
        std::unique_ptr<ValidationTable> cues;
        if (cockpit) {
            cues=std::make_unique<ValidationTable>(out,"Modes","case_id,time,ap,fd,at,vertical,lateral,armed,vertical_limit,thrust_limit,bank_bar,pitch_bar,bank_request,delta_nz,reason");
            ValidationTable checks(out,"FCUControlTests","type,test,status");
            if (checkFcu(&checks)) return 23;
            checks.finish();
        }
        if (robust)
        {
            ValidationTable boundary(out,"Boundary","mach,valid,alphaProt_deg,alphaMax_deg");
            for (double mach:{.81999,.82,.820005,.82002,.82007})
            {
                FlightEnvelope::State state{42800,mach,21000,.32,295,2,0,0,0,0,false,true,false};
                FlightEnvelope::Reading reading;
                FlightEnvelope::setAlphaEnvelope(FlightEnvelope::Aircraft::A320,state,reading,70,nullptr,0);
                const bool valid=bool(reading.sampledPeakAlphaDeg);
                boundary.row({decimal(mach),valid?"1":"0",valid?decimal(reading.alphaProtDeg):QString(),
                              valid?decimal(reading.alphaMaxDeg):QString()});
            }
            boundary.finish();
        }
        if (phasesD || contact || suite=="phases" || suite=="phases-c")
        {
            ValidationTable summary(out,"PhaseSummary","test,status,native_replay,seconds,rotation_s,wheels_clear_s,climb_above_6m_s,"
                "flare_s,first_main_s,first_nose_s,contact_loss_s,recontact_s,go_around_command_s,peak_loaded_cmd_degps,"
                "peak_loaded_actual_degps,peak_below_15m_cmd_degps,peak_auto_cmd_degps,low_clearance_command_steps,"
                "alpha_conflict_steps,contact_measurement_mismatch_steps,contact_edges,manual_override_steps,"
                "manual_latch_after_rearm_steps,peak_nz,telemetry_rows");
            ValidationTable idle(out,"A320IdleFixedState","test,point,accepted_throttle_pct,throttle_pct,IAS_proxy_kt,"
                "alpha_deg,gamma_deg,thrust_along_N,gravity_along_N,drag_N,net_along_N,accel_mps2,gear_drag_N");
            for (const auto type:{Aircraft::A320,Aircraft::A380})
            for (const bool heavy:{false,true})
            {
                const bool narrow=type==Aircraft::A320;
                const double mass=narrow ? (heavy?62500.:42800.) : (heavy?500000.:350000.);
                const double speed=narrow ? (heavy?145.:130.) : (heavy?177.:155.);
                auto exercise=[&](QString name,PhaseExercise command) {
                    const bool ground=command==PhaseExercise::Departure;
                    Input input{type,A320TrimCase::Approach,mass,230,speed+(ground?12:0),ground?3:4,-3,true};
                    PhaseScenario phase{name,input,command,true,true};
                    phase.sustained=suite=="phases-c";
                    phase.handover=phasesD;
                    phase.thrustInterlock=true;
                    if (contact)
                    {
                        if (narrow!=(ImpactExperiment::mass==62500 || ImpactExperiment::mass==42800) || command!=PhaseExercise::Bounce) return;
                        if(ImpactExperiment::mass==300000)phase.input.massKg=300000;
                        phase.audit=phase.fullRate=true;
                        for (int controller:{0,2,3})
                        for (int hz:{60,30,120,240})
                        for (int perturb=0;perturb<=(hz==60 ? 4 : 0);++perturb)
                        {
                            if (StructuralContact::laboratory() &&
                                (perturb || controller==0 || (controller==3 && hz!=60))) continue;
                            if (ForceMeasurement::trace && (perturb || (heavy && hz!=60))) continue;
                            if (suite=="impact" && (controller!=2 || heavy || hz!=60 || perturb)) continue;
                            const bool large=ImpactExperiment::mass==500000 || ImpactExperiment::mass==62500;
                            if (RotationStudy::singleImpact && (controller!=2 || heavy!=large || hz!=60 || perturb)) continue;
                            phase.hz=ImpactExperiment::rate?(ImpactExperiment::rate==360?180:ImpactExperiment::rate):hz;
                            phase.perturb=perturb;
                            phase.sustained=controller==2;
                            phase.handover=controller==3;
                            phase.keepFixture=hz==60 && !perturb;
                            phase.name=QString("Bounce%1Hz%2P%3").arg(controller).arg(hz).arg(perturb);
                            phaseRun(out,raw,phase,summary,idle);
                            if (!RotationStudy::singleImpact && StructuralContact::laboratory() && !heavy && controller==2) {
                                for (double kg:{300000.,400000.}) {
                                    auto extra=phase;
                                    extra.input.massKg=kg;
                                    // Historic SupplementA/C/H used the heavy launch at 400 t.
                                    extra.input.speed=kg==400000.?177.:155.;
                                    phaseRun(out,raw,extra,summary,idle);
                                }
                            }
                        }
                        return;
                    }
                    if (name=="ReboundGo")
                    {
                        phase.goAroundAfterBounce=true;
                        phase.flightPathOffset=-2.5;
                    }
                    phase.audit=phase.fullRate=phase.keepFixture=phasesD;
                    phaseRun(out,raw,phase,summary,idle);
                };
                exercise("Departure",PhaseExercise::Departure);
                exercise("Landing",PhaseExercise::Landing);
                exercise("Bounce",PhaseExercise::Bounce);
                exercise("GoAir",PhaseExercise::EarlyGoAround);
                exercise("GoGround",PhaseExercise::LateGoAround);
                if (phasesD) exercise("ReboundGo",PhaseExercise::LateGoAround);
            }
            summary.finish();
            idle.finish();
            return 0;
        }
        if (perf)
        {
            ValidationTable timing(out,"Kernel","aircraft,operation,batch,us,checksum");
            for (bool wide:{false,true})
            {
                AirbusAT::Sample s{240,.76,27000,wide?400000.:60000.,wide?320000.:60000.,
                    40000,150,310,9500,54000,9500,true,true,false,true};
                s.tas=230;
                for (int variant=0;variant<4;++variant)
                {
                s.pathSpeed=1;
                AirbusAT::Controller at;
                at.select(false,240,60);
                for (bool snapshot:{false,true})
                for (int j=0;j<100;++j)
                {
                    double total=0;
                    auto start=std::chrono::steady_clock::now();
                    for (int k=0;k<1000;++k)
                    {
                        if (snapshot)
                        {
                            volatile AirbusAT::Diagnostic copy=at.state();
                            total+=copy.command+copy.reference;
                        }
                        else
                        {
                            s.cas=240.+.2*std::sin(.01*k);
                            total+=at.update(1./60,s,wide,{variant>0,variant>=2,0.,variant==3});
                        }
                    }
                    const auto us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count();
                    timing.row({wide?"A380":"A320",snapshot?"Snapshot":variant==0?"AT":variant==1?"Filter":variant==2?"Energy":"Robust",QString::number(j),decimal(us/1000),decimal(total)});
                }
            }
            }
            timing.finish();
        }
        ValidationTable cases(out,"Cases","test,status,detail,seconds,peak_roll_rate_degps,peak_pitch_rate_degps,peak_yaw_rate_degps,peak_bank_deg,peak_abs_beta_deg,peak_nz_g,peak_alpha_deg,max_actual_elevator_step_deg,flags,guard_count,native_fixture");
        std::unique_ptr<ValidationTable> moments;
        if (combined)
            moments=std::make_unique<ValidationTable>(out,"StaticPitch","reference,lever_pct,elevator_deg,engine1_Mx,engine2_Mx,engine3_Mx,engine4_Mx,wing_Mx,tail_Mx,total_Mx");
        ValidationTable costs(out,"StepPerformance","test,t_s,physics_us");
        const bool reverse=replayStudy && qEnvironmentVariableIsSet("FS_4GB_REVERSE");
        for (auto type:{reverse ? Aircraft::A380 : Aircraft::A320,reverse ? Aircraft::A320 : Aircraft::A380})
        {
            const bool wide=type==Aircraft::A380;
            if (replayStudy && qEnvironmentVariableIntValue("FS_4GB_ONE")==(wide ? 320 : 380)) continue;
            auto refs=lateralReferences(type);
            auto up=refs[2];
            up.id=wide?"A380_GearUp":"A320_GearUp";
            up.input.gearDown=false;
            refs.push_back(up);
            auto extra=refs[2];
            extra.input.massKg=wide?350000.:42800.;
            for (int config:{3,4,5})
            {
                extra.input.configuration=config;
                extra.id=QString(wide?"A380_Light_":"A320_Light_")+QString::number(config);
                refs.push_back(extra);
            }
            for (int i=0;i<int(refs.size());++i)
            {
                if (i==4 || (perf && i!=0) || (probe && !sensor && i!=0 && i!=3)) continue;
                auto ref=refs[i];
                if (extended4 && i!=2) continue;
                if (matched)
                {
                    // Re-solve the input IAS after matching wind-relative q at launch.
                    const double h=ref.input.altitudeFt*foot, z=1500.;
                    const double v=AirProperties::TAS(ref.input.speed,h,0)*knot;
                    const double g=ref.input.approachFlightPathDeg*radians;
                    const double ratio=AirProperties::Density(h)/AirProperties::Density(z);
                    const double tas=6*std::cos(g)+std::sqrt(ratio*(v*v-12*v*std::cos(g)+36)-36*std::sin(g)*std::sin(g));
                    ref.input.altitudeFt=z/foot;
                    ref.input.speed=AirProperties::Airspeed(tas/knot,z,0);
                }
                const auto result=run(ref.input,true,false);
                if (moments && i<4 && result.sample && result.trim.converged)
                {
                    auto aircraft=create(type);
                    Evaluation eval(type,*aircraft);
                    auto point=result.sample->point;
                    const auto base=solutionControls(type,point);
                    for (double power:{0.,point.throttlePercent,40.,75.,100.})
                    for (double elevator:{base.elevator,15.,25.})
                    {
                        auto controls=base;
                        controls.elevator=elevator;
                        point.throttlePercent=power;
                        if (auto probe=eval.sample(result.condition,point,controls,{},true))
                        {
                            const auto& s=probe->loads;
                            QStringList row{ref.id,decimal(power),decimal(elevator)};
                            for (auto& engine:s.calibrationEngineWrenches) row<<decimal(engine.moment.x);
                            numbers(row,{load(s,ForceGroup::LeftWing).wrench.moment.x+load(s,ForceGroup::RightWing).wrench.moment.x,
                                load(s,ForceGroup::LeftTail).wrench.moment.x+load(s,ForceGroup::RightTail).wrench.moment.x,s.total.moment.x});
                            moments->row(row);
                        }
                    }
                }
                const double level=result.condition.altitudeM;
                const bool approach=i>=2;
                auto fly=[&](QString id,double turn=0,double vs=0,double change=0,int hz=60,double seconds=90)
                {
                    // Limit additional high-volume measurement traces only.
                    if (ForceMeasurement::trace && study4 && !extended4 && !stageD &&
                        (i!=2 || (id!="TailDrop" && id!="TailDropLong"))) return;
                    FBWTest t{id};
                    id=id.section("Hz",0,0);
                    t.hz=hz;
                    t.energyTrace=study;
                    t.options={refined || combined || bankTest,combined};
                    if (authority && id.endsWith("Extended")) t.options={true,true};
                    t.options.robust=robust || candidate || (authority && id.endsWith("Extended"));
                    t.options.trial=suite=="attenuation";
                    t.robustTrace=extended;
                    if (bankTest) t.options.inducedEstimate=.025;
                    if (perf) t.options={id.startsWith("Filter") || id.startsWith("Energy") || id.startsWith("Robust"),
                                         id.startsWith("Energy") || id.startsWith("Robust"),0.,id.startsWith("Robust")};
                    t.tickTrace=(authority && !id.endsWith("Extended")) || (extended && id.contains("Drop")) || (study && i==2 && id=="Tail" && hz==60);
                    if (id.startsWith("Tail"))
                    {
                        t.wind={0,0,-6};
                        t.airStart=id=="TailAir";
                        t.delayedWind=id=="TailLate";
                    }
                    if (id.startsWith("TailWind")) t.wind.z=-id.mid(8).toDouble();
                    if (id=="TailSlow") t.speedScale=.99;
                    if (study4 && id.endsWith("4B")) id.chop(2);
                    if (id=="TailFast") t.speedScale=1.01;
                    if (id=="TailSteep") t.gammaOffset=-.25;
                    if (id=="TailFlat") t.gammaOffset=.25;
                    if (id=="TailSpoolUp") t.powerOffset=3;
                    if (id=="TailSpoolDown") t.powerOffset=-3;
                    if (id.startsWith("Seed") || id.startsWith("Rough"))
                    {
                        t.gust={3,3,1};
                        t.turbulence=.45;
                        if (id.startsWith("Seed")) t.windSeed=id.mid(4).toInt();
                    }
                    if (id=="Low") t.speedScale=.94;
                    t.duration=seconds;
                    t.apTrace=t.thrustTrace=t.detailed=t.trimTelemetry=t.spoilers=true;
                    t.automaticTrim=id!="TrimOff" && !id.endsWith("NoTrim");
                    t.aileronTelemetry=t.independentAilerons=wide;
                    t.engage=id!="TailAlone" && !id.startsWith("Manual_") && !id.startsWith("Alone");
                    t.manualTrim=id=="ManualTrim";
                    t.lawLoss=id=="LawLoss";
                    t.record=id=="Record";
                    if (study4)
                    {
                        t.protectionStudy=int(suite=="protection-on" || suite=="sustained-b");
                        if (stageC) t.protectionStudy=2;
                        if (stageD) t.protectionStudy=3;
                        if (id=="TailDropBias") t.initialTrimOffset=1.;
                        if (id=="TailDropPower") t.powerOffset=5.;
                        t.record=(t.name=="TailDropStudy" && qEnvironmentVariableIsSet("FS_4GB_RECORD")) ||
                            (t.name=="TailDrop" || t.name=="TailDrop300") && i==2;
                        if (id=="Alpha") t.initialAlpha=12.;
                        if (id=="AlphaHigh") t.initialAlpha=16.;
                        if (id=="TailDropHigh") t.startHeight=1500.;
                        if (id=="TailDropClose") t.startHeight=95.;
                        if (id=="TailDropLow") t.speedScale=.95;
                        if (id=="TailDropTrim") t.manualTrim=true;
                    }
                    t.gearCycle=id=="Gear";
                    t.flapIncrement=id=="Extend"?1:id=="Retract"?-1:0;
                    if (id=="Cross") t.wind={8,0,0};
                    if (id=="Head") t.wind={0,0,6};
                    if (id=="Tail") t.wind={0,0,-6};
                    if (id=="Vertical") t.wind={0,2,0};
                    if (id=="Turbulence") { t.gust={3,3,1}; t.turbulence=.45; }
                    if (id.startsWith("Gust")) t.gust={0,14,0};
                    if (id=="Accel") t.throttleStep=12;
                    if (id=="Decel") t.throttleStep=-12;
                    if (perf || replayStudy) t.stepTimes=&costs;
                    const bool autoPower=!id.startsWith("Fixed") && !id.startsWith("Manual_") &&
                        !id.startsWith("Stage") && !id.startsWith("Response");
                    if (id.startsWith("Response")) t.throttleStep=id.endsWith("Up")?15:-15;
                    t.guidanceScript=[=](TrackerAirbusRigidBody& jet,double time){
                        const auto& s=jet.thrustSample();
                        if (autoPower && time==((id=="Accel" || id=="Decel")?5:2))
                            jet.selectAutothrust(id.startsWith("Mach"));
                        if (time==3 && t.engage && !id.startsWith("Stage1"))
                        {
                            jet.selectGuidance(id=="Cross"?L::Track:turn?L::Heading:L::HeadingHold,turn);
                            jet.selectGuidance(vs?V::Speed:V::Altitude,vs,change?std::optional<double>(level+change):std::nullopt);
                        }
                        if (time==12 && id.contains("Drop"))
                        {
                            jet.disconnectAutopilot("Pilot disconnect");
                            if (id.contains("Lever")) jet.disconnectAutothrust();
                        }
                        if (time==50 && id.startsWith("Restore"))
                        {
                            if (id=="RestoreSpeed") jet.selectAutothrust(false,s.cas-3);
                            else if (id=="RestoreLevel") jet.selectGuidance(V::Altitude,0);
                            else if (id=="RestoreCancel") jet.disconnectAutopilot("Pilot disconnect");
                            else if (id=="RestoreManual") jet.moveThrottleLever(-10);
                            else if (id=="RestoreAltitude") jet.selectGuidance(V::Speed,2,level+300);
                            else jet.selectGuidance(V::Speed,id=="RestoreReverse" ? -2. : vs>0 ? .5 : -.5);
                        }
                        if (time==8)
                        {
                            if (id.startsWith("Increase") || id=="SeedStep") jet.selectAutothrust(false,s.cas+8);
                            if (id=="Decrease") jet.selectAutothrust(false,s.cas-8);
                            if (id=="MachUp") jet.selectAutothrust(true,s.mach+.01);
                            if (id=="MachDown") jet.selectAutothrust(true,s.mach-.01);
                            if (id=="Transfer") jet.selectAutothrust(true);
                            if (id=="DisconnectAP") jet.disconnectAutopilot("Explicit disconnect");
                            if (id=="DisconnectAT") jet.disconnectAutothrust();
                            if (id=="TakeLever") jet.moveThrottleLever(8);
                            if (id.startsWith("TakePower")) jet.setPower(jet.getPower(0)+1);
                        }
                        if (time==40 && id=="MaxLever") jet.moveThrottleLever(45);
                        if (time==16 && id=="DisconnectAT") jet.selectAutothrust(false);
                        if (time==30 && id=="Transfer") jet.selectAutothrust(false);
                        if (time==30 && id=="Reverse") jet.selectGuidance(V::Speed,-3);
                    };
                    flyFBWTest(raw,cases,ref,result,t,true);
                };
                if (sensor) {
                    if (i==0 || i==2 || i==3) {
                        for (int k=0;k<10;++k) {
                            FBWTest t{QString("Pilot%1").arg(k)};
                            t.pulse=k==4 ? 7 : 2;
                            t.input.pitch=k==4 ? .2 : k<=2 ? (k==0 ? 0 : k==1 ? -.1 : .1) : k==3 ? -.35 : 0;
                            t.trimTelemetry=t.detailed=true;
                            t.automaticTrim=k!=6;
                            if (k==4) t.exercise=FBWExercise::AftRamp;
                            if (k==5) {t.input.roll=.35;t.exercise=FBWExercise::Reversal;}
                            if (k==6 || k==7) t.throttleStep=10;
                            if (k>=8) {t.cgShift=k==8 ? -.2 : .2;t.pitch=2;}
                            flyFBWTest(raw,cases,ref,result,t,true);
                            if (k==1) flyFBWTest(raw,cases,ref,result,t,false);
                        }
                    }
                    if (i==0) {
                        fly("Turn",25);
                        fly("Gust");
                        fly("Transfer");
                        fly("DisconnectAT");
                        for (int rate:{30,60,120,180,240})
                            fly("HoldHz"+QString::number(rate),0,0,0,rate,15);
                    }
                    if (i==2) fly("TailDrop");
                    continue;
                }
                if (study4)
                {
                    if (extended4)
                    {
                        if (i==2)
                        {
                            if (matched)
                            {
                                fly("TailDrop600",0,0,0,60,600);
                                fly("TailDropStickForward");
                                fly("TailDropBias");
                                fly("TailDropPower");
                                continue;
                            }
                            if (replayStudy)
                            {
                                const int hz=qEnvironmentVariableIntValue("FS_4GB_HZ");
                                const int duration=qEnvironmentVariableIntValue("FS_4GB_SECONDS");
                                const auto fixture=qEnvironmentVariable("FS_4GB_FIXTURE","TailDropStudy");
                                fly(fixture,0,0,0,hz==30 || hz==120 ? hz : 60,
                                    duration>0 && duration<=600 ? duration : 300);
                                continue;
                            }
                            fly("TailDrop300",0,0,0,60,300);
                            fly("TailDropHigh",0,0,0,60,300);
                        }
                        continue;
                    }
                    if (stageC && i<4)
                    {
                        fly("Gear");
                        fly("Transfer");
                        fly("Reverse");
                        fly("Turn",10);
                        fly("Capture",0,2,45);
                        fly("ResponseUp");
                        fly("ResponseDown");
                    }
                    if (i==2)
                    {
                        fly("TailDrop");
                        fly("TailDropLong",0,0,0,60,180);
                        for (auto id:{"Tail","TailDropLever","TailDropNoTrim","GustDrop","TailDropStickAft",
                                     "TailDropStickForward","TailDropLow","TailDropTrim","TailAlone","Head","TailDropClose","TakeLever4B","ManualTrim4B"})
                            fly(id);
                        fly("Cross",-12);
                        fly("LawLoss",0,0,0,60,12);
                        for (int hz:{30,120,240}) fly("TailDropHz"+QString::number(hz),0,0,0,hz);
                    }
                    if (i<2) {
                        if (!stageC) fly("Turn",25);
                        fly("Turbulence",5);
                        for (int hz:{30,120,240})
                        {
                            fly("AlphaHz"+QString::number(hz),0,0,0,hz,30);
                            fly("HoldHz"+QString::number(hz),0,0,0,hz,30);
                        }
                        fly("Alpha",0,0,0,60,30);
                        fly("AlphaHigh",0,0,0,60,30);
                        fly("RestoreClimb",12,16,0,60,150);
                        fly("RestoreDescent",12,-24,0,60,150);
                    }
                    fly("Hold");
                    if (i==5 || i==6) fly("Retract",0,0,0,60,150);
                    continue;
                }
                if (cockpit) {
                    if (i<=3) runFcuPairs(raw,cases,*cues,ref,result,i);
                    continue;
                }
                if (authority)
                {
                    if (i==2) fly("TailExtended",0,0,0,60,180);
                    if (i==0 || (wide && i==1))
                    {
                        fly("RestoreClimbExtended",12,16,0,60,240);
                        fly("RestoreDescentExtended",-12,-24,0,60,200);
                    }
                    if (!wide && i==2)
                        for (auto id:{"Tail","TailPilotEarly","TailPilotLate","TailTrim","TailNoTrim"}) fly(id);
                    continue;
                }
                if (extended)
                {
                    if (candidate)
                    {
                        if (i==2) for (auto id:{"Tail","TailWind5","TailWind5.5","TailWind6.5","TailWind7","TailLate","TailNoTrim"}) fly(id);
                        if (i==1 && wide) fly("Turn",25);
                        if (i==5 || i==6) fly("Retract",0,0,0,60,150);
                        continue;
                    }
                    if (i==0)
                    {
                        for (int seed:{72,2026,9157}) fly("Seed"+QString::number(seed),5,0,0,60,150);
                        fly("SeedStep",5,0,0,60,150);
                        if (!robust)
                        {
                            fly("Turbulence",5);
                            for (int seed:{441,9821}) fly("Seed"+QString::number(seed),5,0,0,60,150);
                        }
                    }
                    if (suite=="attenuation") continue;
                    if (i==2)
                    {
                        for (auto id:{"TailWind5","TailWind5.5","TailWind6.5","TailWind7","TailFast","TailSlow",
                                      "TailSteep","TailFlat","TailSpoolDown","TailSpoolUp"}) fly(id);
                        for (auto id:{"TailDrop","TailDropLever","TailDropNoTrim","GustDrop","DropDescent","DropClimb"})
                            fly(id,0,QString(id)=="DropDescent"?-3:QString(id)=="DropClimb"?4:0);
                    }
                    if (i==3) fly("TailHeavy");
                    if (i==0)
                    {
                        for (auto id:{"Drop","DropNoTrim","DropLever"}) fly(id);
                        if (robust) for (auto id:{"NoiseCycle","NoiseLoss","NoiseMax"}) fly(id,5,QString(id)=="NoiseMax"?16.:0,0,60,150);
                    }
                    if (wide && i==1)
                    {
                        for (auto id:{"RestoreSpeed","RestoreLevel","RestoreCancel","RestoreManual",
                                     "RestoreAltitude","RestoreReverse","RestoreClimb","RestoreDescent"})
                            fly(id,12,QString(id)=="RestoreDescent"?-24:16,0,60,150);
                    }
                    for (int rate:{30,120,240})
                    {
                        auto tagged=[&](QString id,double turn=0,double climb=0,double duration=90){
                            fly(id+"Hz"+QString::number(rate),turn,climb,0,rate,duration);
                        };
                        if (i==2) { tagged("TailSlow"); tagged("TailDrop"); tagged("GustLong",5); }
                        if (i==0 && !wide) tagged("MaxClimb",12,16,120);
                        if (wide && i==1) tagged("Turn",25);
                        if (ref.id.contains("CONF2")) tagged("Retract",0,0,150);
                    }
                    if (!robust) continue;
                }
                if (bankTest)
                {
                    if (i<2) fly("Turn",25);
                    continue;
                }
                if (study)
                {
                    if (suite=="diagnose" && i!=2 && i!=0) continue;
                    if (i==2 || i==0)
                    {
                        fly("Tail"); fly("TailLate"); fly("TailAir");
                        if (i==2) { fly("TailAlone"); fly("TailNoTrim"); }
                        if (i==0)
                        {
                            fly("Turn",25); fly("Turbulence",5);
                            for (int seed:{441,9821}) fly("Seed"+QString::number(seed),5,0,0,60,150);
                        }
                    }
                    if (i<2) { fly("MaxClimb",12,16,0,60,120); fly("IdleDescent",-12,-24,0,60,120); }
                    if (suite=="diagnose") continue;
                    if (i<2)
                    {
                        fly("TurnClimb",25,6,450,60,120);
                        fly("Higher",0,4,750,60,150);
                        if (combined) fly("MaxLever",12,16,0,60,60);
                    }
                    if (i==0 || i==2 || (wide && i==1))
                        for (int hz:{30,120,240})
                        {
                            auto tag=QString::number(hz);
                            if (i==2) fly("Tail"+tag,0,0,0,hz);
                            if (i==0) { fly("Turn"+tag,25,0,0,hz); fly("Rough"+tag,5,0,0,hz); }
                            if (wide && i==1) fly("MaxClimb"+tag,12,16,0,hz,120);
                        }
                    if (combined && i==2)
                    {
                        fly("Takeover");
                        fly("GustLong",5,0,0,60,90);
                    }
                    if (i>1) { fly("Low"); fly("Retract",0,0,0,60,150); }
                    if (!combined) continue;
                    if (i!=0) fly("Turn",approach?10:25);
                }
                if (perf)
                {
                    for (int n=0;n<3;++n)
                        for (QString mode:{"Manual","Stage1","Stage2","Alone","Combined","Filter","Energy","Robust"})
                            fly(mode+"_"+QString::number(n),0,0,0,60,16);
                    continue;
                }
                if (devices)
                {
                    if (approach && i<=5)
                    {
                        fly("Retract",0,0,0,60,150);
                        fly("Extend",0,0,0,60,150);
                    }
                    continue;
                }
                fly("Hold");
                if (!study) fly("Turn",approach?10:25);
                fly("Climb",8,3,approach?20:100);
                if (i==3 && !wide)
                {
                    fly("FixedHold"); fly("FixedTurn",10); fly("FixedClimb",8,3,20);
                }
                if (!approach) { fly("Increase"); fly("MachDown"); }
                if (probe) continue;
                fly("ResponseUp",0,0,0,60,12);
                fly("ResponseDown",0,0,0,60,12);
                if (approach)
                {
                    fly("Glide",0,-result.condition.tasMps*.052336,0,60,45);
                    fly("Extend",0,0,0,60,45);
                    if (!study) fly("Retract",0,0,0,60,45);
                    if (i>4) { fly("Gear"); continue; }
                }
                else
                {
                    fly("MachUp"); fly("Transfer"); fly("Decrease");
                    fly("Accel"); fly("Decel"); fly("Reverse",5,3);
                    fly("Descend",-8,-3,-100);
                    if (!study) fly("MaxClimb",12,16,0,60,120);
                    if (!study) fly("IdleDescent",-12,-24,0,60,120);
                }
                fly("Alone",0,0,0,60,45);
                fly("TrimOff",10);
                if (i==1 || i==3) continue;
                fly("Profile",8,3,60);
                fly("Long",0,0,0,60,180);
                fly("Cross",-12); fly("Head"); if (!study) fly("Tail"); fly("Vertical"); if (!study || i!=0) fly("Turbulence",5);
                fly("DisconnectAP"); fly("DisconnectAT"); fly("ManualTrim");
                fly("LawLoss",0,0,0,60,12); fly("TakeLever",0,0,0,60,14);
                fly("Record",5,2,20,60,35);
                for (int hz:{30,60,120,240})
                {
                    auto suffix=QString::number(hz);
                    fly("Increase"+suffix,0,0,0,hz);
                    fly("Gust"+suffix,5,0,0,hz,18);
                    fly("TakePower"+suffix,10,0,0,hz,15);
                    fly("Capture"+suffix,8,3,approach?20:100,hz);
                }
            }
        }
        if (cues) cues->finish();
        if (moments) moments->finish();
        cases.finish(); costs.finish();
        return 0;
    }
    catch(const std::exception& e){ fprintf(stderr,"%s\n",e.what());return 21; }
}
