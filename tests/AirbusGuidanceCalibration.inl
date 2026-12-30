// Reuse the same production trim, wind field, telemetry and guards as Stage 1.
int FlightCalibration::testGuidance()
{
    using namespace AirbusAP;
    if (difference(1,359)!=2 || difference(359,1)!=-2 || bearing(-360)!=0) return 1;
    for (const auto& config:{AirbusAP::a320,AirbusAP::a380})
    for (int hz:{30,60,120,240})
    {
        Controller ap;
        AirbusFBW::State s;
        s.tas=100; s.qbar=6000; s.valid=s.alphaEnvelope=true; s.alphaProt=12;
        AirbusFBW::Pilot pilot;
        AirbusFBW::Diagnostic law;
        law.phase=AirbusFBW::Phase::Flight;
        Navigation nav{359,1,100,3000,0};
        auto step=[&](){return ap.update(1./hz,s,law,pilot,config,200,true,nav);};
        ap.request(true);
        for(int i=0;i<2*hz;++i) if(!step()) return 2;
        const auto& d=ap.diagnostics();
        ap.select(Lateral::Heading,1);
        ap.select(Vertical::Speed,4,3100.);
        if(!step() || d.demand.bankTarget<=0 || d.demand.deltaNz<=0 || !d.path.armed) return 3;
        nav.climb=4; nav.altitude=3075;
        ap.select(Lateral::Track,359);
        if(!step() || d.path.error!=-2 || d.path.vertical!=Vertical::Capture) return 4;
        nav.groundSpeed=.01;
        if(!step() || d.path.lateral!=Lateral::Attitude || !d.path.lateralLimit) return 5;
        nav.groundSpeed=70; nav.altitude=3100; nav.climb=.1;
        if(!step() || d.path.vertical!=Vertical::Altitude || d.path.lateral!=Lateral::Attitude) return 6;
        ap.select(Vertical::Speed,-3,3200.);
        ap.select(Lateral::TrackHold);
        if(!step() || d.path.armed || !d.path.verticalLimit || d.path.direction!=1) return 7;
        ap.select(Vertical::Speed,-20,3000.);
        nav.climb=1;
        for (int i=0;i<20*hz;++i)
            if(!step() || !std::isfinite(d.demand.deltaNz) || std::abs(d.demand.deltaNz)>config.maxDeltaNz) return 8;
        if(!d.path.armed || d.demand.deltaNz>=0 || !d.path.verticalLimit) return 9;
        pilot.processed.roll=.099;
        if(!step()) return 10;
        pilot.processed.roll=.1;
        if(step() || d.requested()) return 11;
        pilot={};
        ap.request(true);
        if(!step() || d.path.selected()) return 12;
        ap.select(Lateral::Heading,180);
        law.flags=AirbusFBW::Alpha;
        if(step() || d.active()) return 13;
    }
    return 0;
}

int FlightCalibration::runGuidance(const QString& directory,GuidanceSuite suite)
{
    const bool quick=suite==GuidanceSuite::Probe;
    const bool performance=suite==GuidanceSuite::Performance;
    const bool energy=suite==GuidanceSuite::Energy;
    using namespace AirbusAP;
    using L=Lateral;
    using V=Vertical;
    try
    {
        QDir output(directory);
        if (!QDir().mkpath(output.filePath("Telemetry"))) return 20;
        QDir raw(output.filePath("Telemetry"));
        if (performance)
        {
            ValidationTable kernel(output,"ComponentPerformance","aircraft,operation,batch,mean_us,checksum");
            Atmosphere::Field field;
            const GPSLocation origin(36.1512,-5.3497,300);
            auto wind=uniformTestWind({4,0,2});
            wind.turbulenceRms=.45;
            field.configure(wind,origin,0);
            for (bool large : {false,true})
            {
                AirbusAP::Controller ap;
                AirbusFBW::State s;
                s.valid=s.alphaEnvelope=true;
                s.tas=220; s.qbar=8500; s.alphaProt=12;
                AirbusFBW::Diagnostic law;
                law.phase=AirbusFBW::Phase::Flight;
                const auto& params=large ? AirbusAP::a380 : AirbusAP::a320;
                Navigation nav{2,3,222,9500,0};
                auto bench=[&](const char* label,auto sample){
                    double checksum=0;
                    for (int j=0;j<120;++j)
                    {
                        const auto start=std::chrono::steady_clock::now();
                        for (int k=0;k<1000;++k) checksum+=sample(k);
                        const auto us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count();
                        kernel.row({large?"A380":"A320",label,QString::number(j),decimal(us/1000),decimal(checksum)});
                    }
                };
                ap.request(true);
                auto step=[&](int k){
                    nav.heading=k*.01;
                    nav.climb=k*.001;
                    auto* u=ap.update(1./60,s,law,{},params,300,true,nav);
                    return u->bankTarget+u->deltaNz;
                };
                bench("Stage1 with arbitration",step);
                ap.select(L::Heading,10);
                bench("Lateral",step);
                ap.select(V::Altitude);
                bench("Combined",step);
                bench("Snapshot",[&](int k) {
                    const auto snapshot=ap.diagnostics();
                    return snapshot.path.error*k+snapshot.demand.deltaNz;
                });
                bench("Field",[&](int k) { return field.sample(origin.position(),k*.01).total().y; });
            }
            kernel.finish();
        }
        ValidationTable cases(output,"Cases","test,status,detail,seconds,peak_roll_rate_degps,peak_pitch_rate_degps,peak_yaw_rate_degps,peak_bank_deg,peak_abs_beta_deg,peak_nz_g,peak_alpha_deg,max_actual_elevator_step_deg,flags,guard_count,native_fixture");
        ValidationTable costs(output,"StepPerformance","test,t_s,physics_us");
        for (auto type:{Aircraft::A320,Aircraft::A380})
        {
            const auto refs=lateralReferences(type);
            for (int i:{0,1,2,3})
            {
                if (energy && (type!=Aircraft::A320 || i!=3)) continue;
                if ((quick || performance) && i!=0 && i!=2) continue;
                const auto& ref=refs.at(i);
                const auto result=run(ref.input,true,false);
                const bool approach=i>=2;
                const double level=result.condition.altitudeM;
                auto runCase=[&](QString id,L lat,V vert,double angle=0,double speed=0,double change=0,int hz=60,double duration=90) {
                    FBWTest t{id};
                    t.hz=hz;
                    t.duration=approach ? std::min(duration,90.) : duration;
                    t.apTrace=t.detailed=t.trimTelemetry=true;
                    t.automaticTrim=id!="TrimOff";
                    t.spoilers=id!="NoSpoilers";
                    t.aileronTelemetry=type==Aircraft::A380;
                    t.independentAilerons=t.aileronTelemetry && id!="Linked";
                    t.engage=!id.startsWith("Manual");
                    if (id.contains("Cross")) t.wind={8,0,0};
                    if (id=="Headwind") t.wind={0,0,6};
                    if (id=="Tailwind") t.wind={0,0,-6};
                    if (id=="VerticalWind") t.wind={0,2,0};
                    if (id=="Turbulence") { t.gust={3,3,1}; t.turbulence=.45; }
                    if (id.startsWith("Protection")) t.gust={0,14,0};
                    if (id=="Disturbance") t.disturbance={2,0,3};
                    if (approach && id!="OriginalThrust" && !id.startsWith("Protection") && !performance)
                        t.throttleStep=type==Aircraft::A320 ? 13 : 24; // fixed pilot step, no feedback
                    if (id=="PowerUp") t.throttleStep=10;
                    if (id=="PowerDown") t.throttleStep=-10;
                    if (id=="Idle") t.throttleStep=-100;
                    if (id=="Banked") t.bank=8;
                    t.record=id=="Record";
                    if (energy)
                        t.throttleStep=id.section('_',-1).toDouble();
                    else if (performance) t.stepTimes=&costs;
                    t.guidanceScript=[=](TrackerAirbusRigidBody& jet,double time){
                        if (time==3)
                        {
                            if (lat!=L::Attitude) jet.selectGuidance(lat,angle);
                            if (vert!=V::Attitude) jet.selectGuidance(vert,speed,change ? std::optional<double>(level+change) : std::nullopt);
                        }
                        if (time==13 && id=="Reverse") jet.selectGuidance(L::Heading,-12);
                        if (time==22 && id=="VSReverse") jet.selectGuidance(V::Speed,-3);
                        if (time==42 && id=="VSReverse") jet.selectGuidance(V::Speed,3);
                        if (time==14 && id=="Retarget") jet.selectGuidance(V::Speed,3,level+85);
                        if (time==15 && id=="Cancel") jet.selectGuidance(V::Speed,0);
                        if (time==12 && id=="Change") jet.selectGuidance(L::Track,5);
                        if (time==23 && id=="Change") jet.selectGuidance(V::Altitude);
                        if (time==35 && id=="Change") jet.selectGuidance(L::HeadingHold);
                        if (time==40 && id=="Change") jet.selectGuidance(V::Attitude);
                        if (time==45 && id=="Change") jet.selectGuidance(L::Attitude);
                        if (time==10 && id=="Release") jet.disconnectAutopilot("Explicit disconnect");
                    };
                    flyFBWTest(raw,cases,ref,result,t,true);
                };
                if (energy)
                {
                    for(int power : {13,16,19,22,25})
                    {
                        const auto suffix="_"+QString::number(power);
                        runCase("Hold"+suffix,L::HeadingHold,V::Altitude);
                        runCase("Turn"+suffix,L::Heading,V::Altitude,10);
                        runCase("Climb"+suffix,L::Heading,V::Speed,8,3,20);
                    }
                    continue;
                }
                if (performance)
                {
                    for (int j=0;j<3;++j)
                    {
                        const QString n=QString::number(j);
                        runCase("Manual"+n,L::Attitude,V::Attitude,0,0,0,60,12);
                        runCase("Stage1"+n,L::Attitude,V::Attitude,0,0,0,60,12);
                        runCase("Lateral"+n,L::Heading,V::Attitude,5,0,0,60,12);
                        runCase("Vertical"+n,L::Attitude,V::Altitude,0,0,0,60,12);
                        runCase("Combined"+n,L::Heading,V::Altitude,5,0,0,60,12);
                    }
                    continue;
                }
                runCase("Heading",L::Heading,V::Altitude,approach?10:25);
                runCase("TrackCross",L::Track,V::Altitude,-12);
                runCase("Hold",L::HeadingHold,V::Altitude,0,0,0,60,quick?60:180);
                runCase("Climb",L::Heading,V::Speed,8,3,approach?20:100);
                runCase("Descend",L::Track,V::Speed,-8,-3,approach?-55:-100);
                if (approach) runCase("OriginalThrust",L::HeadingHold,V::Altitude);
                if (quick || i%2) continue;
                runCase("Stage1",L::Attitude,V::Attitude);
                runCase("Matched10",L::Heading,V::Altitude,10);
                runCase("TrackHold",L::TrackHold,V::Altitude);
                runCase("HeadingCross",L::Heading,V::Altitude,-12);
                runCase("Headwind",L::Track,V::Speed,5,0);
                runCase("Tailwind",L::Track,V::Speed,-5,0);
                runCase("Turbulence",L::Track,V::Altitude,5);
                runCase("NoSpoilers",L::Heading,V::Altitude,10);
                if(type==Aircraft::A380) runCase("Linked",L::Heading,V::Altitude,10);
                runCase("TrimOff",L::Heading,V::Altitude,10);
                runCase("VerticalWind",L::Attitude,V::Altitude);
                runCase("Disturbance",L::HeadingHold,V::Altitude);
                runCase("PowerUp",L::Attitude,V::Altitude);
                runCase("PowerDown",L::Attitude,V::Altitude);
                runCase("Idle",L::HeadingHold,V::Speed,0,12,0,60,180);
                runCase("ZeroVS",L::Attitude,V::Speed);
                runCase("Release",L::Heading,V::Speed,-20,2,0,60,30);
                for(int hz:{30,60,120,240})
                {
                    const auto n=QString::number(hz);
                    runCase("Protection"+n,L::Heading,V::Altitude,7,0,0,hz,18);
                    runCase("Takeover"+n,L::Heading,V::Speed,20,2,25,hz,20);
                    if (!approach)
                    {
                        runCase("HeadingHz"+n,L::Heading,V::Altitude,-15,0,0,hz,60);
                        runCase("TrackHz"+n,L::Track,V::Speed,12,3,75,hz,90);
                    }
                }
                if(approach) continue;
                runCase("SmallLeft",L::Heading,V::Attitude,-2);
                runCase("SmallRight",L::Heading,V::Attitude,2);
                runCase("Large",L::Heading,V::Altitude,-65,0,0,60,180);
                runCase("Reverse",L::Heading,V::Altitude,30,0,0,60,120);
                runCase("Banked",L::HeadingHold,V::Altitude);
                runCase("VSReverse",L::Track,V::Speed,5,3);
                runCase("VSUp",L::Heading,V::Speed,15,4);
                runCase("VSDown",L::Track,V::Speed,-10,-4);
                runCase("Retarget",L::Heading,V::Speed,3,3,35);
                runCase("Cancel",L::Track,V::Speed,-3,3,45);
                runCase("Change",L::Heading,V::Speed,15,3);
                runCase("Record",L::Heading,V::Speed,5,2,20,60,35);
                runCase("SmallCapture",L::Attitude,V::Speed,0,-1,-10);
                runCase("LargeCapture",L::Track,V::Speed,9,4,350,60,180);
            }
        }
        costs.finish();
        cases.finish();
        return 0;
    }
    catch(const std::exception& e){ fprintf(stderr,"%s\n",e.what());return 21; }
}
