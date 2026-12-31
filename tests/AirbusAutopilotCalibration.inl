// Included in FlightCalibration.cpp to use the production isolated flight harness.
int FlightCalibration::testAutopilotStage1(const QString& timingDirectory)
{
    for (const auto& configuration : {AirbusAP::a320,AirbusAP::a380})
    for (int hz : {30,60,120,240})
    {
        AirbusAP::Controller ap,other;
        AirbusFBW::State s;
        s.valid=s.alphaEnvelope=true;
        s.qbar=3100; s.tas=82; s.pitch=3; s.bank=6; s.alphaProt=12;
        AirbusFBW::Diagnostic law;
        law.phase=AirbusFBW::Phase::Flight;
        law.bankTarget=5;
        AirbusFBW::Pilot pilot;
        const auto step=[&](double clearance=200){return ap.update(1./hz,s,law,pilot,configuration,clearance,true);};
        ap.request(false);
        if (step() || ap.diagnostics().mode!=AirbusAP::Mode::Inhibited) return 1;
        s.wow=true;
        ap.request(true);
        if (step()) return 2;
        s.wow=false;
        if (step()) return 3;
        ap.request(true);
        if (step(59)) return 4;
        ap.request(true);
        s.qbar=1799.99;
        if (step() || QString(ap.diagnostics().reason)!="Dynamic pressure below 1800 Pa") return 51;
        s.qbar=1800;
        if (step()) return 52;
        ap.request(true);
        const auto first=step();
        if (!first || first->deltaNz!=0 || first->bankTarget!=5 || other.diagnostics().requested()) return 5;
        s.pitch=-4;
        for (int i=0;i<2*hz;++i)
            if (!step() || ap.diagnostics().demand.deltaNz>configuration.maxDeltaNz) return 6;
        if (!ap.diagnostics().limited || ap.diagnostics().demand.bankTarget!=6) return 7;
        pilot.processed.roll=-.10;
        if (step() || !ap.diagnostics().overrideByPilot) return 8;
        pilot={};
        if (step()) return 9;
        ap.request(true);
        if (!step()) return 10;
        law.flags=AirbusFBW::Alpha;
        if (step()) return 11;
        law.flags=0;
        ap.request(true);
        s.bank=std::numeric_limits<double>::quiet_NaN();
        if (step()) return 12;
        ap.reset();
        if (ap.diagnostics().mode!=AirbusAP::Mode::Off || step()) return 13;
    }
    if (!timingDirectory.isEmpty())
    {
        QDir folder(timingDirectory);
        if (!QDir().mkpath(timingDirectory)) return 14;
        measureFlightControlCost(folder);
        ValidationTable timing(folder,"GuidancePerformance","aircraft,operation,batch,mean_us,checksum");
        for (bool heavy : {false,true})
        {
            AirbusAP::Controller ap;
            AirbusFBW::State s;
            s.valid=s.alphaEnvelope=true;
            s.qbar=9000; s.tas=150; s.alphaProt=12;
            AirbusFBW::Diagnostic law;
            law.phase=AirbusFBW::Phase::Flight;
            AirbusFBW::Pilot pilot;
            AirbusAutoTrim::Computer trim;
            const auto& params=heavy ? AirbusAP::a380 : AirbusAP::a320;
            ap.request(true);
            auto bench=[&](const char* name,auto operation){
                double sum=0;
                for (int j=0;j<200;++j)
                {
                    const auto start=std::chrono::steady_clock::now();
                    for (int i=0;i<1000;++i) sum+=operation(i);
                    const auto us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count();
                    timing.row({heavy?"A380":"A320",name,QString::number(j),decimal(us/1000),decimal(sum)});
                }
            };
            bench("AP incl arbitration",[&](int i){
                s.pitch=.01*(i%53);
                pilot.processed.roll=.001*(i%33);
                return ap.update(1./60,s,law,pilot,params,300,true)->deltaNz;
            });
            bench("Automatic trim kernel",[&](int i){
                const double e=.1*(i%21);
                return trim.update(1./60,{e,e,0,0},heavy ? AirbusAutoTrim::a380 : AirbusAutoTrim::a320).value_or(0);
            });
        }
        timing.finish();
    }
    return 0;
}

int FlightCalibration::runAutopilotStage1(const QString& directory)
{
    if (const int error=testAutopilotStage1()) return error;
    try
    {
        QDir output(directory);
        if (!QDir().mkpath(output.filePath("Telemetry"))) return 20;
        const QDir raw(output.filePath("Telemetry"));
        ValidationTable summary(output,"Cases","test,status,detail,seconds,peak_roll_rate_degps,peak_pitch_rate_degps,peak_yaw_rate_degps,peak_bank_deg,peak_abs_beta_deg,peak_nz_g,peak_alpha_deg,max_actual_elevator_step_deg,flags,guard_count,native_fixture");
        ValidationTable timing(output,"StepPerformance","test,t_s,physics_us");
        for (auto type : {Aircraft::A320,Aircraft::A380})
        {
            const auto refs=lateralReferences(type);
            for (std::size_t i=0;i<refs.size();++i)
            {
                const auto& ref=refs[i];
                const auto result=run(ref.input,true,false);
                auto make=[&](QString name,double duration=16.) {
                    FBWTest t{name};
                    t.apTrace=t.detailed=t.trimTelemetry=t.engage=t.automaticTrim=t.spoilers=true;
                    t.independentAilerons=t.aileronTelemetry=type==Aircraft::A380;
                    t.duration=duration;
                    return t;
                };
                auto execute=[&](const FBWTest& t,bool normal=true){flyFBWTest(raw,summary,ref,result,t,normal);};
                for (int variant=0;variant<5;++variant)
                {
                    const char* names[]={"DirectReject","Manual","AutoTrim","Capture","Optional"};
                    auto t=make(names[variant],i==0 ? 180 : i==1 ? 120 : i==2 ? 60 : 30);
                    t.engage=variant==0 || variant>=3;
                    t.automaticTrim=variant==2 || variant==4;
                    t.record=variant==4 && i==2;
                    t.stepTimes=&timing;
                    execute(t,variant!=0);
                }
                if (i!=0 && i!=2) continue;
                auto t=make("Cycle");
                t.cycle=true; execute(t);
                t=make("LawLoss"); t.lawLoss=true; execute(t);
                t=make("TrimOverride"); t.manualTrim=true; execute(t);
                t=make("Crosswind"); t.wind={6,0,0}; execute(t);
                t=make("Gust"); t.gust={0,3,1}; t.turbulence=.5; execute(t);
                t=make("Protection"); t.gust={0,14,0}; execute(t);
                t=make("Initial"); t.pitch=1; t.bank=3; execute(t);
                t=make("SpoilersOff"); t.spoilers=false; t.disturbance={0,0,4}; execute(t);
                if (type==Aircraft::A380)
                {
                    t=make("Linked"); t.independentAilerons=false; t.disturbance={0,0,4}; execute(t);
                }
                for (int sign : {-1,1})
                {
                    const auto suffix=QString::number(sign);
                    t=make("Pitch"+suffix); t.disturbance={sign*2.,0,0}; execute(t);
                    t=make("Roll"+suffix); t.disturbance={0,0,sign*4.}; execute(t);
                    t=make("Mouse"+suffix); t.mouse=true; t.input.roll=sign*.8; t.pulse=1; execute(t);
                    t=make("Axis"+suffix); t.input.pitch=sign*1.; t.pulse=2; execute(t);
                }
                for (int hz : {30,60,120,240})
                {
                    t=make("Combined"+QString::number(hz)); t.hz=hz; t.disturbance={2,0,4}; execute(t);
                    t=make("Transfer"+QString::number(hz)); t.hz=hz; t.cycle=true; execute(t);
                }
            }
        }
        summary.finish();
        timing.finish();
        return 0;
    }
    catch (const std::exception& e) { fprintf(stderr,"%s\n",e.what()); return 21; }
}
