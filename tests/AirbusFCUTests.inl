static int checkFcu(ValidationTable* table=nullptr)
{
    using namespace AirbusFCU;
    int failures=0;
    for (bool wide:{false,true}) {
        auto check=[&](QString id,bool ok){
            if (table) table->row({wide?"A380":"A320",id,ok?"PASS":"FAIL"});
            if (!ok) { ++failures; fprintf(stderr,"FCU %s\n",qPrintable(id)); }
        };
        Panel panel;
        auto& t=panel.targets;
        for (Field f:{CAS,Mach,Heading,Track,Altitude,VS}) {
            const int initial=t.value[f];
            t.step(f,1,false);
            check("Fine"+QString::number(f),t.value[f]==initial+(f>=Altitude?100:1));
            t.step(f,1,true);
            check("Coarse"+QString::number(f),t.value[f]==initial+(f==Altitude?1100:f==VS?600:11));
            check("Invalid"+QString::number(f),!t.set(f,NAN) && !t.set(f,t.high[f]+1));
        }
        for (Field f:{Heading,Track}) {
            t.set(f,0);t.step(f,-1,false);
            check(f==Heading?"HeadingWrap":"TrackWrap",t.value[f]==359);
            t.step(f,1,false);check("North",!t.value[f]);
        }
        AirbusAP::Diagnostic ap;
        AirbusAT::Diagnostic at;
        AirbusFBW::State s;
        s.valid=s.alphaEnvelope=true; s.qbar=5000; s.tas=130; s.alphaProt=12;
        PfdParameters p;
        auto& m=p.modes;
        auto show=[&](){presentState(p,false,panel,ap,at,s);};
        show();check("Off",m[3]=="AP OFF" && m[0]=="MAN" && !p.flightDirector.pitchCorrectionDegrees);
        AirbusFBW::Diagnostic law; law.phase=AirbusFBW::Phase::Flight;
        auto& c=panel.director;
        c.request(false);check("Law rejection",!c.diagnostics().requested());
        panel.fd=true;
        c.request(true);
        auto step=[&](){c.update(.02,s,law,{},wide?AirbusAP::a380:AirbusAP::a320,2000,true,{0,0,130,2000,0});};
        step(); c.select(L::Heading,20); c.select(V::Speed,3,2100);
        for(int k=0;k<100;++k) step();
        show();check("FD only HDG climb",m[4]=="FD" && m[3]=="AP OFF" && m[8]=="ALT ARM" &&
            p.flightDirector.bankCorrectionDegrees.value_or(0)>0 && p.flightDirector.pitchCorrectionDegrees.value_or(0)>0);
        c.select(L::Track,340); c.select(V::Speed,-3);
        for(int k=0;k<350;++k) step();
        show();check("FD TRK descent",m[2]=="TRK" && p.flightDirector.bankCorrectionDegrees.value_or(0)<0 &&
            p.flightDirector.pitchCorrectionDegrees.value_or(0)<0);
        ap=c.diagnostics(); panel.director.reset();
        at.mode=AirbusAT::Mode::Speed; at.target=135; at.selected=120; at.constrained=true;
        show();check("AP SPD bounded",m[3]=="AP" && m[0]=="SPD" && m[5]=="120>135");
        ap.path.energyLimited=true;at.high=true;at.energy=1;
        show();check("LOW E MAX",m[11]=="V/S LIM" && m[10].contains("LOW E MAX"));
        at.high=false; at.low=true;at.energy=-1;at.mode=AirbusAT::Mode::Mach;
        show();check("HIGH E IDLE",m[0]=="MACH" && m[10].contains("HIGH E IDLE"));
        ap.path.vertical=V::Capture;show();check("Capture",m[1]=="ALT*");
        ap.path.vertical=V::Altitude;show();check("Altitude",m[1]=="ALT");
        ap={};ap.mode=AirbusAP::Mode::Inhibited;ap.reason="Dynamic pressure below 1800 Pa";panel.disable();
        show();check("Low pressure withdrawal",m[13]=="LOW Q" && m[1].isEmpty() && !p.flightDirector.bankCorrectionDegrees);
        ap.reason="Mach outside alpha table";show();check("Mach withdrawal",m[13]=="MACH RNG");
        at.mode=AirbusAT::Mode::Disconnected;at.reason="Invalid air or motion data";show();
        check("Invalid AT",m[10]=="INVALID" && m[0]=="AT DISC");
        presentState(p,true,panel,ap,at,s);
        check("Replay",m[0]=="A/THR N/A" && !p.thrustTargetKnots && m[3]=="AP N/A");
    }
    return failures;
}

template<class Ref,class Result>
static void runFcuPairs(const QDir& raw,ValidationTable& cases,ValidationTable& cues,
                        const Ref& ref,const Result& result,int index)
{
    using namespace AirbusFCU;
    for (QString id:{"Manual","Heading","Track","Climb","Descend","Speed","Mach","Transfer","Limit","Takeover","Hold"}) {
        if (index>0 && id!="Manual" && id!="Hold" && id!="Limit") continue;
        for (bool panel:{false,true}) {
            const QString name=id+(panel?"_FCU":"_Base");
            FBWTest t{name};
            t.apTrace=t.thrustTrace=t.detailed=t.trimTelemetry=t.spoilers=t.automaticTrim=true;
            t.independentAilerons=t.aileronTelemetry=ref.input.aircraft==FlightCalibration::Aircraft::A380;
            t.duration=index>=2?34:id=="Limit"?120:id=="Manual"?20:75;
            t.engage=id!="Manual";
            t.options={true,true};t.options.robust=true;
            if(id=="Track") t.wind={8,0,0};
            t.guidanceScript=[&,id,panel,name](TrackerAirbusRigidBody& j,double time){
                const auto& s=j.thrustSample();
                auto& t=j.fcu.targets;
                if (time==1 && panel) press(j,FD);
                if (time==2 && id!="Manual") {
                    const bool mach=id=="Mach";
                    const int value=mach?qRound(1000*s.mach):qRound(s.cas);
                    if (panel) { if (mach) press(j,Units); t.set(t.speed(),value); press(j,AT); }
                    else j.selectAutothrust(mach,value/(mach?1000.:1.));
                }
                if (time==3 && (panel || id!="Manual")) {
                    const bool track=id=="Track";
                    const int angle=track?355:id=="Heading" || id=="Manual"?12:0;
                    const int vs=id=="Climb" || id=="Manual"?500:id=="Descend"?-500:id=="Speed"?300:id=="Limit"?3000:0;
                    const int height=qRound(j.cue().path.nav.altitude/.3048)+(vs>0?200:-200);
                    const bool arm=id=="Climb" || id=="Descend";
                    if (panel) {
                        if (track) press(j,Direction);
                        t.set(t.bearing(),angle); press(j,Select);
                        t.set(Altitude,height); t.set(VS,vs);
                        press(j,arm?Arm:vs?VsSet:AltHold);
                    } else {
                        j.selectGuidance(track?L::Track:L::Heading,angle);
                        j.selectGuidance(vs?V::Speed:V::Altitude,vs*.3048/60,arm?std::optional<double>(height*.3048):std::nullopt);
                    }
                }
                if (id=="Transfer" && (time==8 || time==24)) {
                    if (panel) { press(j,Units); press(j,Current); }
                    else j.selectAutothrust(time==8);
                }
                PfdParameters p;
                present(p,j);
                const auto& m=p.modes;
                cues.row({ref.id+"_"+name,decimal(time),m[3],m[4],m[0],m[1],m[2],m[8],m[11],m[10],
                    p.flightDirector.bankCorrectionDegrees?decimal(*p.flightDirector.bankCorrectionDegrees):QString(),
                    p.flightDirector.pitchCorrectionDegrees?decimal(*p.flightDirector.pitchCorrectionDegrees):QString(),
                    decimal(j.cue().demand.bankTarget),decimal(j.cue().demand.deltaNz),j.cue().reason});
            };
            flyFBWTest(raw,cases,ref,result,t,true);
        }
    }
}
