#include "AirbusFlightControl.h"
#include "A380AileronSchedule.h"
#include "AirbusAutomaticPitchTrim.h"
#include "FlightEnvelopeSpeeds.h"
#include <array>
#include "MouseJoystickInput.h"

#include <cstdio>
#include <string_view>
#include <chrono>
#include <limits>

int main(int argc,char** argv)
{
    using namespace AirbusFBW;
    if (argc==2 && std::string_view(argv[1])=="--recovery")
    {
        using R=RecoveryStudy;
        if (transferBias(2,.5)!=.5 || transferBias(-2,-.5)!=-.5 ||
            transferBias(1,1)!=0 || transferBias(1,-1)!=1) return 3;
        for (auto mode:{R::Conditional,R::Combined,R::Reserve})
        {
            for (int hz:{30,60,120,240})
            {
                double bias=-1.;
                for (int i=0;i<hz;++i)
                    bias=recoveryIntegral(mode,bias,bias+2./hz,.05);
                if (bias!=0 || recoveryIntegral(mode,1,.9,.05)!=.9 ||
                    recoveryIntegral(mode,1,1.1,0)!=1.1) return 1;
            }
        }
        if (coordinateTrim(R::Original,.1,1) || !coordinateTrim(R::TrimGate,.1,0) ||
            coordinateTrim(R::Combined,0,0) || !coordinateTrim(R::Reserve,0,-1) ||
            recoveryIntegral(R::Original,1,2,.1)!=2) return 2;
        return 0;
    }
    if (argc==2)
    {
        std::puts("aircraft,samples,median_us,p95_us,p99_us,checksum");
        for (const auto* p:{&AirbusAutoTrim::a320,&AirbusAutoTrim::a380})
        {
            AirbusAutoTrim::Computer trim;
            std::array<double,100> timings{};
            double checksum=0;
            for (auto& elapsed:timings)
            {
                const auto start=std::chrono::steady_clock::now();
                for (int tick=0;tick<10000;++tick)
                {
                    const double elevator=2.+(tick%7)*.08;
                    checksum+=trim.update(1./60,{elevator,elevator,0,0},*p).value_or(0.);
                }
                elapsed=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count()/10000;
            }
            std::sort(timings.begin(),timings.end());
            std::printf("%s,1000000,%.8f,%.8f,%.8f,%.8f\n",p==&AirbusAutoTrim::a320 ? "A320" : "A380",
                timings[50],timings[95],timings[99],checksum);
        }
        return 0;
    }
    int failures=0;
    const auto check=[&](bool condition,const char* description) {
        if (condition) return;
        std::fprintf(stderr,"%s\n",description);
        ++failures;
    };
    for (const auto* p:{&AirbusFBW::a320,&AirbusFBW::a380})
    {
        using AirbusFlare::Mode;
        constexpr double dt=1./60;
        AirbusFlare::Computer flare;
        AirbusFlare::Input s{true,true,true,false,false,p->flare.entryMetres-1,-3,3,0,.15,-5.25,-1,75};
        check(flare.update(dt,s,p->flare).mode==Mode::Standby,"Flare captured a low-altitude reset");
        s.clearance=p->flare.entryMetres+8;
        check(flare.update(dt,s,p->flare).mode==Mode::Armed,"Flare did not arm on the approach");
        s.clearance=p->flare.entryMetres-.1;
        const auto entry=flare.update(dt,s,p->flare);
        check(entry.mode==Mode::Flare && entry.holdTrim && std::abs(entry.target-s.previous)<1.e-8,
            "Flare entry did not preserve the pitch command");
        s.clearance=p->flare.cueMetres-.1;
        const auto cue=flare.update(dt,s,p->flare);
        check(p->flare.pitchWashout ? cue.referencePitch<entry.entryPitch : cue.referencePitch==entry.entryPitch,
            "Flare reference did not follow the aircraft-specific cue");
        s.pitch=4;
        s.pitchRate=1.1;
        s.groundSpeed=70;
        s.clearance=p->flare.cueMetres*.5;
        const auto terms=flare.update(dt,s,p->flare);
        check(std::abs(terms.target-(terms.seed+terms.pilotTerm+terms.rateTerm+terms.restoringCue))<1.e-8,
            "Flare diagnostic terms did not reconcile with the elevator target");
        check(p->flare.pitchWashout ? terms.speedCue==0 : std::abs(terms.speedCue-.25)<1.e-8,
            "Incorrect speed-cue diagnostic or A320 speed-cue leakage");
        s.loaded=true;
        check(flare.update(dt,s,p->flare).mode==Mode::Touchdown,"Flare did not transition at wheel contact");
        s.loaded=false;
        for (int i=0;i<80;++i)
            check(flare.update(dt,s,p->flare).mode==Mode::Touchdown,"Flare recaptured during a low bounce");
        s.goAround=true;
        const auto exit=flare.update(dt,s,p->flare);
        check(exit.mode==Mode::GoAround && exit.blend==0,"Bounce go-around retained flare authority");

        AirbusFBW::Computer computer;
        AirbusFBW::Settings settings;
        settings.law=Law::Normal;
        settings.flare=true;
        AirbusFBW::State aircraft;
        aircraft.valid=aircraft.alphaEnvelope=aircraft.flareLandingConfiguration=true;
        aircraft.mass=p->mass; aircraft.pitchInertia=p->pitchInertia;
        aircraft.rollInertia=p->rollInertia; aircraft.yawInertia=p->yawInertia;
        aircraft.tas=75; aircraft.cas=140; aircraft.qbar=3200; aircraft.flap=25;
        aircraft.alpha=4; aircraft.alphaProt=9; aircraft.alphaMax=11;
        aircraft.verticalSpeed=-3;
        aircraft.flareClearance=p->flare.entryMetres+10;
        computer.update(dt,{},aircraft,*p,settings);
        aircraft.flareClearance=p->flare.entryMetres-1;
        for (int i=0;i<45;++i)
            aircraft.actual=computer.update(dt,{},aircraft,*p,settings);
        check(computer.diagnostics().flare.blend==1,"Airborne flare failed to blend into pitch control");
        aircraft.alpha=12;
        const auto before=aircraft.actual.pitch;
        const auto after=computer.update(dt,{},aircraft,*p,settings);
        check(computer.diagnostics().flare.protectionPriority && computer.diagnostics().pitchPriority==Alpha,
            "Flare displaced the existing alpha protection");
        check(std::abs(after.pitch-before)<=p->surfaceRate*dt+1.e-8,"Flare protection handover bypassed elevator slew");
    }
    for (const auto& params:{AirbusAutoTrim::a320,AirbusAutoTrim::a380})
    {
        using AirbusAutoTrim::Status;
        constexpr double dt=1./60;
        AirbusAutoTrim::Computer trim;
        AirbusAutoTrim::Input input{.1,.1,1,1};
        for (int i=0;i<300;++i)
            check(!trim.update(dt,input,params),"Automatic trim moved inside deadband");
        for (const int sign:{-1,1})
        {
            trim.reset(Status::Off);
            input={3.*sign,3.*sign,1,1};
            for (int i=0;i<60;++i)
                check(!trim.update(dt,input,params),"Automatic trim followed a short elevator pulse");
            std::optional<double> step;
            for (int i=0;i<300;++i)
                step=trim.update(dt,input,params);
            check(step && *step*sign*params.transferSign>0 &&
                std::abs(*step)<=params.rate*dt,"Automatic trim direction or rate incorrect");
            input.stabiliserL=input.stabiliserR=sign*params.transferSign*params.travel;
            check(!trim.update(dt,input,params) && trim.diagnostics().status==Status::TravelLimit,
                "Automatic trim exceeded stabiliser limit");
            input.elevatorL=input.elevatorR=-3.*sign;
            check(!trim.update(dt,input,params),"Automatic trim reversed without persistence");
            const auto saturated=input.stabiliserL;
            for (int i=0;i<500;++i)
            {
                const auto delta=trim.update(dt,input,params).value_or(0.);
                input.stabiliserL+=delta;
                input.stabiliserR+=delta;
            }
            check(std::abs(input.stabiliserL)<std::abs(saturated),"Automatic trim failed to recover from saturation");
        }
        for (const auto status:{Status::Ground,Status::Replay,Status::Manual,Status::Protection,Status::AirData})
        {
            input={-3,-3,2,2,status};
            check(!trim.update(dt,input,params) && trim.diagnostics().status==status,
                "Automatic trim ignored flight interlock");
            input.inhibit=Status::Settled;
            check(!trim.update(dt,input,params),"Automatic trim resumed immediately after an interlock");
        }
        input={-3,-3,2,2,Status::Settled,true};
        for (int i=0;i<300;++i)
            check(!trim.update(dt,input,params),"Automatic trim commanded nose-up against alpha protection");
        check(trim.diagnostics().noseUpBlocked,"Automatic trim failed to report alpha interlock");
        input.elevatorL=input.elevatorR=3;
        double recovery=0;
        for (int i=0;i<450;++i)
            recovery+=trim.update(dt,input,params).value_or(0.);
        check(recovery*params.noseUpSign<0,"Automatic trim rejected persistent nose-down recovery trim");
        input={1,-1,0,0};
        check(!trim.update(dt,input,params) && trim.diagnostics().status==Status::Asymmetric,
            "Automatic trim concealed elevator asymmetry");
        input.elevatorL=std::numeric_limits<double>::quiet_NaN();
        check(!trim.update(dt,input,params) && trim.diagnostics().status==Status::AirData,
            "Automatic trim accepted an invalid elevator sample");
        double first=0;
        for (const int hz:{60,120,240})
        {
            trim.reset(Status::Off);
            input={-2,-2,0,0};
            for (int i=0;i<20*hz;++i)
            {
                const double delta=trim.update(1./hz,input,params).value_or(0.);
                input.stabiliserL+=delta;
                input.stabiliserR+=delta;
            }
            if (hz==60) first=input.stabiliserL;
            check(std::abs(first-input.stabiliserL)<.015,"Automatic trim depends excessively on timestep");
        }
    }
    for (const auto& p:{a320,a380})
    {
        State s;
        s.tas=130; s.cas=235; s.mach=.4; s.qbar=8100; s.valid=true;
        s.mass=p.mass; s.pitchInertia=p.pitchInertia; s.rollInertia=p.rollInertia; s.yawInertia=p.yawInertia;
        s.alphaProt=12; s.alphaMax=16; s.vmax=330; s.envelope=true; s.alphaEnvelope=true;
        Settings normal;
        normal.law=Law::Normal;
        constexpr auto dt=1./60;
        {
            Computer phase;
            Settings experimental=normal;
            experimental.handover=true;
            auto state=s;
            state.alpha=5; state.pitch=12; state.vls=state.cas+3; state.recoveryClearance=90;
            auto cycle=[&](int n) {while(n-->0) phase.update(dt,{},state,p,experimental);};
            cycle(90);
            check(phase.diagnostics().unload>.001,"Eligible manual climb");
            state.wow=true;
            cycle(1);
            check(phase.diagnostics().contactLock && !phase.diagnostics().unload,"Immediate touchdown");
            state.wow=false; state.verticalSpeed=8;
            cycle(240);
            check(phase.diagnostics().contactLock && !phase.diagnostics().energyEligible,"Bounce lockout");
            state.goAround=true;
            cycle(90);
            state.wow=true;
            cycle(1);
            state.wow=false;
            cycle(100);
            check(phase.diagnostics().contactLock,"Touchdown resets dwell");
            cycle(21);
            check(!phase.diagnostics().contactLock && phase.diagnostics().unload<.01,"Gradual climb re-entry");
            cycle(90);
            check(phase.diagnostics().unload>.001,"Restored after go-around");
            Pilot forward;
            forward.processed.pitch=-1;
            phase.update(dt,forward,state,p,experimental);
            check(phase.diagnostics().protectedNz<=0,"Forward takeover");
            state.recoveryClearance=std::numeric_limits<double>::quiet_NaN();
            cycle(1);
            check(!phase.diagnostics().energyEligible && !phase.diagnostics().unload,"Invalid clearance");
            experimental.handover=false;
            state.recoveryClearance=90;
            cycle(120);
            check(!phase.diagnostics().unload,"Disabled handover");
        }
        {
            Computer studyC;
            auto c=normal;
            c.sustained=true;
            auto low=s;
            low.alpha=5; low.pitch=10; low.vls=low.cas+5;
            for (int i=0;i<90;++i)
                studyC.update(dt,{},low,p,c);
            check(studyC.diagnostics().unload>0 && studyC.diagnostics().protectedNz<1 &&
                  studyC.diagnostics().recovery==0,"Energy unloading failed");
            c.recovery=true;
            low.qbar=1600; low.alpha=14; low.pitch=19;
            studyC.update(dt,{},low,p,c);
            check(studyC.diagnostics().recovery==0,"Stacked protection");
            low.vls=0;
            studyC.update(dt,{},low,p,c);
            check(!studyC.diagnostics().energyEligible && !studyC.diagnostics().unload,"Invalid VLS");
            low.vls=low.cas; low.pitch=low.alpha-2;
            studyC.update(dt,{},low,p,c);
            check(!studyC.diagnostics().unload,"Descent release");
            Guidance ap;
            low.pitch=20;
            studyC.update(dt,{},low,p,c,nullptr,&ap);
            check(!studyC.diagnostics().energyEligible,"AP command ownership");
            Computer reference,study;
            auto options=normal;
            options.recovery=true;
            auto state=s;
            state.loadMeasured=true;
            for (int n=0;n<120;++n)
                check(reference.update(dt,{},state,p,normal).pitch==study.update(dt,{},state,p,options).pitch,
                      "Protection changed nominal pitch");
            state.alpha=state.alphaProt;
            check(reference.update(dt,{},state,p,normal).pitch==study.update(dt,{},state,p,options).pitch,
                  "High pressure gust changed");
            state.qbar=1650;
            reference.update(dt,{},state,p,normal);
            auto demand=study.update(dt,{},state,p,options);
            check(study.diagnostics().protectedNz<reference.diagnostics().protectedNz &&
                study.diagnostics().recovery>0 && demand.pitch>0 && demand.pitch<=p.surfaceRate*dt+1e-6,
                "Protection sense, priority or slew");
            state.alphaEnvelope=false;
            study.update(dt,{},state,p,options);
            check(study.diagnostics().recovery==0,"Protection used invalid envelope");
            options.law=Law::Direct;
            study.update(dt,{},state,p,options);
            check(study.diagnostics().recovery==0,"Protection leaked into Direct");
        }
        Computer a,b;
        Pilot pilot;
        pilot.processed={.25,.5,0};
        pilot.directDegrees={-8.75,12.5,0};
        check(a.update(dt,pilot,s,p,{}).roll==12.5,"Direct did not pass through manual demand");
        for (int i=0;i<180;++i)
        {
            a.update(dt,pilot,s,p,normal);
            b.update(dt/2,pilot,s,p,normal);
            b.update(dt/2,pilot,s,p,normal);
        }
        check(a.diagnostics().phase==Phase::Flight,"Airborne capture did not reach flight");
        check(a.diagnostics().command.pitch<0 && a.diagnostics().command.roll>0,"Incorrect control direction");
        check(std::abs(a.diagnostics().command.roll-b.diagnostics().command.roll)<.1,"Different roll at 60/120 Hz");
        check(std::abs(a.diagnostics().command.pitch-b.diagnostics().command.pitch)<.1,"Different pitch at 60/120 Hz");
        s.alpha=17;
        s.pitch=-22;
        s.bank=72;
        s.cas=350;
        for (int i=0;i<120;++i) a.update(dt,pilot,s,p,normal);
        check((a.diagnostics().flags & (Alpha|Bank|OverspeedAdvisory))==(Alpha|Bank|OverspeedAdvisory),
            "Alpha, bank or overspeed flag missing");
        check(a.diagnostics().nzDemand<1 && a.diagnostics().rollDemand<0,"Protection did not favour recovery");
        check(b.diagnostics().flags==0,"Controller instances share state");
        s.wow=true;
        for (int i=0;i<6;++i) a.update(dt,pilot,s,p,normal);
        check(a.diagnostics().phase==Phase::Flight,"Short wheel contact changed phase");
        for (int i=0;i<60;++i) a.update(dt,pilot,s,p,normal);
        check(a.diagnostics().phase==Phase::Ground,"Sustained contact did not recover ground authority");
        check(a.diagnostics().command.roll==12.5,"Ground command did not return to available manual authority");
        s.wow=false;
        s.valid=false;
        pilot.processed.roll=std::numeric_limits<double>::quiet_NaN();
        a.update(dt,pilot,s,p,normal);
        check(a.diagnostics().phase==Phase::Unavailable && a.diagnostics().inputLimited,
            "Invalid input did not report fallback");

        const auto mouse=MouseJoystickSettings::defaultsFor(p.mass==a320.mass ? MouseJoystickProfile::A320 : MouseJoystickProfile::A380);
        for (const auto direction:{-1.,1.})
        {
            double prior=0;
            for (const double magnitude:{0.,.10,.25,.50,.75,1.})
            {
                const auto mapped=mouse.map({direction*magnitude,direction*magnitude});
                check(mapped.roll*direction>=prior && mapped.pitch*direction>=0,"Mouse mapping reverses direction");
                prior=mapped.roll*direction;
            }
            const auto mapped=mouse.map({direction,direction});
            check(std::abs(mapped.roll-direction)<1e-12 && std::abs(mapped.pitch-direction)<1e-12,"Mouse mapping clips full authority");
        }
        s.valid=true; s.alpha=2; s.pitch=3; s.bank=0; s.cas=220; s.qbar=4000; s.tas=115;
        s.nz=3.75; s.loadMeasured=false;
        a.reset();
        pilot={};
        a.update(dt,pilot,s,p,normal);
        check(!a.diagnostics().loadMeasured && a.diagnostics().nzFiltered==1,"Unsolved load was used");
        s.loadMeasured=true;
        a.update(dt,pilot,s,p,normal);
        check(a.diagnostics().nzFiltered==3.75 && a.diagnostics().nzDemand<=2.5 &&
            a.diagnostics().command.pitch>0,"First measured high load did not command unloading");
        s.nz=1;
        s.bank=42;
        a.reset();
        a.update(dt,pilot,s,p,normal);
        check(a.diagnostics().bankTarget==33 && a.diagnostics().rollDemand<0,"Neutral engagement captured excessive bank");
        pilot.processed.roll=1;
        s.bank=71;
        a.update(dt,pilot,s,p,normal);
        check(a.diagnostics().pilotRollDemand==15 && a.diagnostics().rollDemand<0,"Pilot demand was hidden by the bank limit");
        s.bank=0;
        s.rollRate=-18;
        s.qbar=730;
        a.reset();
        for (int i=0;i<180;++i) a.update(dt,pilot,s,p,normal);
        check((a.diagnostics().positionAxes&Diagnostic::Aileron) &&
            (a.diagnostics().antiWindupAxes&Diagnostic::Aileron) &&
            a.diagnostics().integral.roll<1,"Saturated roll accumulated integral");
        pilot.processed.roll=-1;
        s.rollRate=0;
        for (int i=0;i<40;++i) a.update(dt,pilot,s,p,normal);
        check(a.diagnostics().command.roll<0,"Aileron did not reverse after saturation");
        s.alpha=17; s.pitch=-20; s.cas=56; s.tas=34; s.qbar=700;
        pilot.processed.pitch=-1;
        pilot.directDegrees.pitch=35;
        a.update(dt,pilot,s,p,normal);
        check(a.diagnostics().alphaAvailable && a.diagnostics().command.pitch>0,"Low-speed fallback blocked nose-down recovery");

        s.alpha=4; s.pitch=5; s.bank=25; s.cas=150; s.tas=80; s.qbar=3000;
        s.beta=4; s.yawRate=2; s.lateralG=.14;
        auto isolation=normal;
        isolation.yaw=false;
        isolation.coordination=true;
        a.reset();
        a.update(dt,{},s,p,isolation);
        check(a.diagnostics().yawRateTerm==0 && a.diagnostics().yawBetaTerm==0 &&
              a.diagnostics().yawCoordinationTerm!=0,"Coordination-only test included damper terms");
        isolation.yaw=true;
        isolation.coordination=false;
        a.update(dt,{},s,p,isolation);
        check(a.diagnostics().yawRateTerm!=0 && a.diagnostics().yawBetaTerm!=0 &&
              a.diagnostics().yawCoordinationTerm==0,"Damper-only test included coordination");
        a.update(dt,{{},{0,0,1},{0,0,25}},s,p,normal);
        check(a.diagnostics().damping.yaw==0,"Automatic yaw conflicted with full manual rudder");
    }
    for (const bool narrowBody : {true, false})
    {
        const auto calculate = narrowBody ? A320FlightEnvelope::calculate : A380FlightEnvelope::calculate;
        const std::array<double, 6> flaps = narrowBody ? std::array<double, 6>{0, 0, 10, 15, 20, 35}
                                                      : std::array<double, 6>{0, 0, 8, 17, 26, 33};
        const std::array<double, 6> slats = narrowBody ? std::array<double, 6>{0, 18, 18, 22, 22, 27}
                                                      : std::array<double, 6>{0, 20, 20, 20, 23, 23};
        FlightEnvelope::State state{narrowBody ? 62500. : 400000., .25, 85000., 1.05, 332., 4.,
                                    0, 0, 0., 0., false, true, true};
        for (std::size_t i = 0; i < flaps.size(); ++i)
        {
            state.flapDeg = flaps[i];
            state.slatDeg = slats[i];
            const auto advisory = calculate(state, nullptr, 0.);
            state.alphaAdvisory = false;
            state.lever = 4; // Alpha comes from the actual surfaces, independently of selection.
            const auto active = calculate(state, nullptr, 0.);
            check(advisory && active && advisory->sampledPeakAlphaDeg &&
                advisory->zeroLiftDeg < advisory->alphaProtDeg &&
                advisory->alphaProtDeg < advisory->alphaMaxDeg &&
                advisory->alphaMaxDeg < *advisory->sampledPeakAlphaDeg &&
                advisory->alphaMaxDeg == active->alphaMaxDeg &&
                advisory->tape.alphaMaxKnots && !active->tape.alphaMaxKnots,
                "Invalid measured alpha envelope or advisory gating");
            state.alphaAdvisory = true;
            state.lever = 0;
            if (!i)
                continue;
            state.flapDeg -= (flaps[i] - flaps[i-1]) * 1.e-4;
            state.slatDeg -= (slats[i] - slats[i-1]) * 1.e-4;
            const auto moving = calculate(state, nullptr, 0.);
            check(moving && advisory && std::abs(moving->alphaProtDeg - advisory->alphaProtDeg) < .01,
                  "Alpha discontinuity approaching an authored detent");
        }
        // Moving the lever back must not raise the redline while FULL surfaces remain out.
        state.lever = 3;
        state.configuration = 4;
        state.flapDeg = flaps.back();
        state.slatDeg = slats.back();
        const auto retracting = calculate(state, nullptr, 0.);
        const double fullLimit = narrowBody ? 177. : 182.;
        check(retracting && retracting->vmaxKnots == fullLimit &&
              retracting->currentFlapLimitKnots == fullLimit,
              "VMAX lost the FULL restriction before retraction");
        state.flapDeg = flaps[4];
        state.slatDeg = slats[4];
        const auto retracted = calculate(state, nullptr, 0.);
        check(retracted && retracted->vmaxKnots == (narrowBody ? 185. : 196.),
              "VMAX did not advance after CONF 3 was reached");
        state.lever = state.configuration = 0;
        const auto cleanSelected = calculate(state, nullptr, 0.);
        check(cleanSelected && cleanSelected->tape.manoeuvre != SpeedTapeEnvelope::Manoeuvre::GreenDot,
              "Green Dot appeared while the flaps or slats were still deployed");
        state.mach = .65;
        const auto unsupported = calculate(state, nullptr, 0.);
        check(unsupported && unsupported->vmaxKnots && !unsupported->sampledPeakAlphaDeg &&
              !unsupported->tape.alphaProtKnots, "Unsupported alpha data disabled a non-alpha indication");
        state.flapDeg = state.slatDeg = 0;
        state.mach = narrowBody ? .78 : .85;
        const auto cruise = calculate(state, nullptr, 0.);
        check(cruise && cruise->sampledPeakAlphaDeg && cruise->alphaMaxDeg < *cruise->sampledPeakAlphaDeg,
              "Missing clean cruise alpha envelope");
    }
    {
        using namespace A380Ailerons;
        const auto low=schedule(150,.22,4000,26,23);
        const auto cruise=schedule(276,.85,12100,0,0);
        check(low.left==25 && cruise.left==18,"Incorrect A380 scheduled travel");
        check(schedule(0,.85,12100,0,0).left==25,"Invalid schedule air data did not fall back");
        for (const auto limits : {low,cruise,Limits{16,22,.12}})
        {
            for (int i=-100;i<=100;++i)
            {
                const double request=i*.25;
                const auto a=allocate(request,limits);
                check(std::abs(a.left)<=limits.left+1.e-10 && std::abs(a.right)<=limits.right+1.e-10,
                      "Scheduled A380 aileron exceeded travel");
                check(std::abs((a.left-a.right)*.5-std::clamp(request,-limits.virtualTravel(),
                      limits.virtualTravel()))<1.e-10,"A380 allocation lost attainable roll travel");
                const auto mirror=allocate(-request,{limits.right,limits.left,limits.differential});
                check(a.left==mirror.right && a.right==mirror.left,"A380 mirrored allocation differed");
            }
        }
        check(allocate(0,low).left==0 && allocate(0,low).right==0,"A380 neutral introduced droop");
        const WingValues effectiveness{140,165,260};
        for (const double travel:{18.,20.,25.})
            for (int i=-100;i<=100;++i)
            {
                const double target=.25*i;
                const auto a=distribute(target,travel,effectiveness);
                const auto b=distribute(-target,travel,effectiveness);
                double supplied=0,capacity=0,sum=0;
                for (std::size_t j=0;j<surfacesPerWing;++j)
                {
                    check(std::abs(a.target[j])<=a.limit[j]+1.e-10 && a.limit[j]<=25 && a.target[j]==-b.target[j],
                          "Independent A380 surface allocation was asymmetric or outside its limits");
                    supplied+=a.target[j]*effectiveness[j];
                    capacity+=a.limit[j]*effectiveness[j];
                    sum+=effectiveness[j];
                }
                check(std::abs(supplied-std::clamp(target*sum,-capacity,capacity))<1.e-8,
                      "Independent A380 surface redistribution did not conserve attainable virtual command");
            }
        const auto high=distribute(10.,18.,effectiveness);
        check(high.target[0]>high.target[1] && high.target[1]>high.target[2],
              "A380 cruise allocation did not progressively unload the outboard aileron");
        for (double cas=200;cas<=340;cas+=.1)
            check(std::abs(schedule(cas,.5,7000,0,0).left-schedule(cas+.1,.5,7000,0,0).left)<.011,
                  "A380 schedule discontinuity");
    }
    return failures!=0;
}
