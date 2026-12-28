#include "AirbusFlightControl.h"

#include <cstdio>
#include <limits>

int main()
{
    using namespace AirbusFBW;
    int failures=0;
    const auto check=[&](bool condition,const char* description) {
        if (condition) return;
        std::fprintf(stderr,"%s\n",description);
        ++failures;
    };
    for (const auto& p:{a320,a380})
    {
        State s;
        s.tas=130; s.cas=235; s.mach=.4; s.qbar=8100; s.valid=true;
        s.mass=p.mass; s.pitchInertia=p.pitchInertia; s.rollInertia=p.rollInertia; s.yawInertia=p.yawInertia;
        s.alphaProt=12; s.alphaMax=16; s.vmax=330; s.envelope=true;
        Settings normal;
        normal.law=Law::Normal;
        constexpr auto dt=1./60;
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
    }
    return failures!=0;
}
