#pragma once
#include "AirbusAutopilot.h"
#include <array>

// Shared per-aircraft selections. Editing a value never queues an engagement.
// Values use display units, including thousandths of Mach.
namespace AirbusFCU {
enum Field { CAS, Mach, Heading, Track, Altitude, VS };
struct Targets {
    std::array<int,6> value{210,780,0,0,0,0};
    bool mach=false, track=false;
    static constexpr int low[]={60,100,0,0,-1000,-6000};
    static constexpr int high[]={450,990,359,359,50000,6000};
    bool set(Field f,double v) {
        if (!std::isfinite(v) || v<low[f] || v>high[f]) return false;
        value[f]=int(std::round(v));
        return true;
    }
    void step(Field f,int ticks,bool coarse) {
        const double inc=f==Altitude ? (coarse?1000:100) : f==VS ? (coarse?500:100) : coarse?10:1;
        const auto v=value[f]+ticks*inc;
        set(f,f==Heading || f==Track ? AirbusAP::bearing(v) : std::clamp(v,double(low[f]),double(high[f])));
    }
    Field speed() const { return mach?Mach:CAS; }
    Field bearing() const { return track?Track:Heading; }
};

struct Panel {
    Targets targets;
    AirbusAP::Controller director;
    bool fd=false, syncLateral=false,syncVertical=false,syncSpeed=false;
    void disable() { fd=false; director.reset(); }
};
}
