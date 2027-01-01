#pragma once
// Process-local calibration flags, never set by normal startup or replay.
namespace ImpactExperiment {
inline thread_local int mode=0, mass=0, rate=0;
inline thread_local bool reverse=false, noEngine=false, wheelsOnly=false;
inline bool unrestricted(){return mode==3;}
inline bool coupled(){return mode>=2;}
struct SlopeScope {
    SlopeScope(bool engineOff,bool wheel){noEngine=engineOff;wheelsOnly=wheel;}
    ~SlopeScope(){noEngine=wheelsOnly=false;}
};
}
