#pragma once
// Process-local calibration flags, never set by normal startup or replay.
namespace ImpactExperiment {
inline thread_local int mode=0, mass=0, rate=0;
// Negative disables the J2 instrumentation. Zero observes historical L3.
inline thread_local int bottom=-1, leafRate=0;
inline thread_local double parentTime=0;
inline thread_local bool firstBottom=false, firstHull=false;
// K3A single-process calibration command only.
inline thread_local int forkMethod=0, forkSpin=0;
inline thread_local bool block=false,shuffle=false,bounded=false,reported=false;
inline thread_local bool compareCompliance=false;
inline thread_local bool reverse=false, noEngine=false, wheelsOnly=false;
inline bool unrestricted(){return mode==3;}
inline bool coupled(){return mode>=2;}
struct SlopeScope {
    SlopeScope(bool engineOff,bool wheel){noEngine=engineOff;wheelsOnly=wheel;}
    ~SlopeScope(){noEngine=wheelsOnly=false;}
};
}
