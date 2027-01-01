#pragma once
#include <cstdint>
#include <algorithm>
#include <limits>
#include <stdexcept>
#include <cstring>
#include <cmath>
#include <cstdio>

// A unit of credit represents one nanosecond times the configured Hz.
// Whole ticks cost exactly one billion units, including at 180 Hz.
namespace SimulationTiming {
using I=std::int64_t;
constexpr I second=1000000000;
struct Config {
    int mode=0, hz=0;
    bool interpolate=false;
};
inline Config config;
inline bool parse(const char* option, Config& out){
    for(int hz:{120,150,180,240,480,960})for(int mode:{1,2}){
        if(mode==2 && hz!=180)continue;
        char name[32];
        std::snprintf(name,sizeof name,"T%d-%d",mode,hz);
        const auto n=std::strlen(name);
        if(std::strncmp(option,name,n)==0 && (!option[n] || !std::strcmp(option+n,"-interp"))){
            out={mode,hz,option[n]!=0};
            return true;
        }
    }
    if(std::strcmp(option,"T0"))return false;
    out={};return true;
}

struct Clock {
    I ticks=0, credit=0, elapsed=0;
    int hz=180;
    static constexpr int budget=32;
    explicit Clock(int rate=180):hz(rate){
        if(hz<=0 || hz>960)throw std::invalid_argument("clock rate");
    }
    I due() const{return credit/second;}
    double alpha() const{return due()?1.:double(credit)/second;}
    I boundary(I more) const{
        // First tick whose start is not earlier than the event.
        if(more<0 || more>(std::numeric_limits<I>::max()-credit)/hz)
            throw std::overflow_error("input time");
        const I total=credit+more*hz;
        return ticks+total/second+(total%second!=0);
    }
    template<class F> int advance(I ns,bool paused,F fn){
        if(paused)return 0;
        if(ns<0 || ns>(std::numeric_limits<I>::max()-credit)/hz ||
           ns>std::numeric_limits<I>::max()-elapsed)throw std::overflow_error("frame interval");
        elapsed+=ns;credit+=ns*hz;
        int count=0;
        while(due() && count<budget){
            fn(ticks,1./hz);
            credit-=second;++ticks;++count;
        }
        return count;
    }
};
struct Sample {
    I ticks=0,leaves=0,wall=0,debt=0,retired=0,remainder=0;
    double alpha=0,physicsMs=0,frameMs=0;
    int work=0;
};
inline thread_local Sample live;
inline thread_local bool recordingTick=false;
struct RecordingScope {
    bool prior=recordingTick;
    RecordingScope(){recordingTick=true;}
    ~RecordingScope(){recordingTick=prior;}
};
}
