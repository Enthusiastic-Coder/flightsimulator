#pragma once
#include <cstdint>
#include <cmath>
#include <algorithm>
#include <stdexcept>
namespace SuspensionStudy {
// 720000 units/s represent every study Hz, FPS and whole millisecond exactly.
// The caller owns a fresh clock per scene. Paused presentation carries no time.
struct Clock {
    static constexpr int units=720000;
    std::int64_t ticks=0, balance=0;
    int rate;
    explicit Clock(int hz):rate(hz){
        if(hz<=0 || units%hz)throw std::invalid_argument("study frequency");
    }
    double alpha() const{return double(balance)/units;}
    template<class F> int advance(int elapsed,bool paused,F step){
        if(elapsed<0)throw std::invalid_argument("negative frame");
        if(paused)return 0;
        balance+=std::int64_t(elapsed)*rate;
        int count=0;
        while(balance>=units){
            step(ticks,1./rate);
            ++ticks;++count;balance-=units;
        }
        return count;
    }
};
struct Probe {
    int mode=0,leaves=0,springs=0,queries=0,tyres=0,dampers=0,groups=0;
    double time=0,age=0,last=0,outer=0,rate=0;
    double peak=0,impulse=0,stroke=0,loaded=0,stop=0,nonWheelPeak=0;
    void sample(double dt,double load,double compression,double bump,bool wheel){
        if(!wheel){nonWheelPeak=std::max(nonWheelPeak,load);return;}
        peak=std::max(peak,load);impulse+=load*dt;
        if(load>0)loaded+=dt;
        stroke=std::max(stroke,compression);stop=std::max(stop,bump);
    }
};
inline thread_local Probe* probe=nullptr;
struct Scope {
    Probe* old=probe;
    explicit Scope(Probe& p){probe=&p;}
    ~Scope(){probe=old;}
};
inline int frame(int fps,int i){
    switch(fps){
    case 0:return (i%2?33:16)*720;
    case -1:return (8+(i*37%21))*720;
    case -2:return (i%17==4?50:16)*720;
    case -3:return (i%20==4?100:16)*720;
    case -4:return (i==8?250:16)*720;
    default:return Clock::units/fps;
    }
}
struct Oscillator {
    double x=.03,v=0;
    void midpoint(double k,double c,double m,double h,double weight){
        const double mid=(v+.5*h*(weight-k*x)/m)/(1+.5*h*(c+.5*h*k)/m);
        x+=h*mid;v=2*mid-v;
    }
};
inline int check(){
    for(int hz:{120,150,180,240,480,960})for(int fps:{15,30,45,60,90,120,144,240,0,-1,-2,-3,-4}){
        Clock clock(hz);
        int left=Clock::units*3,count=0;
        Oscillator a;
        for(int i=0;left;++i){
            int dt=std::min(left,frame(fps,i));left-=dt;
            auto update=[&](std::int64_t tick,double h){
                if(tick!=count++)throw std::logic_error("tick lost");
                a.midpoint(40000,0,400,h,0);
            };
            clock.advance(dt,true,update);clock.advance(dt,false,update);
            if(clock.alpha()<0 || clock.alpha()>=1)return 1;
        }
        if(count!=hz*3 || clock.balance || std::abs(200*a.v*a.v+20000*a.x*a.x-18)>1e-9)return 2;
        clock=Clock(hz);
        if(clock.ticks || clock.balance)return 3;
    }
    return 0;
}
}
