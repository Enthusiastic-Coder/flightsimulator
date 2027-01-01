#pragma once
#include "WheelDynamics.h"
#include <algorithm>
#include <cmath>

// Isolated study only. All torques in N m, signed speeds in m/s.
// No reference estimate or controller ever writes a kinematic state.
namespace AntiLock {
enum State {Inactive, Build, Hold, Release, Recover};
inline double slip(double v,double rim){
    return (v<0?-1.:1.)*(v-rim)/std::max(1.,std::abs(v));
}
struct Speed {
    double omega=0,radius=0,road=0,side=0,load=0;
    double rim()const{return radius*omega;}
    bool contact()const{return load>0.;}
};
struct Config {
    int distribution=2,logic=1,hz=100,reference=0,sensor=0;
    double build=6,dump=20;
    int surface=0;
    double threshold=.04;
};
struct Channel {
    State state=Inactive;
    double measured=0,delay=0,reference=0,ratio=0,accel=0,angle=0;
    double normal=0,share=0,target=0,pressure=0,capacity=0;
    double locked=0,severe=0,excess=0,eligible=0,active=0,first=-1;
    double lastRelease=-1,worstRecovery=0,estimateError=0;
    int releases=0,missed=0;
    bool present=false,valid=false;
    void sense(Speed s,int sensor,double h,bool dropout){
        const double rim=s.rim();
        valid=s.contact() && !dropout && std::isfinite(rim) && std::abs(rim)<150;
        if(!valid){++missed;accel=0;return;}
        const double sample=sensor?.05*std::round(rim/.05):rim;
        const double prior=measured;
        measured=!present || !sensor?sample:prior-std::expm1(-h/.015)*(delay-prior);
        delay=sample;
        accel=present && h>0?(measured-prior)/h:0;
    }
    void decide(double now,const Config& cfg){
        const double a=std::abs(reference);
        ratio=slip(reference,measured);
        if(!valid){state=Release;return;}
        if(a<1. || (state==Inactive && a<1.5)){state=Inactive;return;}
        const double decel=reference<0?accel:-accel;
        if(ratio>=cfg.threshold || (decel>18 && ratio>.008))state=Release;
        else if(state==Release && ratio>.009)state=Release;
        else if(ratio>.5*cfg.threshold)state=Hold;
        else if(state==Release || (state==Recover && ratio>.003))state=Recover;
        else state=Build;
        if(lastRelease>=0 && ratio<.05 && state!=Release){
            worstRecovery=std::max(worstRecovery,now-lastRelease);lastRelease=-1;
        }
    }
    void advance(double h,const Config& cfg,double pedal){
        const double rate=state==Release?-cfg.dump:state==Hold?0.:
                          state==Recover?.35*cfg.build:cfg.build;
        const double prior=pressure;
        pressure=std::clamp(pressure+rate*h,0.,pedal);
        if(pressure>target)pressure=std::min(pedal,std::max(target,prior-cfg.dump*h));
    }
};
struct Controller {
    Config cfg;
    Channel wheel[4];
    double clock=0,next=0,last=0,period=0,estimate=0,bank=0,curve=0;
    double maxInterval=0,minInterval=1e9;
    int ticks=0;
    bool sampled=false;
    static int slot(const WheelDynamics::Patch& p){return (p.arm.z>0?2:0)+(p.arm.x>0);}
    static Speed sample(const WheelDynamics::Patch& p){
        return {p.omega,p.radius,p.velocity*p.t,p.velocity*p.s,p.normal};
    }
    double gripFactor(int i)const{
        const int pattern=cfg.surface;
        bool low=false;
        switch(pattern){
        case 1:low=i<2;break;
        case 2:low=i>=2;break;
        case 3:low=i==0;break;
        case 4:low=i==1;break;
        case 5:low=i==0||i==3;break;
        case 6:low=i==1||i==2;break;
        case 7:case 8:{
            const double start=3.+.15*((i>=2)^(pattern==8));
            low=clock>=start && clock<start+1;break;
        }
        case 9:low=i==0 && clock>=3 && clock<3.2;break;
        default:return 1;
        }
        return low?.35:1.;
    }
    void update(WheelDynamics::Set& set,double mass,double h,double front){
        const bool tick=clock+1e-10>=next;
        if(tick){
            period=clock-last;last=clock;
            if(ticks){minInterval=std::min(minInterval,period);maxInterval=std::max(maxInterval,period);}
            ++ticks;
            // No duplicate evaluations when the requested clock exceeds physics.
            next=(std::floor(clock*cfg.hz+1e-8)+1)/cfg.hz;
        }
        sampled=tick;
        const double alpha=-std::expm1(-h/.04);
        double fastest=0,axle[2]{};
        for(int j=0;j<set.count;++j){
            auto& p=set.points[j];const int i=slot(p);auto& c=wheel[i];
            p.mu*=gripFactor(i);
            auto s=sample(p);
            c.angle+=p.omega*h;
            c.normal=clock?c.normal+alpha*(s.load-c.normal):s.load;
            axle[i/2]+=c.normal;
            if(tick){
                const bool dropout=cfg.sensor==2 && i==0 && clock>=3 && clock<3.09;
                c.sense(s,cfg.sensor,period,dropout);
                if(c.valid && std::abs(c.measured)>std::abs(fastest))fastest=c.measured;
            }
        }
        if(tick){
            if(cfg.reference==2 && set.demand>0 && std::abs(estimate)>0)
                estimate=std::copysign(std::max(std::abs(fastest),std::abs(estimate)-3.5*period),estimate);
            else estimate=fastest;
        }
        const double total=axle[0]+axle[1];
        State previous[4]{};
        for(int j=0;j<set.count;++j){
            auto& p=set.points[j];const int i=slot(p);auto& c=wheel[i];
            auto s=sample(p);previous[i]=c.state;
            double fixed=cfg.distribution==1?.58:front;
            c.share=.5*(i<2?fixed:1-fixed);
            if(cfg.distribution>=3 && total>1)
                c.share=.05+.8*(cfg.distribution==3?.5*axle[i/2]:c.normal)/total;
            c.target=2*c.share*set.demand;
            c.capacity=.125*mass*9.80665*p.radius;
            if(tick){
                c.reference=cfg.reference?estimate:s.road;
                if(cfg.logic && set.demand>0)c.decide(clock,cfg);
                else {c.ratio=slip(c.reference,c.measured);c.state=Inactive;}
            }
            if(cfg.distribution==5 && total>1){
                // Lane geometry feed-forward with a fixed friction prior.
                // No measured radial error, heading or yaw enters this cap.
                const double q=c.reference*c.reference*curve;
                const double lateral=std::abs(q*std::cos(bank)-9.80665*std::sin(bank));
                const double normal=9.80665*std::cos(bank)+q*std::sin(bank);
                const double room=std::sqrt(std::max(0.,std::pow(.26794919243*normal,2)-lateral*lateral));
                c.target=std::min(c.target,.96*room*mass*c.normal/total*p.radius/c.capacity);
            }
            c.target=std::min(c.target,1.);
            if(!s.contact() || set.demand<=0){
                c.pressure=0;c.state=Inactive;c.target=0;c.lastRelease=-1;
                if(!s.contact()){c.present=false;c.valid=false;}
            }else if(tick)c.present=c.valid;
        }
        // Select-low on each axle for the optional coordinated comparison.
        if(tick && cfg.logic==2)for(int i:{0,2}){
            auto& a=wheel[i];auto& b=wheel[i+1];
            if(a.present && b.present && (a.state==Release || b.state==Release))
                a.state=b.state=Release;
        }
        double sum=0;
        for(int i=0;i<4;++i){
            auto& c=wheel[i];
            if(c.state==Release && previous[i]!=Release){
                if(c.first<0)c.first=clock;
                if(c.lastRelease<0)c.lastRelease=clock;
                ++c.releases;
            }
            if(c.state==Release || c.state==Recover || c.state==Hold)c.active+=h;
            if(c.target<=0 && set.demand<=0)c.pressure=0;
            else c.advance(h,cfg,set.demand);
            sum+=c.pressure;
        }
        const double scale=sum>2*set.demand?2*set.demand/sum:1;
        for(int j=0;j<set.count;++j){
            auto& p=set.points[j];auto& c=wheel[slot(p)];
            c.pressure*=scale;p.brake=c.pressure*c.capacity;
            auto s=sample(p);
            const double a=std::abs(s.road),k=slip(s.road,s.rim());
            if(s.contact() && a>1 && std::abs(s.rim())<.05)c.locked+=h;
            if(s.contact() && a>3 && set.demand>0){
                c.eligible+=h;
                if(k>.8)c.severe+=h;
                c.excess+=h*std::pow(std::max(0.,k-cfg.threshold),2);
                c.estimateError+=h*std::pow(c.reference-s.road,2);
            }
        }
        clock+=h;
    }
};
}
