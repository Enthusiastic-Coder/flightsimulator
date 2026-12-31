#pragma once
#include "WheelStudy.h"
#include <QFile>
#include <QTextStream>
#include <QDir>
#include <map>

struct WheelLedger {
    struct Account {
        QString name;
        double lastU=0,spin=0,elastic=0,normal=0,tyre=0,input=0,brake=0,loss=0,peak=0,impulse=0,lateral=0;
        int calls=0,positive=0;
    };
    static inline thread_local WheelLedger* current=nullptr;
    std::map<const void*,Account> byWheel;
    QFile samples,energy;
    QTextStream detail,totals;
    QString name;
    int hz=0;
    double t=0,initial=0,r0=0;
    bool trace=false;
    explicit WheelLedger(const QDir& path):
        samples(path.filePath("ContactTicks.csv")),energy(path.filePath("Mechanical.csv")),
        detail(&samples),totals(&energy) {}
    bool open(){
        if(!samples.open(QIODevice::WriteOnly|QIODevice::NewOnly)||
           !energy.open(QIODevice::WriteOnly|QIODevice::NewOnly))return false;
        detail.setRealNumberPrecision(11);
        totals.setRealNumberPrecision(13);
        detail<<"case,hz,parent_s,id,call,dt,v,side,vn,preSpin,postSpin,fx,fy,N,capacity,slip,angleRad,spinJ,springJ,inputJ,brakeJ,normalWorkJ,chassisJ,contactResidualJ\n";
        totals<<"case,hz,time,id,translationJ,rotationJ,gravityJ,spinJ,springJ,normalWorkJ,tyreWorkJ,driveDeltaJ,brakeJ,contactResidualJ,peakGrip,positiveTicks,longNs,sideNs,systemDeltaJ\n";
        return true;
    }
    template<class Body> double chassis(Body& b, double& k,double& a,double& p){
        const auto w=b.angularVelocity();
        k=.5*b.getMass()*(b.velocity()*b.velocity());
        a=.5*(w*(b.inertiaMatrix()*w));
        p=b.getMass()*9.80665*(b.position().Magnitude()-r0);
        return k+a+p;
    }
    template<class Body,class Wheels> void begin(QString id,int rate,Body& b,Wheels& wheels){
        byWheel.clear(); name=id;hz=rate;
        r0=b.position().Magnitude();
        double k,a,p;
        initial=chassis(b,k,a,p);
        trace=id.contains("fullBrake") || (rate==60 && (id.contains("coast")||id=="park"||id=="ride"));
        for(auto& [key,g]:b.forceGeneratorMap())for(auto* w:wheels)if(g==w){
            auto& s=w->spring();
            auto& x=byWheel[&s];
            x.name=QString::fromStdString(key);
            x.lastU=-s.getWheelSpeed();
            const auto m=s.usesAircraftWheelContact()?s.aircraftWheelParameters().inertia/std::pow(s.getWheelRadius(),2):.5*s.springMass();
            x.spin=.5*m*x.lastU*x.lastU;
            x.elastic=.5*s.staticCompressionLoad()*(s.unloadedLength()-s.separatorDistance());
            initial+=x.spin+x.elastic;
        }
        current=this;
        WheelStudy::observer=[](const void* key,const WheelStudy::Sample& s){current->sample(key,s);};
    }
    void sample(const void* key,const WheelStudy::Sample& r){
        auto it=byWheel.find(key); if(it==byWheel.end())return;
        auto& x=it->second;
        const double start=.5*r.m*r.u*r.u;
        const double input=start-x.spin;
        const double tyre=r.dt*(r.x*r.v+r.y*r.w);
        const double normal=r.dt*r.n*r.vn;
        x.spin=.5*r.m*r.end*r.end;
        const double residue=tyre+x.spin-start+r.brakeJ;
        x.elastic=r.elastic;
        x.normal+=normal;x.tyre+=tyre;x.brake+=r.brakeJ;x.input+=input;x.loss+=residue;
        x.impulse+=r.x*r.dt;x.lateral+=r.y*r.dt;
        if(r.cap>0)x.peak=std::max(x.peak,std::hypot(r.x,r.y)/r.cap);
        x.positive+=residue>1e-8;
        ++x.calls;
        if(trace)detail<<name<<','<<hz<<','<<t<<','<<x.name<<','<<x.calls<<','<<r.dt<<','<<r.v<<','<<r.w<<','<<r.vn<<','<<r.u<<','<<r.end<<','<<r.x<<','<<r.y<<','<<r.n<<','<<r.cap<<','<<WheelStudy::slip(r.v,r.u)<<','<<WheelStudy::angle(r.v,r.w)<<','<<x.spin<<','<<x.elastic<<','<<input<<','<<r.brakeJ<<','<<normal<<','<<tyre<<','<<residue<<'\n';
    }
    template<class Body> void publish(double time,Body& b){
        double k,a,p;
        auto delta=chassis(b,k,a,p)-initial;
        // Stable name order across processes, independent of pointer allocation.
        std::map<QString,Account> sorted;
        for(const auto& pair:byWheel)sorted.emplace(pair.second.name,pair.second);
        for(const auto& pair:sorted)delta+=pair.second.spin+pair.second.elastic;
        for(auto& [id,x]:sorted)totals<<name<<','<<hz<<','<<time<<','<<id<<','<<k<<','<<a<<','<<p<<','<<x.spin<<','<<x.elastic<<','<<x.normal<<','<<x.tyre<<','<<x.input<<','<<x.brake<<','<<x.loss<<','<<x.peak<<','<<x.positive<<','<<x.impulse<<','<<x.lateral<<','<<delta<<'\n';
    }
    static void end(){WheelStudy::observer=nullptr;current=nullptr;WheelStudy::mode=WheelStudy::Reference;}
    ~WheelLedger(){end();}
};
