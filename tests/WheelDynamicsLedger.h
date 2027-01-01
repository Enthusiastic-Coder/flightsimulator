#pragma once
#include "WheelDynamics.h"
#include <map>
#include <QDir>
#include <QFile>
#include <QTextStream>

struct WheelDynamicsLedger {
    struct Row {
        QString id;
        WheelDynamics::Patch last;
        double heat=0,input=0,work=0,jx=0,jy=0,peak=0,gain=0,dt=0,lock=-1,impulseError=0;
        int calls=0,positive=0,transitions=0;
        double lockedSeconds=0,recovered=-1,maxTorqueError=0;
    };
    std::map<SpringModel*,Row> rows;
    QFile file;
    QTextStream stream;
    QString name;
    double time=0,r0=0,initial=0;
    int hz=0;
    static inline thread_local WheelDynamicsLedger* current=nullptr;
    explicit WheelDynamicsLedger(const QDir& path):file(path.filePath("Dynamics.csv")),stream(&file){}
    bool extended=false;
    bool open(){
        if(!file.open(QIODevice::WriteOnly|QIODevice::NewOnly))return false;
        stream.setRealNumberPrecision(14);
        stream<<"case,hz,t,id,dt,calls,I,R,v,side,omega,rim,slip,angle,N,cap,fx,fy,requestX,requestY,brakeDemandNm,brakeNm,driveNm,reactionNm,alpha,heatJ,inputJ,workJ,maxGainJ,positive,peakGrip,Jx,Jy,lock,transitions,angularError,spinJ,springJ,translationJ,rotationJ,gravityJ,deltaJ,residualJ";
        if(extended)stream<<",lockedSeconds,recovered,torqueExcess";
        stream<<'\n';
        return true;
    }
    static double stored(SpringModel& s){
        return .5*s.staticCompressionLoad()*(s.unloadedLength()-s.separatorDistance());
    }
    template<class Body> void begin(QString label,int rate,Body& b,WheelDynamics::Set& set){
        name=label;hz=rate;time=0;
        r0=b.position().Magnitude();
        initial=.5*b.getMass()*(b.velocity()*b.velocity());
        rows.clear();
        for(auto& [id,g]:b.forceGeneratorMap())if(auto* w=dynamic_cast<WheelSpringForceGenerator*>(g)){
            auto& s=w->spring();
            rows[&s].id=QString::fromStdString(id);
            initial+=stored(s)+set.scale*std::pow(s.getWheelSpeed()/s.getWheelRadius(),2);
        }
        current=this;
        set.observe=[](const WheelDynamics::Patch& p,double dt){
            auto& r=current->rows.at(p.spring);
            if(r.calls && (p.normal>0)!=(r.last.normal>0))++r.transitions;
            r.last=p;r.dt=dt;++r.calls;
            r.heat+=p.heat;r.input+=p.input;r.work+=p.work;r.jx+=p.x;r.jy+=p.y;
            r.peak=std::max(r.peak,p.peak);
            r.gain=std::max(r.gain,p.maxGain);r.positive+=p.maxGain>1e-8;
            r.impulseError=std::max(r.impulseError,std::abs(p.inertia*(p.omega-p.initial)-p.drive*dt+p.brakeImpulse+p.radius*p.x));
            if(current->extended){
                r.maxTorqueError=std::max(r.maxTorqueError,std::abs(p.brakeImpulse/dt)-p.brake);
                if(p.brake>0 && std::abs(p.freeSpeed)>1 && std::abs(p.omega*p.radius)<.05)
                    r.lockedSeconds+=dt;
                if(r.lock>=0 && r.recovered<0 && std::abs(p.omega*p.radius)>.25)
                    r.recovered=r.calls*dt;
            }
            if(r.lock<0 && p.brake>0 && std::abs(p.freeSpeed)>1 && std::abs(p.omega*p.radius)<.05)r.lock=r.calls*dt;
        };
    }
    template<class Body> void publish(double t,Body& b){
        const auto w=b.angularVelocity();
        const double k=.5*b.getMass()*(b.velocity()*b.velocity()),a=.5*(w*(b.inertiaMatrix()*w));
        const double g=b.getMass()*9.80665*(b.position().Magnitude()-r0);
        double delta=k+a+g-initial,balance=0;
        std::map<QString,const Row*> ordered;
        for(auto& [key,r]:rows)ordered[r.id]=&r;
        for(auto& [id,r]:ordered){
            if(!r->calls)throw std::runtime_error("missing wheel observation");
            delta+=stored(*r->last.spring)+r->last.energy();
            balance+=r->work+r->input-r->heat;
        }
        for(auto& [id,r]:ordered){
            const auto& p=r->last;
            const double h=r->dt,u=p.radius*p.omega;
            stream<<name<<','<<hz<<','<<t<<','<<id<<','<<h<<','<<r->calls;
            for(double v:{p.inertia,p.radius,p.freeSpeed,p.side,p.omega,u,WheelStudy::slip(p.freeSpeed,u),
                WheelStudy::angle(p.freeSpeed,p.side),p.normal,p.mu*p.normal,p.x/h,p.y/h,p.requestX/h,p.requestY/h,
                p.brake,p.brakeImpulse/h,p.drive,-p.radius*p.x/h,(p.omega-p.initial)/h,r->heat,r->input,r->work,
                r->gain,double(r->positive),r->peak,r->jx,r->jy,r->lock,double(r->transitions),r->impulseError,
                p.energy(),stored(*p.spring),k,a,g,delta,delta-balance})stream<<','<<v;
            if(extended)stream<<','<<r->lockedSeconds<<','<<r->recovered<<','<<r->maxTorqueError;
            stream<<'\n';
        }
    }
    ~WheelDynamicsLedger(){if(current==this)current=nullptr;}
};
