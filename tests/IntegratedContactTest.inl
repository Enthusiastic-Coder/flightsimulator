#pragma once
#include "../IntegratedContact.h"
#include <chrono>
#include <cstdio>
#include <string>
namespace JointFixture {
using namespace JointLab;
inline Matrix3x3D diagonal(double a,double b,double c){return {a,0,0,0,b,0,0,0,c};}
inline int check(){
    int failures=0;
    auto test=[&](const char* key,double value,double tol=1e-7){
        const bool ok=std::abs(value)<=tol;
        std::printf("%s,%.13g,%.13g,%d\n",key,value,tol,ok);failures+=!ok;
    };
    std::puts("test,error,tolerance,pass");
    const V n(0,1,0),t(0,0,-1);
    for(double r:{-2.,0.,2.})for(double e:{0.,.3,1.})for(double u:{-25.,-1.,1.}){
        Batch b;auto& p=b.add();p.r={r,-1,0};p.n=n;p.v=n*u;p.target=e*std::max(0.,-u);
        b.solve(5,diagonal(.2,.2,.1),.005,{});
        test("normal",p.j-std::max(0.,-u)*(1+e)/(.2+r*r/10));
        test("restitution",u+b.dv.y+b.dw.z*r-(u>0?u:-e*u));
        test("nonadhesion",std::min(0.,p.j));test("passive",std::max(0.,b.work));
        test("angular",10*b.dw.z-r*p.j);
    }
    for(double m:{2.,7.}){
        // Two translating bodies with opposing off-centre impulses.
        const double a=2,b=-1,ia=5,ib=9;
        const double k=1./2+1/m+a*a/ia+b*b/ib;
        const double j=3/k,va=-3+j/2,vb=-j/m,wa=a*j/ia,wb=-b*j/ib;
        test("pair P",2*va+m*vb+6);
        test("pair orbital H",ia*wa+ib*wb+(a-b)*m*vb);
        test("pair restitution",va+a*wa-vb-b*wb);
    }
    Row spring;spring.k=120000;spring.bump=2e7;spring.onset=.12;
    for(double x:{.02,.12,.16,.25}){
        test("elastic derivative",(spring.energy(x+1e-6)-spring.energy(x-1e-6))/2e-6-spring.elastic(x),.0001);
        for(double rate:{-5.,0.,8.}){
            Batch b;auto& p=b.add();p=spring;p.depth=x;p.c=8000;p.n=n;p.v=n*rate;
            b.solve(100,diagonal(1,1,1),.002,{});
            test("damper",std::min(0.,b.loss));
            test("spring balance",std::max(0.,b.work+p.energy(x-.002*(rate+b.dv.y))-p.energy(x)));
        }
    }
    for(bool rev:{false,true})for(double sign:{-1.,1.})for(int count:{1,2,4}){
        Batch b;b.reverse=rev;
        const V v(.8,-2,sign*5),w(.1,.2,.3);
        const auto I=diagonal(200,400,300);
        for(int i=0;i<count;++i){
            auto& p=b.add();p.r={i%2?1.:-1.,-.5,i<2?-1.:1.};
            p.v=v+(w^p.r);p.n=n;p.basis(t);p.mu=.4;p.spin=sign*9;p.radius=.3;p.inertia=2;
            p.brake=1;p.drive=.1*sign;
        }
        b.solve(500,I.Inverse(),.005,w);
        V P{},H{};double dE=0;
        for(int i=0;i<count;++i){
            auto& p=b.rows[i];
            test("disk",std::max(0.,std::hypot(p.x,p.y)-p.j*p.mu));
            P+=p.impulse();H+=(p.r^p.impulse())+p.side*(p.inertia*(p.spin-p.initial));
            dE+=.5*p.inertia*(p.spin*p.spin-p.initial*p.initial);
        }
        test("carrier H",(I*b.dw-H).Magnitude());
        test("carrier P",(b.dv*500.-P).Magnitude());
        auto ke=[&](V a,V f){return 250*(a*a)+.5*(f*(I*f));};
        test("block energy",ke(v+b.dv,w+b.dw)-ke(v,w)+dE-b.work,1e-6);
        test("oblique",std::max(0.,b.work));
    }
    for(double tilt:{0.,.1,.4})for(double speed:{0.,10.}){
        Batch b;const V drift(speed,0,0),omega(.3,.1,-.2);
        for(int i=0;i<4;++i){
            auto& p=b.add();p.n=n;p.basis(t);p.mu=.267949;
            p.r={i%2?1.:-1.,0.,i<2?-1.:1.};p.deck=drift+(omega^p.r);
            p.v=drift+(omega^p.r)-p.deck+V(tilt,-1,0);
        }
        b.solve(100,diagonal(.01,.01,.01),.01,omega);
        test("bank breakaway",tilt+b.dv.x-std::max(0.,tilt-.267949),1e-6);
        test("balance",b.dv.y-1);
    }
    for(double speed:{-120.,-3.,3.}){
        // Planar time of impact inside a leaf. No velocity correction on departure.
        double gap=.001,h=.005;
        Batch b;auto& p=b.add();p.v=n*speed;p.target=-gap/h;p.n=n;
        b.solve(3,diagonal(.1,.1,.1),h,{});
        test("swept end",gap+h*(speed+b.dv.y)-std::max(0.,gap+h*speed));
    }
    test("scope",active!=nullptr);
    return failures?1:0;
}

inline int parkingCheck(){
    for(int n:{1,2,4,8,16})for(bool reverse:{false,true})for(double bank:{0.,.05,-.05}){
        Batch b;b.paired=true;b.reverse=reverse;
        for(int i=0;i<n;++i){
            auto& p=b.add();p.r={n==1?0.:i%2?.8:-.8,-.8,n<4?0.:i%4<2?-1.4:1.4};
            p.n={0,1,0};p.basis({0,0,-1});p.mu=.267949;
            p.v={bank/180,-9.80665/180,0};p.k=18000./(.06*n);p.depth=.06;
            p.c=40000./n;p.brake=500./180;p.radius=.35577;p.inertia=1.6;
        }
        b.solve(18000./9.80665,diagonal(1./3600,1./4700,1./1200),1./180,{});
        double residual=0,cap=0;
        for(int i=0;i<n;++i){
            auto& p=b.rows[i];auto v=p.v+b.delta(p);
            residual=std::max({residual,std::abs(v*p.t-p.radius*(p.spin+b.dw*p.side)),std::abs(v*p.side)});
            cap=std::max(cap,std::hypot(p.x,p.y)/(p.mu*p.j));
        }
        std::printf("%d,%d,%g,%d,%.12g,%.12g,%.12g\n",n,int(reverse),bank,b.iterations,b.error,residual,cap);
        if(!(b.error<1e-9 && residual<1e-8 && cap<=1.001 && b.iterations<128))return 1;
    }
    return 0;
}

// Fixed-basis translational and small-angle rotational rig. Each mount
// samples a prescribed road or deck. No orientation feedback or clamps.
inline int matrix(bool reverse,bool timed,bool paired=false,int correction=0){
    const double mass=1833.5,g=9.80665;
    const auto I=diagonal(3612.6822,4784.15374,1171.47155),inv=I.Inverse();
    const char* cases[]={"Park","Drop","Pitch","Roll","Single","Front","Rear","Alternating","Wave","Step",
      "Hard","Heave","Translate","SlowAccel","FastAccel","Yaw","SixAxis","Release","Cold","Warm","Roof","Corner"};
    if(timed)std::puts("case,hz,step,ns,iterations");
    else std::puts("case,hz,step,time,y,speed,roll,pitch,vn,depth,travel,bottom,load,J,H,spin,KE,rotation,spinJ,potential,spring,bump,damper,brake,sliding,deck,normalWork,numerical,closure,Perror,Herror,iterations,error,grip,active,contactTime,FL,FR,RL,RR");
    for(int index=0;index<22;++index)for(int hz:{150,180,240,480,960}){
        int id=reverse?21-index:index;
        if(paired && id!=0 && id!=1 && id!=9 && id!=10 && id!=19 && id!=4 && id!=5 && id!=11)continue;
        if(correction && hz==150)continue;
        if(timed && (hz!=180 || (id!=1 && id!=16)))continue;
        double h=1./hz;
        const bool roof=id>=20;
        V pos{},v{},angle{},w{};
        if(id==1||id==2||id==3||id==10||id==18||id==19||roof){pos.y=.15;v.y=id==10?-6:-2;}
        if(id==2)angle.x=.06;
        if(id==3||id==21)angle.z=.1;
        if(id==12)v.x=6;
        double spins[4]{},prior[4]{},duration=0;
        double previous=0;
        for(int step=0;step<(id==0 && hz==180?61:3)*hz;++step){
            const double t=step*h;
            const V oldV=v,oldW=w;
            auto kinetic=[&](){return .5*(mass*(v*v)+w*(I*w));};
            double before=kinetic(),spring=0,bump=0,spinE=0;
            v.y-=g*h;
            Batch b;b.reverse=reverse;b.paired=paired;
            b.block=correction!=0;b.shuffled=correction==5;
            b.midpoint=correction>=4;
            if(b.midpoint)b.halfGravity=.5*g*h;
            const V omega=id==15?V(0,.08,0):id==16?V(.01*std::cos(t),.03,.01*std::cos(t)):V{};
            for(int i=0;i<4;++i){
                auto& p=b.add();
                p.r={i%2?.80184:-.80184,-.8,i<2?-1.199:1.65414};
                p.n={0,1,0};p.basis({0,0,-1});p.mu=.267949;
                double masses[]={510,565,370,389};
                p.k=masses[i]*g/.06;p.c=i<2?16000:8000;
                p.onset=.16;p.bump=28e6;p.inertia=1.6;p.radius=.35577;
                p.brake=id==17 && t>=1?0:500*h;
                if(roof){
                    p.r={i%2?.65:-.65,-.78,i<2?-.127:1.15};
                    p.k=9e5;p.c=14000;p.inertia=p.radius=p.brake=p.bump=0;
                }
                double offset=0,dy=0;
                if((id==4 && i==0)||(id==5 && i<2)||(id==6 && i>=2)||id==7||id==8){
                    double a=t-(id==7?i*.2:0);
                    if(a>0 && (a<.2 || id==8)){
                        offset=.03*(1-std::cos(31.4159265359*a));dy=.03*31.4159265359*std::sin(31.4159265359*a);
                    }
                }
                if(id==9 && t>.25 && i==1)offset=.04;
                if(id==11||id==16){offset=.05*std::sin(3*t);dy=.15*std::cos(3*t);}
                if(id==16)offset+=(V(.01*std::sin(t),0,.01*std::sin(t))^p.r).y;
                p.deck=V(id==12?6:id==13?t:id==14?5*t:id==16?t*.3:0,dy,id==16?t*.4:id==17?std::min(t,.8):0)+(omega^p.r);
                if(b.midpoint){
                    // Exact average vertical speed over a continuous prescribed interval.
                    const double end=t+h;
                    if(id==11 || id==16){
                        double next=.05*std::sin(3*end);
                        if(id==16)next+=(V(.01*std::sin(end),0,.01*std::sin(end))^p.r).y;
                        p.deck.y=(next-offset)/h;
                    }
                    if(id>=4 && id<=8){
                        const double a=end-(id==7?i*.2:0);
                        const double next=((id!=4 || !i) && (id!=5 || i<2) && (id!=6 || i>=2) &&
                            a>0 && (a<.2 || id==8))?.03*(1-std::cos(31.4159265359*a)):0.;
                        p.deck.y=(next-offset)/h;
                    }
                }
                p.depth=(roof?0:.06)-pos.y-(angle^p.r).y+offset;
                p.v=v+(w^p.r)-p.deck;p.spin=spins[i];
                if(id==19)p.j=prior[i];
                auto d=std::max(0.,p.depth);
                spring+=.5*p.k*d*d;bump+=p.energy(d)-.5*p.k*d*d;
            }
            auto begin=std::chrono::steady_clock::now();
            b.solve(mass,inv,h,w);
            if(timed)std::printf("%s,%d,%d,%lld,%d\n",cases[id],hz,step,
                (long long)std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-begin).count(),b.iterations);
            v+=b.dv;w+=b.dw;angle+=(b.midpoint?(oldW+w)*.5:w)*h;
            double maxD=0,J=0,spinChange=0,grip=0,un=0,normalWork=0;
            V P{},H{};int loaded=0;
            for(int i=0;i<4;++i){
                auto& p=b.rows[i];spins[i]=p.spin;prior[i]=p.j;
                P+=p.impulse();H+=(p.r^p.impulse())+p.side*(p.inertia*(p.spin-p.initial));
                J+=p.j;loaded+=p.j>0;maxD=std::max(maxD,p.depth);
                normalWork+=p.j*((p.v+b.delta(p)*.5)*p.n);
                un=std::min(un,p.v*p.n);
                spinChange+=.5*p.inertia*(p.spin*p.spin-p.initial*p.initial);
                spinE+=.5*p.inertia*p.spin*p.spin;
                if(p.j>0)grip=std::max(grip,std::hypot(p.x,p.y)/(p.mu*p.j));
            }
            double E=before+spinE-spinChange+mass*g*pos.y+spring+bump;
            double numerical=step?E-previous:0.;
            previous=E+b.support-b.sliding-b.heat-b.loss;
            pos+=(b.midpoint?(oldV+v)*.5:v)*h;
            duration+=(loaded>0)*h;
            double closure=kinetic()-before+spinChange-b.work-b.support+mass*g*h*(oldV.y-.5*g*h);
            if(!timed){
                std::printf("%s,%d,%d",cases[id],hz,step);
                for(double x:{t,pos.y,v.Magnitude(),angle.z,angle.x,un,maxD,std::min(.16,maxD),std::max(0.,maxD-.16),
                    J/h,J,H.Magnitude(),spins[0],.5*mass*(v*v),.5*(w*(I*w)),spinE,mass*g*pos.y,spring,bump,b.loss,
                    b.heat,b.sliding,b.support,normalWork,numerical,closure,(mass*(v-oldV)+V(0,mass*g*h,0)-P).Magnitude(),
                    (I*(w-oldW)-H).Magnitude(),double(b.iterations),b.error,grip,double(loaded),duration,
                    b.rows[0].j/h,b.rows[1].j/h,b.rows[2].j/h,b.rows[3].j/h})std::printf(",%.12g",x);
                std::puts("");
            }
        }
    }
    return 0;
}
}
