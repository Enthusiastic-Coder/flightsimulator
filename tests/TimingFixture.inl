#include "PresentationPose.h"
#include "AudiPresentation.h"
static int timingFixture(int part){
    using namespace SimulationTiming;
    if(part==1){
        for(double sign:{-1.,1.}){
            AudiPresentation::Pair w;
            w.capture(&w,{sign*359.99*180./glm::pi<double>(),1.,5.},true);
            w.capture(&w,{sign*.01*180./glm::pi<double>(),3.,-5.},false);
            auto p=w.sample(.5);
            if(std::abs(p.spin-w.start.spin-sign*.01*180./glm::pi<double>())>1e-8 ||
               p.travel!=2. || p.steer!=0.)return 80;
        }
        for(int hz:{120,150,180,240,480,960})
        for(int fps:{10,15,20,24,30,45,50,60,75,90,120,144,165,240}){
            Clock c(hz);
            I count=0;
            auto step=[&](I tick,double h){if(tick!=count++ || h!=1./hz)throw std::logic_error("tick");};
            for(I i=0;i<10*fps;++i){
                c.advance((i+1)*second/fps-i*second/fps,false,step);
                if(c.ticks*second+c.credit!=c.elapsed*hz)return 1;
            }
            while(c.due())c.advance(0,false,step);
            if(count!=10*hz || c.credit || c.boundary(1)!=count+1)return 2;
            c.advance(second,true,step);
            if(c.ticks!=count || c.elapsed!=10*second)return 3;
            if(c.advance(second,false,step)!=32 || c.due()!=hz-32)return 4;
            if(c.boundary(0)!=11*hz)return 5;
        }
        Config a;
        if(parse("T1-180x",a)||!parse("T1-180-interp",a)||!a.interpolate||!parse("T0",a)||a.mode)return 6;
    }else if(part==2){
        Pair p;
        Pose a,b;b.x.x=2;b.q=-a.q;
        p.publish(a,b);
        if(!p.valid||p.sample(.5).x.x!=1||p.sample(.5).q.w!=1)return 7;
        b.q=glm::angleAxis(.1,V(0.,1.,0.));
        p.publish(a,b);
        if(std::abs(glm::angle(p.sample(.5).q)-.05)>1e-12)return 8;
        b.x.x=1000;p.publish(a,b);
        if(p.valid || p.sample(.25).x.x!=1000)return 9;
        { RecordingScope s;if(!recordingTick)return 10; }
        if(recordingTick)return 11;
    }else{
        for(int hz:{120,150,180,240,480,960})for(double c:{0.,200.,4000.,8000.}){
            SuspensionStudy::Oscillator s;
            double heat=0;
            for(int i=0;i<10*hz;++i){
                double v=s.v;s.midpoint(40000,c,100,1./hz,0);
                heat+=.25*c*(v+s.v)*(v+s.v)/hz;
                if(std::abs(50*s.v*s.v+20000*s.x*s.x+heat-18)>18e-9)return 12;
            }
        }
    }
    return 0;
}
