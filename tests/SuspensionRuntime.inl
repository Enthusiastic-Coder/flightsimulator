// Included after placement in RuntimeCircle. Dedicated process only.
if(schedule){
    using namespace SuspensionStudy;
    SimulationTiming::Clock clock(hz);
    using SimulationTiming::I;
    constexpr I second=SimulationTiming::second;
    quint64 hash=14695981039346656037ULL;
    auto sample=[&](double v){
        unsigned char data[sizeof v];
        std::memcpy(data,&v,sizeof v);
        for(auto x:data){hash^=x;hash*=1099511628211ULL;}
    };
    Probe p;p.mode=mode;
    Scope observe(p);
    const I duration=seconds*second;
    auto previous=body->position();
    auto lastQ=PhysicsMath::toGL(body->getOrientation());
    double lastWheel=wheels.front()->spring().wheelAnglePosition();
    double peak=0;
    int calls=0;
    const auto startPos=previous;
    I left=duration;
    for(I f=0;left || clock.due();++f){
        const I interval=fps>0?(f+1)*second/fps-f*second/fps:
            fps==-5?(f%15==3?600:16)*1000000LL:frame(fps,int(f))*second/Clock::units;
        I elapsed=std::min(left,interval);
        if(left>second)elapsed=std::min(elapsed,left-second);
        left-=elapsed;
        qint64 costNs=0;
        const int old=p.leaves;
        auto advance=[&](std::int64_t tick,double step){
            previous=body->position();lastQ=PhysicsMath::toGL(body->getOrientation());
            lastWheel=wheels.front()->spring().wheelAnglePosition();
            if(speed>0 && tick==hz)body->applyBrakes(true);
            weather.advance(step);
            p.outer=p.time;
            QElapsedTimer timer;timer.start();
            body->onForceGeneratorCheckActive();
            body->onBeforeUpdate(step);
            body->onUpdate(step);
            body->onAfterUpdate(step);
            costNs+=timer.nsecsElapsed();
            ++calls;
            for(auto v:{body->position(),body->velocity(),body->angularVelocity()}){
                sample(v.x);sample(v.y);sample(v.z);
            }
            const auto rot=PhysicsMath::toGL(body->getOrientation());
            sample(rot.w);sample(rot.x);sample(rot.y);sample(rot.z);
            for(auto* w:wheels){
                peak=std::max(peak,w->spring().springForce());
                sample(w->spring().springForce());sample(w->spring().getWheelSpeed());
                sample(w->spring().wheelAnglePosition());
            }
            tickOut<<mode<<','<<hz<<','<<fps<<','<<interpolate<<','<<f<<','<<calls<<','<<p.leaves<<','<<hash<<'\n';
        };
        if(mode)clock.advance(elapsed,false,advance);
        else advance(left+elapsed==second?hz:-1,float(double(elapsed)/second));
        const double alpha=clock.alpha();
        const auto delta=body->position()-startPos;
        double view=0;
        if(interpolate){
            auto a=PhysicsMath::toGL(body->getOrientation());
            if(glm::dot(a,lastQ)<0)a=-a;
            auto qView=glm::normalize(glm::slerp(lastQ,a,alpha));
            auto pos=previous+(body->position()-previous)*alpha;
            double wheelView=lastWheel+alpha*std::remainder(wheels.front()->spring().wheelAnglePosition()-lastWheel,6.283185307179586);
            view=(pos-startPos).Magnitude()+qView.w+wheelView;
        }
        scheduleOut<<name<<','<<mode<<','<<hz<<','<<fps<<','<<interpolate<<','<<f<<','<<elapsed<<','<<p.rate<<','<<p.last<<','<<p.leaves-old<<','<<p.leaves<<','<<calls<<','<<p.time<<','<<alpha<<','<<p.queries<<','<<p.springs<<','<<p.dampers<<','<<p.tyres<<','<<p.age<<','<<delta.x<<','<<delta.y<<','<<delta.z<<','<<body->velocity().Magnitude()<<','<<body->getEuler().x<<','<<peak<<','<<p.peak<<','<<p.impulse<<','<<p.loaded<<','<<p.stroke<<','<<p.stop<<','<<p.nonWheelPeak<<','<<view<<','<<clock.due()<<','<<hash<<','<<costNs<<'\n';
        if(!std::isfinite(delta.Magnitude()+view+peak) || std::abs(body->getEuler().z)>65){failed=true;break;}
    }
    GroundExperiment::driver=nullptr;
    return;
}
