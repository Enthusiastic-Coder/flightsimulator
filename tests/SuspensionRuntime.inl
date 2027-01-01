// Included after placement in RuntimeCircle. Dedicated process only.
if(schedule){
    using namespace SuspensionStudy;
    Clock clock(hz);
    Probe p;p.mode=mode;
    Scope observe(p);
    const int duration=seconds*Clock::units;
    auto previous=body->position();
    auto lastQ=PhysicsMath::toGL(body->getOrientation());
    double lastWheel=wheels.front()->spring().wheelAnglePosition();
    double peak=0;
    int calls=0;
    const auto startPos=previous;
    for(int f=0,left=duration;left;++f){
        int elapsed=std::min(left,frame(fps,f));
        if(left>Clock::units)elapsed=std::min(elapsed,left-Clock::units);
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
            for(auto* w:wheels)peak=std::max(peak,w->spring().springForce());
        };
        if(mode)clock.advance(elapsed,false,advance);
        else advance(left+elapsed==Clock::units?hz:-1,double(elapsed)/Clock::units);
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
        scheduleOut<<name<<','<<mode<<','<<hz<<','<<fps<<','<<interpolate<<','<<f<<','<<elapsed<<','<<p.rate<<','<<p.last<<','<<p.leaves-old<<','<<p.leaves<<','<<calls<<','<<p.time<<','<<alpha<<','<<p.queries<<','<<p.springs<<','<<p.dampers<<','<<p.tyres<<','<<p.age<<','<<delta.x<<','<<delta.y<<','<<delta.z<<','<<body->velocity().Magnitude()<<','<<body->getEuler().x<<','<<peak<<','<<p.peak<<','<<p.impulse<<','<<p.loaded<<','<<p.stroke<<','<<p.stop<<','<<p.nonWheelPeak<<','<<view<<','<<costNs<<'\n';
        if(!std::isfinite(delta.Magnitude()+view+peak) || std::abs(body->getEuler().z)>65){failed=true;break;}
    }
    GroundExperiment::driver=nullptr;
    return;
}
