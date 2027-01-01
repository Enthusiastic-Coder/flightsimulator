// Runs in a separate simulator instance. Only the initial state is prescribed.
using namespace CircularSurface;
auto& world=sim._WorldSystem;
QTimer timer;
bool started=false,ok=false;
auto argument=[&](QString key,QString fallback){
    const int i=recordings.indexOf(key);
    return i<0 ? fallback : recordings.value(i+1,fallback);
};
const auto vehicle=argument("--circle","Audi");
const bool manual=recordings.contains("--manual");
QObject::connect(&timer,&QTimer::timeout,&sim,[&]{
    if (started || sim.performanceSample().id<4) return;
    started=true;
    timer.stop();
    sim.setRunning(false);
    if(recordings.contains("--daylight")){
        EnvironmentalClock noon;noon.selectUtc(QDate(2026,6,21),QTime(12,0));
        auto state=sim._environment.save();
        const auto stamp=noon.save();
        for(auto it=stamp.begin();it!=stamp.end();++it)state.insert(it.key(),it.value());
        sim._environment.restore(state);
    }
    if (sim._airport!=Airport::EGLL && !sim.switchAirport(Airport::EGLL)) { sim.close();return; }
    JSONRigidBody* body=nullptr;
    for(auto* p:world.replayVehicles()) {
        const QString id=dynamic_cast<AudiA8RigidBody*>(p)?"Audi":dynamic_cast<SR22RigidBody*>(p)?"SR22":
            dynamic_cast<HarrierJSONRigidBody*>(p)?"Harrier":dynamic_cast<BAAirbus380JSONRigidBody*>(p)?"A380":
            dynamic_cast<TrackerAirbusRigidBody*>(p)?"A320":"";
        if(id==vehicle) body=p;
    }
    if (!body) { sim.close();return; }
    body->setShowState(true);
    world.focusReplayVehicle(body);
    if(world.focusedRigidBody()!=body){sim.close();return;}
    body->setUsingMouse(false);
    world.selectCamera(WorldSystem::CameraMode::Chase);
    if(recordings.contains("--joint-film")){
        auto entry=ReplayLibrary::inspect(argument("--joint-film",""));
        // These synthetic Airbus fixtures use testOrigin (EGLL at sea level).
        // Ground calibration writes LXGB metadata. Never replace the scene under
        // the selected body or edit the original file to correct its label.
        const bool plane=vehicle.startsWith("A3") && !recordings.contains("--raw-height");
        if(plane)entry.airport="EGLL";
        if(!entry.airport.isEmpty() && entry.airport!="EGLL"){sim.close();return;}
        const auto message=sim.loadReplayEntry(entry);
        if(!message.isEmpty()){qWarning()<<message;sim.close();return;}
        const double first=argument("--from","0.2").toDouble();
        const int count=argument("--frames","48").toInt();
        if(world.focusedRigidBody()!=body){sim.close();return;}
        sim.seekPlayback(*body,first+2.);
        double lift=0;
        if(plane){
            HeightData surface;
            const auto point=body->getGPSLocation();
            world.getHeightFromPosition(point,surface);
            lift=point._height-surface.Height();
            qInfo()<<"Flat fixture display offset (m)"<<lift;
        }
        sim.seekPlayback(*body,first);
        QJsonObject state;
        world.persistWriteState(state);
        auto view=state.value("ActiveCamera").toObject();
        view.insert("ChaseAngle",argument("--angle","90").toDouble());
        view.insert("ChaseDistance",argument("--distance","65").toDouble());
        view.insert("ChaseHeight",argument("--height","6").toDouble());
        world.persistReadState(QJsonObject{{"ActiveCamera",view}});
        sim.refreshActiveCamera(true);
        ReplayVideoOptions opt;
        opt.cockpit=recordings.contains("--inside");
        opt.camera=opt.cockpit?WorldSystem::CameraMode::Cockpit:WorldSystem::CameraMode::Chase;
        opt.size={960,540};opt.fps=12;opt.start=first;
        opt.end=std::min(first+count/12.,body->getFlightRecorder().totalTime()-.01);
        QString error=sim.beginVideoCapture(opt);
        if(!error.isEmpty()){qWarning()<<error;sim.close();return;}
        sim._videoCapture->fixtureDisplayLift=lift;
        QElapsedTimer wall;wall.start();
        QFile perf(output.filePath("Capture.csv"));perf.open(QIODevice::WriteOnly);
        QTextStream samples(&perf);samples<<"frame,t,ns\n";
        int i=0;
        while(i<count && first+i/12.<opt.end && wall.elapsed()<90000){
            auto start=wall.nsecsElapsed();
            auto image=sim.captureVideoFrame(first+i/12.,opt.camera,error);
            if(image.isNull() && error.isEmpty()){
                QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents,10);
                continue;
            }
            samples<<i<<','<<first+i/12.<<','<<wall.nsecsElapsed()-start<<'\n';
            if(!error.isEmpty()||!image.save(output.filePath(QString("Shot_%1.jpg").arg(i,4,10,QChar('0'))),"JPG",94))break;
            ++i;
        }
        sim.endVideoCapture();ok=i>0 && error.isEmpty();sim.close();return;
    }
    std::vector<WheelSpringForceGenerator*> wheels;
    for(const auto& [name,g]:body->forceGeneratorMap())
        if(auto* w=dynamic_cast<WheelSpringForceGenerator*>(g)) wheels.push_back(w);
    if(wheels.size()<3){sim.close();return;}
    QFile table(output.filePath("Motion.csv")),detail(output.filePath("Wheels.csv")),events(output.filePath("Events.csv")),timing(output.filePath("Cost.csv"));
    for(auto* file:{&table,&detail,&events,&timing})
        if(!file->open(QIODevice::WriteOnly|QIODevice::NewOnly)){sim.close();return;}
    QTextStream motion(&table),wheel(&detail),event(&events),cost(&timing);
    motion.setRealNumberPrecision(13);
    wheel.setRealNumberPrecision(10);
    motion<<"case,hz,t,x,z,height,r,target,speed,radialSpeed,inwardAcceleration,yaw,roll,pitch,vy,weightN,load,loaded,steer,drive,brake,windX,windZ,aeroUp,aeroIn,aeroTangent,aeroNormal,engineUp,engineIn,engineTangent,engineNormal,springImpulseX,springImpulseY,springImpulseZ,angularImpulseX,angularImpulseY,angularImpulseZ,branchG,intervalG,residual,energy,valid,nozzleDeg,engineCommand\n";
    wheel<<"case,hz,t,id,load,compression,clearance,steer,forward,side,peripheral,Fforward,Fside,capacity,util,nx,ny,nz,brake,attachX,attachY,attachZ,radius,rest\n";
    event<<"case,hz,t,kind,id,value\n";
    cost<<"case,hz,t,stepNs\n";
    auto o=origin();
    HeightData datum;
    world.getHeightFromPosition(o,datum);
    o._height=-datum.Height();
    qInfo("Circular mesh origin MSL %.6f",o._height);
    const auto q=o.makeQOrientation();
    const bool car=vehicle=="Audi";
    const bool study=recordings.contains("--tyre-study");
    const bool d2=car && study && recordings.contains("--brake-plan");
    bool finite=d2 || (car && study && recordings.contains("--finite-wheel"));
    BrakeStudy::Policy policy;
    AntiLock::Controller controller;
    QFile pressureFile(output.filePath("Pressure.csv"));
    QTextStream pressure(&pressureFile);
    const bool detailed=recordings.contains("--abs-detail");
    const bool captureBrake=recordings.contains("--capture-brake");
    const bool rawTiming=recordings.contains("--abs-timing");
    double steerPulse=0,yawSeed=0,sideSeed=0,offset=0;
    QFile more(output.filePath("Chassis.csv"));
    if(d2 && !more.open(QIODevice::WriteOnly|QIODevice::NewOnly)){sim.close();return;}
    QTextStream extra(&more);extra.setRealNumberPrecision(14);
    if(d2)extra<<"case,t,heading,wx,wz,leaves,iterations,netGainJ,missingSpinNs,springFL,damperFL,stopFL,rateFL,springFR,damperFR,stopFR,rateFR,springRL,damperRL,stopRL,rateRL,springRR,damperRR,stopRR,rateRR\n";
    WheelDynamicsLedger dynamics(output);
    dynamics.extended=d2;
    if(finite && !dynamics.open()){sim.close();return;}
    WheelDynamics::Set set;
    double demand=1;
    WheelLedger ledger(output);
    if(study && !ledger.open()){sim.close();return;}
    const bool hold=recordings.contains("--static-study");
    if(hold && (study || manual)){sim.close();return;}
    StaticSupport::Set supportLab;
    QFile supportFile(output.filePath("Support.csv"));
    if(hold && !supportFile.open(QIODevice::WriteOnly|QIODevice::NewOnly)){sim.close();return;}
    QTextStream trace(&supportFile);
    trace.setRealNumberPrecision(14);
    if(hold)trace<<"case,hz,t,dt,index,kg,armX,armY,armZ,N,mu,brakeMax,brakeNm,omega,ux,uy,Fx,Fy,requestN,workJ,brakeMidJ,iterations,residual,separator_m,dx,dy,dz,speed,wx,wy,wz,cgX,cgY,cgZ,leaves,netImpulseWorkJ,maxGainJ,maxResidual,limitHits,transitions,normalNs,brakeMidTotalJ,patchMidTotalJ,patchSlipTravel,peakGrip\n";
    double massTest=0;
    int variant=0;
    double grade=0,crossGrade=0;
    const bool schedule=recordings.contains("--suspension-clock");
    QFile ticks(output.filePath("Ticks.csv"));
    if(schedule && !ticks.open(QIODevice::WriteOnly|QIODevice::NewOnly)){sim.close();return;}
    QTextStream tickOut(&ticks);
    if(schedule)tickOut<<"mode,hz,fps,interp,frame,call,leaves,hash\n";
    bool failed=false;
    QFile frames(output.filePath("Schedule.csv"));
    if(schedule && !frames.open(QIODevice::WriteOnly|QIODevice::NewOnly)){sim.close();return;}
    QTextStream scheduleOut(&frames);scheduleOut.setRealNumberPrecision(17);
    int fps=60,mode=0,interpolate=0;
    auto run=[&](QString name,int hz,int lane,int direction,double speed,int seconds,bool film=false){
        GroundExperiment::Inputs input;
        input.circularGrip=name.contains("Disk");
        input.tangentSlip=name.contains("Tangent");
        input.plane=name.startsWith("plane");
        input.dx=name.contains("Cross")?.08748866:0;
        input.dz=name.contains("Up")?-.08748866:name.contains("Down")?.08748866:0;
        if(name.startsWith("planeSlope")){
            input.dx=std::tan(DegreesToRadians(crossGrade));
            input.dz=-std::tan(DegreesToRadians(grade));
        }
        GroundExperiment::driver=manual?nullptr:&input;
        auto& weather=world.atmosphere();
        Atmosphere::Settings settings;
        if(name=="wind" || name.startsWith("gust")) {
            settings.source=Atmosphere::Source::Manual;
            settings.layerCount=1;
            settings.layers[0].velocity={7,0,0};
            if(name.startsWith("gust")){
                settings.gust={{0,2,6},2.,5.,0.};
                settings.turbulenceRms=.7;settings.seed=name=="gust1"?72431:3931;
            }
        }
        weather=Weather{};
        sim.configureAtmosphere(settings);
        body->setState(JSONRigidBody::STATE::NORMAL);
        body->reset();
        if(hold && massTest>0)body->setMass(massTest);
        body->setPower(0);
        if(!car)body->airFlapIncr(-4);
        if(name=="flaps")body->airFlapIncr(2);
        if(name=="landing")body->airFlapIncr(4);
        body->applyBrakes(speed==0 && name!="launch" && !manual);
        auto support=AircraftWheel::staticSupport(wheels,body->cg(),body->getMass()*9.80665,
            vehicle=="Harrier"?AircraftWheel::StaticSupportMode::UnilateralGeometry:
            vehicle=="A380"?AircraftWheel::StaticSupportMode::AuthoredGeometry:AircraftWheel::StaticSupportMode::NominalTravel);
        auto p=start(lane);
        if(d2 && offset!=0){auto radial=p-centre();radial.y=0;p+=radial.Unit()*offset;}
        const auto target=radius(p)-offset;
        auto along=layout()[14+lane].toDouble()-layout()[lane].toDouble();
        auto across=layout()[lane+1].toDouble()-layout()[lane].toDouble();
        auto n=(across^along).Unit();
        if(input.plane) { n=Vector3D(-input.dx,1,-input.dz).Unit();along={0,-input.dz,-1}; }
        auto forward=along.Unit()*double(direction);
        const auto orientation=MathSupport<double>::MakeQHeading(RadiansToDegrees(std::atan2(forward.x,-forward.z)))*
            MathSupport<double>::MakeQPitch(-RadiansToDegrees(std::asin(forward.y)));
        if(policy.control){
            controller.curve=input.plane?0.:1./target;
            controller.bank=input.plane?DegreesToRadians(crossGrade):std::acos(std::clamp(n.y,-1.,1.));
        }
        auto normalBody=QVRotate(~orientation,n);
        auto attitude=orientation*MathSupport<double>::MakeQBank(RadiansToDegrees(std::atan2(normalBody.x,normalBody.y)));
        double lift=0;
        int j=0;
        const bool wet=name=="wet" || (manual && recordings.contains("--wet"));
        for(auto* w:wheels) {
            auto& s=w->spring();
            auto foot=support.empty()?s.equilibriumContactPosition(w->getContactPoint()):support[j].point;
            lift-=n*(QVRotate(attitude,foot-body->cg())+body->cg());
            if(car)s.setContactFrictionCoefficient(wet?RadiansToDegrees(std::atan(.5*std::tan(DegreesToRadians(15.)))):15.);
            if (!car) s.setAircraftSurfaceGrip(wet?.5:1.);
            if(!car) s.setDrivingState(speed==0 && name!="launch" && !manual ? SpringModel::DrivingState::BRAKE : SpringModel::DrivingState::NEUTRAL);
            const bool slow=policy.control && name.contains("Asym") && w->getContactPoint().x<0;
            s.setWheelSpeed(-speed*(slow?.65:1.));
            ++j;
        }
        if(policy.control && name.contains("Rebound"))lift+=.2*j;
        lift=lift/j+(car?.15:0)+(name=="touch"?1.:0.);
        // Fit the initial height and pitch only. Predict normal and pitch balance
        // on the incline assuming static traction. Never adjust a running state.
        if(vehicle=="SR22" && name.startsWith("planeSlope") && name.contains("Fit_")){
            double alpha=0;
            const double weight=massTest*9.80665;
            auto residual=[&](double y,double a){
                auto rot=attitude*MathSupport<double>::MakeQPitch(RadiansToDegrees(a));
                Vector3D result{-weight*n.y,0,0};
                for(auto* wheel:wheels){
                    auto& s=wheel->spring();
                    auto r=QVRotate(rot,s.aircraftUnloadedPoint(wheel->getContactPoint())-body->cg());
                    double d=-y-n*(r+body->cg()); // fixture plane already compensates the legacy bias
                    double force=s.aircraftSpringStiffness()*d;
                    result.x+=force;
                    result.y+=force*((r+n*d)^Vector3D(0,1,0)).x/n.y;
                }
                return result;
            };
            for(int it=0;it<10;++it){
                auto f=residual(lift,alpha);
                if(f.Magnitude()<1e-5)break;
                auto u=(residual(lift+.00001,alpha)-f)/.00001;
                auto v=(residual(lift,alpha+.00001)-f)/.00001;
                if(std::abs((u^v).z)<1e-6)break;
                lift-=(f^v).z/(u^v).z;
                alpha-=(u^f).z/(u^v).z;
            }
            attitude=attitude*MathSupport<double>::MakeQPitch(RadiansToDegrees(alpha));
        }
        body->setWorldFrame();
        body->setPosition(GPSLocation(o.position()+QVRotate(q,p+n*lift-Vector3D(0,input.plane?o._height:0,0))));
        body->setOrientation(q*attitude);
        body->setVelocity(QVRotate(q,forward*speed-n*(name=="touch"?1.:0.)));
        body->setAngularVelocity(0,d2?yawSeed:0,0);
        if(d2 && sideSeed!=0)body->setVelocity(QVRotate(q,forward*speed+(forward^n)*sideSeed));
        body->GSRigidBody::update(0.);
        if(manual){ GroundExperiment::driver=nullptr;return; }
#include "SuspensionRuntime.inl"
        if(name=="ride"){
            QFile meta(output.filePath("Placement.csv"));
            if(meta.open(QIODevice::WriteOnly|QIODevice::NewOnly)){
                QTextStream log(&meta);
                log.setRealNumberPrecision(12);
                log<<"origin_msl,x,y,z,target,bodyHeight,normalX,normalY,normalZ\n"<<o._height<<','<<p.x<<','<<p.y<<','<<p.z<<','<<target<<','<<body->Height()<<','<<n.x<<','<<n.y<<','<<n.z<<'\n';
            }
        }
        const double dt=1./hz;
        StaticSupport::Scope staticScope(hold?&supportLab:nullptr);
        const auto initialPosition=body->position();
        supportLab.count=0;
        supportLab.order=recordings.contains("--reverse-static")?1:0;
        supportLab.limit=recordings.contains("--single-static")?1:48;
        supportLab.bias=name.contains("65bias")?.65:.58;
        double elapsed=0,netWork=0,maxGain=0,maxResidual=0,peakGrip=0;
        double normalNs[8]{},brakeTotal[8]{},patchTotal[8]{},travel[8]{};
        int leaves=0,hits=0,transitions[8]{},state[8]{};
        for(auto& mode:state)mode=-1;
        int nextSample=0;
        if(hold)supportLab.observe=[&](const StaticSupport::Set& lab,double h){
            ++leaves;
            hits+=lab.iterations==lab.limit;
            maxResidual=std::max(maxResidual,lab.residual);
            double delta=0;
            for(int k=0;k<lab.count;++k){
                const auto& a=lab.points[k];
                int mode=a.normal<=0?0:a.slip()>.001?1:2;
                transitions[k]+=state[k]!=-1 && mode!=state[k];
                state[k]=mode;
                normalNs[k]+=a.normal*h;
                if(a.normal>0)travel[k]+=a.slip()*h;
                if(a.normal*a.mu>0)peakGrip=std::max(peakGrip,a.impulse().Magnitude()/(a.normal*a.mu*h));
                brakeTotal[k]+=a.heat;patchTotal[k]+=a.work;
                delta+=a.work-a.heat;
            }
            netWork+=delta;maxGain=std::max(maxGain,delta);
            elapsed+=h;
            if(elapsed+1.e-8<nextSample*.1)return;
            ++nextSample;
            auto d=QVRotate(~q,body->position()-initialPosition);
            const auto w=body->angularVelocity();
            for(int k=0;k<lab.count;++k){
                const auto& a=lab.points[k];
                trace<<name<<','<<hz<<','<<elapsed<<','<<h<<','<<k<<','<<body->getMass()<<','<<a.arm.x<<','<<a.arm.y<<','<<a.arm.z
                     <<','<<a.normal<<','<<a.mu<<','<<a.brake<<','<<a.b/h<<','<<a.spin<<','<<a.ux<<','<<a.uy<<','<<a.x/h<<','<<a.y/h
                     <<','<<a.request/h<<','<<a.work<<','<<a.heat<<','<<lab.iterations<<','<<lab.residual<<','<<a.spring->separatorDistance()
                     <<','<<d.x<<','<<d.y<<','<<d.z<<','<<body->velocity().Magnitude()<<','<<w.x<<','<<w.y<<','<<w.z
                     <<','<<body->cg().x<<','<<body->cg().y<<','<<body->cg().z<<','<<leaves<<','<<netWork<<','<<maxGain<<','<<maxResidual<<','<<hits<<','<<transitions[k]
                     <<','<<normalNs[k]<<','<<brakeTotal[k]<<','<<patchTotal[k]<<','<<travel[k]<<','<<peakGrip<<'\n';
            }
        };
        WheelDynamics::Scope scope(finite?&set:nullptr);
        BrakeStudy::Scope brakeScope(d2 && finite?&policy:nullptr);
        SpringModel::LegacyLoadSample loads[4]{};
        auto corner=[](auto* wheel){
            const auto mount=wheel->getContactPoint();
            return (mount.z>0?2:0)+(mount.x>0);
        };
        if(d2)for(auto* w:wheels)w->spring().setLegacyLoadSample(&loads[corner(w)]);
        if(finite){
            set.acceleration=set.demand=0;
            set.count=0;
            set.reverse=recordings.contains("--reverse-wheels");
            dynamics.begin(name,hz,*body,set);
        }else if(study){
            WheelStudy::mode=static_cast<WheelStudy::Mode>(variant%6);
            ledger.begin(name,hz,*body,wheels);
        }
        if(film)body->startRecording();
        for(int i=0;i<hz*seconds;++i){
            const double t=i*dt;
            Reading before(*body);
            const double vr=before.radial*before.velocity;
            const double aim=RadiansToDegrees(std::atan(2.85314/target));
            input.steer=direction*aim;
            if(name=="released" || input.plane || speed==0) input.steer=0;
            if(name.startsWith("lap") || name=="wind" || name.startsWith("gust")){
                input.steer=direction*std::clamp(aim+.014*(before.r-target)+.32*vr,-4.,4.);
                input.accelerator=std::clamp(.5*(speed-before.speed),-4.,6.);
            }
            if(name=="vector" || name=="conventional") {
                auto* jet=dynamic_cast<HarrierJSONRigidBody*>(body);
                jet->commandLiveNozzleDegrees(name=="vector"?90:0);
                jet->setPower(70);
            }
            if(name=="launch") { input.accelerator=6; if(!car)body->setPower(100); }
            if(name=="fixed")input.accelerator=2;
            input.progressive=name=="partial" && t>=2;
            const bool braking=(name.contains("Brake")||name=="touch") && t>=2;
            // The toolbar is a switch. Reproduce the historical repeated reset
            // separately from a single press on the identical model.
            if(braking && (variant<6 || i==2*hz))body->applyBrakes(true);
            if(finite){
                set.demand=braking?demand:0;
                if(name.startsWith("release") && i>=4*hz){
                    if(i==4*hz)body->applyBrakes(false);
                    set.demand=0;
                }
                if(name=="rampBrake")set.demand=std::clamp((t-2.)/1.,0.,1.);
                if(name.startsWith("planeDrive"))input.accelerator=t<3?3:-3;
                if(name.startsWith("turnDrive"))input.accelerator=2;
                if(name.startsWith("released"))input.steer=0;
            }
            if(d2){
                if(t>=2.4 && t<2.8)input.steer+=steerPulse;
                if(name.contains("Ramp"))set.demand*=std::clamp((t-2.)/2.,0.,1.);
                if(name.contains("Cycle") && ((t>=4 && t<6)||(t>=8 && t<10)))set.demand=0;
                if(name.contains("Park"))set.demand=t<4 || t>=7?demand:0;
                if(name.contains("Hold"))set.demand=demand;
                if(name.contains("Open"))input.steer=0;
                if(policy.control && name.contains("Rebound"))set.demand=demand;
            }
            if(!car) {
                // Pilot channels at the spring request interface. Preserve caster,
                // scheduled steering, brake torque and production tyre dynamics.
                for(auto& [id,g]:body->forceGeneratorMap()) if(auto* w=dynamic_cast<WheelSpringForceGenerator*>(g)){
                    auto& s=w->spring();
                    if(name=="partial") s.setAircraftBrake(input.progressive?.45:0.);
                    if(vehicle=="Harrier" || vehicle=="SR22")
                        if(name!="partial")s.setAircraftBrake(braking || (speed==0 && name!="launch"));
                    if((name=="gentle" || name=="partial") && vehicle!="SR22" &&
                       (id.find("front")!=std::string::npos || id.find("nose")!=std::string::npos))
                        s.setSteeringAngle(direction*.5);
                }
            }
            if(hold){
                supportLab.demand=name.contains("Free")?0.:name.contains("Half")?.5:
                    name.contains("Cycle") && ((t>=2 && t<5)||(t>=8 && t<10))?0.:
                    speed>0 && t<2?0.:1.;
                if(name.contains("Steer"))input.steer=std::sin(t)*2.;
            }
            const bool sample=i%(hz/10)==0 || i+1==hz*seconds;
            if(!car && sample)body->requestFlowFrame();
            StepImpulseAudit audit;
            Vector3D suspensionImpulse{},angularImpulse{};
            audit.observe=[&](const StepImpulseAudit::Branch& leaf,Vector3D,QuarternionD frame){
                suspensionImpulse+=leaf.spring*leaf.dt;
                angularImpulse+=QVRotate(frame,leaf.applied)*leaf.dt;
                const auto raw=QVRotate(~frame,leaf.torque);
                if((raw-leaf.applied).Magnitude()>1)
                    event<<name<<','<<hz<<','<<t<<",limiter,body,"<<raw.Magnitude()<<'\n';
                for(auto& [id,g]:body->forceGeneratorMap()){
                    auto* s=dynamic_cast<SpringForceGenerator*>(g);
                    if(!s || s->spring().hasWheels() || !s->isActive(body) || !s->observation().valid)continue;
                    const double force=s->observation().force.Magnitude();
                    if(force>.01)event<<name<<','<<hz<<','<<t<<",structural_Ns,"<<QString::fromStdString(id)<<','<<force*leaf.dt<<'\n';
                }
            };
            if(study)ledger.t=t;
            StepImpulseAudit::current=&audit;
            weather.advance(dt);
            QElapsedTimer clock;clock.start();
            body->onForceGeneratorCheckActive();
            body->onBeforeUpdate(dt);
            body->onUpdate(dt);
            body->onAfterUpdate(dt);
            const auto ns=clock.nsecsElapsed();
            const auto& a=body->forceSample();
            StepImpulseAudit::current=nullptr;
            Reading b(*body);
            const bool stop=!a.valid || !std::isfinite(b.r) || (!input.plane && std::abs(b.r-target)>85) || std::abs(body->getEuler().z)>65;
            if(rawTiming && !sample && !stop)cost<<name<<','<<hz<<','<<(i+1)*dt<<','<<ns<<'\n';
            if(policy.control && (sample || stop || detailed)){
                for(int k=0;k<4;++k){
                    const auto& p=set.points[k];
                    if(!p.spring)continue;
                    const int index=AntiLock::Controller::slot(p);
                    const auto& c=controller.wheel[index];
                    pressure<<name<<','<<(i+1)*dt<<','<<index<<','<<set.demand<<','<<c.measured<<','<<c.reference
                        <<','<<c.ratio<<','<<c.accel<<','<<int(c.state)<<','<<c.target<<','<<c.pressure<<','<<p.brake
                        <<','<<c.locked<<','<<c.severe<<','<<c.eligible<<','<<c.excess<<','<<c.estimateError
                        <<','<<c.releases<<','<<c.active<<','<<c.first<<','<<c.worstRecovery<<','<<c.missed
                        <<','<<controller.ticks<<','<<controller.last<<','<<controller.period<<','<<controller.minInterval
                        <<','<<controller.maxInterval<<','<<controller.bank<<','<<p.spring->getSteeringAngle()
                        <<','<<c.angle<<','<<p.freeSpeed<<','<<p.omega*p.radius<<','<<p.normal<<','<<p.mu<<','<<p.side
                        <<','<<p.brakeImpulse*audit.branches/dt<<','<<c.valid<<','<<c.share<<'\n';
                }
            }
            if(sample || stop) {
                if(d2){
                    const auto fwd=QVRotate(~q*body->getOrientation(),Vector3D(0,0,-1));
                    const auto omega=body->angularVelocity();
                    extra<<name<<','<<(i+1)*dt<<','<<RadiansToDegrees(std::atan2(fwd.x,-fwd.z))
                         <<','<<omega.x<<','<<omega.z<<','<<audit.branches<<','<<policy.iterations
                         <<','<<policy.netGain<<','<<policy.spinReaction;
                    for(const auto& x:loads)extra<<','<<x.spring<<','<<x.damper<<','<<x.bodyStop+x.strutStop<<','<<x.rate;
                    extra<<'\n';
                }
                if(finite)dynamics.publish((i+1)*dt,*body);
                else if(study)ledger.publish((i+1)*dt,*body);
                if(!sample && !car)body->clearFlowFrame();
                const double time=(i+1)*dt;
                cost<<name<<','<<hz<<','<<time<<','<<ns<<'\n';
                double load=0;int loaded=0;
                for(auto& [id,g]:body->forceGeneratorMap()) if(auto* w=dynamic_cast<WheelSpringForceGenerator*>(g)) {
                    auto& s=w->spring();
                    Wheel x(*body,s);
                    auto pt=w->getContactPoint();
                    load+=x.load;loaded+=x.load>1;
                    wheel<<name<<','<<hz<<','<<time<<','<<QString::fromStdString(id)<<','<<x.load<<','<<x.compression<<','<<w->Height()+(car?0:.15)<<','<<s.getSteeringAngle()<<','<<x.vz<<','<<x.vx<<','<<x.spin<<','<<x.longitudinal<<','<<x.lateral<<','<<x.capacity<<','<<x.grip<<','<<x.n.x<<','<<x.n.y<<','<<x.n.z<<','<<(car?int(dynamic_cast<AudiA8RigidBody*>(body)->driverState().brake):s.aircraftContact().brakeRequest)<<','<<pt.x<<','<<pt.y<<','<<pt.z<<','<<s.getWheelRadius()<<','<<s.unloadedLength()<<'\n';
                }
                auto wind=body->ambientWindBody(&weather,body->cg());
                auto euler=body->getEuler();
                motion<<name<<','<<hz<<','<<time<<','<<b.p.x<<','<<b.p.z<<','<<body->Height()<<','<<b.r<<','<<target<<','<<b.speed<<','<<(b.radial*b.velocity)<<','<<b.accel<<','<<body->angularVelocity().y<<','<<euler.z<<','<<euler.x<<','<<b.velocity.y<<','<<body->getMass()*9.80665<<','<<load<<','<<loaded<<','<<input.steer<<','<<input.accelerator<<','<<int(input.progressive || ((name.contains("Brake")||name=="touch") && t>=2) || (speed==0 && name!="launch"))<<','<<wind.x<<','<<wind.z<<',';
                if(!car && body->flowFrame()) {
                    auto f=QVRotate(~q,QVRotate(body->flowFrame()->bodyToWorld,body->flowFrame()->aerodynamicForce));
                    Vector3D engines{};
                    for(auto& load:body->flowFrame()->loads)
                        if(load.group==int(ForceGroup::LeftEngine)||load.group==int(ForceGroup::RightEngine))
                            engines+=QVRotate(~q,QVRotate(body->flowFrame()->bodyToWorld,load.force));
                    const auto normal=QVRotate(~q,QVRotate(body->getGPSLocation().makeQOrientation(),
                        QVRotate(wheels.front()->spring().getHeightData().qNormal().toDouble(),Vector3D(0,1,0))));
                    const auto tangent=b.radial^Vector3D(0,1,0);
                    motion<<f.y<<','<<-(f*b.radial)<<','<<(f*tangent)<<','<<(f*normal)<<',';
                    if(engines.Magnitude()>0)
                        motion<<engines.y<<','<<-(engines*b.radial)<<','<<(engines*tangent)<<','<<(engines*normal);
                    else motion<<",,,";
                } else motion<<",,,,,,,";
                motion<<','<<suspensionImpulse.x<<','<<suspensionImpulse.y<<','<<suspensionImpulse.z
                      <<','<<angularImpulse.x<<','<<angularImpulse.y<<','<<angularImpulse.z;
                motion<<','<<a.specificBranch.y/9.80665<<','<<a.specificEnd.y/9.80665<<','<<a.residual.Magnitude()<<','<<.5*(b.velocity*b.velocity)+9.80665*body->Height()<<','<<int(a.valid)<<',';
                if(auto* jet=dynamic_cast<HarrierJSONRigidBody*>(body))motion<<jet->nozzleDegrees();
                motion<<',';
                if(!car)motion<<body->getPower(0);
                motion<<'\n';
            }
            if(stop){event<<name<<','<<hz<<','<<t<<",stop,screen,"<<b.r-target<<'\n';break;}
        }
        if(d2)for(auto* w:wheels)w->spring().setLegacyLoadSample(nullptr);
        WheelLedger::end();
        GroundExperiment::driver=nullptr;
        if(film) {
            body->setState(JSONRigidBody::STATE::NORMAL);
            QString error;
            if(!ReplayLibrary::save(*body,output.filePath(name+".bin"),"EGLL",{},&error))qWarning()<<error;
            else if(d2){
                error=sim.loadReplayEntry(ReplayLibrary::inspect(output.filePath(name+".bin")));
                if(!error.isEmpty()){qWarning()<<error;return;}
                sim.seekPlayback(*body,3.);sim.seekPlayback(*body,.5);
                for(int k=0;k<2;++k){
                    ReplayVideoOptions opt;
                    opt.camera=k?WorldSystem::CameraMode::Cockpit:WorldSystem::CameraMode::Chase;
                    opt.cockpit=k;opt.size={960,540};opt.fps=12;opt.start=1.;opt.end=6.;
                    error=sim.beginVideoCapture(opt);
                    if(!error.isEmpty()){qWarning()<<error;return;}
                    QElapsedTimer wait;wait.start();
                    for(int frame=0;frame<60 && wait.elapsed()<90000;++frame){
                        auto image=sim.captureVideoFrame(1.+frame/12.,opt.camera,error);
                        if(image.isNull() && error.isEmpty()){
                            QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents,10);
                            --frame;continue;
                        }
                        if(!error.isEmpty() || !image.save(output.filePath(
                           QString("%1_%2_%3.jpg").arg(name).arg(k).arg(frame,4,10,QChar('0'))),"JPG",94)){
                            qWarning()<<"capture failed"<<error;break;
                        }
                    }
                    sim.endVideoCapture();
                }
                sim.toggleMemoryReplay();
            }
        }
        motion.flush();wheel.flush();event.flush();cost.flush();
    };
    if(schedule){
        scheduleOut<<"case,mode,hz,fps,interp,frame,elapsedNs,rate,h,substeps,leaves,calls,time,alpha,queries,springs,dampers,tyres,outerAge,x,y,z,speed,pitch,sampled,peak,impulse,wheelSeconds,stroke,stop,nonWheelPeak,view,debt,hash,ns\n";
        QFile specs(output.filePath("Springs.csv"));
        if(!specs.open(QIODevice::WriteOnly|QIODevice::NewOnly)){sim.close();return;}
        QTextStream spec(&specs);spec.setRealNumberPrecision(15);
        spec<<"vehicle,mass,channel,springMass,k,c,length,stroke\n";
        for(auto* w:wheels){const auto& s=w->spring();spec<<vehicle<<','<<body->getMass()<<','<<s.channelMass()<<','<<s.springMass()<<','<<s.aircraftSpringStiffness()<<','<<s.aircraftDamping()<<','<<s.unloadedLength()<<','<<s.aircraftStroke()<<'\n';}
        const bool reverse=recordings.contains("--reverse-study");
        std::vector<int> rates{120,150,180,240,480,960},patterns{10,15,20,24,30,45,50,60,75,90,120,144,165,240,0,-1,-2,-3,-4,-5};
        if(reverse){std::reverse(rates.begin(),rates.end());std::reverse(patterns.begin(),patterns.end());}
        for(int m:{0,1,2})for(int r:rates)for(int pattern:patterns){
            if(m==0 && r!=150)continue;
            if(m==2 && r!=180)continue;
            if(!car && pattern!=60 && pattern!=-1 && pattern!=30)continue;
            if(m && r!=180 && pattern!=60 && pattern!=-1)continue;
            mode=m;fps=pattern;interpolate=0;
            run("touch",r,6,1,5,2);
            if(m==1 && r==180){interpolate=1;run("touch",r,6,1,5,2);}
        }
        tickOut.flush();scheduleOut.flush();spec.flush();ok=!failed;sim.close();return;
    }
    if(d2){
        QFile plan(argument("--brake-plan",""));
        if(!plan.open(QIODevice::ReadOnly)){sim.close();return;}
        while(!plan.atEnd()){
            const auto a=QString::fromUtf8(plan.readLine()).trimmed().split(',');
            if(a.size()!=17 && a.size()!=26){sim.close();return;}
            policy=BrakeStudy::Policy{};
            policy.mode=a[1].toInt();policy.front=a[2].toDouble();
            if(a.size()==26){
                controller={};
                auto& c=controller.cfg;
                c={a[17].toInt(),a[18].toInt(),a[19].toInt(),a[20].toInt(),a[21].toInt(),
                   a[22].toDouble(),a[23].toDouble(),a[24].toInt(),a[25].toDouble()};
                if((policy.mode!=6 && policy.mode!=7) || c.distribution<1 || c.distribution>5 ||
                   c.logic<0 || c.logic>2 || c.hz<10 || c.hz>500 || c.reference<0 || c.reference>2 ||
                   c.sensor<0 || c.sensor>2 || !(c.build>0 && c.dump>0 && c.threshold>0 && c.threshold<=1)){
                    sim.close();return;
                }
                policy.control=&controller;
                if(!pressureFile.isOpen()){
                    if(!pressureFile.open(QIODevice::WriteOnly|QIODevice::NewOnly)){sim.close();return;}
                    pressure.setRealNumberPrecision(12);
                    pressure<<"case,t,corner,pedal,sensed,reference,ratio,accel,state,target,pressure,allowance,locked,severe,eligible,excess,estError,cycles,active,first,recovery,missed,ticks,last,period,minDt,maxDt,bank,steering,angle,road,rim,N,mu,side,torque,valid,share\n";
                }
            }
            const auto inertia=a[3].toDouble();
            demand=a[4].toDouble();
            const int hz=a[5].toInt(),dir=a[6].toInt(),seconds=a[8].toInt();
            const double v=a[7].toDouble();
            grade=a[9].toDouble();crossGrade=a[10].toDouble();
            policy.leftGrip=a[11].toDouble();policy.rightGrip=a[12].toDouble();
            steerPulse=a[13].toDouble();yawSeed=a[14].toDouble();sideSeed=a[15].toDouble();
            offset=a[16].toDouble();
            if(!a[0].contains(QRegularExpression("^[A-Za-z0-9_-]+$")) ||
               !(hz>=30 && hz<=960 && seconds>0 && seconds<=500 && std::abs(dir)==1 &&
                 inertia>0 && inertia<=30 && policy.front>=0 && policy.front<=1 &&
                 demand>=0 && demand<=1 && std::abs(v)<=80 && policy.mode>=0 && policy.mode<=7 &&
                 policy.leftGrip>=0 && policy.rightGrip>=0)){sim.close();return;}
            set.scale=inertia*.5;
            set.method=WheelDynamics::Method::Hold;
            variant=6;finite=policy.mode!=0;
            run(a[0],hz,6,dir,v,seconds,captureBrake);
        }
        if(pressureFile.isOpen()){
            pressure.flush();if(pressure.status()!=QTextStream::Ok){sim.close();return;}
        }
        extra.flush();dynamics.stream.flush();
        ok=extra.status()==QTextStream::Ok && dynamics.stream.status()==QTextStream::Ok;
        sim.close();return;
    }
    if(hold){
        const bool quick=recordings.contains("--static-quick");
        const double base=body->getMass();
        if(recordings.contains("--tick-park")){
            SuspensionStudy::Probe fixed;
            fixed.mode=1;
            SuspensionStudy::Scope scope(fixed);
            if(vehicle=="SR22"){
                for(double kg:{1250.,1400.,1600.,3600*.45359237})
                for(int slope:{0,5,10,12,13,14,15,-10,99})for(QString option:{"OffFit","Fit"}){
                    ImpactExperiment::SlopeScope engine(option.contains("Off"),false);
                    massTest=kg;grade=slope==99?0:slope;crossGrade=slope==99?5:0;
                    for(int hz:{180,240}){
                        if(hz==240 && slope!=13)continue;
                        run("planeSlope"+option+"_"+QString::number(kg,'f',1)+"_"+QString::number(slope),
                            hz,6,1,0,slope==13 && kg==1600?300:slope==13?120:60);
                    }
                }
            }else{
                massTest=vehicle=="A320"?62500.:vehicle=="A380"?500000.:vehicle=="Harrier"?8000.:base;
                for(int slope:{0,5,-5,15,20,99}){
                    grade=slope==99?0:slope;crossGrade=slope==99?5:0;
                    auto suffix=QString::number(slope);
                    run("planeSlopeHold_"+suffix,180,6,1,0,slope==99?300:60);
                    run("planeSlopeCycle_"+suffix,180,6,1,0,12);
                }
            }
            supportLab.observe={};
            trace.flush();ok=true;sim.close();return;
        }
        if(vehicle=="Harrier" && recordings.contains("--strike-support")){
            massTest=8000;
            for(bool wheel:{false,true}){
                ImpactExperiment::SlopeScope scope(false,wheel);
                grade=0;crossGrade=5;
                run(wheel?"planeSlopeWheel":"planeSlopeAll",60,6,1,0,12);
                crossGrade=0;
                run(wheel?"planeWheel":"planeAll",60,6,1,0,12);
            }
            supportLab.observe={};
            trace.flush();ok=true;sim.close();return;
        }
        if(vehicle=="SR22" && recordings.contains("--travel-grade")){
            for(double kg:{1250.,1400.,1600.,3600*.45359237})
            for(int slope:{0,12,13,14,15})for(QString option:{"OffFit","Fit"}){
                ImpactExperiment::SlopeScope scope(option.contains("Off"),false);
                massTest=kg;grade=slope;crossGrade=0;
                run("planeSlope"+option+"_"+QString::number(kg,'f',1)+"_"+QString::number(slope),
                    60,6,1,0,kg>=1600 && slope==13?120:60);
            }
            supportLab.observe={};
            trace.flush();ok=true;sim.close();return;
        }
        if(vehicle=="SR22" && recordings.contains("--strike-grade")){
            for(double kg:{1250.,1400.,1600.,3600*.45359237})
            for(int slope:{12,13,14,15})for(QString option:{"Base","Off","OffWheel","OffFit","Fit"}){
                ImpactExperiment::SlopeScope scope(option.contains("Off"),option.contains("Wheel"));
                massTest=kg;grade=slope;crossGrade=0;
                run("planeSlope"+option+"_"+QString::number(kg,'f',1)+"_"+QString::number(slope),60,6,1,0,8);
            }
            supportLab.observe={};
            trace.flush();ok=true;sim.close();return;
        }
        if(vehicle=="SR22" && recordings.contains("--spring-grade")){
            for(double kg:{1250.,1400.,1600.,3600*.45359237}){
                massTest=kg;grade=12;crossGrade=0;
                run("planeSlopePitch_"+QString::number(kg,'f',1)+"_12",60,6,1,0,8);
            }
            supportLab.observe={};
            trace.flush();ok=true;sim.close();return;
        }
        for(int hz:{30,60,120,240}){
            if(quick && hz!=60)continue;
            run("park",hz,6,1,0,22);
            grade=0;crossGrade=5;run("planeSlopeBank",hz,6,1,0,12);
        }
        for(int lane=0;lane<13;++lane)for(int dir:{1,-1})
            run(QString("band_%1_%2").arg(lane).arg(dir),60,lane,dir,0,10);
        for(auto n:{"Free","Half","Cycle","Steer","Stop","65bias","Seam"})
            run(n,60,6,1,QString(n)=="Stop"?3:QString(n)=="Seam"?2:0,12);
        for(auto n:{"planeFlat","planeUp","planeDown","planeCrossUp","planeUpCycle","planeDownFree","planeUpHalf","wind","touch"})
            run(n,60,6,1,QString(n)=="touch"?5:0,12);
        std::vector<double> masses{base};
        if(vehicle=="A320")masses={42800,62500};
        if(vehicle=="A380")masses={300000,350000,400000,500000};
        if(vehicle=="SR22")masses={1250,1400,1600,3600*.45359237};
        if(vehicle=="Harrier")masses={8000,8800};
        for(double mass:masses){
            massTest=mass;
            const auto tag=QString::number(mass,'f',1);
            grade=0;crossGrade=5;
            run("planeSlopeLong_"+tag,60,6,1,0,quick?12:vehicle=="A320" && mass==62500?320:75);
            if(vehicle=="SR22" || car){
                for(double slope:{-20.,-15.,5.,10.,12.5,13.,14.,15.,16.,17.5,20.}){
                    grade=slope;crossGrade=0;
                    run("planeSlopePitch_"+tag+"_"+QString::number(slope),60,6,1,0,8,recordings.contains("--slope-film") && mass==1400 && slope==15);
                }
            }
            if(vehicle=="A320" && mass==62500 && !quick)
                run("ringLong_"+tag,60,6,1,0,320);
        }
        supportLab.observe={};
        trace.flush();ok=true;sim.close();return;
    }
    if(manual){
        run("manual",60,std::clamp(argument("--lane","6").toInt(),1,11),recordings.contains("--reverse")?-1:1,
            std::clamp(argument("--speed","0").toDouble(),0.,80.),0);
        sim.refreshActiveCamera(true);sim.setRunning(true);ok=true;
        return;
    }
    if(study){
        if(finite){
            variant=6; // One toolbar transition per brake run.
            const bool reversed=recordings.contains("--reverse-order");
            for(int i=0;i<5;++i){
                const int model=reversed?4-i:i;
                set.method=static_cast<WheelDynamics::Method>(model);
                const auto suffix=QString("_")+QChar(char('C'+model));
                for(int hz:{30,60,120,240}){
                    demand=1;
                    run("planeSlopeCoast"+suffix,hz,6,1,15,9);
                    run("fullBrake"+suffix,hz,6,1,20,16);
                }
                if(recordings.contains("--finite-quick") || model<3)continue;
                if(model==3){
                    for(int dir:{1,-1})run(dir>0?"lapCW_F":"lapCCW_F",60,6,dir,54,205);
                    continue;
                }
                for(int dir:{1,-1})run(dir>0?"lapCW_G":"lapCCW_G",60,6,dir,54,402);
                for(double v:{0.,1.,5.,10.,15.,20.,30.,40.,45.,50.,54.,60.})
                    run(QString("planeSpeed_%1").arg(v),60,6,1,v,6);
                for(double level:{0.,.1,.25,.5,.75,1.}){
                    demand=level;
                    run(QString("planeBrake_%1").arg(int(level*100)),60,6,1,20,17);
                    run(QString("turnBrake_%1").arg(int(level*100)),60,6,1,20,17);
                }
                demand=1;
                for(double scale:{.5,1.5,2.}){
                    set.scale=scale;
                    run(QString("inertiaBrake_%1").arg(scale),60,6,1,20,16);
                }
                set.scale=1;
                for(QString label:{"planeUpBrake","planeDownBrake","planeCrossBrake","planeCrossUpBrake",
                                   "rampBrake","releaseBrake","planeDrive","turnDrive","releasedOpen","coastRing"})
                    run(label,60,6,1,label=="planeDrive"?1:20,14);
            }
            ok=dynamics.stream.status()==QTextStream::Ok;
            sim.close();return;
        }
        if (car && recordings.contains("--level-coast")) {
            grade=crossGrade=0;
            for (int model:{0,5}) {
                variant=model;
                for (int hz:{30,60,120,240,480})
                    run(QString("planeSlopeCoast_%1_0").arg(model),hz,6,1,15,9);
            }
            ok=true;sim.close();return;
        }
        if(car) {
            for(int j=0;j<12;++j){
                variant=recordings.contains("--reverse-order")?11-j:j;
                auto suffix=QString("_%1").arg(variant);
                for(int hz:{30,60,120,240}) {
                    run("fullBrake"+suffix,hz,6,1,20,variant<6?10:16);
                    if(variant<6)run("coast"+suffix,hz,6,1,45,15);
                }
                if(variant<6)for(int dir:{1,-1})run((dir==1?"lapCW":"lapCCW")+suffix,60,6,dir,54,205);
            }
            variant=5;
            for(int lane:{2,6,10})for(int dir:{1,-1})for(double speed:{5.,10.,20.,30.,40.,45.,50.,54.,55.59,60.,65.,70.})
                run(QString("lapArc_%1_%2_%3").arg(lane).arg(dir).arg(speed),60,lane,dir,speed,15);
        }
        for(int a:{-20,-15,-10,-5,-3,-1,0,1,3,5,10,15,20})for(int axis:{0,1,2}){
            grade=axis==1?0:a;
            crossGrade=axis==0?0:a;
            run(QString("planeSlope_%1_%2").arg(axis).arg(a),60,6,1,0,12);
        }
        for(int hz:{30,60,120,240}){
            run("park",hz,6,1,0,22);
            if(!car)run("fullBrake",hz,6,1,20,10);
        }
        run("partial",60,6,1,20,12);
        if(!car){
            run("touch",60,6,1,vehicle=="SR22"?32:60,18);
            run("launch",60,6,1,0,40);
        }
        run("ride",60,6,1,car?50:8,6);
        run("rideReverse",60,6,-1,car?50:8,6);
        ok=true;sim.close();return;
    }
    if(recordings.contains("--bench")){
        if(!recordings.contains("--tick-cost"))for(int repeat=0;repeat<3;++repeat) {
            run("planeFlat",60,6,1,0,20);
            run("planeUp",60,6,1,0,20);
            run("park",60,6,1,0,20);
        }
    } else if(!recordings.contains("--quick")){
        for(int hz:{30,60,120,240}) {
            for(QString name:{"planeFlat","planeUp","planeDown","planeCross","planeCrossUp","park"})
                run(name,hz,6,1,0,22);
            run("planeDownBrake",hz,6,1,14,10,hz==60);
            run("planeUpBrake",hz,6,1,14,10);
            run("planeCrossReverse",hz,6,-1,0,22);
            if(car)run("lapStress",hz,6,1,54,45);
            run("coast",hz,6,1,car?45:8,15);
            run("fullBrake",hz,6,1,20,10,hz==60);
        }
        for(QString name:{"released","fixed","partial","wind","gust1","gust2","wet","inner","outer","under","over"})
            run(name,60,name=="inner"?10:name=="outer"?2:6,1,name=="under"?25:name=="over"?65:car?50:10,20);
        if(car) {
            run("lapTangent",60,6,1,54,205);
            run("lapDisk",60,6,1,54,205);
            run("lapTangentDisk",60,6,1,54,205);
            run("lapSlow",60,6,1,45,245);
            run("lapCW",60,6,1,54,205);
            run("lapCCW",60,6,-1,54,205);
        }
        else {
            run("gentle",60,6,1,10,20);
            for(QString name:{"flaps","landing","touch"})
                run(name,60,6,1,vehicle=="SR22"?32:60,18);
        }
        run("launch",60,6,1,0,65,true);
    }
    if(vehicle=="Harrier" && !recordings.contains("--quick")){
        run("conventional",60,6,1,8,8);
        run("vector",60,6,1,8,8);
        dynamic_cast<HarrierJSONRigidBody*>(body)->commandLiveNozzleDegrees(0);
    }
    run("ride",60,6,recordings.contains("--reverse")?-1:1,car?50:8,6,true);
    if(car && !recordings.contains("--bench")) {
        QJsonObject camera;
        world.persistWriteState(camera);
        auto active=camera.value("ActiveCamera").toObject();
        active.insert("ChaseDistance",9.);
        active.insert("ChaseHeight",1.6);
        camera.insert("ActiveCamera",active);
        world.persistReadState(QJsonObject{{"ActiveCamera",active}});
    }
    if (recordings.contains("--contact-frame")) {
        QJsonObject state;
        world.persistWriteState(state);
        auto view=state.value("ActiveCamera").toObject();
        const double range=vehicle=="A380"?110.:vehicle=="A320"?62.:car?10.:24.;
        view.insert("ChaseDistance",range);
        view.insert("ChaseHeight",range*.16);
        view.insert("ChaseAngle",65.);
        world.persistReadState(QJsonObject{{"ActiveCamera",view}});
    }
    if (recordings.contains("--contact-frame")) {
        QFile geometry(output.filePath("Anchors.csv"));
        if (!geometry.open(QIODevice::WriteOnly|QIODevice::NewOnly)) {sim.close();return;}
        QTextStream g(&geometry);
        g.setRealNumberPrecision(15);
        g<<"vehicle,key,mass,channel,separatorMass,length,stroke,k,damping,mu,valid,gap";
        for (auto field:{"anchor","arm","query","normal","pointWorld"})
            for (auto axis:{"x","y","z"}) g<<','<<field<<'_'<<axis;
        g<<"\n";
        for (auto& [id,gen]:body->forceGeneratorMap()) {
            auto* p=dynamic_cast<SpringForceGenerator*>(gen);
            if (!p || p->spring().hasWheels() || p->spring().usesAircraftWheelContact()) continue;
            const auto& s=p->observation();
            auto& spring=p->spring();
            const auto a=p->getContactPoint();
            g<<vehicle<<','<<QString::fromStdString(id)<<','<<body->getMass()<<','<<spring.channelMass()
             <<','<<spring.springMass()<<','<<spring.unloadedLength()<<','<<spring.aircraftStroke()
             <<','<<spring.aircraftSpringStiffness()<<','<<spring.aircraftDamping()<<','<<spring.groundFrictionCoefficient()
             <<','<<s.valid<<','<<s.gap;
            for (auto v:{a,a-body->cg(),a+spring.suspensionAxis()*s.separator,s.normal,s.pointWorld})
                g<<','<<v.x<<','<<v.y<<','<<v.z;
            g<<'\n';
        }
    }
    world.updateCameraView();
    sim.refreshActiveCamera(true);
    auto& panel=sim.aerodynamicWindow();
    QKeyEvent key(QEvent::KeyPress,SimulatorShortcuts::diagnostics,Qt::NoModifier);
    QApplication::sendEvent(&sim,&key);
    if(recordings.contains("--rotation-check")){
        for(auto* tabs:panel.findChildren<QTabWidget*>())
            for(int i=0;i<tabs->count();++i)if(tabs->tabText(i)=="Rigid Body / Rotation")tabs->setCurrentIndex(i);
        auto* shape=panel.findChild<QComboBox*>("rotationShape");
        auto* method=panel.findChild<QComboBox*>("rotationMethod");
        auto* play=panel.findChild<QPushButton*>("rotationPlay");
        auto* step=panel.findChild<QPushButton*>("rotationStep");
        if(!shape || !method || !play || !step){sim.close();return;}
        panel.resize(1060,850);shape->setCurrentIndex(3);method->setCurrentIndex(4);
        QApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
        play->click();play->click();
        for(int i=0;i<12;++i)step->click();
        // Allow the 250 ms read-only live telemetry refresh before capture.
        QEventLoop refresh;
        QTimer::singleShot(300,&refresh,&QEventLoop::quit);
        refresh.exec(QEventLoop::ExcludeUserInputEvents);
        panel.grab().save(output.filePath("Rotation.png"));
        if(auto* math=panel.findChild<QComboBox*>("rotationMath")){
            shape->setCurrentIndex(10);
            for(int id:{0,1,2}){
                math->setCurrentIndex(id);step->click();
                panel.grab().save(output.filePath(QString("Math%1.png").arg(id)));
            }
            shape->setCurrentIndex(12);
            panel.grab().save(output.filePath("Rejected.png"));
            shape->setCurrentIndex(2);math->setCurrentIndex(0);
        }
        method->setCurrentIndex(0);
    }
    for(auto* tabs:panel.findChildren<QTabWidget*>())
        for(int i=0;i<tabs->count();++i) if(tabs->tabText(i)=="Ground Physics")tabs->setCurrentIndex(i);
    if(auto* box=panel.findChild<QCheckBox*>("circleView"))box->setChecked(true);
    if(recordings.contains("--layout-check")){
        if(auto* expand=panel.findChild<QPushButton*>("brakeStudy")){
            expand->click();
            panel.resize(960,760);
            QApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
            panel.grab().save(output.filePath("BrakePanel.png"));
            auto* mode=panel.findChild<QComboBox*>("contactMode");
            auto* course=panel.findChild<QComboBox*>("contactCourse");
            auto* reset=panel.findChild<QPushButton*>("contactReset");
            if(mode && course && reset){
                mode->setCurrentIndex(7);
                panel.findChild<QComboBox*>("absSplit")->setCurrentIndex(2);
                panel.findChild<QComboBox*>("absMode")->setCurrentIndex(1);
                if(recordings.contains("--abs-preview")){
                    auto* job=panel.findChild<QProcess*>("absStudyJob");
                    job->setProperty("folder",recordings.value(recordings.indexOf("--abs-preview")+1));
                    job->finished(0,QProcess::NormalExit);
                }
                QApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
                panel.grab().save(output.filePath("ABSPanel.png"));
                reset->click();
                course->setCurrentIndex(3);mode->setCurrentIndex(11);
                QApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
                panel.grab().save(output.filePath("JointPanel.png"));
                reset->click();
                if(mode->currentIndex()!=0 || course->currentIndex()!=0){sim.close();return;}
            }
            expand->click();
        }
    }
    if(recordings.contains("--bench")) {
        // Explicit moving run. The original benchmark remains paused.
        const bool moving=recordings.contains("--moving-cost");
        if(recordings.contains("--tick-film"))body->startRecording();
        if(moving)sim.setRunning(true);
        // Warm up at each setting before collecting 60 distinct frames.
        auto* box=panel.findChild<QCheckBox*>("circleView");
        if(!box){sim.close();return;}
        box->setChecked(false);
        if(recordings.contains("--cockpit-cost")){
            world.selectCamera(WorldSystem::CameraMode::Cockpit);
            sim.refreshActiveCamera(true);
        }
        if(recordings.contains("--closed-cost"))panel.hide();
        auto* frames=new QFile(output.filePath("Frames.csv"),&sim);
        if(!frames->open(QIODevice::WriteOnly|QIODevice::NewOnly)){sim.close();return;}
        frames->write(moving?"repeat,overlay,frame,intervalMs,cpuMs,pavementMs,physicsMs,width,height,speed,ticks,leaves,debt,alpha,wallNs,steps,tickMs,blend\n":
                             "repeat,overlay,frame,intervalMs,cpuMs,pavementMs,physicsMs,width,height\n");
        auto* sampler=new QTimer(&sim);
        QObject::connect(sampler,&QTimer::timeout,&sim,[&,frames,sampler,box,body,moving,last=quint64(0),count=0]()mutable{
            const auto& s=sim.performanceSample();
            if (s.id==last) {sim.update();return;}
            last=s.id;
            if (count%70>=10) {
                QTextStream row(frames);
                row<<count/140<<','<<int(box->isChecked())<<','<<s.id<<','<<s.intervalMs<<','<<s.frameCpuMs<<','
                   <<s.cpu[FramePerformance::Pavement].value_or(-1)<<','<<s.physicsCpuMs<<','<<s.framebuffer.width()<<','<<s.framebuffer.height();
                if(moving){
                    const auto& l=SimulationTiming::live;
                    row<<','<<body->velocity().Magnitude()<<','<<l.ticks<<','<<l.leaves<<','<<l.debt<<','<<l.alpha
                       <<','<<l.wall<<','<<l.work<<','<<l.physicsMs<<','<<SimulationTiming::presentation.vehicle.valid;
                }
                if(recordings.contains("--tick-film") && count<70)
                    sim.grabFramebuffer().save(output.filePath(QString("View%1.jpg").arg(count,3,10,QChar('0'))));
                row<<'\n';
            }
            if(++count==(recordings.contains("--tick-cost")?140:420)) {
                frames->close();sampler->stop();ok=true;
                if(recordings.contains("--tick-film")){
                    sim.setRunning(false);
                    body->setState(JSONRigidBody::STATE::NORMAL);
                    QString error;
                    ok=ReplayLibrary::save(*body,output.filePath("Moving.bin"),"EGLL",{},&error);
                    if(!ok)qWarning()<<error;
                }
                sim.close();return;
            }
            if(count%70==0 && !recordings.contains("--closed-cost"))box->toggle();
            sim.update();
        });
        sampler->start(10);
        return;
    }
    QTimer::singleShot(1800,&sim,[&,body,car]{
        sim.grabFramebuffer().save(output.filePath("Chase.png"));
        sim.aerodynamicWindow().grab().save(output.filePath("F11.png"));
        if(recordings.contains("--spring-panel")){
            auto& window=sim.aerodynamicWindow();
            if(auto* button=window.findChild<QPushButton*>("springComparison")){
                button->click();
                for(auto* dialog:window.findChildren<QDialog*>())if(dialog->isVisible()){
                    dialog->grab().save(output.filePath("SpringPanel.png"));dialog->close();break;
                }
            }
        }
        if(recordings.contains("--layout-check")){
            auto& window=sim.aerodynamicWindow();
            const auto previous=window.size();
            window.resize(960,700);
            window.grab().save(output.filePath("F11Compact.png"));
            window.resize(previous);
        }
        if(car) {
            QJsonObject previous;
            world.persistWriteState(previous);
            for(int angle:{90,-90,180}){
                QJsonObject state;
                world.persistWriteState(state);
                auto view=state.value("ActiveCamera").toObject();
                view.insert("ChaseAngle",angle);view.insert("ChaseDistance",7.);
                view.insert("ChaseHeight",angle==90?2.5:1.);
                state.insert("ActiveCamera",view);
                world.persistReadState(QJsonObject{{"ActiveCamera",view}});
                sim.refreshActiveCamera(true);
                sim.grabFramebuffer().save(output.filePath(QString("Side%1.png").arg(angle)));
            }
            world.persistReadState(QJsonObject{{"ActiveCamera",previous.value("ActiveCamera")}});
            sim.refreshActiveCamera(true);
        }
        const int old=recordings.indexOf("--historical-bin");
        if (old>=0) {
            const auto message=sim.loadReplayEntry(ReplayLibrary::inspect(recordings.value(old+1)));
            if (!message.isEmpty()) {qWarning()<<message;sim.close();return;}
            sim.seekPlayback(*body,3.);
            sim.seekPlayback(*body,.25);
            sim.toggleMemoryReplay();
            qInfo("Historical recording reopened and seeks requested");
        }
        auto error=sim.loadReplayEntry(ReplayLibrary::inspect(output.filePath("ride.bin")));
        if(error.isEmpty()) {
            sim.seekPlayback(*body,4.);
            sim.seekPlayback(*body,.5);
            if(recordings.contains("--reject-inertia")){
                auto tensor=body->inertiaMatrix();
                const double m=body->getMass();
                const auto cg=body->cg();
                if(body->setMassProperties(m+1,{},tensor*0.) || body->getMass()!=m ||
                   (body->cg()-cg).Magnitude()!=0 || !body->setMassProperties(m,cg,tensor)){
                    qWarning("Replay inertia transaction failed");sim.close();return;
                }
                std::fprintf(stderr,"Replay mass transaction rejected and restored\n");
            }
            for(int k=0;k<2;++k) {
                ReplayVideoOptions opt;
                opt.camera=k?WorldSystem::CameraMode::Cockpit:WorldSystem::CameraMode::Chase;
                opt.cockpit=k;opt.size={960,540};opt.fps=12;opt.start=1;opt.end=3;
                error=sim.beginVideoCapture(opt);
                if(!error.isEmpty())break;
                for(int i=0;i<24;++i){
                    auto frame=sim.captureVideoFrame(1.+i/12.,opt.camera,error);
                    if(frame.isNull() && error.isEmpty()) {
                        QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents,10);
                        --i;continue;
                    }
                    if(!error.isEmpty())break;
                    if(!frame.save(output.filePath(QString("view%1_%2.png").arg(k).arg(i,2,10,QChar('0'))))) {
                        error="Video frame write failed";break;
                    }
                }
                sim.endVideoCapture();
            }
        }
        if(!error.isEmpty())qWarning()<<error;
        else {
            sim.toggleMemoryReplay();
            QKeyEvent reset(QEvent::KeyPress,Qt::Key_F5,Qt::NoModifier);
            QApplication::sendEvent(&sim,&reset);
            qInfo("Reset after replay state %d height %.3f",int(body->getState()),body->Height());
        }
        ok=error.isEmpty();
        sim.close();
    });
});
timer.start(100);
return sim.run("Circular runway • isolated Heathrow experiment") && ok ? 0 : 1;
