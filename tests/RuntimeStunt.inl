using namespace Proving;
auto& world=sim._WorldSystem;
QTimer timer;
bool ok=false;
QObject::connect(&timer,&QTimer::timeout,&sim,[&]{
    if(sim.performanceSample().id<4)return;
    timer.stop();sim.setRunning(false);
    if(sim._airport!=Airport::EGLL && !sim.switchAirport(Airport::EGLL)){sim.close();return;}
    auto run=[&]()->bool{
        QFile plan(recordings.value(recordings.indexOf("--stunt")+1));
        if(!plan.open(QIODevice::ReadOnly))return false;
        QFile detail(output.filePath("Motion.csv")),cost(output.filePath("Timing.csv")),geo(output.filePath("Road.csv"));
        for(auto* f:{&detail,&cost,&geo})if(!f->open(QIODevice::NewOnly|QIODevice::WriteOnly))return false;
        QTextStream out(&detail),timing(&cost),road(&geo);
        out.setRealNumberPrecision(13);road.setRealNumberPrecision(12);
        out<<"id,hz,t,leaf,x,y,z,vx,vy,vz,speed,up,pitch,roll,wx,wy,wz,part,angle,curvature,N,loaded,peakG,branchG,vertical,air,structureNs,bottom,landingNs,impact,tyreJ,dampingJ,driveJ,brakeJ,KE,rotJ,spinJ,springJ,gravityJ,limit,angularNs,entry,maxAir,saturated,stopJ";
        for(int j=0;j<4;++j)for(auto k:{"load","length","slip","rim","face","nx","ny","nz","px","py","pz"})out<<','<<k<<j;
        const bool extra=recordings.contains("--joint-ledger");
        if(extra)out<<",iterations,error,exhausted,relativeWork";
        out<<"\n";timing<<"id,stepNs,queries,queryNs\n";
        road<<"preset,ramp,i,part,x,y,z,X,Y,Z,nx,ny,nz,width,angle,k\n";
        int last=-1;
        while(!plan.atEnd()){
            auto a=QString::fromUtf8(plan.readLine()).trimmed().split(',');
            if(a.size()<13)continue;
            const QString name=a[0];
            int preset=a[1].toInt(),ramp=a[2].toInt(),start=a[3].toInt(),hz=a[5].toInt(),camera=a[12].toInt();
            const double speed=a[4].toDouble(),duration=a[6].toDouble();
            if(preset<0||preset>4||start<0||start>9||hz<10||hz>960||duration>90||speed<0||ramp<5||ramp>30)return false;
            if(!sim.provingGround(preset,ramp,start,speed,camera,a[10].toDouble(),a[11].toDouble()))return false;
            auto* car=dynamic_cast<AudiA8RigidBody*>(world.focusedRigidBody());
            if(!car)return false;
            car->setUsingMouse(false);
            if(last!=preset*100+ramp){
                last=preset*100+ramp;int j=0;
                for(auto& c:lab.track.cells)
                    road<<preset<<','<<ramp<<','<<j++<<','<<c.part<<','<<c.a.x<<','<<c.a.y<<','<<c.a.z<<','<<c.b.x<<','<<c.b.y<<','<<c.b.z<<','<<c.n.x<<','<<c.n.y<<','<<c.n.z<<','<<c.width<<','<<c.angle<<','<<c.k<<'\n';
            }
            bool film=recordings.contains("--film");
            lab.profile=true;
            // Optional columns 14-15 select constant inertia and D2 contact mode.
            const double inertia=a.value(13).toDouble();
            if(!std::isfinite(inertia) || inertia<0 || inertia>30)return false;
            WheelDynamics::Set spinSet;
            spinSet.scale=inertia*.5;
            spinSet.method=WheelDynamics::Method::Hold;
            BrakeStudy::Policy policy;
            policy.mode=a.value(14,"6").toInt();policy.front=.65;
            lab.filtered=policy.mode>=8;
            lab.swept=policy.mode>=10;
            const bool joint=(policy.mode==9 || policy.mode==11 || policy.mode==12) && inertia>0;
            JointLab::Batch batch;batch.road=true;batch.hardRoad=policy.mode==12;batch.roadInertia=inertia;
            JointLab::Scope joined(joint?&batch:nullptr);
            spinSet.observe=[](const WheelDynamics::Patch& p,double){
                lab.tyre+=p.work;lab.brake-=p.heat;lab.drive+=p.input;
                lab.saturated+=p.peak>=.999999;
                int i=(p.arm.z>0?2:0)+(p.arm.x>0);
                lab.wheel[i].rim=p.radius*p.omega;
            };
            if(film)car->startRecording();
            GroundExperiment::Inputs in;
            const double dt=1./hz;double angular=0;int limited=0;
            for(int i=0;i<hz*duration;++i){
                const double t=i*dt;
                in.accelerator=a[7].toDouble();
                in.progressive=(a[8]=="before" && !lab.entrySpeed)||(a[8]=="loop" && lab.entrySpeed>0);
                in.steer=(t>.6 && t<.8)?a[9].toDouble():0;
                StepImpulseAudit audit;
                audit.observe=[&](const StepImpulseAudit::Branch& b,V,QuarternionD q){
                    limited+=(QVRotate(~q,b.torque)-b.applied).Magnitude()>1;
                    angular+=b.applied.Magnitude()*b.dt;
                };
                StepImpulseAudit::current=&audit;
                GroundExperiment::driver=&in;
                world.atmosphere().advance(dt);
                QElapsedTimer clock;clock.start();
                WheelDynamics::Scope spinScope(inertia>0 && !joint?&spinSet:nullptr);
                BrakeStudy::Scope brakeScope(inertia>0?&policy:nullptr);
                spinSet.demand=in.progressive?1:0;
                car->onForceGeneratorCheckActive();car->onBeforeUpdate(dt);car->onUpdate(dt);car->onAfterUpdate(dt);
                const auto ns=clock.nsecsElapsed();
                GroundExperiment::driver=nullptr;StepImpulseAudit::current=nullptr;
                auto& l=lab;
                auto p=local(car->toNonLocalTranslateFrame(car->cg()));
                auto v=QVRotate(~origin().makeQOrientation(),car->velocity());
                auto w=car->angularVelocity();
                auto up=QVRotate(~origin().makeQOrientation()*car->getOrientation(),V(0,1,0));
                auto euler=car->getEuler();
                double spin=0,spring=0;
                for(auto& [id,f]:car->forceGeneratorMap())if(auto* wheel=dynamic_cast<WheelSpringForceGenerator*>(f)){
                    auto& s=wheel->spring();
                    spin+=inertia>0?.5*inertia*std::pow(s.getWheelSpeed()/s.getWheelRadius(),2):.25*s.springMass()*std::pow(s.getWheelSpeed(),2);
                    spring+=.5*s.aircraftSpringStiffness()*std::pow(s.unloadedLength()-s.separatorDistance(),2);
                }
                timing<<name<<','<<ns<<','<<l.queries<<','<<l.queryNs<<'\n';
                l.queries=l.queryNs=0;
                out<<name<<','<<hz<<','<<l.time<<','<<dt/std::max(1,audit.branches)
                   <<','<<p.x<<','<<p.y<<','<<p.z<<','<<v.x<<','<<v.y<<','<<v.z<<','<<v.Magnitude()
                   <<','<<up.y<<','<<euler.x<<','<<euler.z<<','<<w.x<<','<<w.y<<','<<w.z
                   <<','<<l.part<<','<<l.angle<<','<<l.curvature<<','<<l.total<<','<<l.loaded<<','<<l.peak
                   <<','<<car->forceSample().specificBranch.y/g<<','<<l.vertical<<','<<l.air<<','<<l.structure
                   <<','<<l.penetration<<','<<l.landingNs<<','<<l.impact<<','<<l.tyre<<','<<l.damping
                   <<','<<l.drive<<','<<l.brake<<','<<.5*car->getMass()*(v*v)<<','<<.5*(w*(car->inertiaMatrix()*w))
                   <<','<<spin<<','<<spring<<','<<car->getMass()*g*p.y<<','<<limited<<','<<angular<<','<<l.entrySpeed<<','<<l.maxAir<<','<<l.saturated<<','<<l.lastStopJ;
                for(auto& wheel:l.wheel)
                    out<<','<<wheel.load<<','<<wheel.travel<<','<<wheel.slip<<','<<wheel.rim<<','<<wheel.face
                       <<','<<wheel.n.x<<','<<wheel.n.y<<','<<wheel.n.z<<','<<wheel.road.x<<','<<wheel.road.y<<','<<wheel.road.z;
                if(extra)out<<','<<l.iterations<<','<<l.residual<<','<<l.exhausted<<','<<l.work;
                out<<'\n';

                if(!std::isfinite(p.y)||p.y< -14||v.Magnitude()>160||l.penetration>.4)break;
            }
            out.flush();road.flush();timing.flush();
            if(film){
                car->setState(JSONRigidBody::STATE::NORMAL);QString error;
                auto dest=output.filePath(name+".bin");
                if(!ReplayLibrary::save(*car,dest,"EGLL",{},&error))return false;
                if(!sim.loadReplayEntry(ReplayLibrary::inspect(dest)).isEmpty())return false;
                sim.seekPlayback(*car,1.);sim.seekPlayback(*car,.2);
                sim.provingCamera(camera);
                ReplayVideoOptions opt;
                opt.camera=camera==0?WorldSystem::CameraMode::Chase:camera==1?WorldSystem::CameraMode::Cockpit:WorldSystem::CameraMode::Free;
                opt.cockpit=camera==1;opt.size={960,540};opt.fps=12;opt.start=.1;
                opt.end=car->getFlightRecorder().totalTime()-.05;
                error=sim.beginVideoCapture(opt);
                if(!error.isEmpty()){qWarning()<<error;return false;}
                for(int i=0;i<12*(opt.end-.1);++i){
                    auto frame=sim.captureVideoFrame(.1+i/12.,opt.camera,error);
                    if(frame.isNull() && error.isEmpty()){
                        QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents,10);
                        --i;continue;
                    }
                    if(!error.isEmpty()||!frame.save(output.filePath(name+QString("_%1.jpg").arg(i,4,10,QChar('0'))),"JPG",95)){
                        sim.endVideoCapture();return false;
                    }
                }
                sim.endVideoCapture();
                sim.toggleMemoryReplay();
            }
        }
        if(recordings.contains("--render-test")){
            sim.setRunning(false);
            sim.setGpuPerformanceEnabled(true);
            QFile frames(output.filePath("Frames.csv"));
            if(!frames.open(QIODevice::NewOnly|QIODevice::WriteOnly))return false;
            QTextStream rows(&frames);
            rows<<"pass,shown,id,interval,cpu,gpu,draws,triangles,width,height\n";
            for(int pass=0;pass<6;++pass){
                sim.stuntScene->setShowState(pass%2!=0);
                auto last=sim.performanceSample().id;
                QElapsedTimer timer;timer.start();
                for(int i=0;i<50;){
                    sim.requestUpdate();
                    QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents,10);
                    if(timer.elapsed()>20000)return false;
                    auto s=sim.performanceSample();
                    if(last==s.id)continue;
                    last=s.id;
                    if(++i>10)rows<<pass<<','<<(pass%2)<<','<<last<<','<<s.intervalMs<<','<<s.frameCpuMs<<','
                        <<s.gpuFrameMs.value_or(-1)<<','<<s.draws<<','<<s.triangles<<','<<s.framebuffer.width()<<','<<s.framebuffer.height()<<'\n';
                }
            }
            sim.setGpuPerformanceEnabled(false);
            auto& panel=sim.aerodynamicWindow();
            QKeyEvent key(QEvent::KeyPress,SimulatorShortcuts::diagnostics,Qt::NoModifier);
            if(!panel.isVisible())QApplication::sendEvent(&sim,&key);
            for(auto* tabs:panel.findChildren<QTabWidget*>())
                for(int i=0;i<tabs->count();++i)if(tabs->tabText(i)=="Vehicle Proving Ground")tabs->setCurrentIndex(i);
            QElapsedTimer wait;wait.start();
            while(wait.elapsed()<700)QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents,10);
            if(!panel.isVisible() || !panel.grab().save(output.filePath("Panel.png")))return false;
            panel.hide();
            auto* current=world.focusedRigidBody();
            bool changed=false;
            for(auto* v:world.replayVehicles())if(v!=current && world.focusReplayVehicle(v)){
                changed=world.focusedRigidBody()==v;
                break;
            }
            if(!changed || !world.focusReplayVehicle(current))return false;
        }
        sim.provingGround(-1,0,-1,0,0);
        if(lab.car || lab.visible)return false;
        return detail.error()==QFileDevice::NoError;
    };
    ok=run();sim.close();
});
timer.start(100);
return sim.run("Heathrow vehicle proving ground") && ok?0:1;
