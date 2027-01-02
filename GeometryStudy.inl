// Included after the isolated aircraft adapters in FlightCalibration.cpp.
#include <fstream>
#include <iomanip>

int FlightCalibration::geometryStudy(const QString& directory)
{
    if (directory=="sixaxis")
    {
        AeroFlow::Tunnel tunnel;
        for (auto type:{AeroFlow::Aircraft::A320,AeroFlow::Aircraft::A380,AeroFlow::Aircraft::SR22})
        {
            AeroFlow::Condition c;
            c.aircraft=type;
            c.speed=type==AeroFlow::Aircraft::SR22?65:150;
            c.height=1000;
            c.balance=true;
            c.mass=type==AeroFlow::Aircraft::SR22?1400:type==AeroFlow::Aircraft::A380?350000:55000;
            c.aeroStudy=type==AeroFlow::Aircraft::A320?3:type==AeroFlow::Aircraft::A380?1:0;
            if (!tunnel.solveCondition(c).isEmpty()) return 11;
            auto a=tunnel.evaluate(c).frame;
            if (!a || a->totalForce.Magnitude()>.001*c.mass*gravity ||
                a->totalMoment.Magnitude()>.0001*c.mass*gravity*AeroFlow::references(type).span) return 12;
            c.aeroStudy=0;
            auto b=tunnel.evaluate(c).frame;
            if (!b || (type!=AeroFlow::Aircraft::SR22 && b->totalForce.y<=a->totalForce.y)) return 13;
        }
        return 0;
    }
    if (directory=="selftest")
    {
        AeroFlow::Tunnel tunnel;
        for (auto type:{AeroFlow::Aircraft::A320,AeroFlow::Aircraft::A380,AeroFlow::Aircraft::SR22})
        {
            AeroFlow::Condition c;
            c.aircraft=type;
            c.speed=type==AeroFlow::Aircraft::SR22?65:150;
            if (!tunnel.solveCondition(c).isEmpty()) return 1;
            auto a=tunnel.evaluate(c).frame;
            if (!a || a->totalForce.Magnitude()>100 || std::abs(a->totalMoment.x)>100) return 2;
            c.wingOffset=1;
            auto b=tunnel.evaluate(c).frame;
            c.wingOffset=0;
            auto d=tunnel.evaluate(c).frame;
            if (!b || !d || b->totalForce.y<=a->totalForce.y ||
                (d->totalForce-a->totalForce).Magnitude()>1.e-5) return 3;
        }
        return 0;
    }
    const int method=qEnvironmentVariableIntValue("FS_4GC2_ROTATION");
    if (method!=0 && method!=3 && method!=5) return 8;
    RotationStudy::Scope rotation(method);
    QDir dir(directory);
    std::ifstream in(dir.filePath("requests.txt").toStdWString());
    auto table=[&](const char* name,const char* header){
        std::ofstream f(dir.filePath(name).toStdWString());
        f<<std::setprecision(17)<<header<<'\n';
        return f;
    };
    auto rows=table("Forces.csv","id,status,iterations,alpha,pitch,elevator,trim,power,thrust,along,normal,Mx,L,D,CL,CD,Cm,gearDrag,induced,wingCL,rho,q,ias,mach,cgx,cgy,cgz,Ixx,S,b,mac,engineMx,tailMx,wingMx,limiter,us");
    auto groups=table("Groups.csv","id,group,Fx,Fy,Fz,Mx,My,Mz");
    auto panels=table("Panels.csv","id,group,x,y,z,area,nx,ny,nz,alpha,cl,cd,cm,q,vx,vy,vz,wx,wy,wz,Fx,Fy,Fz,Mx,My,Mz,x0,y0,z0,x1,y1,z1,x2,y2,z2,x3,y3,z3");
    auto derivatives=table("Linear.csv","id,axis,step,vx,vy,vz,Fx,Fy,Fz,Mx,My,Mz");
    auto balance=table("Balance.csv","id,valid,passes,peak,pivotRatio,beta,aileron,rudder,Fx,Fy,Fz,Mx,My,Mz,Iyy,Izz,mass");
    auto motion=table("Flight.csv","id,t,leaves,dt,height,tas,alpha,pitch,q,vs,Mx,adjustment,bank,beta,rollRate,yawRate");
    if (!in || !rows || !groups || !panels || !motion) return 4;
    std::string id;
    int model,cg,config,gear,mode,hz,seconds;
    double mass,h,v,gamma,wing,tail,a,e,t,p,beta,rate;
    while (in>>id)
    {
        if (!(in>>model>>mass>>cg>>h>>v>>gamma>>config>>gear>>wing>>tail>>mode>>a>>e>>t>>p>>beta>>rate>>hz>>seconds)) return 5;
        const auto start=std::chrono::steady_clock::now();
        if (model<0 || model>2 || mode<0 || mode>6 || mass<=0 || v<=0 ||
            std::abs(a)>45 || std::abs(beta)>40 || std::abs(e)>25 || std::abs(t)>(model==2?17:10) ||
            p<0 || p>100 || hz<150 || hz>960 || seconds<0 || seconds>600) return 5;
        AeroFlow::Condition input;
        input.aircraft=static_cast<AeroFlow::Aircraft>(model);
        input.wingOffset=wing; input.tailOffset=tail;
        input.height=h; input.speed=v; input.mass=mass; input.pathDeg=gamma;
        input.configuration=config; input.gearDown=gear; input.cgPreset=cg;
        AeroFlow::Tunnel tunnel;
        const auto seed=tunnel.evaluate(input);
        if (!seed.frame) { rows<<id<<",invalidSeed\n"; continue; }
        const auto type=AeroFlow::calibrationAircraft(input.aircraft);
        auto plane=create(type);
        if (!plane || !plane->ready()) return 6;
        auto& body=plane->body();
        body.reset();
        body.setCG(seed.frame->cg);
        input.balance=mode==4 || mode==5;
        input.aeroStudy=qEnvironmentVariableIntValue("FS_4GC2_PROFILE");
        if (qEnvironmentVariableIsSet("FS_4GC2_CG")) FlightCalibrationAccess::engineStudy(body);
        if (model==2)
            FlightCalibrationAccess::sr22PropellerAudit(dynamic_cast<SR22RigidBody&>(body),true,
                !qEnvironmentVariableIsSet("FS_4GC2_NO_TORQUE"),!qEnvironmentVariableIsSet("FS_4GC2_NO_WASH"));
        AeroFlow::installAngles(*plane,input);
        A320TrimCondition c;
        c.massKg=mass; c.altitudeM=h; c.tasMps=v; c.flightPathDeg=gamma;
        c.gearDown=gear || model==2;
        configureCondition(c,type,config);
        Evaluation eval(type,*plane);
        Controls u{t,e};
        auto point=pointFor(c,{a,t,p},u);
        A320TrimAttempt root;
        const bool solving=mode>0 && mode<6;
        if (solving)
        {
            root=solve(eval,c);
            if (!root.point) { rows<<id<<",noRoot\n"; continue; }
            point=*root.point;
            u=solutionControls(type,point);
        }
        AeroFlow::BalancedFlight six;
        if (solving && mode>=4 && root.converged && !root.saturated)
        {
            auto dimensions=AeroFlow::references(input.aircraft);
            six=AeroFlow::balanceFlight(eval,c,point,dimensions.span,dimensions.chord,model==2);
            auto& x=six.x;
            beta=x[3]; u={x[1],0,x[4],x[5]};
            point=pointFor(c,{x[0],x[1],x[2]},u);
        }
        plane->captureSections(mode==2 || mode==3 || mode>=5);
        auto sample=eval.sample(c,point,u,{beta,{solving?0.:rate,0,0}},true);
        if (!sample) { rows<<id<<",invalidWrench\n"; continue; }
        const auto& s=*sample;
        const auto& r=s.point;
        const auto& l=s.loads;
        const auto ref=AeroFlow::references(input.aircraft);
        const double w=mass*gravity;
        const auto& net=l.total;
        balance<<id<<','<<six.valid<<','<<six.passes<<','<<six.peak<<','<<six.pivotRatio<<','<<beta
            <<','<<u.aileron<<','<<u.rudder;
        for (double v:{net.force.x,net.force.y,net.force.z,net.moment.x,net.moment.y,net.moment.z,
            plane->inertia().y,plane->inertia().z,double(body.getMass())}) balance<<','<<v;
        balance<<'\n';
        const bool ok=(mode<4 || six.valid) && root.converged && !root.saturated && std::hypot(r.alongN,r.normalN)<.001*w &&
            std::abs(r.pitchNm)<.0001*w*ref.chord && !eval.limiterEvents && r.throttlePercent>0 && r.throttlePercent<100;
        rows<<id<<','<<(solving?(ok?"root":"failed"):"probe")<<','<<root.iterations;
        for (double value:{r.aoaDeg,r.pitchDeg,r.elevatorDeg,r.trimDeg,r.throttlePercent,r.thrustN,
            r.alongN,r.normalN,r.pitchNm,r.liftN,r.dragN,s.cl,s.cd,s.aeroPitchNm/(l.dynamicPressure*ref.area*ref.chord),
            s.gearDrag,s.inducedDrag,s.wingCl,l.density,l.dynamicPressure,l.ias,l.mach,l.cg.x,l.cg.y,l.cg.z,
            plane->inertia().x,ref.area,ref.span,ref.chord,r.enginePitchNm[0]+r.enginePitchNm[1],
            r.tailPitchNm[0]+r.tailPitchNm[1],r.wingPitchNm[0]+r.wingPitchNm[1],eval.maxLimiter,
            std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count()})
            rows<<','<<value;
        rows<<'\n';
        auto vec=[](std::ostream& out,Vector3D x){out<<','<<x.x<<','<<x.y<<','<<x.z;};
        for (int i=0;i<int(l.components.size());++i)
        {
            groups<<id<<','<<i;
            vec(groups,l.components[i].wrench.force); vec(groups,l.components[i].wrench.moment);
            groups<<'\n';
        }
        for (auto& x:plane->sections())
        {
            panels<<id<<','<<int(x.group);
            vec(panels,x.panel->getContactPoint());
            panels<<','<<x.panel->getArea();
            vec(panels,x.panel->getNormal().toDouble());
            panels<<','<<x.aoa<<','<<x.cl<<','<<x.cd<<','<<x.cm<<','<<x.pressure;
            vec(panels,x.flow); vec(panels,x.wake); vec(panels,x.force); vec(panels,x.armMoment+x.intrinsic);
            for (int j=0;j<4;++j) vec(panels,x.panel->getBoundary(j).toDouble());
            panels<<'\n';
        }
        if (ok && mode==5)
        {
            plane->captureSections(false);
            // Frozen local force derivatives. Pitch is varied via air path at
            // constant alpha. Rotor speed is settled by the existing adapter.
            for (int axis=0;axis<10;++axis)
                for (double factor:{-1.,-.5,.5,1.})
                {
                    double delta=factor*(axis==0?.2:axis<3?.04:axis<6?.002:.1);
                    auto perturbed=c;
                    Controls cmd=u;
                    Vector3D rates{};
                    double alpha=point.aoaDeg, slip=beta, power=point.throttlePercent;
                    if (axis==0) perturbed.tasMps+=delta;
                    if (axis==1) { alpha+=delta; perturbed.flightPathDeg-=delta; }
                    if (axis==2) slip+=delta;
                    if (axis==3) rates.x=delta;
                    if (axis==4) rates.y=delta;
                    if (axis==5) rates.z=delta;
                    if (axis==6) perturbed.flightPathDeg+=delta;
                    if (axis==7) cmd.elevator+=delta;
                    if (axis==8) cmd.trim+=delta;
                    if (axis==9) power+=delta;
                    auto x=pointFor(perturbed,{alpha,cmd.trim,power},cmd);
                    auto y=eval.sample(perturbed,x,cmd,{slip,rates},true);
                    if (!y) continue;
                    derivatives<<id<<','<<axis<<','<<delta;
                    vec(derivatives,body.velocityBody());
                    vec(derivatives,y->loads.total.force);
                    vec(derivatives,y->loads.total.moment);
                    derivatives<<'\n';
                }
            if (!eval.sample(c,point,u,{beta,{}},true)) return 9;
        }
        if (!ok || !seconds) continue;
        // A perturbation follows verification of the unperturbed root.
        if (mode==3 || mode>=4) body.setAngularVelocity(rate,0,mode>=4?e:0.);
        for (int i=1;i<=hz*seconds;++i)
        {
            plane->applyControls(u,true);
            plane->step(1./hz);
            const auto& f=body.forceSample();
            auto& z=plane->snapshot();
            if (i==1 || i%(hz/30)==0 || i==hz*seconds)
                motion<<id<<','<<double(i)/hz<<','<<f.branches<<','<<f.branchDt<<','<<body.Height()<<','
                    <<body.velocity().Magnitude()<<','<<z.aoa<<','<<z.attitudeDeg.x<<','<<body.angularVelocity().x
                    <<','<<z.verticalSpeedMps<<','<<z.total.moment.x<<','<<z.integrationAdjustment.moment.Magnitude()
                    <<','<<z.attitudeDeg.y<<','<<z.sideslip<<','<<body.angularVelocity().z<<','<<body.angularVelocity().y<<'\n';
            if (!(body.Height()>30 && body.Height()<20000 && body.velocity().Magnitude()<AirProperties::SpeedOfSound(body.Height(),0))
                || !finite(body.angularVelocity()) || !finite(z.total.force))
            { motion<<id<<",guard\n"; break; }
        }
    }
    return in.eof() && rows && panels && groups && motion && derivatives && balance ? 0 : 7;
}
