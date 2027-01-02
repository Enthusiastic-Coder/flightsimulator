// Included after the isolated aircraft adapters in FlightCalibration.cpp.
#include <fstream>
#include <iomanip>

int FlightCalibration::geometryStudy(const QString& directory)
{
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
    auto motion=table("Flight.csv","id,t,leaves,dt,height,tas,alpha,pitch,q,vs,Mx,adjustment,bank,beta,rollRate,yawRate");
    if (!in || !rows || !groups || !panels || !motion) return 4;
    std::string id;
    int model,cg,config,gear,mode,hz,seconds;
    double mass,h,v,gamma,wing,tail,a,e,t,p,beta,rate;
    while (in>>id)
    {
        if (!(in>>model>>mass>>cg>>h>>v>>gamma>>config>>gear>>wing>>tail>>mode>>a>>e>>t>>p>>beta>>rate>>hz>>seconds)) return 5;
        const auto start=std::chrono::steady_clock::now();
        if (model<0 || model>2 || mode<0 || mode>3 || mass<=0 || v<=0 ||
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
        AeroFlow::installAngles(*plane,input);
        A320TrimCondition c;
        c.massKg=mass; c.altitudeM=h; c.tasMps=v; c.flightPathDeg=gamma;
        c.gearDown=gear || model==2;
        configureCondition(c,type,config);
        Evaluation eval(type,*plane);
        Controls u{t,e};
        auto point=pointFor(c,{a,t,p},u);
        A320TrimAttempt root;
        if (mode)
        {
            root=solve(eval,c);
            if (!root.point) { rows<<id<<",noRoot\n"; continue; }
            point=*root.point;
            u=solutionControls(type,point);
        }
        plane->captureSections(mode==2 || mode==3);
        auto sample=eval.sample(c,point,u,{beta,{mode?0.:rate,0,0}},true);
        if (!sample) { rows<<id<<",invalidWrench\n"; continue; }
        const auto& s=*sample;
        const auto& r=s.point;
        const auto& l=s.loads;
        const auto ref=AeroFlow::references(input.aircraft);
        const double w=mass*gravity;
        const bool ok=root.converged && !root.saturated && std::hypot(r.alongN,r.normalN)<.001*w &&
            std::abs(r.pitchNm)<.0001*w*ref.chord && !eval.limiterEvents && r.throttlePercent>0 && r.throttlePercent<100;
        rows<<id<<','<<(mode?(ok?"root":"failed"):"probe")<<','<<root.iterations;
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
        if (!ok || !seconds) continue;
        // A perturbation follows verification of the unperturbed root.
        if (mode==3) body.setAngularVelocity(rate,0,0);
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
    return in.eof() && rows && panels && groups && motion ? 0 : 7;
}
