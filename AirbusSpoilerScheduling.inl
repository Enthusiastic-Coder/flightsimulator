namespace
{
using SpoilerController=AirbusSpoilers::Controller;
using SpoilerConditions=AirbusSpoilers::Conditions;

void spoilerInterlocks(const QDir& out)
{
    ValidationTable results(out,"InterlockTests","aircraft,test,status");
    for (const auto type : {Aircraft::A320,Aircraft::A380})
    {
        const auto& schedule=type==Aircraft::A320 ? AirbusSpoilers::a320Schedule : AirbusSpoilers::a380Schedule;
        const auto name=QString::fromLatin1(profile(type).name);
        const auto check=[&](const char* test,bool pass) {
            results.row({name,QString::fromLatin1(test),pass ? "PASS" : "FAIL"});
            if (!pass)
            {
                results.finish();
                throw std::runtime_error(test);
            }
        };
        const auto maximum=[](const auto& positions) { return *std::max_element(positions.begin(),positions.end()); };
        const auto any=[](const auto& positions) {
            return std::any_of(positions.begin(),positions.end(),[](double v){return v>0;});
        };
        SpoilerController c(schedule);
        const SpoilerConditions air{{},150,200,.5,0};
        c.setRollDemand(1);
        c.rollEnabled=false;
        check("Roll off",!any(c.update(air,1./60)));
        c.rollEnabled=true;
        for (const double magnitude : {.25,.5,1.})
        {
            c.setRollDemand(magnitude);
            const auto positive=c.update(air,1./60);
            c.setRollDemand(-magnitude);
            const auto negative=c.update(air,1./60);
            bool mirror=any(positive);
            for (unsigned i=0;i<schedule.groupsPerWing;++i)
                mirror=mirror && positive[i]==negative[i+schedule.groupsPerWing] &&
                                  positive[i+schedule.groupsPerWing]==negative[i];
            check(magnitude==.25 ? "Roll 25% mirror" : magnitude==.5 ? "Roll 50% mirror" : "Roll 100% mirror",mirror);
        }
        c.setRollDemand(0);
        c.speedbrake=1;
        const auto symmetric=c.update(air,1./60);
        bool equal=any(symmetric);
        for (unsigned i=0;i<schedule.groupsPerWing;++i)
            equal=equal && symmetric[i]==symmetric[i+schedule.groupsPerWing];
        check("Speedbrake symmetry",equal);
        c.setRollDemand(1);
        const auto combined=c.update(air,1./60);
        check("Combined allocation bounds",maximum(combined)<=1 &&
              std::all_of(combined.begin(),combined.end(),[](double x){return x>=0;}));
        check("Roll priority at saturation",combined[2*schedule.groupsPerWing-1]>
              combined[schedule.groupsPerWing-1]);
        c.rollEnabled=false;
        check("Disable active roll preserves symmetric speedbrake",c.update(air,1./60)==symmetric);
        c.rollEnabled=true;
        c.setRollDemand(0);
        auto changed=air;
        changed.iasKt=schedule.lowSpeedKt;
        check("Low speed inhibition",!any(c.update(changed,1./60)));
        changed=air;
        changed.mach=schedule.machFadeEnd;
        check("Mach fade reaches zero",!any(c.update(changed,1./60)));
        changed=air;
        changed.full=true;
        check("FULL flap limit",std::abs(maximum(c.update(changed,1./60))-
              maximum(symmetric)*schedule.fullFactor)<1e-12);
        changed=air;
        changed.throttle=.97;
        check("Thrust interlock",!any(c.update(changed,1./60)));
        c.speedbrake=0;
        check("Stow returns every target to neutral",!any(c.update(air,1./60)));
        c.reset();
        c.armed=true;
        check("Armed airborne",!any(c.update(air,.7)));
        changed=air;
        changed.contact.left=true;
        check("Single main side contact",!any(c.update(changed,.05)));
        changed.contact.right=true;
        check("Both main sides touchdown",maximum(c.update(changed,.05))==1 && c.groundEligible);
        check("Bounce drops dump target",!any(c.update(air,.12)) && !c.groundEligible);
        check("Bounce recontact",maximum(c.update(changed,.05))==1);
        auto power=changed;
        power.throttle=.95;
        check("Go-around removes dump",!any(c.update(power,.05)) && !c.groundEligible);
        check("Go-around idle on same contact does not relatch",!any(c.update(changed,.05)));
        c.reset();
        c.armed=true;
        power.groundKt=schedule.rtoKt-1;
        changed.groundKt=power.groundKt;
        check("Below reject threshold takeoff roll",!any(c.update(power,.2)));
        check("Below reject threshold idle",!any(c.update(changed,.2)));
        power.groundKt=changed.groundKt=schedule.rtoKt+1;
        check("Takeoff thrust blocks dump",!any(c.update(power,.2)));
        check("Armed rejected takeoff",maximum(c.update(changed,.1))==1);
        c.armed=false;
        check("Disarm retracts",!any(c.update(changed,.1)));
        c.reset();
        c.armed=true;
        c.groundEnabled=false;
        c.update(air,.7);
        check("Automatic ground switch off",!any(c.update(changed,.1)));
        c.groundEnabled=true;
        check("Enable on established rollout cannot dump",!any(c.update(changed,.1)));
        c.reset();
        c.armed=true;
        c.update(air,.7);
        const SpoilerConditions parked{{true,true},0,0,0,0};
        check("Idle parking contact clears landing qualification",!any(c.update(parked,.1)));
        c.reset();
        c.toggleDiagnosticSide(true);
        const auto manual=c.update(air,.1);
        check("Diagnostic left preserved",manual[0]==1 && manual[schedule.groupsPerWing]==0);
        c.reset();
        c.toggleDiagnosticSpeedbrake();
        const auto half=c.update(air,.1);
        check("Diagnostic symmetric half travel preserved",half[0]==.5 && half[schedule.groupsPerWing]==.5);
        c.reset();
        check("Reset neutralizes all modes",!any(c.update(air,.1)) && !c.armed && c.speedbrake==0);
    }
    results.finish();
}

void spoilerSchedulingMotion(const QDir& out,ValidationTable& summary,const ValidationCase& test,
                             QString mode,double demand)
{
    auto plane=spoilerTestAircraft(test.input.aircraft,false);
    auto& aircraft=spoilerAirframe(*plane);
    const auto name=QString::fromLatin1(profile(test.input.aircraft).name);
    const auto id=name+"_"+mode+QStringLiteral("_%1").arg(demand);
    Evaluation eval(test.input.aircraft,*plane);
    auto condition=*conditionFor(test.input);
    const auto trim=measureTrim(eval,test,condition);
    if (!trim.sample || trim.status!="Converged")
    {
        summary.row({name,id,mode,"Initial trim unavailable"});
        return;
    }
    auto pose=trim.sample->point;
    auto controls=solutionControls(test.input.aircraft,pose);
    auto wheels=spoilerWheels(aircraft);
    const bool ground=mode=="Touchdown" || mode=="Bounce" || mode=="GoAround" || mode=="RTO" || mode=="Disarmed";
    const bool reject=mode=="RTO";
    if (ground)
    {
        condition.altitudeM=0;
        condition.tasMps=(reject ? 100. : 125.)*knot;
        condition.flightPathDeg=reject ? 0. : -2.;
        condition.gearDown=true;
        pose.pitchDeg=2;
        pose.aoaDeg=pose.pitchDeg-condition.flightPathDeg;
        pose.throttlePercent=reject ? 80 : 0;
        controls.trim=0;
    }
    aircraft.reset();
    aircraft.setSpoilerSchedulingActive(true);
    const auto makePose=[&](double altitude) {
        setPose(aircraft,condition,pose,GPSLocation(testOrigin,altitude),0,{},{});
    };
    makePose(condition.altitudeM);
    if (!plane->configure(condition,pose.throttlePercent))
    {
        summary.row({name,id,mode,"Initialisation failed"});
        return;
    }
    plane->applyControls(controls,true);
    if (ground)
    {
        double low=0;
        for (auto* wheel : wheels)
        {
            const auto point=wheel->spring().equilibriumContactPosition(wheel->getContactPoint());
            low=std::min(low,double(GPSLocation(aircraft.toNonLocalTranslateFrame(point))._height));
        }
        makePose(-low+(reject ? .03 : 3.5));
    }
    auto& schedule=aircraft.spoilerController();
    schedule.rollEnabled=mode!="AileronOnly";
    schedule.armed=ground && mode!="Disarmed";
    QString header="aircraft,test,time_s,roll_demand,speedbrake,armed,main_left,main_right,ground_eligible,"
                   "ground_status,brake_status,roll_deg_s,bank_deg,yaw_deg,beta_deg,lift_N,drag_N,"
                   "pitch_Nm,roll_Nm,yaw_Nm,wheel_normal_N,throttle_pct";
    for (std::size_t i=0;i<aircraft.spoilerCount();++i)
        header+=QStringLiteral(",target_%1_deg,actual_%1_deg").arg(i+1);
    ValidationTable trace(out,id,header.toLatin1().constData());
    double peakRoll=0,peakYaw=0,peakWheel=0,peakAngle=0,finalAngle=0,last=0,deltaMax=0;
    unsigned contacts=0,deployments=0,airDump=0;
    bool moved=false,powered=false,hadDeployment=false;
    QString status="Completed";
    std::array<double,AirbusSpoilers::maximumGroups> previous{};
    for (int i=0;i<=(ground ? 8 : 4)*validationHz;++i)
    {
        const double t=i*validationDt;
        if (!ground)
        {
            controls.aileron=t>=.5 && t<2 ? demand*25 : 0;
            schedule.speedbrake=(mode=="Speedbrake" || mode=="Combined") && t>=.5 && t<2 ? 1 : 0;
        }
        if (reject && t>=2 && !powered)
        {
            aircraft.setPower(0);
            powered=true;
        }
        if (mode=="GoAround" && hadDeployment && !powered && t>2)
        {
            aircraft.setPower(95);
            powered=true;
        }
        if (mode=="Bounce" && hadDeployment && !moved && t>2)
        {
            // Scripted short bounce to exercise contact loss and reacquisition.
            const auto up=QVRotate(aircraft.getQGps(),Vector3D(0,1,0));
            aircraft.setPosition(GPSLocation(aircraft.getGPSLocation().position()+up*.45));
            moved=true;
        }
        plane->applyControls(controls,false);
        plane->step(i ? validationDt : 0);
        const auto loads=plane->snapshot();
        const auto sample=eval.assemble(pose);
        if (!finite(loads.beforeIntegration.force) || !finite(loads.beforeIntegration.moment) ||
            !std::isfinite(loads.altitude))
        {
            status="Non-finite guard";
            break;
        }
        last=t;
        contacts+=schedule.contact.both();
        deployments+=schedule.groundEligible;
        airDump+=schedule.groundEligible && !schedule.contact.both();
        hadDeployment=hadDeployment || schedule.groundEligible;
        peakRoll=std::max(peakRoll,std::abs(loads.rates.z)/radians);
        peakYaw=std::max(peakYaw,std::abs(loads.rates.y)/radians);
        const auto up=aircraft.toLocalFrame(QVRotate(aircraft.getQGps(),Vector3D(0,1,0)));
        double normal=0;
        for (auto* wheel : wheels)
            if (wheel->spring().isGroundContact())
                normal+=std::max(0.,wheel->spring().getBodyForce()*up);
        peakWheel=std::max(peakWheel,normal);
        finalAngle=0;
        QStringList angles;
        for (std::size_t k=0;k<aircraft.spoilerCount();++k)
        {
            const double angle=aircraft.spoilerAngle(k);
            deltaMax=std::max(deltaMax,std::abs(previous[k]-angle));
            previous[k]=angle;
            finalAngle=std::max(finalAngle,angle);
            numbers(angles,{aircraft.spoilerTarget(k),angle});
        }
        peakAngle=std::max(peakAngle,finalAngle);
        if (i%3) continue;
        QStringList row{name,id};
        numbers(row,{t,schedule.rollDemand(),schedule.speedbrake,double(schedule.armed),double(schedule.contact.left),
            double(schedule.contact.right),double(schedule.groundEligible),double(schedule.groundStatus),double(schedule.speedbrakeStatus),
            -loads.rates.z/radians,loads.attitudeDeg.y,loads.attitudeDeg.z,loads.sideslip,sample.point.liftN,
            sample.point.dragN,loads.beforeIntegration.moment.x,-loads.beforeIntegration.moment.z,-loads.beforeIntegration.moment.y,
            normal,aircraft.getPower(0)});
        row+=angles;
        trace.row(row);
    }
    trace.finish();
    if (status=="Completed")
    {
        const bool intentionalStow=mode=="AileronOnly" || mode=="Disarmed";
        if ((intentionalStow ? peakAngle!=0 : peakAngle<=0) || airDump ||
            (ground && mode!="Disarmed" && !hadDeployment) ||
            (mode=="GoAround" && (!powered || finalAngle!=0)) ||
            (mode=="Bounce" && !moved) ||
            deltaMax>(test.input.aircraft==Aircraft::A320 ? 80. : 45.)*validationDt+.001 ||
            (!ground && finalAngle!=0))
            status="Validation failed";
    }
    QStringList row{name,id,mode,status};
    numbers(row,{demand,last,peakRoll,peakYaw,peakWheel,peakAngle,finalAngle,deltaMax,double(contacts),
                 double(deployments),double(airDump)});
    summary.row(row);
}
}

int FlightCalibration::runAirbusSpoilerScheduling(const QString& directory)
{
    try
    {
        const QDir out(directory);
        if (QFileInfo::exists(directory) || !QDir().mkpath(out.filePath("Telemetry")))
            throw std::runtime_error("A new scheduling calibration directory is required.");
        spoilerInterlocks(out);
        ValidationTable summary(out,"SchedulingDynamics","aircraft,test,mode,status,roll_command,duration_s,peak_roll_deg_s,"
            "peak_yaw_deg_s,peak_wheel_normal_N,peak_angle_deg,final_angle_deg,max_step_angle_deg,both_contact_steps,dump_steps,unsafe_airborne_steps");
        for (const auto type : {Aircraft::A320,Aircraft::A380})
        {
            const auto refs=lateralReferences(type);
            const auto ground=std::find_if(refs.begin(),refs.end(),[](const auto& r){return r.id.endsWith("_BASE_C");});
            for (double command : {-.25,-.5,-1.,.25,.5,1.})
            {
                spoilerSchedulingMotion(QDir(out.filePath("Telemetry")),summary,refs.front(),"AileronOnly",command);
                spoilerSchedulingMotion(QDir(out.filePath("Telemetry")),summary,refs.front(),"RollAssist",command);
            }
            spoilerSchedulingMotion(QDir(out.filePath("Telemetry")),summary,refs.front(),"Speedbrake",0);
            spoilerSchedulingMotion(QDir(out.filePath("Telemetry")),summary,refs.front(),"Combined",1);
            for (const QString mode : {"Touchdown","Bounce","GoAround","RTO","Disarmed"})
                spoilerSchedulingMotion(QDir(out.filePath("Telemetry")),summary,*ground,mode,0);
        }
        summary.finish();
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Airbus spoiler scheduling: %s\n",error.what());
        return 2;
    }
}
