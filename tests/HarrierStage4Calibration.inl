namespace
{
constexpr const char* harrierNozzleNames[]{"Front left","Front right","Rear left","Rear right"};

struct HarrierNozzleMeasurement
{
    std::array<AeroFlow::Load,4> nozzles;
    Vector3D force,moment,engineForce,engineMoment;
    double scalar=0;
};

HarrierNozzleMeasurement harrierNozzleMeasurement(const AeroFlow::Frame& frame)
{
    HarrierNozzleMeasurement output;
    std::size_t next=0;
    for (const auto& load:frame.loads)
    {
        if (load.resolvedNozzle)
        {
            windRequire(next<output.nozzles.size(),"Unexpected additional Harrier nozzle");
            output.nozzles[next++]=load;
            output.scalar+=load.force.Magnitude();
            output.force+=load.force;
            output.moment+=load.moment;
        }
        else if (load.group==static_cast<int>(ForceGroup::LeftEngine))
        {
            output.engineForce+=load.force;
            output.engineMoment+=load.moment;
        }
    }
    windRequire(next==output.nozzles.size(),"Four physical Harrier nozzle samples required");
    return output;
}

std::shared_ptr<const AeroFlow::Frame> harrierPropulsionSample(HarrierBaselineBody& body,double dt)
{
    body.requestFlowFrame();
    body.advance(dt);
    const auto frame=body.flowFrame();
    windRequire(frame && finite(frame->totalForce) && finite(frame->totalMoment),"Invalid Harrier force frame");
    return frame;
}

struct HarrierPropulsionScenario
{
    const char* name;
    double height,speed,pitch,throttle;
    float initialNozzle;
    int flaps,seconds;
    float stepNozzle=-1,reverseNozzle=-1,stepThrottle=-1;
    int wind=0;
};

void harrierPropulsionDynamics(const QDir& out,HarrierBaselineBody& body,ValidationTable& summary,
    const HarrierPropulsionScenario& scenario,int hz)
{
    body.setCG({-.0216314923,1.9121238,.0547661632});
    auto weather=uniformTestWind({scenario.wind==1?6.:0.,scenario.wind==2?3.:0.,0.});
    if(scenario.wind==3) { weather.seed=72431; weather.turbulenceRms=1.4; }
    body.world.atmosphere().field().configure(weather,testOrigin,0);
    body.seed(scenario.height,scenario.speed,scenario.pitch,0,scenario.throttle,scenario.initialNozzle,scenario.flaps);
    const auto baseline=harrierPropulsionSample(body,0);
    const auto baseThrust=harrierNozzleMeasurement(*baseline);
    ValidationTable telemetry(out,QString(scenario.name)+"_"+QString::number(hz),
        "t_s,nozzle_command_deg,fl_actual_deg,fr_actual_deg,rl_actual_deg,rr_actual_deg,lever_pct,n1_pct,n2_pct,budget_n,available_n,applied_n,forward_n,vertical_n,lateral_n,mx_nm,my_nm,mz_nm,altitude_m,tas_mps,pitch_deg,roll_deg,heading_deg,vertical_mps,omega_x,omega_y,omega_z,world_x_m,world_y_m,world_z_m,velocity_world_x,velocity_world_y,velocity_world_z,aero_fx,aero_fy,aero_fz,aero_mx,aero_my,aero_mz,net_fx,net_fy,net_fz,net_mx,net_my,net_mz,f0_x,f0_y,f0_z,m0_x,m0_y,m0_z,f1_x,f1_y,f1_z,m1_x,m1_y,m1_z,f2_x,f2_y,f2_z,m2_x,m2_y,m2_z,f3_x,f3_y,f3_z,m3_x,m3_y,m3_z");
    QString status="Completed";
    double jump=0,disagreement=0,previous=body.nozzleDegrees();
    double peakPitch=0,peakRoll=0;
    int step=0;
    auto frame=baseline;
    for (;step<=hz*scenario.seconds;++step)
    {
        if (step==hz)
        {
            if (scenario.stepNozzle>=0) body.commandNozzle(scenario.stepNozzle);
            if (scenario.stepThrottle>=0) body.setPower(scenario.stepThrottle);
        }
        if (step==hz+hz/2 && scenario.reverseNozzle>=0) body.commandNozzle(scenario.reverseNozzle);
        if (step) frame=harrierPropulsionSample(body,1./hz);
        const auto state=body.engineState(false);
        const auto load=harrierNozzleMeasurement(*frame);
        const double actual=body.nozzleDegrees();
        jump=std::max(jump,std::abs(actual-previous));
        previous=actual;
        const auto& motion=body.capture.snapshot;
        peakPitch=std::max(peakPitch,std::abs(motion.attitudeDeg.x));
        peakRoll=std::max(peakRoll,std::abs(motion.attitudeDeg.y));
        const auto nozzles=body.nozzles();
        for (auto* nozzle:nozzles) disagreement=std::max(disagreement,std::abs(double(nozzle->pitch())+actual));
        if (step%(hz/20)==0)
        {
            const auto wind=body.world.atmosphere().windVelocityWorld(body.position());
            const auto airspeed=(body.velocity()-wind).Magnitude();
            QStringList row;
            numbers(row,{double(step)/hz,body.nozzleCommand,-nozzles[0]->pitch(),-nozzles[1]->pitch(),-nozzles[2]->pitch(),
                -nozzles[3]->pitch(),state.throttlePercent,state.n1,state.n2,state.thrustNewtons,state.availableThrustNewtons,
                load.scalar,-load.force.z,load.force.y,load.force.x});
            vectorFields(row,load.moment);
            numbers(row,{motion.altitude,airspeed,motion.attitudeDeg.x,motion.attitudeDeg.y,motion.attitudeDeg.z,motion.verticalSpeedMps});
            vectorFields(row,motion.rates);
            vectorFields(row,body.position());
            vectorFields(row,body.velocity());
            vectorFields(row,frame->aerodynamicForce); vectorFields(row,frame->aerodynamicMoment);
            vectorFields(row,frame->totalForce); vectorFields(row,frame->totalMoment);
            for (const auto& nozzle:load.nozzles) { vectorFields(row,nozzle.force); vectorFields(row,nozzle.moment); }
            telemetry.row(row);
        }
        if (motion.altitude<30.) { status="Ground-clearance guard"; break; }
        if (peakPitch>70. || peakRoll>80.) { status="Attitude guard"; break; }
    }
    telemetry.finish();
    QStringList row{scenario.name,QString::number(hz),status};
    numbers(row,{double(scenario.seconds),double(std::min(hz*scenario.seconds,step))/hz,jump,disagreement,
        peakPitch,peakRoll,body.Height(),body.nozzleDegrees(),baseThrust.scalar});
    summary.row(row);
    windRequire(jump<=70./hz+2.e-5 && disagreement<1.e-5,"Harrier nozzle actuator exceeded limits");
}

void harrierStage4Batch(const QDir& directory,bool quick)
{
    HarrierBaselineBody body;
    const auto authored=body.cg();
    ValidationTable fixed(directory,"NozzleVectorTests","alt_m,ground_speed_mps,tas_mps,wind_case,temperature_k,pressure_pa,lever_pct,command_deg,actual_deg,n1_pct,n2_pct,available_n,budget_n,scalar_thrust_n,lateral_n,vertical_n,forward_n,analytic_vertical_n,analytic_forward_n,mx_nm,my_nm,mz_nm,vector_error_n,scalar_budget_error_n,engine_force_error_n,engine_moment_error_nm,individual_arm_error_nm,net_fx,net_fy,net_fz,net_mx,net_my,net_mz");
    ValidationTable each(directory,"IndividualNozzleForces","alt_m,ground_speed_mps,wind_case,lever_pct,command_deg,id,actual_deg,scalar_thrust_n,share,station_x,station_y,station_z,arm_x,arm_y,arm_z,body_fx,body_fy,body_fz,world_fx,world_fy,world_fz,body_mx,body_my,body_mz");
    const auto evaluate=[&](double height,double speed,double lever,float angle,int windCase) {
        auto settings=uniformTestWind({windCase==1?8.:0.,windCase==2?3.:0.,0.});
        if (windCase==3) { settings.seed=72551; settings.turbulenceRms=1.4; }
        body.world.atmosphere().field().configure(settings,testOrigin,0);
        body.world.atmosphere().advance(3);
        body.seed(height,speed,speed>0?5:0,0,lever,angle,angle>60?2:0);
        const auto frame=harrierPropulsionSample(body,0);
        const auto loads=harrierNozzleMeasurement(*frame);
        const auto spool=body.engineState(false);
        const double actual=body.nozzleDegrees();
        const auto theta=actual*radians;
        const auto analytic=loads.scalar*Vector3D(0,std::sin(theta),-std::cos(theta));
        double armError=0;
        const auto actuators=body.nozzles();
        for (unsigned i=0;i<loads.nozzles.size();++i)
        {
            const auto& load=loads.nozzles[i];
            const auto r=load.position-body.cg();
            armError=std::max(armError,(load.moment-(r^load.force)).Magnitude());
            QStringList row;
            numbers(row,{height,speed,double(windCase),lever,angle});
            row<<harrierNozzleNames[i];
            numbers(row,{-actuators[i]->pitch(),load.force.Magnitude(),loads.scalar>0?load.force.Magnitude()/loads.scalar:0});
            vectorFields(row,load.position); vectorFields(row,r); vectorFields(row,load.force);
            vectorFields(row,QVRotate(frame->bodyToWorld,load.force)); vectorFields(row,load.moment);
            each.row(row);
        }
        const double directionError=(loads.force-analytic).Magnitude();
        const double forceResidual=(loads.engineForce-loads.force).Magnitude();
        const double momentResidual=(loads.engineMoment-loads.moment).Magnitude();
        const double budgetError=loads.scalar-spool.thrustNewtons;
        QStringList data;
        numbers(data,{height,speed,body.capture.snapshot.tas,double(windCase),
            AirProperties::Temperature(std::clamp(height,0.,11000.)),AirProperties::Pressure(height),
            lever,angle,actual,spool.n1,spool.n2,spool.availableThrustNewtons,spool.thrustNewtons,
            loads.scalar,loads.force.x,loads.force.y,-loads.force.z,analytic.y,-analytic.z,
            loads.moment.x,loads.moment.y,loads.moment.z,directionError,budgetError,forceResidual,momentResidual,armError});
        vectorFields(data,frame->totalForce); vectorFields(data,frame->totalMoment);
        fixed.row(data);
        windRequire(directionError<.05 && std::abs(budgetError)<.05 && forceResidual<.01 &&
                    momentResidual<.01 && armError<1.e-7,"Harrier thrust-vector or wrench reconciliation failed");
    };
    for (const auto angle:{0.f,15.f,30.f,45.f,60.f,75.f,90.f,100.f})
        for (double lever:{0.,35.,80.,100.})
        {
            evaluate(300,0,lever,angle,0);
            if (!quick)
            {
                evaluate(50,0,lever,angle,0);
                evaluate(1500,100,lever,angle,0);
                evaluate(6000,170,lever,angle,0);
                for (int wind:{1,2,3}) evaluate(300,0,lever,angle,wind);
            }
        }
    fixed.finish();
    each.finish();

    ValidationTable hover(directory,"HoverEquilibriumComparison","alt_m,cg_variant,cg_x_m,throttle_pct,engine_available_n,n1_pct,n2_pct,nozzle_deg,main_thrust_n,net_fx_n,net_fy_n,net_fz_n,pitch_nm,yaw_nm,roll_nm,front_pitch_nm,rear_pitch_nm,line_offset_x_m,line_offset_y_m,line_offset_z_m,residual_couple_nm");
    body.world.atmosphere().field().configure(uniformTestWind({}),testOrigin,0);
    for (double height:{50.,300.,1500.})
        for (const auto mode:{QString("Authored"),QString("Centred"),QString("Mirrored")})
        {
            const double throttle=hoverThrottle(height);
            const double x=mode=="Authored"?authored.x:mode=="Centred"?0:-authored.x;
            body.setCG({x,authored.y,authored.z});
            body.seed(height,0,0,0,throttle,90,2);
            auto frame=harrierPropulsionSample(body,0);
            const auto measured=harrierNozzleMeasurement(*frame);
            const auto engine=body.engineState(false);
            const auto line=(measured.force^measured.moment)/(measured.force*measured.force);
            const auto residual=measured.moment-(line^measured.force);
            QStringList row{decimal(height),mode};
            numbers(row,{x,throttle,engine.availableThrustNewtons,engine.n1,engine.n2,body.nozzleDegrees(),measured.scalar});
            vectorFields(row,frame->totalForce); vectorFields(row,frame->totalMoment);
            numbers(row,{measured.nozzles[0].moment.x+measured.nozzles[1].moment.x,
                         measured.nozzles[2].moment.x+measured.nozzles[3].moment.x});
            vectorFields(row,line);
            numbers(row,{residual.Magnitude()});
            hover.row(row);
            windRequire(std::abs(frame->totalForce.y)<.2,"Harrier vertical force balance has not converged");
        }
    hover.finish();

    ValidationTable actuator(directory,"NozzleActuatorSweep","hz,t_s,command_deg,actual_deg,actual_rl_deg,rate_deg_s,vector_error_n,sum_budget_error_n,residual_force_n");
    ValidationTable reaction(directory,"ReactionEnergyRegression","sample,command_deg,actual_deg,energy,actual_angle_energy,allocated_n,main_nozzle_n,reaction_budget_n,reaction_fx,reaction_fy,reaction_fz");
    for (int hz:{60,120,240})
    {
        body.setCG(authored);
        body.seed(300,0,0,0,80,0,2);
        body.commandNozzle(150);
        double command=100,previous=0;
        for (int step=0;step<=hz*4;++step)
        {
            if (step==hz/2) { command=15; body.commandNozzle(15); }
            if (step==hz) { command=100; body.commandNozzle(100); }
            if (step==hz*3) { command=0; body.commandNozzle(-25); }
            // A frozen pose isolates the mechanical rate from the trajectory.
            body.setWorldFrame();
            const GPSLocation position(testOrigin,300);
            body.setPosition(position); body.setOrientation(position.makeQOrientation());
            body.setVelocity({}); body.setAngularVelocity(0,0,0);
            body.GSRigidBody::update(0);
            const auto frame=harrierPropulsionSample(body,step?1./hz:0.);
            const double actual=body.nozzleDegrees();
            const double rate=(actual-previous)*hz;
            const auto observed=harrierNozzleMeasurement(*frame);
            const auto theta=actual*radians;
            QStringList row;
            numbers(row,{double(hz),double(step)/hz,command,actual,-body.nozzles()[2]->pitch(),rate,
                (observed.force-observed.scalar*Vector3D(0,std::sin(theta),-std::cos(theta))).Magnitude(),
                observed.scalar-body.engineState(false).thrustNewtons,(observed.force-observed.engineForce).Magnitude()});
            actuator.row(row);
            windRequire(actual>=0 && actual<=100 && std::abs(rate)<=70.01,"Invalid nozzle rate or travel");
            if (quick)
                windRequire(std::abs(body.actualNozzleRate()-rate)<.01,"Nozzle diagnostic rate differs from integrated travel");
            if (step==0) windRequire(actual==0,"Nozzle moved at zero time");
            if (step==hz*3-1) windRequire(actual==100,"Nozzle did not reach its upper stop");
            previous=actual;
        }
    }
    actuator.finish();

    for (const bool turningUp:{true,false})
    {
        body.seed(300,0,0,0,80,turningUp?0:90,2);
        body._leftWingBleed.setDw({0,0,.002f});
        body._rightWingBleed.setDw({0,0,.002f});
        body.commandNozzle(turningUp?90:0);
        for (int step=0;step<6;++step)
        {
            const auto f=harrierPropulsionSample(body,step?1./60.:0.);
            const auto loads=harrierNozzleMeasurement(*f);
            const auto spool=body.engineState(false);
            const double actual=body.nozzleDegrees();
            QStringList row{turningUp?"Deploy":"Retract"};
            numbers(row,{body.nozzleCommand,actual,body._engineFG.getEnergy(),std::sin(std::min(90.,actual)*radians),
                spool.thrustNewtons,loads.scalar,spool.thrustNewtons-loads.scalar});
            vectorFields(row,loads.engineForce-loads.force);
            reaction.row(row);
            if (quick)
                windRequire(std::abs(body._engineFG.getEnergy()-std::sin(std::min(90.,actual)*radians))<1.e-6,
                            "Reaction authority followed the command instead of the physical nozzle");
        }
        body._leftWingBleed.setDw({});
        body._rightWingBleed.setDw({});
    }
    reaction.finish();
    if (quick) return;

    ValidationTable dynamics(directory,"HoverDynamicSummary","case,hz,status,planned_s,actual_s,max_step_deg,max_angle_disagreement_deg,peak_pitch_deg,peak_roll_deg,end_alt_m,end_nozzle_deg,initial_applied_n");
    const double balance=hoverThrottle(300);
    const HarrierPropulsionScenario scenarios[]{
        {"HoverBalanced",300,0,0,balance,90,2,20},
        {"HoverFull",300,0,0,100,90,2,16},
        {"HoverThrottleStep",300,0,0,balance,90,2,16,-1,-1,84},
        {"HoverNozzleStep",300,0,0,balance,90,2,16,85},
        {"HoverHorizontalWind",300,0,0,balance,90,2,12,-1,-1,-1,1},
        {"HoverVerticalWind",300,0,0,balance,90,2,12,-1,-1,-1,2},
        {"HoverTurbulence",300,0,0,balance,90,2,12,-1,-1,-1,3},
        {"TransitionForwardVertical",300,55,6,65,0,2,16,90},
        {"TransitionForwardPartial",300,55,6,65,0,2,16,45},
        {"TransitionVerticalForward",300,0,0,balance,90,2,16,0},
        {"TransitionVerticalPartial",300,0,0,balance,90,2,16,45},
        {"TransitionReversal",300,55,6,65,0,2,16,90,20},
        {"IntermediateHold",300,55,6,65,45,2,16}
    };
    for (const auto& scenario:scenarios) harrierPropulsionDynamics(directory,body,dynamics,scenario,60);
    for (int hz:{120,240})
    {
        harrierPropulsionDynamics(directory,body,dynamics,scenarios[0],hz);
        harrierPropulsionDynamics(directory,body,dynamics,scenarios[11],hz);
    }
    dynamics.finish();

    ValidationTable performance(directory,"PerformanceComparison","condition,repeat,force_step_us,snapshot_step_us,tunnel_evaluation_us");
    AeroFlow::Tunnel tunnel;
    for (const bool vertical:{false,true})
    {
        AeroFlow::Condition c;
        c.aircraft=AeroFlow::Aircraft::Harrier; c.speed=vertical?0:100; c.height=300;
        c.nozzle=vertical?90:0; c.alpha=vertical?0:5; c.throttle=80; c.configuration=vertical?2:0;
        body.world.atmosphere().field().configure(uniformTestWind({}),testOrigin,0);
        body.seed(c.height,c.speed,c.alpha,0,c.throttle,float(c.nozzle),c.configuration);
        const auto timing=[](int count,const auto& fn) {
            const auto start=std::chrono::steady_clock::now();
            for (int i=0;i<count;++i) fn();
            return std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count()/count;
        };
        for (int i=0;i<5;++i)
        {
            const auto force=timing(250,[&] { body.advance(0); });
            const auto capture=timing(250,[&] { harrierPropulsionSample(body,0); });
            const auto isolated=timing(25,[&] { windRequire(bool(tunnel.evaluate(c).frame),"Harrier tunnel failure"); });
            QStringList row{vertical?"Vertical":"Forward"};
            numbers(row,{double(i),force,capture,isolated});
            performance.row(row);
        }
    }
    performance.finish();
}
}

int FlightCalibration::runHarrierStage4(const QString& directory)
{
    try
    {
        windRequire(!QFileInfo::exists(directory) && QDir().mkpath(directory),"New Stage 4 result directory required");
        harrierStage4Batch(QDir(directory),false);
        return 0;
    }
    catch(const std::exception& error)
    {
        std::fprintf(stderr,"Harrier Stage 4: %s\n",error.what());
        return 1;
    }
}

int FlightCalibration::testHarrierPropulsion()
{
    try
    {
        QTemporaryDir directory;
        windRequire(directory.isValid(),"Harrier propulsion test directory unavailable");
        harrierStage4Batch(QDir(directory.path()),true);
        return 0;
    }
    catch(const std::exception& error)
    {
        std::fprintf(stderr,"Harrier propulsion regression: %s\n",error.what());
        return 1;
    }
}
