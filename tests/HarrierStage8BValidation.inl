#include <cstring>
#include <string_view>

namespace
{
void stage8BInitialStates(const QDir& directory)
{
    ValidationTable initial(directory,"InitialStateAudit",
        "case,mass_kg,cg_x,cg_y,cg_z,i11,i12,i13,i21,i22,i23,i31,i32,i33,alt_m,"
        "air_x,air_y,air_z,ground_x,ground_y,ground_z,pitch_deg,heading_deg,bank_deg,"
        "rate_x,rate_y,rate_z,throttle_pct,n1_pct,n2_pct,thrust_n,nozzle_cmd_deg,nozzle_deg,"
        "elevator_deg,rudder_deg,left_aileron_deg,flap_deg,rx_req_n,ry_req_n,rz_req_n");
    ValidationTable residuals(directory,"InitialForceMomentResiduals",
        "case,balanced,fx_n,fy_n,fz_n,mx_nm,my_nm,mz_nm,ax,ay,az,angular_ax,angular_ay,angular_az,"
        "main_up_n,reaction_up_n,aero_up_n,gravity_up_n,other_up_n,net_up_n,budget_error_n");
    for (const auto& c:stage8TransitionCases)
    {
        HarrierBaselineBody body;
        body.setMass(c.mass);
        auto wind=uniformTestWind(c.wind);
        if (c.gust)
        {
            wind.gust.peak={4,1,-2}; wind.gust.startSeconds=4; wind.gust.durationSeconds=5;
            wind.turbulenceRms=1.05; wind.seed=72551;
        }
        body.world.atmosphere().field().configure(wind,testOrigin,0);
        body.seed(c.height,c.speed,c.speed>0?4:0,0,c.power,c.start,0);
        body.controls(0,0,0);
        body.setReactionPilotInput({},true);
        auto& feeder=body._engineFG;
        const auto frame=harrierPropulsionSample(body,0);
        const auto engine=body.engineState(false);
        const auto& i=body.inertiaMatrix();
        QStringList row{c.name};
        numbers(row,{body.getMass()}); vectorFields(row,body.cg());
        numbers(row,{i.e11,i.e12,i.e13,i.e21,i.e22,i.e23,i.e31,i.e32,i.e33,body.Height()});
        vectorFields(row,body.relativeAirflow(feeder.getWeather(),body.cg()));
        vectorFields(row,body.velocityBody()); vectorFields(row,body.getEuler());
        vectorFields(row,body.angularVelocity());
        numbers(row,{body.getPower(0),engine.n1,engine.n2,engine.thrustNewtons,body.commandedNozzleDegrees(),body.nozzleDegrees()});
        vectorFields(row,body.transitionSurfaces(true));
        numbers(row,{body.flapDegrees()});
        Vector3D request;
        for (auto* jet:reactionElements(body))
            request+=jet->reactionLoad().direction*double(jet->reactionLoad().requested);
        vectorFields(row,request);
        initial.row(row);

        const auto main=harrierNozzleMeasurement(*frame);
        const auto reaction=measureReaction(body,*frame);
        const auto vertical=[&](const Vector3D& force) {
            return QVRotate(frame->bodyToWorld,force)*frame->worldCG.Unit();
        };
        const auto gravity=load(body.capture.snapshot,ForceGroup::Gravity).wrench.force;
        const auto other=frame->totalForce-gravity-main.engineForce-frame->aerodynamicForce;
        const auto values=components(*frame);
        bool balanced=true;
        for (std::size_t axis=0;axis<values.size();++axis)
            balanced &= std::abs(values[axis])<(axis<3 ? 2. : 3.);
        row={c.name,balanced?"yes":"no"};
        vectorFields(row,frame->totalForce); vectorFields(row,frame->totalMoment);
        vectorFields(row,frame->totalForce/body.getMass());
        vectorFields(row,i.Inverse()*frame->totalMoment);
        numbers(row,{vertical(main.force),vertical(reaction.force),vertical(frame->aerodynamicForce),
                     vertical(gravity),vertical(other),vertical(frame->totalForce),reaction.budgetError});
        residuals.row(row);
    }
}

void stage8BSolverCases(const QDir& directory)
{
    const HarrierCondition conditions[]{
        {"Clean100",1000,100,0,0,{4.,-2.5,10.}},
        {"ForwardSeed65",1000,65,0,0,{7.,-3.,10.}},
        {"IntermediateSeed45",750,45,0,0,{7.,-3.,60.},55},
        {"ReversalSeed37",750,37,0,0,{7.,-3.,65.},20},
        {"Vectored65",1000,65,0,0,{7.,-3.,60.},90},
        {"HoverStationary",300,0,0,0,{0.,0.,87.},90},
        {"HoverStationaryHigh",3000,0,0,0,{0.,0.,100.},90},
    };
    HarrierLateralProbe reused;
    ValidationTable equilibria(directory,"EquilibriumSolverValidation",
        "case,mode,status,alt_m,tas_mps,gamma_deg,flap_detent,iterations,residual_norm,"
        "seed_alpha_deg,seed_stab_deg,seed_throttle_pct,seed_beta_or_bank_deg,seed_aileron_deg,seed_rudder_deg,"
        "alpha_deg,stabilator_deg,throttle_pct,beta_or_bank_deg,aileron_deg,rudder_deg,"
        "fx_n,fy_n,fz_n,mx_nm,my_nm,mz_nm,remaining_aileron_deg,remaining_rudder_deg,remaining_stabilator_deg");
    ValidationTable order(directory,"FreshReusedSolverComparison",
        "case,nozzle_deg,status_equal,control_delta,residual_delta,applied_wrench_delta,reused_return_delta,"
        "reaction_request_n,steady_thrust_n");
    ValidationTable dynamics(directory,"BalancedLaunchComparison",
        "case,seed,controller,hz,time_s,alt_m,tas,pitch,bank,rate,force_n,moment_nm,"
        "surface_elev_deg,surface_rudder_deg,surface_aileron_deg,thrust_n,status");
    for (const auto& c:conditions)
    {
        const double mass=c.height==3000?8800:8000;
        reused.body.setMass(mass);
        HarrierLateralProbe fresh;
        fresh.body.setMass(mass);
        const auto a=solveHarrier(reused,c,reused.authored.x);
        const auto b=solveHarrier(fresh,c,fresh.authored.x);
        const auto fa=components(*reused.evaluate(c,a.x,reused.authored.x));
        const auto fb=components(*fresh.evaluate(c,b.x,fresh.authored.x));
        reused.evaluate(conditions[0],conditions[0].initial,reused.authored.x,{.05,-.1,.15});
        const auto returned=components(*reused.evaluate(c,a.x,reused.authored.x));
        const auto maxDelta=[](const HarrierState& x,const HarrierState& y) {
            double difference=0;
            for (std::size_t n=0;n<x.size();++n) difference=std::max(difference,std::abs(x[n]-y[n]));
            return difference;
        };
        QStringList row{c.name};
        numbers(row,{c.nozzle,double(a.converged==b.converged),maxDelta(a.x,b.x),maxDelta(a.loads,b.loads),
                     maxDelta(fa,fb),maxDelta(fa,returned),0.,reused.body.engineState(false).thrustNewtons});
        order.row(row);
        writeHarrierBalance(equilibria,c,QString("%1° nozzle, wings level").arg(c.nozzle),a);
        windRequire(a.converged==b.converged && maxDelta(fa,fb)<1.e-6 && maxDelta(fa,returned)<1.e-6,
                    "Stage 8B equilibrium solver depends on evaluation order");
        if (!a.converged)
            continue;
        for (const int hz:{30,60,120,240})
            for (const bool balance:{false,true})
                for (const bool blend:{false,true})
                {
                    HarrierLateralProbe probe;
                    auto& body=probe.body;
                    body.setMass(mass);
                    const auto& state=balance?a.x:c.initial;
                    probe.initialise(c,state,probe.authored.x);
                    body._engineFG.transitionEnabled=blend;
                    for (int step=0;step<=6*hz;++step)
                    {
                        probe.command(state,false);
                        body.setReactionPilotInput({},true);
                        const auto frame=harrierPropulsionSample(body,step ? 1./hz : 0.);
                        measureReaction(body,*frame);
                        const auto angles=body.getEuler();
                        const double rate=body.angularVelocity().Magnitude();
                        const char* status=body.Height()<30?"ground buffer":
                            std::abs(angles.x)>70 || std::abs(angles.z)>80 || rate>3?"attitude or rate guard":"running";
                        const bool guard=std::strcmp(status,"running")!=0;
                        if (guard || step%(hz/30)==0)
                        {
                            row={c.name,balance?"balanced":"unbalanced",blend?"Stage8":"Stage5"};
                            numbers(row,{double(hz),double(step)/hz,body.Height(),
                                body.relativeAirflow(body._engineFG.getWeather(),body.cg()).Magnitude(),
                                angles.x,angles.z,rate,frame->totalForce.Magnitude(),frame->totalMoment.Magnitude()});
                            vectorFields(row,body.transitionSurfaces(true));
                            numbers(row,{body.engineState(false).thrustNewtons});
                            row<<status; dynamics.row(row);
                        }
                        if (guard) break;
                    }
                }
    }
}

struct Stage8BHandoverSample
{
    Vector3D error, requested;
    double oldError=0;
    bool grounded=false, priorHover=false, captured=false, priorPosition=false, position=false;
};

Stage8BHandoverSample stage8BHandover(ValidationTable* output,const char* scenario,int hz)
{
    const std::string_view name(scenario);
    HarrierBaselineBody body;
    body.setMass(8000);
    seedReaction(body,300,0,87,90,{});
    auto& feeder=body._engineFG;
    feeder.transitionEnabled=true;
    feeder.assistanceMode=HarrierAssistance::Mode::Attitude;
    feeder.hoverSettings.mode=name=="inner attitude only"?HarrierHover::Mode::Off:HarrierHover::Mode::Hover;
    const auto position=body.position();
    const auto original=body.getOrientation();
    const auto disturbed=original*HarrierAssistance::rotation({.07,.11,-.065});
    const auto step=[&](const QuarternionD& orientation) {
        body.setWorldFrame();
        body.setPosition(position);
        body.setOrientation(orientation);
        body.setVelocity({});
        body.setAngularVelocity(0,0,0);
        body.GSRigidBody::update(0);
        body.controls(0,0,0);
        body.setReactionPilotInput({},true);
        const auto frame=harrierPropulsionSample(body,1./hz);
        return measureReaction(body,*frame);
    };
    for (int n=0;n<hz;++n) step(original);
    const auto before=feeder.reactionState().assistance;
    Stage8BHandoverSample sample;
    sample.priorHover=feeder.hoverState().activeMode==HarrierHover::Mode::Hover;
    sample.priorPosition=feeder.hoverState().positionCaptured;
    sample.oldError=HarrierAssistance::rotationError(disturbed,before.reference).Magnitude();
    if (name=="mode cancellation" || name=="inner attitude only")
        feeder.hoverSettings.mode=HarrierHover::Mode::Off;
    else if (name=="hover to altitude")
        feeder.hoverSettings.mode=HarrierHover::Mode::Altitude;
    else if (name=="manual throttle")
        body.setPower(79);
    else
        body.commandNozzle(60);

    for (int n=0;n<=hz/2;++n)
    {
        const auto reaction=step(disturbed);
        const auto& state=feeder.transitionState();
        const auto& control=feeder.reactionState().assistance;
        const auto& hover=feeder.hoverState();
        if (n==0)
        {
            sample.error=control.error;
            sample.requested=state.requested;
            sample.grounded=state.ground;
            sample.captured=control.captured;
            sample.position=hover.positionCaptured;
        }
        if (!output) continue;
        QStringList row{scenario};
        numbers(row,{double(hz),double(n)/hz,double(sample.priorHover),double(sample.priorPosition),
            sample.oldError,double(control.captured),double(hover.positionCaptured),double(hover.status),
            double(hover.activeMode),body.commandedNozzleDegrees(),body.nozzleDegrees(),body.getPower(0),
            body.engineState(false).n1,body.engineState(false).n2});
        vectorFields(row,control.error); vectorFields(row,state.requested); vectorFields(row,state.allocated);
        vectorFields(row,state.delivered); vectorFields(row,reaction.moment); vectorFields(row,state.surfaceActual);
        numbers(row,{feeder.reactionState().scale,state.verticalMargin,reaction.budgetError});
        output->row(row);
    }
    return sample;
}

void stage8BGates(const QDir& directory)
{
    ValidationTable table(directory,"AuthorityGateCrossings",
        "tas_seed,actual_seed,command_deg,step,hz,actual_nozzle,actual_tas,q_pa,airspeed_gate,nozzle_gate,"
        "aero_x,aero_y,aero_z,reaction_x,reaction_y,reaction_z,blend_x,blend_y,blend_z,"
        "requested_x,requested_y,requested_z,allocated_x,allocated_y,allocated_z,"
        "measured_rc_x,measured_rc_y,measured_rc_z,minimum_support_n,budget_error_n");
    for (const double speed:{0.,11.99,12.,12.01,35.,49.9,49.99,50.,50.01,50.1})
        for (const float nozzle:{0.f,30.f,90.f})
        {
            HarrierBaselineBody body;
            body.setMass(8000);
            seedReaction(body,300,speed,87,nozzle,{});
            auto& feeder=body._engineFG;
            feeder.transitionEnabled=true;
            body.commandNozzle(nozzle==0?90:nozzle);
            for (int n=0;n<3;++n)
            {
                body.controls(-2,1,1);
                body.setReactionPilotInput({.15f,.13f,.19f},true);
                const auto frame=harrierPropulsionSample(body,n?1./60.:0.);
                const auto reaction=measureReaction(body,*frame);
                const auto& state=feeder.transitionState();
                const auto& rc=feeder.reactionState();
                QStringList row;
                numbers(row,{speed,nozzle,body.commandedNozzleDegrees(),double(n),60,
                    body.nozzleDegrees(),rc.airspeed,state.dynamicPressure,rc.speedFactor,rc.nozzleFactor});
                vectorFields(row,state.aerodynamic); vectorFields(row,state.reaction); vectorFields(row,state.weight);
                vectorFields(row,state.requested); vectorFields(row,state.allocated); vectorFields(row,reaction.moment);
                numbers(row,{state.verticalMargin,reaction.budgetError});
                table.row(row);
            }
        }
}
}

int FlightCalibration::runHarrierStage8B(const QString& path)
{
    try
    {
        QDir directory(path);
        windRequire(directory.mkpath("."),"Stage 8B output directory unavailable");
        stage8BInitialStates(directory);
        stage8BSolverCases(directory);
        stage8BGates(directory);
        ValidationTable table(directory,"ControlHandoverTests",
            "scenario,hz,time_s,prior_hover,prior_position,old_error_rad,inner_captured,position_captured,"
            "hover_status,hover_mode,nozzle_cmd_deg,nozzle_deg,throttle_pct,n1_pct,n2_pct,"
            "error_x,error_y,error_z,request_x,request_y,request_z,allocated_x,allocated_y,allocated_z,"
            "estimated_delivery_x,estimated_delivery_y,estimated_delivery_z,measured_rc_x,measured_rc_y,measured_rc_z,"
            "actual_elevator_deg,actual_rudder_deg,actual_aileron_deg,budget_scale,vertical_margin_n,budget_error_n");
        for (int hz:{30,60,120,240})
            for (const auto* name:{"inner attitude only","mode cancellation","hover to altitude","manual throttle","manual nozzle"})
                stage8BHandover(&table,name,hz);
        const QDir historical(directory.filePath("HistoricalScripts"));
        windRequire(directory.mkpath("HistoricalScripts"),"Stage 8B historical telemetry directory unavailable");
        transitionTrajectories(historical,true,&directory);
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Harrier Stage 8B: %s\n",error.what());
        return 1;
    }
}

int FlightCalibration::testHarrierStage8BHandover()
{
    try
    {
        for (int hz:{30,60,120,240})
        {
            for (const auto* scenario:{"mode cancellation","hover to altitude","manual throttle","manual nozzle"})
            {
                const auto result=stage8BHandover(nullptr,scenario,hz);
                windRequire(result.priorHover && result.priorPosition && result.oldError>.1,
                            "Stage 8B test did not establish an offset hover reference");
                windRequire(result.captured && !result.position && !result.grounded &&
                            result.error.Magnitude()<1.e-8 && result.requested.Magnitude()<1.e-6,
                            "Stage 8B inner hold retained the released hover reference");
            }
            const auto inner=stage8BHandover(nullptr,"inner attitude only",hz);
            windRequire(!inner.priorHover && inner.captured && inner.error.Magnitude()>.1,
                        "Stage 8B reset an inner reference with no prior hover ownership");
        }
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Harrier Stage 8B handover: %s\n",error.what());
        return 1;
    }
}
