#include "AircraftWheelStaticSupport.h"
#include <numeric>

namespace
{
void stage9LandingTests(const QDir& out,bool effect)
{
    out.mkpath("Telemetry");
    QDir raw(out.filePath("Telemetry"));
    ValidationTable summary(out,"HoverDynamicSummary",
        "case,version,hz,outcome,trace,contact_sequence,seconds,final_alt_error_m,peak_alt_error_m,rms_alt_error_m,"
        "final_vs_error_mps,peak_vs_mps,rms_vs_error_mps,drift_m,rms_position_error_m,peak_attitude_error_deg,"
        "peak_rate_rad_s,vs_settling_s,lever_effort_pct_s,reaction_impulse_ns,minimum_main_n,minimum_margin_n,saturation_s,"
        "first_touchdown_s,touchdown_vs_mps,touchdown_horizontal_mps,touchdown_pitch_deg,touchdown_bank_deg,peak_wheel_load_n,"
        "end_contacts,bounces,latch_seen,capture_seen,manual_seen,max_budget_residual_n,"
        "attitude_pass,altitude_pass,position_pass,vertical_speed_pass,touchdown_pass");
    ValidationTable wheel(out,"IndividualWheelLoads",
        "case,hz,time_s,wheel,calibrated,contact_dt_s,surface_clearance_m,compression_m,compression_rate_mps,"
        "elastic_n,damper_n,strut_stop_n,body_stop_n,normal_n,longitudinal_n,lateral_n,separator_m,vertical_mps,height_m,"
        "normal_x,normal_y,normal_z,velocity_x,velocity_y,velocity_z,force_x,force_y,force_z,moment_x,moment_y,moment_z,"
        "rate_x,rate_y,rate_z");
    HarrierBaselineBody body;
    body.enableWingGroundEffect(effect);
    reactionActuatorsWarm(body);
    for (const auto& c:hoverCases)
    {
        const bool audit=named(c,u"Land050") || named(c,u"BounceStress") || named(c,u"GroundInhibition") ||
            named(c,u"PartialContact");
        runHoverCase(raw,summary,body,c,60,false,audit?&wheel:nullptr);
        runHoverCase(raw,summary,body,c,60,true);
        if (named(c,u"VSZero") || named(c,u"AltitudeCapture") || named(c,u"CombinedDrift") || named(c,u"Land050"))
            for (const int hz:{30,120,240})
                runHoverCase(raw,summary,body,c,hz,false,audit?&wheel:nullptr);
    }
    for (const auto& c:hoverCases)
        if (named(c,u"BounceStress") || named(c,u"GroundInhibition"))
            for (const int hz:{30,120,240})
            {
                HarrierBaselineBody fresh;
                fresh.enableWingGroundEffect(effect);
                reactionActuatorsWarm(fresh);
                runHoverCase(raw,summary,fresh,c,hz,false,&wheel);
            }
    QDir nearRaw(out.filePath("NearSurfaceTelemetry"));
    out.mkpath("NearSurfaceTelemetry");
    ValidationTable nearSummary(out,"NearSurfaceHoverTests",
        "case,version,hz,outcome,trace,contact_sequence,seconds,final_alt_error_m,peak_alt_error_m,rms_alt_error_m,"
        "final_vs_error_mps,peak_vs_mps,rms_vs_error_mps,drift_m,rms_position_error_m,peak_attitude_error_deg,"
        "peak_rate_rad_s,vs_settling_s,lever_effort_pct_s,reaction_impulse_ns,minimum_main_n,minimum_margin_n,saturation_s,"
        "first_touchdown_s,touchdown_vs_mps,touchdown_horizontal_mps,touchdown_pitch_deg,touchdown_bank_deg,peak_wheel_load_n,"
        "end_contacts,bounces,latch_seen,capture_seen,manual_seen,max_budget_residual_n,"
        "attitude_pass,altitude_pass,position_pass,vertical_speed_pass,touchdown_pass");
    for (const HoverCase& c:std::array<HoverCase,2>{{
        {"NearSurfaceHover",HoverMode::Hover,30,4,8000,stage6HoverPower},
        {"NearSurfaceCrosswind",HoverMode::Hover,30,4,8000,stage6HoverPower,{}, {6,0,0}},
    }})
        for (const int hz:{30,60,120,240})
        {
            HarrierBaselineBody fresh;
            fresh.enableWingGroundEffect(effect);
            reactionActuatorsWarm(fresh);
            runHoverCase(nearRaw,nearSummary,fresh,c,hz,false,nullptr,true);
        }
}

void stage9Geometry(const QDir& out)
{
    HarrierBaselineBody body;
    ValidationTable table(out,"LandingGearGeometry",
        "wheel,x_m,y_m,z_m,axis_x,axis_y,axis_z,unloaded_x,unloaded_y,unloaded_z,radius_m,"
        "free_length_m,equilibrium_length_m,stroke_m,design_mass_kg,legacy_unsprung_mass_kg,stiffness_n_m,damping_n_s_m,"
        "calibrated,friction,rolling_resistance,brake_moment_per_design_load,wheel_inertia_kg_m2");
    constexpr const char* names[]{"nose","main","left outrigger","right outrigger"};
    const auto wheels=body.wheels();
    for (std::size_t i=0;i<wheels.size();++i)
    {
        const auto& wheel=*wheels[i];
        auto& spring=wheels[i]->spring();
        const auto point=wheel.getContactPoint();
        QStringList row{names[i]};
        vectorFields(row,point); vectorFields(row,spring.suspensionAxis());
        vectorFields(row,spring.aircraftUnloadedPoint(point));
        numbers(row,{spring.getWheelRadius(),spring.unloadedLength(),
            (spring.equilibriumContactPosition(point)-point).Magnitude(),spring.aircraftStroke(),
            spring.channelMass(),spring.springMass(),spring.aircraftSpringStiffness(),spring.aircraftDamping(),
            double(spring.usesAircraftWheelContact()),
            spring.usesAircraftWheelContact()?spring.aircraftWheelParameters().friction:spring.groundFrictionCoefficient(),
            spring.aircraftWheelParameters().rollingResistance,spring.aircraftWheelParameters().brakeForcePerDesignLoad,
            spring.aircraftWheelParameters().inertia});
        table.row(row);
    }
}

void stage9GroundRuns(const QDir& out,bool effect)
{
    ValidationTable table(out,"GroundSettlingTests",
        "case,mass_kg,hz,t_s,alt_m,pitch_deg,bank_deg,vertical_mps,ground_mps,contacts,"
        "nose_n,main_n,left_n,right_n,total_wheel_n,weight_n,vertical_force_n,pitch_nm,roll_nm,main_nozzle_n,"
        "translational_ke_j,rotational_ke_j,potential_j,nose_longitudinal_n,nose_lateral_n,main_longitudinal_n,"
        "main_lateral_n,nose_angle_deg,brake,throttle_pct,guard");
    struct Fixture { const char* name; double height, speed, bank; bool brake,steer,unload; bool engineOff=false; double slope=0; };
    const Fixture fixtures[]{
        {"settling",.34,0,0,true,false,false},
        {"static engine-off",.34,0,0,true,false,false,true},
        {"sloping",.34,0,0,true,false,false,true,3.},
        {"uneven contact",.34,0,6,true,false,false},
        {"free rolling",.12,7,0,false,false,false},
        {"braking",.12,7,0,true,false,false},
        {"steering and braking",.12,7,0,true,true,false},
        {"vertical unloading",.34,0,0,true,false,true},
    };
    HarrierBaselineBody sample;
    const double authored=sample.getMass();
    for (const double mass:{7000.,8000.,8800.,authored})
        for (const int hz:{30,60,120,240})
            for (const auto& c:fixtures)
            {
                if ((mass!=8000. || hz!=60) && std::strcmp(c.name,"settling")!=0 &&
                    std::strcmp(c.name,"static engine-off")!=0)
                    continue;
                HarrierBaselineBody body;
                body.enableWingGroundEffect(effect);
                body.setMass(mass);
                body.world.surfaceRoll=c.slope;
                body.seed(c.height,c.speed,0,0,0,c.unload?90:0,0);
                if (c.engineOff)
                    body._engineFG.setIsActive(false);
                if (c.bank!=0)
                {
                    body.setOrientation(body.getOrientation()*MathSupport<double>::MakeQ(0,0,c.bank));
                    body.GSRigidBody::update(0);
                }
                body.setReactionPilotInput({},true);
                for (auto* wheel:body.wheels())
                    wheel->spring().setDrivingState(c.brake?SpringModel::DrivingState::BRAKE:SpringModel::DrivingState::NEUTRAL);
                const int duration=c.engineOff?20:12;
                for (int step=0;step<duration*hz;++step)
                {
                    const double t=double(step)/hz;
                    if (c.unload && t>=4.)
                        body.setPower(float(std::min(100.,(t-4.)*22.)));
                    if (c.steer && t>=2.)
                        body._front_wheel.spring().setSteeringAngle(12.);
                    const auto frame=harrierPropulsionSample(body,1./hz);
                    const auto up=frame->worldCG.Unit();
                    const auto ground=body.hoverGroundState();
                    const auto attitude=body.getEuler();
                    const auto velocity=body.velocityBody();
                    const auto w=body.angularVelocity();
                    const double vertical=QVRotate(body.getOrientation(),velocity)*up;
                    const double normal=std::accumulate(ground.loads.begin(),ground.loads.end(),0.);
                    const bool guard=!finite(w) || w.Magnitude()>3. ||
                        std::abs(attitude.x)>70 || std::abs(attitude.z)>80 || body.Height() < -1.6;
                    if (step%std::max(1,hz/30)==0 || guard)
                    {
                        QStringList row{c.name};
                        numbers(row,{mass,double(hz),t+1./hz,body.Height(),attitude.x,attitude.z,vertical,
                            HarrierHover::horizontal(QVRotate(body.getOrientation(),velocity),up).Magnitude(),
                            double(ground.contacts),ground.loads[0],ground.loads[1],ground.loads[2],ground.loads[3],
                            normal,mass*body.gravity().Magnitude(),QVRotate(frame->bodyToWorld,frame->totalForce)*up,
                            frame->totalMoment.x,frame->totalMoment.z,c.engineOff?0.:harrierNozzleMeasurement(*frame).scalar,
                            .5*mass*(velocity*velocity),.5*(w*(body.inertiaMatrix()*w)),mass*body.gravity().Magnitude()*body.Height(),
                            body._front_wheel.spring().aircraftContact().longitudinal,
                            body._front_wheel.spring().aircraftContact().lateral,
                            body._middle_wheel.spring().aircraftContact().longitudinal,
                            body._middle_wheel.spring().aircraftContact().lateral,body._front_wheel.spring().getSteeringAngle(),
                            double(c.brake),body.getPower(0),double(guard)});
                        table.row(row);
                    }
                    if (guard) break;
                }
            }
}
}

int FlightCalibration::runHarrierStage9(const QString& path,bool effect)
{
    try
    {
        QDir directory(path);
        windRequire(directory.mkpath("."),"Stage 9 output directory unavailable");
        stage9Geometry(directory);
        stage9LandingTests(directory,effect);
        stage9GroundRuns(directory,effect);
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Harrier Stage 9: %s\n",error.what());
        return 1;
    }
}

int FlightCalibration::testHarrierStage9Ground()
{
    try
    {
        using AircraftWheel::compliantLoad;
        constexpr double travel=.30, stiffness=2.1e5, damping=1.4e4;
        windRequire(compliantLoad(0.,travel,4.,stiffness,damping).normal()==0.,
                    "Harrier wheel generated a reaction without compression");
        for (const double rate:{-4.,-.2,0.,.2,4.})
        {
            const auto load=compliantLoad(.08,travel,rate,stiffness,damping);
            windRequire(load.normal()>=0. && load.damper*(-rate)<=0.,
                        "Harrier wheel damping supplied energy");
        }
        const auto before=compliantLoad(.8*travel-1.e-6,travel,0.,stiffness,damping);
        const auto after=compliantLoad(.8*travel+1.e-6,travel,0.,stiffness,damping);
        windRequire(before.bumpStop==0. && after.bumpStop>0. &&
                    after.normal()-before.normal()<.5,"Harrier bump-stop force discontinuity");
        const auto bottom=compliantLoad(travel,travel,0.,stiffness,damping);
        const auto beyond=compliantLoad(travel+.03,travel,0.,stiffness,damping);
        windRequire(beyond.bumpStop>bottom.bumpStop && beyond.normal()>bottom.normal(),
                    "Harrier stop must store compression energy with positive compliance");
        HarrierBaselineBody body;
        for (const double mass:{7000.,8000.,8800.})
        {
            const auto assemblies=body.wheels();
            const std::vector<WheelSpringForceGenerator*> wheels(assemblies.begin(),assemblies.end());
            const double weight=mass*9.80665;
            const auto supports=AircraftWheel::staticSupport(wheels,body.cg(),weight,
                AircraftWheel::StaticSupportMode::UnilateralGeometry);
            windRequire(supports.size()==4,"Unbalanced Harrier static gear");
            double reaction=0;
            Vector3D moment;
            for (const auto& support:supports)
            {
                reaction+=support.normal;
                moment+=(support.point-body.cg())^Vector3D(0,support.normal,0);
            }
            windRequire(std::abs(reaction-weight)<.001 && moment.Magnitude()<.015,
                        "Harrier static contact force or moment imbalance");
        }
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Harrier ground contact: %s\n",error.what());
        return 1;
    }
}

namespace
{
struct WingFixture
{
    double altitude=3, speed=85, pitch=5, power=50, mass=8000, slope=0;
    float nozzle=0;
    Vector3D wind;
    bool surface=true;
};

struct WingResult
{
    std::array<HarrierGroundEffect::WingLoad,2> wings;
    HarrierNozzleMeasurement main;
    ReactionMeasurement reaction;
    Vector3D force,moment,up;
    std::array<double,4> nozzleClearance{};
    bool surface=false;
};

WingResult sampleStage9Wing(const WingFixture& c,bool enabled)
{
    HarrierBaselineBody body;
    body.setMass(c.mass);
    body.world.surfaceRoll=c.slope;
    body.world.surfaceAvailable=c.surface;
    // Freeze the aerodynamic datum independently of physical contact. A
    // low or inclined test plane can intersect wheels and scrape points.
    body.world.isolateContactSurface=true;
    body.world.atmosphere().field().configure(uniformTestWind(c.wind),testOrigin,0);
    body.seed(c.altitude,c.speed,c.pitch,0,c.power,c.nozzle,0);
    body.enableWingGroundEffect(enabled);
    body.setReactionPilotInput({},true);
    const auto frame=harrierPropulsionSample(body,0.);
    WingResult result;
    result.force=frame->totalForce;
    result.moment=frame->totalMoment;
    result.up=QVRotate(~frame->bodyToWorld,frame->worldCG.Unit());
    result.wings={body._left_wing.groundEffect(),body._right_wing.groundEffect()};
    result.main=harrierNozzleMeasurement(*frame);
    result.reaction=measureReaction(body,*frame);
    result.surface=c.surface;
    if (c.surface)
        for (std::size_t i=0;i<result.main.nozzles.size();++i)
        {
            HeightData data;
            if (body.world.groundEffectSurface(body.toNonLocalTranslateFrame(result.main.nozzles[i].position),data))
                result.nozzleClearance[i]=data.Height()+AircraftWheel::legacyHeightBias;
        }
    return result;
}

void groundEffectSweeps(const QDir& out)
{
    ValidationTable sweep(out,"GroundEffectClearanceSweep",
        "id,alt_m,ground_speed_mps,pitch_deg,lever_pct,mass_kg,terrain_slope_deg,nozzle_deg,enabled,has_surface,"
        "wing_left_clearance_m,wing_right_clearance_m,valid_left,valid_right,reduction_left,reduction_right,"
        "drag_removed_left_n,drag_removed_right_n,wing_fx,wing_fy,wing_fz,wing_mx,wing_my,wing_mz,"
        "total_fx,total_fy,total_fz,total_mx,total_my,total_mz,vertical_resultant_n,budget_error_n");
    ValidationTable forces(out,"GroundEffectForceConsistency",
        "id,alt_m,nozzle_deg,external_force_delta_x,external_force_delta_y,external_force_delta_z,"
        "recorded_delta_x,recorded_delta_y,recorded_delta_z,residual_n");
    ValidationTable moments(out,"GroundEffectMomentConsistency",
        "id,alt_m,nozzle_deg,external_moment_delta_x,external_moment_delta_y,external_moment_delta_z,"
        "recorded_delta_x,recorded_delta_y,recorded_delta_z,residual_nm");
    ValidationTable powered(out,"PoweredGroundEffect",
        "id,alt_m,nozzle_deg,lever_pct,enabled,nozzle_station,identified_surface,nozzle_clearance_m,"
        "actual_force_x,actual_force_y,actual_force_z,main_vertical_n,reaction_vertical_n,powered_ground_force_n");
    ValidationTable surfaces(out,"SurfaceHeightValidation",
        "id,alt_m,terrain_slope_deg,input_available,left_valid,right_valid,left_clearance_m,right_clearance_m");
    int id=0;
    for (const double height:{0.,.1,.4,1.,2.,4.,8.,10.,12.,300.})
        for (int condition=0;condition<7;++condition)
        {
            WingFixture c;
            c.altitude=height;
            if (condition==1) { c.nozzle=90; c.speed=0.; c.power=87.; c.pitch=0.; }
            if (condition==2) { c.nozzle=55; c.speed=40.; c.power=85.; c.pitch=8.; c.mass=8800; }
            if (condition==3) { c.slope=3.; c.wind={4,0,6}; }
            if (condition==4) { c.slope=25.; c.wind={0,3,-2}; }
            if (condition==5) { c.surface=false; c.nozzle=90; }
            if (condition==6) { c.nozzle=100; c.speed=5.; c.power=100.; c.wind={8,0,0}; c.pitch=0.; }
            const auto off=sampleStage9Wing(c,false);
            const auto on=sampleStage9Wing(c,true);
            for (const auto* state:{&off,&on})
            {
                const auto& left=state->wings[0]; const auto& right=state->wings[1];
                const auto wingForce=left.force+right.force;
                const auto wingMoment=left.moment+right.moment;
                QStringList row;
                numbers(row,{double(id),height,c.speed,c.pitch,c.power,c.mass,c.slope,c.nozzle,double(state==&on),
                    double(c.surface),left.surface.clearance,right.surface.clearance,
                    double(left.surface.valid),double(right.surface.valid),left.surface.reduction,right.surface.reduction,
                    left.removedDrag,right.removedDrag});
                vectorFields(row,wingForce); vectorFields(row,wingMoment);
                vectorFields(row,state->force); vectorFields(row,state->moment);
                numbers(row,{state->force*state->up,state->reaction.budgetError});
                sweep.row(row);
                for (std::size_t engine=0;engine<state->main.nozzles.size();++engine)
                {
                    row.clear();
                    numbers(row,{double(id),height,c.nozzle,c.power,double(state==&on),double(engine),double(state->surface),
                        state->nozzleClearance[engine]});
                    vectorFields(row,state->main.nozzles[engine].force);
                    numbers(row,{state->main.force*state->up,state->reaction.force*state->up,0.});
                    powered.row(row);
                }
            }
            const auto force=on.wings[0].force+on.wings[1].force;
            const auto moment=on.wings[0].moment+on.wings[1].moment;
            const auto measuredForce=on.force-off.force;
            const auto measuredMoment=on.moment-off.moment;
            QStringList row;
            numbers(row,{double(id),height,c.nozzle});
            vectorFields(row,measuredForce); vectorFields(row,force);
            numbers(row,{(force-measuredForce).Magnitude()});
            forces.row(row);
            row.clear(); numbers(row,{double(id),height,c.nozzle});
            vectorFields(row,measuredMoment); vectorFields(row,moment);
            numbers(row,{(moment-measuredMoment).Magnitude()}); moments.row(row);
            row.clear();
            numbers(row,{double(id++),height,c.slope,double(c.surface),double(on.wings[0].surface.valid),
                         double(on.wings[1].surface.valid),on.wings[0].surface.clearance,on.wings[1].surface.clearance});
            surfaces.row(row);
            windRequire((force-measuredForce).Magnitude()<1.e-5 && (moment-measuredMoment).Magnitude()<1.e-5,
                        "Harrier wing ground-effect wrench does not match the production force difference");
        }
}

void stage9PassiveProbes(const QDir& out)
{
    ValidationTable spring(out,"SpringDamperTests",
        "compression_m,rate_mps,spring_n,damper_n,stop_n,total_n,damper_power_w,elastic_energy_j");
    ValidationTable stops(out,"BumpStopTests","compression_m,force_n,bump_force_n,increment_n");
    ValidationTable energy(out,"MechanicalEnergyBalance",
        "step,t_s,compression_m,rate_mps,kinetic_j,elastic_j,gravity_j,total_j,damping_work_j,energy_residual_j");
    constexpr double k=213200.,c=14000.,stroke=.3,m=3500.,g=9.80665;
    const auto stored=[](double compression) {
        const double x=std::max(0.,compression),b=std::max(0.,x-.8*stroke);
        return .5*k*x*x + k*b*b*b/stroke;
    };
    double previously=0;
    for (int step=-2;step<=40;++step)
    {
        const double x=step*.01;
        for (double rate:{-4.,-1.,0.,1.,4.})
        {
            const auto load=AircraftWheel::compliantLoad(x,stroke,rate,k,c);
            QStringList row;
            numbers(row,{x,rate,load.spring,load.damper,load.bumpStop,load.normal(),-rate*load.damper,stored(x)});
            spring.row(row);
            if (rate==0.)
            {
                row.clear(); numbers(row,{x,load.normal(),load.bumpStop,load.normal()-previously});
                stops.row(row); previously=load.normal();
            }
        }
    }
    const double dt=1./2000.;
    double position=-.25,v=1.5,work=0;
    const double e0=.5*m*v*v+stored(position)-m*g*position;
    for (int step=0;step<5000;++step)
    {
        const auto load=AircraftWheel::compliantLoad(position,stroke,v,k,c);
        // A unilateral release clips the combined contact load. The
        // effective damper work must use the force actually transmitted.
        work-=(load.normal()-load.spring-load.bumpStop)*v*dt;
        v+=(g-load.normal()/m)*dt;
        position+=v*dt;
        if (step%10==0)
        {
            const double kinetic=.5*m*v*v,elastic=stored(position),gravity=-m*g*position;
            const double total=kinetic+elastic+gravity;
            QStringList row;
            numbers(row,{double(step),(step+1)*dt,position,v,kinetic,elastic,gravity,total,work,total-e0-work});
            energy.row(row);
        }
    }
    ValidationTable tyre(out,"TyreForceTests",
        "speed_mps,side_mps,brake_pct,normal_n,force_long_n,force_lateral_n,grip_n,slip,initial_omega,final_omega,"
        "brake_nm,contact_power_w");
    AircraftWheel::Parameters tyreModel{4.,.52,.012,.52,0,false,true};
    for (double speed:{-8.,-.01,.01,8.})
        for (double side:{-2.,0.,2.})
            for (double brake:{0.,1.})
            {
                AircraftWheel::Contact contact;
                contact.normal=25000; contact.surfaceFriction=tyreModel.friction;
                contact.speed=speed; contact.lateralSpeed=side; contact.brakeRequest=brake;
                constexpr double radius=.3377;
                contact.omega=speed/radius;
                const double prior=contact.omega;
                AircraftWheel::resolveTyre(contact,tyreModel,1./60,radius,25000,false);
                const double power=contact.lateral*side+contact.longitudinal*(speed-contact.omega*radius);
                QStringList row;
                numbers(row,{speed,side,100*brake,contact.normal,contact.longitudinal,contact.lateral,
                             tyreModel.friction*contact.normal,contact.slip,prior,contact.omega,contact.brakeTorque,power});
                tyre.row(row);
                windRequire(std::hypot(contact.longitudinal,contact.lateral)<13000.001 &&
                            contact.lateral*side<=0. && power<1.e-5,"Harrier tyre exceeded grip or supplied slip energy");
            }
}

void stage9WheelWrenches(const QDir& out)
{
    ValidationTable forces(out,"ContactForceConsistency","wheel,slope_deg,compression_target_m,normal_n,force_error_n");
    ValidationTable moments(out,"ContactMomentConsistency",
        "wheel,slope_deg,compression_target_m,arm_x,arm_y,arm_z,moment_x,moment_y,moment_z,moment_error_nm");
    for (const double slope:{0.,3.})
        for (const double depth:{-.03,.05,.25,.34})
            for (std::size_t i=0;i<4;++i)
            {
                HarrierBaselineBody body;
                body.world.surfaceRoll=slope;
                auto* wheel=body.wheels()[i];
                auto& spring=wheel->spring();
                const auto unloaded=spring.aircraftUnloadedPoint(wheel->getContactPoint());
                body.seed(-unloaded.y-depth,0,0,0,0,0,0);
                body.setWorldFrame();
                body.setVelocity(QVRotate(body.getOrientation(),Vector3D(.22,-.5,-2.)));
                body.GSRigidBody::update(0.);
                body.setBodyFrame(); body.setForce({}); body.setTorque({});
                wheel->WheelSpringForceGenerator::onApplyForce(&body,1./60.);
                const auto actual=body.getForce();
                const auto normal=QVRotate(~body.getGroundOrientation(),
                    QVRotate(spring.getHeightData().qNormal().toDouble(),Vector3D(0,1,0)));
                const auto patch=spring.aircraftPatch(wheel->getContactPoint(),
                    spring.getHeightData().Height()+AircraftWheel::legacyHeightBias,normal);
                const auto force=spring.getBodyForce();
                const auto arm=patch-body.cg(),expected=arm^force;
                QStringList row;
                numbers(row,{double(i),slope,depth,spring.aircraftContact().normal,(actual-force).Magnitude()});
                forces.row(row);
                row.clear(); numbers(row,{double(i),slope,depth});
                vectorFields(row,arm); vectorFields(row,body.getTorque());
                numbers(row,{(body.getTorque()-expected).Magnitude()}); moments.row(row);
                windRequire((actual-force).Magnitude()<1.e-7 && (body.getTorque()-expected).Magnitude()<1.e-7,
                            "Harrier wheel contact force or moment did not match the production accumulator");
            }
}

void stage9Performance(const QDir& out)
{
    ValidationTable table(out,"PerformanceSamples",
        "mode,repeat,sample,contact_us,terrain_query_us,physics_us,snapshot_us,tunnel_us");
    const auto time=[](const auto& call) {
        const auto start=std::chrono::steady_clock::now();
        call();
        return std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count();
    };
    for (int repeat=0;repeat<5;++repeat)
        for (int variant=0;variant<3;++variant)
        {
            const int mode=repeat%2?2-variant:variant;
            HarrierBaselineBody body;
            auto& nose=body._front_wheel;
            if (mode==0)
                for (auto* wheel:body.wheels()) wheel->spring().configureAircraftWheel({});
            body.seed(.04,0,0,0,0,0,0);
            body.enableWingGroundEffect(mode==2);
            AeroFlow::Condition condition;
            condition.aircraft=AeroFlow::Aircraft::Harrier; condition.height=300; condition.speed=60;
            AeroFlow::Tunnel tunnel;
            windRequire(bool(tunnel.evaluate(condition).frame),"Harrier tunnel initialisation in timing fixture");
            const auto position=body.position();
            const auto orientation=body.getOrientation();
            const auto restore=[&] {
                body.setWorldFrame(); body.setPosition(position); body.setOrientation(orientation);
                body.setVelocity({}); body.setAngularVelocity(0,0,0); body.GSRigidBody::update(0);
            };
            for (int sample=0;sample<60;++sample)
            {
                restore();
                HeightData surface;
                const auto terrain=time([&] { body.world.getHeightFromPosition(body.getGPSLocation(),surface); });
                const auto contact=time([&] { nose.WheelSpringForceGenerator::onApplyForce(&body,1./60.); });
                restore();
                const auto physics=time([&] { body.advance(1./60.); });
                restore();
                const auto snapshot=time([&] { harrierPropulsionSample(body,1./60.); });
                const auto isolated=time([&] { windRequire(bool(tunnel.evaluate(condition).frame),"Harrier tunnel timing"); });
                QStringList row{mode==0?"Legacy fixture":mode==1?"Calibrated wing effect off":"Calibrated wing effect on"};
                numbers(row,{double(repeat),double(sample),contact,terrain,physics,snapshot,isolated});
                table.row(row);
            }
        }
}
}

int FlightCalibration::runHarrierStage9GroundEffect(const QString& path)
{
    try
    {
        QDir directory(path);
        windRequire(directory.mkpath("."),"Stage 9 ground-effect directory unavailable");
        groundEffectSweeps(directory);
        stage9PassiveProbes(directory);
        stage9WheelWrenches(directory);
        stage9Performance(directory);
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Harrier ground-effect calibration: %s\n",error.what());
        return 1;
    }
}

int FlightCalibration::testHarrierStage9GroundEffect()
{
    try
    {
        using HarrierGroundEffect::inducedDragReduction;
        constexpr double span=HarrierConventionalAerodynamics::referenceSpan;
        for (const double fraction:{0.,.05,.1,.25,1.,1.1})
        {
            const auto a=inducedDragReduction(fraction*span-1.e-6,span);
            const auto b=inducedDragReduction(fraction*span+1.e-6,span);
            windRequire(a>=0. && b>=0. && a<=.476 && b<=.476 && std::abs(a-b)<1.e-5,
                        "Discontinuous Harrier wing ground-effect fraction");
        }
        for (int mode=0;mode<4;++mode)
        {
            WingFixture c;
            if (mode==1) c.altitude=300;
            if (mode==2) c.surface=false;
            if (mode==3) { c.nozzle=90; c.speed=0.; c.pitch=0.; }
            const auto off=sampleStage9Wing(c,false),on=sampleStage9Wing(c,true);
            const auto force=on.wings[0].force+on.wings[1].force;
            const auto moment=on.wings[0].moment+on.wings[1].moment;
            windRequire((on.force-off.force-force).Magnitude()<1.e-5 &&
                        (on.moment-off.moment-moment).Magnitude()<1.e-5 &&
                        on.main.scalar==off.main.scalar,"Harrier wing ground-effect accounting changed propulsion");
            windRequire(mode==0?force.Magnitude()>1.:on.force==off.force && on.moment==off.moment,
                        "Harrier wing ground-effect enable or inhibit check failed");
        }
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Harrier wing ground effect: %s\n",error.what());
        return 1;
    }
}
