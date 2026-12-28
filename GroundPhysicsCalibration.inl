#include "AircraftWheelStaticSupport.h"

namespace
{
struct GroundCase
{
    QString name;
    double mass, speed = 0, sink = 0, height = .01, brake = 0, steering = 0;
    double leftGrip = 1, rightGrip = 1;
    int seconds = 12, hz = 60;
    bool antiSkid = true, takeoff = false, dump = false, schedule = false;
    double pitchSlope = 0, crossSlope = 0;
    bool normalLaw = false;
    bool approachModes = false;
};

std::vector<GroundCase> groundCases(Aircraft type)
{
    const bool cirrus = type == Aircraft::SR22;
    const auto masses = type == Aircraft::A320 ? std::array{42800.,55000.,62500.}
        : type == Aircraft::A380 ? std::array{350000.,400000.,500000.}
        : std::array{1250.,1400.,1600.};
    const double landing = cirrus ? 42 : type == Aircraft::A320 ? 67 : 77;
    std::vector<GroundCase> result;
    for (double mass : masses)
    {
        result.push_back({"Parked",mass,0,0,.01,1});
        const int takeoffSeconds = type == Aircraft::A380 && mass == 500000 ? 65 : 45;
        result.push_back({"Takeoff",mass,0,0,.01,0,0,1,1,takeoffSeconds,60,true,true});
        result.push_back({"Rollout",mass,landing,0,.01,1,0,1,1,31});
        result.push_back({"Rollout_partial",mass,landing,0,.01,.45,0,1,1,31});
    }
    const auto mass = masses[1];
    for (const auto slope : {std::pair{2.,0.},std::pair{0.,2.},std::pair{2.,2.}})
    {
        GroundCase parked{QStringLiteral("Slope_%1_%2").arg(slope.first).arg(slope.second),mass,0,0,.01,1};
        parked.pitchSlope=slope.first;
        parked.crossSlope=slope.second;
        result.push_back(parked);
    }
    result.push_back({"Coast",mass,landing,0,.01,0,0,1,1,30});
    result.push_back({"Taxi_release_restart",mass,0,0,.01,1,0,1,1,24});
    result.push_back({"Taxi_left",mass,6,0,.01,0,23});
    result.push_back({"Taxi_right",mass,6,0,.01,0,-23});
    result.push_back({"Taxi_reversal",mass,6,0,.01,.25,20});
    result.push_back({"Taxi_differential_left",mass,8,0,.01,.35});
    result.push_back({"Taxi_differential_right",mass,8,0,.01,.35});
    for (int hz : {60,120,240})
    {
        result.push_back({"Drop",mass,0,1.5,.45,0,0,1,1,8,hz});
        result.push_back({"Touchdown",mass,landing,1.5,.45,0,0,1,1,10,hz});
    }
    result.push_back({"Wet",mass,landing,0,.01,1,0,.52,.52,34});
    result.push_back({"Split",mass,landing,0,.01,1,0,1,.52,30});
    if (!cirrus)
    {
        result.push_back({"Wet_anti_skid_off",mass,landing,0,.01,1,0,.52,.52,34,60,false});
        result.push_back({"Dump_manual",mass,landing,0,.01,1,0,1,1,31,60,true,false,true});
        result.push_back({"Landing_auto_dump",mass,landing,1.25,1.2,1,0,1,1,32,60,true,false,false,true});
        result.push_back({"Rejected_takeoff",mass,landing*.75,0,.01,1,0,1,1,32,60,true,false,false,true});
        result.push_back({"Touchdown_go_around",mass,landing,1.25,1.2,0,0,1,1,20,60,true,false,false,true});
    }
    return result;
}

bool groundMathChecks()
{
    using namespace AircraftWheel;
    if (normalLoad(-.01,.4,5,100000,5000,20000) != 0 ||
        normalLoad(.04,.4,-10,100000,5000,20000) != 0 ||
        normalLoad(.1,.4,0,100000,5000,20000) != 10000)
        return false;
    Parameters p{28,.72,.014,1.1,0,true};
    for (int sign : {-1,1})
        for (double rate : {60.,120.,240.})
        {
            Contact sample;
            sample.normal = 20000;
            sample.surfaceFriction = p.friction;
            sample.speed = 40*sign;
            sample.lateralSpeed = 4;
            double work = 0;
            const double radius = .6;
            for (int t = 0; t < rate; ++t)
            {
                resolveTyre(sample,p,1/rate,radius,20000,true);
                if (sample.lateral > 0 || std::hypot(sample.longitudinal,sample.lateral) >
                    sample.surfaceFriction*sample.normal + 1e-8)
                    return false;
                work += sample.longitudinal * sample.speed / rate;
            }
            if (work >= 0 || sample.omega * sign <= 0)
                return false;
            sample.normal = 0;
            sample.brakeRequest = 1;
            resolveTyre(sample,p,1/rate,radius,20000,true);
            if (sample.longitudinal != 0 || sample.lateral != 0 || sample.brakeTorque != 0)
                return false;
        }
    return true;
}

void groundProbe(Aircraft type, const GroundCase& test, const QDir& output, bool legacy,
                 ValidationTable& manifest, ValidationTable& geometry, ValidationTable& performance,
                 const Atmosphere::Settings& wind = {})
{
    auto aircraft = create(type);
    if (!aircraft || !aircraft->ready())
        throw std::runtime_error("Ground test aircraft could not initialise.");
    auto& body = aircraft->body();
    body.reset();
    aircraft->setGroundSlope(test.pitchSlope,test.crossSlope);
    auto& atmosphere=aircraft->testAtmosphere();
    atmosphere.field().configure(wind,testOrigin,atmosphere.seconds());
    const auto aircraftName = QString::fromLatin1(profile(type).name);
    const auto id = QStringLiteral("%1_%2_%3_%4Hz").arg(aircraftName,test.name)
        .arg(test.mass,0,'f',0).arg(test.hz);
    const bool rejected = test.name=="Rejected_takeoff";
    const bool goAround = test.name=="Touchdown_go_around";
    const int configuration = rejected ? (type==Aircraft::A320 ? 2 : 3)
        : test.takeoff ? (type==Aircraft::SR22 ? 1 : 3) : (type==Aircraft::SR22 ? 2 : 4);
    const auto initial = FlightCalibration::Input{type,A320TrimCase::Approach,test.mass,1000,
        type==Aircraft::SR22 ? 85. : 150.,configuration,-3,true};
    const auto calibrated = conditionFor(initial);
    if (!calibrated)
        throw std::runtime_error("Ground test seed is outside the calibration configuration envelope.");
    auto condition = *calibrated;
    condition.altitudeM = 0;
    condition.tasMps = test.speed;
    condition.flightPathDeg = RadiansToDegrees(std::atan2(-test.sink,test.speed));
    if (test.speed > 0)
        condition.tasMps = std::hypot(test.speed,test.sink);
    A320TrimPoint point{};
    setPose(body,condition,point,GPSLocation(testOrigin,0),0,{},{});
    const double power = rejected ? 1 : 0;
    if (!aircraft->configure(condition,100*power))
        throw std::runtime_error("Ground test configuration failed.");
    aircraft->applyControls({},true);

    std::vector<WheelSpringForceGenerator*> wheels;
    std::vector<QString> labels;
    for (auto& [label,force] : body.forceGeneratorMap())
        if (auto* wheel = dynamic_cast<WheelSpringForceGenerator*>(force))
        {
            labels.push_back(QString::fromStdString(label));
            wheels.push_back(wheel);
        }
    const auto mode = type == Aircraft::A380
        ? AircraftWheel::StaticSupportMode::AuthoredGeometry : AircraftWheel::StaticSupportMode::NominalTravel;
    const auto support = AircraftWheel::staticSupport(wheels,body.cg(),test.mass*gravity,mode);
    if (wheels.size()<3)
        throw std::runtime_error("Ground test requires at least three gear assemblies.");
    const auto nose = *std::min_element(wheels.begin(),wheels.end(),[](auto* a,auto* b) {
        return a->getContactPoint().z < b->getContactPoint().z;
    });
    double lowest = 0;
    std::vector<Vector3D> initialContacts;
    for (std::size_t index=0; index<wheels.size(); ++index)
    {
        auto* wheel = wheels[index];
        auto& spring = wheel->spring();
        const auto& params = spring.aircraftWheelParameters();
        const auto local = support.empty() || legacy ? spring.equilibriumContactPosition(wheel->getContactPoint()) :
            support[index].point;
        initialContacts.push_back(local);
        const auto position = GPSLocation(body.toNonLocalTranslateFrame(local));
        lowest = std::min(lowest,static_cast<double>(position._height));
        if (test.name=="Parked" && test.mass==groundCases(type).front().mass)
        {
            QStringList fields{aircraftName,labels[index]};
            vectorFields(fields,wheel->getContactPoint());
            vectorFields(fields,spring.aircraftUnloadedPoint(wheel->getContactPoint()));
            numbers(fields,{spring.getWheelRadius(),spring.aircraftStroke(),spring.aircraftSpringStiffness(),
                legacy ? 0 : params.inertia,legacy ? spring.groundFrictionCoefficient() : params.friction,
                legacy ? 0 : params.rollingResistance,legacy ? 0 : params.brakeForcePerDesignLoad});
            geometry.row(fields);
        }
        if (legacy)
            spring.configureAircraftWheel({});
        const double x = wheel->getContactPoint().x;
        spring.setAircraftSurfaceGrip(x<0 ? test.leftGrip : x>0 ? test.rightGrip : 1);
        spring.setAircraftAntiSkid(test.antiSkid);
        spring.setWheelSpeed(-test.speed * (test.sink==0));
    }
    auto start = GPSLocation(testOrigin,-lowest+test.height-(legacy ? AircraftWheel::legacyHeightBias : 0));
    const auto groundRotation = MathSupport<double>::MakeQOrientation(
        Vector3D(test.pitchSlope,0,test.crossSlope));
    const auto surfaceUp=QVRotate(groundRotation,Vector3D(0,1,0));
    if (!legacy && !support.empty())
    {
        Vector3D mean;
        for (const auto& sample:initialContacts)
            mean+=sample;
        mean/=static_cast<double>(initialContacts.size());
        double xx=0,zz=0,xz=0,xy=0,zy=0;
        for (const auto& sample:initialContacts)
        {
            const auto d=sample-mean;
            xx+=d.x*d.x;
            zz+=d.z*d.z;
            xz+=d.x*d.z;
            xy+=d.x*d.y;
            zy+=d.z*d.y;
        }
        const double determinant=xx*zz-xz*xz;
        const double pitch=RadiansToDegrees(std::atan((zy*xx-xy*xz)/determinant));
        const double bank=-RadiansToDegrees(std::atan((xy*zz-zy*xz)/determinant));
        const auto attitude=groundRotation*MathSupport<double>::MakeQOrientation(Vector3D(pitch,0,bank));
        const auto offset=body.cg()+QVRotate(attitude,mean-body.cg());
        start=GPSLocation(testOrigin,static_cast<float>(test.height-(surfaceUp*offset)/surfaceUp.y));
        setPose(body,condition,point,start,0,{},{});
        body.setOrientation(start.makeQOrientation()*attitude);
        body.GSRigidBody::update(0);
    }
    else
        setPose(body,condition,point,start,0,{},{});

    if (test.speed == 0 && test.sink > 0)
        body.setVelocity(QVRotate(body.getQGps(),Vector3D(0,-test.sink,0)));
    auto* airbus = dynamic_cast<TrackerAirbusRigidBody*>(&body);
    if (airbus)
    {
        if (test.normalLaw)
        {
            auto settings=airbus->flightControlSettings();
            settings.law=AirbusFBW::Law::Normal;
            settings.automaticTrim=test.approachModes;
            settings.flare=test.approachModes;
            airbus->setFlightControlSettings(settings);
        }
        if (test.dump)
            for (unsigned i=0;i<airbus->spoilerCount();++i)
                airbus->setSpoilerRequest(i,1);
        if (test.schedule)
        {
            airbus->setSpoilerSchedulingActive(true);
            airbus->spoilerController().armed = true;
        }
    }
    const bool fixture = test.normalLaw || (!legacy && (test.name=="Wet" || (test.name=="Touchdown" && test.hz==60)));
    if (fixture)
    {
        body.getFlightRecorder().reset();
        body.getFlightRecorder().recordInitialSample();
    }
    const auto groundHeader=QStringLiteral(
        "time_s,speed_mps,vertical_mps,distance_m,lateral_m,pitch_deg,roll_deg,heading_deg,yaw_rate_deg_s,"
        "fx_N,fy_N,fz_N,mx_Nm,my_Nm,mz_Nm,engine_thrust_N,aero_lift_N,aero_drag_N,total_normal_N,"
        "assembly,expected_static_N,normal_N,compression_m,compression_rate_mps,wheel_rpm,slip,"
        "lateral_speed_mps,fx_tyre_N,fy_tyre_N,brake_request,brake_torque_Nm,brake_pressure,surface_mu,"
        "steering_request_deg,steering_deg,spoiler_eligible");
    const auto columns=groundHeader+(test.normalLaw ? QStringLiteral(
        ",fbw_phase,fbw_blend,fbw_flags,fbw_wow,pilot_pitch,elevator_target_deg,elevator_actual_deg") : QString{});
    ValidationTable telemetry(output,id,columns.toLatin1().constData());
    double maxNormal=0,maxStroke=0,finalSpeed=test.speed,travel=0,minimumSpeed=test.speed;
    double firstContact=-1,airborneAfterContact=-1,stopped=-1;
    std::vector<double> elapsed;
    elapsed.reserve(test.seconds*test.hz);
    QString status="Completed";
    bool snapshotWasAirborne=false;
    const double dt=1.0/test.hz;
    for (int tick=0; tick<test.seconds*test.hz; ++tick)
    {
        const double seconds=tick*dt;
        double brake = test.brake;
        double steering = test.steering;
        double elevator=0;
        if (test.name=="Taxi_release_restart")
        {
            body.setPower(seconds<3 || (seconds>10 && seconds<16) ? 0 : type==Aircraft::SR22 ? 14 : 25);
            brake = seconds<3 || (seconds>10 && seconds<16);
        }
        if (test.name=="Taxi_reversal" && seconds>4)
            steering = -steering;
        if (test.takeoff && airborneAfterContact>=0 && seconds-airborneAfterContact>=5 &&
            snapshotWasAirborne)
            break;
        if (test.takeoff)
        {
            body.setPower(100);
            const double rotate = type==Aircraft::SR22 ? 38 : type==Aircraft::A320 ? 70 : 78;
            Controls controls{};
            if (finalSpeed>rotate)
                // Verified by the baseline elevator-pulse responses. Positive
                // elevator is nose-up on SR22 and nose-down on both Airbuses.
                controls.elevator = type==Aircraft::SR22 ? 9 : -8;
            elevator=controls.elevator;
            if (!test.normalLaw)
                aircraft->applyControls(controls,false);
        }
        if (rejected)
        {
            const bool abort = seconds>=1.5;
            body.setPower(abort ? 0 : 100);
            brake = abort ? 1 : 0;
        }
        if (goAround)
        {
            const bool advanceThrust = firstContact>=0 && seconds-firstContact>=1.5;
            body.setPower(advanceThrust ? 85 : 0);
            if (advanceThrust)
            {
                Controls controls{};
                controls.elevator = -6;
                elevator=controls.elevator;
                if (!test.normalLaw)
                    aircraft->applyControls(controls,false);
            }
        }
        if (airbus && test.normalLaw)
        {
            const AirbusFBW::Axes axes{-elevator/airbus->flightControlParameters().elevatorTravel,0,0};
            airbus->setFlightControlPilot({axes,axes,{}});
        }
        for (auto* wheel : wheels)
        {
            auto& spring = wheel->spring();
            const double x = wheel->getContactPoint().x;
            const bool leftOnly = test.name=="Taxi_differential_left";
            const bool rightOnly = test.name=="Taxi_differential_right";
            const double amount = wheel==nose || (leftOnly && x>=0) || (rightOnly && x<=0) ? 0 : brake;
            spring.setAircraftBrake(amount);
            spring.setDrivingState(amount>0 ? SpringModel::DrivingState::BRAKE : SpringModel::DrivingState::NEUTRAL);
            if (wheel==nose)
                spring.setSteeringAngle(steering);
        }
        const auto before=std::chrono::steady_clock::now();
        aircraft->step(dt);
        elapsed.push_back(std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-before).count());
        const auto& snapshot=aircraft->snapshot();
        const auto velocity=QVRotate(~body.getQGps(),body.velocity());
        finalSpeed=velocity.MagnitudeXZ();
        minimumSpeed=std::min(minimumSpeed,finalSpeed);
        travel+=finalSpeed*dt;
        const auto offset=QVRotate(~start.makeQOrientation(),body.getGPSLocation().position()-start.position());
        if (!std::isfinite(finalSpeed) || !finite(snapshot.total.force) ||
            std::abs(snapshot.attitudeDeg.x)>35 || std::abs(snapshot.attitudeDeg.y)>45 ||
            snapshot.altitude < -4 || finalSpeed>160 || snapshot.altitude>160)
        {
            status="Flight guard";
            qWarning().noquote()<<id<<"guard at"<<seconds<<"s, speed"<<finalSpeed<<"altitude"<<snapshot.altitude
                <<"pitch/bank"<<snapshot.attitudeDeg.x<<snapshot.attitudeDeg.y
                <<"force"<<QString::fromStdString(snapshot.total.force.toString());
            if (tick>0)
                break;
        }
        double normal=0;
        const auto up=QVRotate(~body.getGroundOrientation(),surfaceUp);
        for (auto* wheel:wheels)
        {
            const auto& spring=wheel->spring();
            normal+=legacy ? (wheel->spring().isGroundContact() ?
                std::max(0.,wheel->getAppliedForce()*up) : 0.) : spring.aircraftContact().normal;
            maxStroke=std::max(maxStroke,spring.aircraftContact().compression);
        }
        snapshotWasAirborne = normal < test.mass*gravity*.005 && snapshot.altitude > 4;
        maxNormal=std::max(maxNormal,normal);
        if (normal>test.mass*gravity*.025 && firstContact<0)
            firstContact=seconds+dt;
        if (firstContact>=0 && normal<test.mass*gravity*.005 && airborneAfterContact<0)
            airborneAfterContact=seconds+dt;
        if (stopped<0 && test.speed>1 && finalSpeed<.5)
            stopped=seconds+dt;
        if (tick%(test.hz/20))
            continue;
        if (fixture)
            aircraft->record(.05);
        const auto aero=snapshot.total.force-load(snapshot,ForceGroup::Gravity).wrench.force-propulsion(snapshot);
        Vector3D wheelForce;
        for (auto* wheel:wheels)
            wheelForce+=wheel->getAppliedForce();
        for (std::size_t i=0;i<wheels.size();++i)
        {
            auto* wheel=wheels[i];
            auto& spring=wheel->spring();
            const auto& contact=spring.aircraftContact();
            QStringList values;
            numbers(values,{seconds+dt,finalSpeed,velocity.y,travel,offset.x,snapshot.attitudeDeg.x,
                snapshot.attitudeDeg.y,snapshot.attitudeDeg.z,RadiansToDegrees(body.angularVelocity().y)});
            vectorFields(values,snapshot.total.force);
            vectorFields(values,snapshot.total.moment);
            numbers(values,{propulsion(snapshot).Magnitude(),(aero-wheelForce)*up,
                -(aero-wheelForce)*pathAlong(snapshot),normal});
            values<<labels[i];
            numbers(values,{support.empty() ? 0 : support[i].normal,legacy ? std::max(0.,wheel->getAppliedForce()*up) :
                contact.normal,contact.compression,contact.compressionRate,
                -spring.getWheelSpeed()/spring.getWheelRadius()*60/(2*3.141592653589793),contact.slip,
                contact.lateralSpeed,contact.longitudinal,contact.lateral,contact.brakeRequest,contact.brakeTorque,
                contact.brakePressure,contact.surfaceFriction,spring.aircraftSteeringRequest(),spring.getSteeringAngle(),
                airbus && airbus->spoilerController().groundEligible ? 1.0 : 0.0});
            if (airbus && test.normalLaw)
            {
                const auto& d=airbus->flightControlDiagnostic();
                const auto& m=airbus->flightControlMeasurements();
                numbers(values,{double(d.phase),d.blend,double(d.flags),d.wow ? 1. : 0.,
                    airbus->flightControlPilot().processed.pitch,d.command.pitch,m.actual.pitch});
            }
            telemetry.row(values);
        }
    }
    if (status=="Completed" && test.takeoff && !snapshotWasAirborne)
        status="Liftoff not sustained";
    if (status=="Completed" && rejected && airborneAfterContact>=0)
        status="Ground contact lost during reject";
    telemetry.finish();
    QString fixtureStatus;
    if (fixture)
    {
        const auto path=output.filePath(id+".bin");
        fixtureStatus="Save failed";
        if (ReplayLibrary::save(body,path,QStringLiteral("LXGB")))
        {
            fixtureStatus="Read-back failed";
            auto destination=create(type);
            auto& reader=destination->body().getFlightRecorder();
            const auto info=DataRecorder::inspect(path);
            if (info && reader.accepts(*info) && reader.load(path.toStdString()) && reader.seek(info->duration))
            {
                const auto expected=body.getFlightRecorder().worldPositionAt(info->duration);
                const auto readBack=reader.worldPositionAt(info->duration);
                if (expected && readBack && (*expected-*readBack).Magnitude()<1e-6)
                    fixtureStatus="Saved and verified";
            }
        }
    }
    QStringList summary{id,aircraftName,test.name,status,fixtureStatus};
    numbers(summary,{test.mass,static_cast<double>(test.hz),test.speed,test.sink,finalSpeed,minimumSpeed,travel,firstContact,
        airborneAfterContact,stopped,maxNormal,maxStroke,body.Height()});
    manifest.row(summary);
    if (!elapsed.empty())
    {
        std::sort(elapsed.begin(),elapsed.end());
        auto percentile=[&](double q){return elapsed[static_cast<std::size_t>(q*(elapsed.size()-1))];};
        QStringList timing{id};
        numbers(timing,{static_cast<double>(elapsed.size()),percentile(.5),percentile(.95),percentile(.99)});
        performance.row(timing);
    }
}

bool a380HeavyParkingCheck()
{
    auto aircraft = create(Aircraft::A380);
    if (!aircraft || !aircraft->ready())
        return false;
    auto& body = aircraft->body();
    std::vector<WheelSpringForceGenerator*> wheels;
    for (const auto& entry : body.forceGeneratorMap())
        if (auto* wheel = dynamic_cast<WheelSpringForceGenerator*>(entry.second))
            wheels.push_back(wheel);
    const double weight = 500000 * gravity;
    const auto support = AircraftWheel::staticSupport(wheels, body.cg(), weight,
        AircraftWheel::StaticSupportMode::AuthoredGeometry);
    if (support.size() != 5)
        return false;

    double totalLoad = 0;
    Vector3D moment;
    int bumpStopContacts = 0;
    for (std::size_t i = 0; i < wheels.size(); ++i)
    {
        auto& spring = wheels[i]->spring();
        const auto unloaded = spring.aircraftUnloadedPoint(wheels[i]->getContactPoint());
        const double compression = support[i].point.y - unloaded.y;
        const double load = AircraftWheel::normalLoad(compression, spring.aircraftStroke(), 0,
            spring.aircraftSpringStiffness(), 0, gravity * spring.channelMass());
        if (load <= 0 || std::abs(load - support[i].normal) > .001)
            return false;
        if (compression > spring.aircraftStroke())
        {
            if (unloaded.z <= 0 || compression - spring.aircraftStroke() > .005)
                return false;
            ++bumpStopContacts;
        }
        totalLoad += load;
        moment += (unloaded - body.cg()) ^ Vector3D(0,load,0);
    }
    return bumpStopContacts == 2 && std::abs(totalLoad - weight) < .001 &&
        moment.Magnitude() < .02;
}
}

int FlightCalibration::runGroundCalibration(const QString& directory,bool legacy,bool mathsOnly)
{
    if (!groundMathChecks())
    {
        qCritical("Ground tyre invariants failed.");
        return 1;
    }
    if (mathsOnly)
    {
        if (!a380HeavyParkingCheck())
        {
            qCritical("A380 heavy parking support check failed.");
            return 1;
        }
        return 0;
    }
    try
    {
        if (directory.isEmpty() || QFileInfo::exists(directory) || !QDir().mkpath(directory))
            throw std::runtime_error("Choose a new ground calibration directory.");
        const QDir out(directory);
        ValidationTable manifest(out,"TestManifest",
            "id,aircraft,scenario,status,replay,mass_kg,hz,initial_speed_mps,sink_mps,final_speed_mps,"
            "minimum_speed_mps,distance_m,first_contact_s,first_all_clear_after_contact_s,first_stop_s,"
            "peak_total_normal_N,peak_stroke_m,final_altitude_m");
        ValidationTable geometry(out,"GearGeometryAudit",
            "aircraft,assembly,attach_x_m,attach_y_m,attach_z_m,unloaded_x_m,unloaded_y_m,unloaded_z_m,"
            "radius_m,stroke_m,stiffness_N_m,inertia_kg_m2,peak_mu,rolling_resistance,brake_force_design_load_ratio");
        ValidationTable performance(out,"GroundStepTiming","id,steps,median_us,p95_us,p99_us");
        for (const auto type : {Aircraft::A320,Aircraft::A380,Aircraft::SR22})
            for (const auto& test : groundCases(type))
            {
                qInfo().noquote()<<profile(type).name<<test.name<<test.mass<<test.hz;
                groundProbe(type,test,out,legacy,manifest,geometry,performance);
            }
        manifest.finish();
        geometry.finish();
        performance.finish();
        return 0;
    }
    catch (const std::exception& error)
    {
        qCritical("Ground calibration: %s",error.what());
        return 2;
    }
}
