namespace
{
Atmosphere::Settings uniformTestWind(Vector3D tangent)
{
    Atmosphere::Settings settings;
    settings.source=Atmosphere::Source::Manual;
    settings.layerCount=1;
    settings.layers[0]={0,tangent};
    return settings;
}

void windRequire(bool ok,const char* failure)
{
    if (!ok)
        throw std::runtime_error(failure);
}

void testAtmosphereField(const QDir* output)
{
    const GPSLocation origin(36.1512,-5.3497,0);
    const auto p=origin.position();
    const auto east=QVRotate(origin.makeQOrientation(),Vector3D(1,0,0));
    Atmosphere::Field field;
    windRequire(field.sample(p,500).total()==Vector3D{} && !field.active(),"Calm field was not zero");
    std::unique_ptr<ValidationTable> checks;
    if (output)
        checks=std::make_unique<ValidationTable>(*output,"WindDirectionTests",
            "case,expected_east_mps,expected_up_mps,expected_south_mps,east_mps,up_mps,south_mps");
    const std::array<Vector3D,4> compass{{{0,0,10},{-10,0,0},{0,0,-10},{10,0,0}}};
    for (unsigned i=0; i<compass.size(); ++i)
    {
        field.configure(uniformTestWind(Atmosphere::fromMeteorological(i*90.,10/Atmosphere::metresPerSecondPerKnot)),origin,0);
        const auto w=field.sample(p,0).total();
        const auto local=QVRotate(~origin.makeQOrientation(),w);
        windRequire((local-compass[i]).Magnitude()<1e-9,"Wind cardinal or world rotation error");
        for (double heading : {0.,45.,90.,175.})
        {
            const auto orientation=origin.makeQOrientation(7,heading,-12);
            windRequire((QVRotate(orientation,QVRotate(~orientation,w))-w).Magnitude()<1e-9,"Body transform error");
        }
        if (checks)
        {
            QStringList row{QString::number(i*90)};
            vectorFields(row,compass[i]);
            vectorFields(row,local);
            checks->row(row);
        }
    }
    if (checks) checks->finish();
    windRequire(std::abs(Atmosphere::fromMeteorological(0,60).z-1852./60.)<1e-12,"Knot conversion error");
    windRequire(std::abs(Atmosphere::crabHeading(origin,0,50,10.*east)+RadiansToDegrees(std::asin(.2)))<1.e-10,
        "Crosswind crab sign error");

    auto settings=uniformTestWind(Atmosphere::fromMeteorological(350,20));
    settings.layers[1]={1000,Atmosphere::fromMeteorological(10,20,4)};
    settings.layerCount=2;
    settings.gust={{3,4,0},5,8,20};
    field.configure(settings,origin,0);
    const auto middle=GPSLocation(origin,500).position();
    const auto sample=field.sample(middle,0);
    const auto mid=Atmosphere::toGeographic(middle,sample.mean);
    windRequire(std::abs(mid.x)<1e-10 && std::abs(mid.y-2)<1e-10 && mid.z>10,"Vector profile interpolation error");
    windRequire(field.sample(p,5).gust.Magnitude()<1e-9 && std::abs(field.sample(p,9).gust.Magnitude()-5)<1e-9 &&
        field.sample(p,13).gust.Magnitude()<1e-9,"Gust shape or duration error");
    windRequire(field.sample(p+east*40.,5.1).gust.Magnitude()==0 &&
        std::abs(field.sample(p+east*40.,11).gust.Magnitude()-5)<1e-9,"Gust propagation error");
    if (output)
    {
        ValidationTable profile(*output,"MeanWindProfileTests","altitude_msl_m,east_mps,up_mps,south_mps");
        for (float h:{0.f,100.f,250.f,500.f,750.f,900.f,1000.f,1500.f})
        {
            const auto point=GPSLocation(origin,h).position();
            QStringList row{decimal(h)};
            vectorFields(row,Atmosphere::toGeographic(point,field.sample(point,0).mean));
            profile.row(row);
        }
        profile.finish();
        ValidationTable gust(*output,"GustShapeTests","seconds,origin_total_gust_mps,east_40m_total_gust_mps");
        for (int i=0;i<=80;++i)
        {
            const double t=i*.25;
            QStringList row;
            numbers(row,{t,field.sample(p,t).gust.Magnitude(),field.sample(p+east*40.,t).gust.Magnitude()});
            gust.row(row);
        }
        gust.finish();
    }
    settings=uniformTestWind({0,0,4});
    settings.source=Atmosphere::Source::Metar;
    field.configure(settings,origin,0);
    const auto fixed=EnvironmentWeather::decodeSurfaceWind({{"wdir",90},{"wspd",12},{"wgst",20}});
    const auto variable=EnvironmentWeather::decodeSurfaceWind({{"wdir","VRB"},{"wspd",6}});
    const auto missing=EnvironmentWeather::decodeSurfaceWind({});
    const auto invalid=EnvironmentWeather::decodeSurfaceWind({{"wdir",361},{"wspd",15}});
    const auto calm=EnvironmentWeather::decodeSurfaceWind({{"wspd",0}});
    windRequire(fixed.valid && fixed.peakKnots==20 && variable.valid && variable.variable && !missing.valid && !invalid.valid &&
        calm.valid && calm.speedKnots==0,"METAR validity error");
    field.setSurfaceReport(fixed,0);
    windRequire(field.sample(p,0).mean.Magnitude()==0,"METAR blend onset discontinuity");
    const auto later=field.sample(p,12);
    windRequire(std::abs(later.mean.Magnitude()-12*Atmosphere::metresPerSecondPerKnot)<1e-9 &&
        later.gust.Magnitude()<=8*Atmosphere::metresPerSecondPerKnot,"METAR peak interpretation error");
    field.setSurfaceReport(variable,12);
    windRequire((field.sample(p,12).mean-later.mean).Magnitude()<1e-9 &&
        std::abs(field.sample(p,24).mean.Magnitude()-6*Atmosphere::metresPerSecondPerKnot)<1e-9,"Variable wind blend error");
    field.setSurfaceReport(invalid,24);
    windRequire(field.sample(p,36).total().Magnitude()==0,"Invalid METAR calm fallback error");
    if (output)
    {
        ValidationTable metar(*output,"METARIntegrationTests","case,valid,variable,speed_kt,reported_peak_kt");
        const std::array reports{fixed,variable,missing,invalid,calm};
        const std::array labels{"fixed","variable","missing","invalid","calm"};
        for (std::size_t i=0;i<reports.size();++i)
        {
            const auto& r=reports[i];
            QStringList row{QString::fromLatin1(labels[i])};
            numbers(row,{double(r.valid),double(r.variable),r.speedKnots,r.peakKnots});
            metar.row(row);
        }
        metar.finish();
    }

    settings=uniformTestWind({});
    settings.turbulenceRms=1.4;
    settings.seed=72431;
    field.configure(settings,origin,0);
    Weather clock;
    clock.field().configure(settings,origin,0);
    const auto original=field.sample(p,21.).turbulence;
    for (int i=400;i>=0;--i)
        field.sample(p+east*double(i),i*.17);
    windRequire(field.sample(p,21.).turbulence==original,"Query order affected the wind");
    windRequire(clock.windVelocityWorld(p)==clock.windVelocityWorld(p),"Static simulation clock error");
    for (const int rate:{60,120,240})
    {
        Weather stepped;
        stepped.field().configure(settings,origin,0);
        for (int i=0;i<rate*21;++i) stepped.advance(1./rate);
        stepped.advance(0);
        windRequire((stepped.windVelocityWorld(p)-original).Magnitude()<1e-9,"Sample depends on timestep");
    }
    auto different=settings;
    ++different.seed;
    Atmosphere::Field comparison;
    comparison.configure(different,origin,0);
    windRequire((comparison.sample(p,21.).turbulence-original).Magnitude()>1e-3,"Seed did not change the sample");
    double x=0;
    Vector3D sum, squares;
    constexpr int count=60000;
    const std::array separations{2.,11.67,34.1,79.75,160.,320.,640.};
    const std::array lags{.25,1.,4.,10.,30.,60.};
    std::array<double,separations.size()> spatial{};
    std::array<double,lags.size()> temporal{};
    for (int i=0; i<count; ++i)
    {
        const double t=i/10.;
        const auto v=field.sample(p,t).turbulence;
        const auto local=Atmosphere::toGeographic(p,v);
        sum+=local;
        squares+=Vector3D(local.x*local.x,local.y*local.y,local.z*local.z);
        x+=v*v;
        windRequire(v.Magnitude() <= 9*settings.turbulenceRms,"Unbounded turbulence sample");
        for (std::size_t j=0;j<spatial.size();++j)
            spatial[j]+=v*field.sample(p+east*separations[j],t).turbulence;
        for (std::size_t j=0;j<temporal.size();++j)
            temporal[j]+=v*field.sample(p,t+lags[j]).turbulence;
    }
    const auto mean=sum/double(count);
    const auto rms=Vector3D(std::sqrt(squares.x/count),std::sqrt(squares.y/count),std::sqrt(squares.z/count));
    windRequire(mean.Magnitude()<.10 && std::abs(rms.x-1.4)<.25 && std::abs(rms.z-1.4)<.25 &&
        std::abs(rms.y-.91)<.2 && spatial[0]/x>.995 && spatial.back()<spatial[1],"Turbulence statistics outside tolerance");
    if (output)
    {
        ValidationTable statistics(*output,"TurbulenceStatistics","axis,mean_mps,rms_mps,expected_rms_mps,samples");
        statistics.row({"East",decimal(mean.x),decimal(rms.x),"1.4",QString::number(count)});
        statistics.row({"Up",decimal(mean.y),decimal(rms.y),"0.91",QString::number(count)});
        statistics.row({"South",decimal(mean.z),decimal(rms.z),"1.4",QString::number(count)});
        statistics.finish();
        ValidationTable space(*output,"SpatialCorrelationTests","separation_m,normalized_dot_correlation");
        for (std::size_t j=0;j<spatial.size();++j)
            space.row({decimal(separations[j]),decimal(spatial[j]/x)});
        space.finish();
        ValidationTable time(*output,"TemporalConsistencyTests","lag_s,normalized_dot_correlation");
        for (std::size_t j=0;j<temporal.size();++j)
            time.row({decimal(lags[j]),decimal(temporal[j]/x)});
        time.finish();
    }
}
}
namespace
{
void windPerformance(const QDir& out)
{
    const GPSLocation origin(36.1512,-5.3497);
    const auto start=origin.position();
    const auto east=QVRotate(origin.makeQOrientation(),Vector3D(1,0,0));
    ValidationTable table(out,"AtmosphericPerformance","case,samples,p50_ns_per_sample,p95_ns_per_sample,p99_ns_per_sample,field_bytes");
    for (int kind=0;kind<3;++kind)
    {
        auto settings=kind==0 ? Atmosphere::Settings{} : uniformTestWind({4,0,8});
        if (kind==2) settings.turbulenceRms=1.4;
        Weather atmosphere;
        atmosphere.field().configure(settings,origin,0);
        std::array<double,64> durations{};
        double checksum=0;
        constexpr int samplesPerBatch=1800;
        for (std::size_t batch=0;batch<durations.size();++batch)
        {
            atmosphere.advance(1./60.);
            const auto before=std::chrono::steady_clock::now();
            for (int sample=0;sample<samplesPerBatch;++sample)
                checksum+=atmosphere.windVelocityWorld(start+east*double(sample%80)).x;
            const auto elapsed=std::chrono::steady_clock::now()-before;
            durations[batch]=std::chrono::duration<double,std::nano>(elapsed).count()/samplesPerBatch;
        }
        windRequire(std::isfinite(checksum),"Wind performance checksum invalid");
        std::sort(durations.begin(),durations.end());
        const std::array labels{"Calm","Mean","Turbulence"};
        QStringList row{QString::fromLatin1(labels[kind])};
        numbers(row,{double(durations.size()*samplesPerBatch),durations[31],durations[60],durations[62],
            double(sizeof(Atmosphere::Field))});
        table.row(row);
    }
    table.finish();
}

class HarrierWindProbe final : public HarrierJSONRigidBody
{
public:
    HarrierWindProbe() : HarrierJSONRigidBody("Harrier:Harrier_EGLL")
    {
        setCG(Vector3F(-0.0216314923f,1.9121238f,0.0547661632f).toDouble());
        setInertiaMatrix(static_cast<JSONRigidBody&>(*this).physicalInertia().toDouble());
        onInitialise(&world);
    }
    IsolatedTerrain world;
    AerodynamicCapture capture;
private:
    AerodynamicCapture* takeAerodynamicCapture() override { return &capture; }
    ForceGroup aerodynamicGroup(const GSForceGenerator& generator) const override
    {
        if (&generator==&_left_wing) return ForceGroup::LeftWing;
        if (&generator==&_right_wing) return ForceGroup::RightWing;
        if (&generator==&_left_tail_wing) return ForceGroup::LeftTail;
        if (&generator==&_right_tail_wing) return ForceGroup::RightTail;
        if (&generator==&_engineFG) return ForceGroup::LeftEngine;
        if (&generator==&_vertical_tail) return ForceGroup::Fin;
        return JSONRigidBody::aerodynamicGroup(generator);
    }
    void readAerodynamicState(AerodynamicCapture& out, double) override { readMotion(*this,out.snapshot); }
};

struct WindCase { const char* name; Vector3D wind; bool matchAir; bool parked=false; };
const std::array<WindCase,7> windCases{{
    {"Calm",{},false},{"Headwind",{0,0,10},false},{"Tailwind",{0,0,-10},false},
    {"Crosswind",{8,0,0},false},{"Updraught",{0,4,0},false},
    {"MatchedTAS",{8,2,10},true},{"StationaryWind",{0,0,10},false,true}
}};

void writeWindFixed(ValidationTable& table,ValidationTable& groups,const QString& type,const WindCase& test,
                    const AerodynamicSnapshot& state,const AerodynamicSnapshot& calm)
{
    const auto change=state.beforeIntegration-calm.beforeIntegration;
    QStringList row{type,QString::fromLatin1(test.name)};
    numbers(row,{state.tas,state.ias,state.groundSpeed,state.mach,state.aoa,state.sideslip,state.dynamicPressure});
    vectorFields(row,state.beforeIntegration.force);
    vectorFields(row,state.beforeIntegration.moment);
    numbers(row,{change.force.Magnitude(),change.moment.Magnitude()});
    table.row(row);
    for (std::size_t i=0;i<forceGroupNames.size();++i)
    {
        QStringList fields{type,QString::fromLatin1(test.name),QString::fromLatin1(forceGroupNames[i])};
        vectorFields(fields,state.components[i].wrench.force);
        vectorFields(fields,state.components[i].wrench.moment);
        groups.row(fields);
    }
    if (test.matchAir)
        windRequire(std::abs(state.tas-calm.tas)<1e-7 && change.force.Magnitude()<((type=="SR22" || type=="Harrier") ? .2 : .002) && change.moment.Magnitude()<((type=="SR22" || type=="Harrier") ? .2 : .02),
            "Matched air-relative fixed-state load mismatch");
    if (test.parked)
        windRequire(std::abs(state.tas-10.)<1e-7 &&
            (state.components[std::size_t(ForceGroup::LeftWing)].wrench.force.Magnitude()>1.),
            "Stationary airframe did not experience wind");
}

struct DisturbanceCase
{
    const char* name;
    Vector3D gust;
    double turbulence=0;
    bool normal=false, autoTrim=false, independent=false;
    double front=0;
};

void runWindFlight(const QDir& out,ValidationTable& summary,const Result& result,const QString& name,
    const DisturbanceCase& scenario,bool saveReplay)
{
    const auto type=result.input.aircraft;
    auto model=create(type);
    auto& body=model->body();
    const auto& condition=result.condition;
    const auto& point=result.sample->point;
    body.reset();
    const GPSLocation start(testOrigin,float(condition.altitudeM));
    setPose(body,condition,point,start,0,{},{});
    windRequire(model->configure(condition,point.throttlePercent),"Wind dynamic configuration");
    model->applyControls(solutionControls(type,point),true);
    model->step(0);
    auto* airbus=dynamic_cast<TrackerAirbusRigidBody*>(&body);
    const bool normal=airbus && scenario.normal;
    const bool autoTrim=normal && scenario.autoTrim;
    const bool allocate=normal && type==Aircraft::A380 && scenario.independent;
    if (normal)
    {
        AirbusFBW::Settings settings;
        settings.law=AirbusFBW::Law::Normal;
        settings.automaticTrim=autoTrim;
        settings.independentAilerons=allocate;
        airbus->setFlightControlSettings(settings);
    }
    auto settings=uniformTestWind({});
    settings.gust={scenario.gust,3,3,scenario.front};
    settings.turbulenceRms=scenario.turbulence;
    // Sample synthetic turbulence from a trimmed baseline first. The selected
    // turbulence field is steady in its statistics throughout the run.
    auto& atmosphere=model->testAtmosphere();
    atmosphere.field().configure(settings,start,atmosphere.seconds());
    if (saveReplay)
        body.startRecording();

    QString header="seconds,world_x_m,world_y_m,world_z_m,world_vx_mps,world_vy_mps,world_vz_mps,"
        "air_x_mps,air_y_mps,air_z_mps,mean_x_mps,mean_y_mps,mean_z_mps,gust_x_mps,gust_y_mps,gust_z_mps,"
        "turb_x_mps,turb_y_mps,turb_z_mps,total_x_mps,total_y_mps,total_z_mps,"
        "altitude_m,terrain_clearance_m,tas_mps,ias_proxy_mps,ground_speed_mps,mach,q_pa,pitch_deg,roll_deg,heading_deg,"
        "aoa_deg,beta_deg,ground_gamma_deg,ground_vertical_mps,wx_radps,wy_radps,wz_radps,"
        "fx_n,fy_n,fz_n,mx_nm,my_nm,mz_nm,elevator_target_deg,elevator_actual_deg,left_actual_deg,right_actual_deg,"
        "rudder_deg,stabiliser_deg,alpha_available,alpha_active,auto_trim_status,flare_phase,main_gear_contact,normal_load_g";
    for (int i=0;i<6;++i) header+=QStringLiteral(",aileron_%1_target_deg,aileron_%1_actual_deg").arg(i+1);
    ValidationTable raw(out,name,header.toLatin1().constData());
    double peakWind=0, peakBank=0, peakTasChange=0, sumWind=0, sumBank=0, peakRate=0, peakNz=0;
    int samples=0;
    double last=0;
    QString status="Completed";
    constexpr double dt=1./60.;
    for (int i=0;i<=720;++i)
    {
        if (i) model->step(dt);
        const auto& s=model->snapshot();
        last=i*dt;
        const auto clearance=body.getGPSLocation()._height;
        if (!std::isfinite(s.tas) || s.tas < 18 || !finite(body.velocity()) ||
            !finite(body.angularVelocity()) || body.angularVelocity().Magnitude()>2 || clearance<60)
        {
            status="Flight guard";
            break;
        }
        if (i%3) continue;
        const auto wind=atmosphere.field().sample(body.position(),atmosphere.seconds());
        const auto air=body.velocity()-wind.total();
        QStringList row{decimal(last)};
        for (const auto& v:{body.position(),body.velocity(),air,wind.mean,wind.gust,wind.turbulence,wind.total()})
            vectorFields(row,v);
        numbers(row,{s.altitude,clearance,s.tas,s.ias,s.groundSpeed,s.mach,s.dynamicPressure,
            s.attitudeDeg.x,s.attitudeDeg.y,s.attitudeDeg.z,s.aoa,s.sideslip,s.flightPathDeg,s.verticalSpeedMps});
        vectorFields(row,s.rates);
        vectorFields(row,s.total.force);
        vectorFields(row,s.total.moment);
        const auto controls=model->surfaces();
        const auto aero=airbus ? airbus->flightControlDiagnostic() : AirbusFBW::Diagnostic{};
        const double nz=s.total.force.y/s.mass/gravity+std::cos(DegreesToRadians(s.attitudeDeg.x))*
                       std::cos(DegreesToRadians(s.attitudeDeg.y));
        numbers(row,{double(body.hydraulics().getDeflection(controls.elevatorL)),s.elevatorLeft,s.calibrationAileron,
            double(controls.aileronR->getDeflection()),s.calibrationRudder,s.trimLeft,
            double(aero.alphaAvailable),double((aero.flags&AirbusFBW::Limiter::Alpha)!=0),
            airbus ? double(airbus->automaticTrimDiagnostic().status) : -1.,double(aero.phase),
            airbus ? double(airbus->flightControlMeasurements().wow) : 0.,nz});
        if (auto* a380=dynamic_cast<BAAirbus380JSONRigidBody*>(&body))
            for (const auto& surface:a380->aileronStates()) numbers(row,{surface.target,surface.actual});
        else for (int j=0;j<12;++j) row<<QString();
        raw.row(row);
        const double disturbance=(wind.gust+wind.turbulence).Magnitude();
        peakWind=std::max(peakWind,disturbance);
        peakBank=std::max(peakBank,std::abs(s.attitudeDeg.y));
        peakTasChange=std::max(peakTasChange,std::abs(s.tas-condition.tasMps));
        peakRate=std::max(peakRate,s.rates.Magnitude());
        peakNz=std::max(peakNz,std::abs(nz-1));
        sumWind+=disturbance*disturbance;
        sumBank+=s.attitudeDeg.y*s.attitudeDeg.y;
        ++samples;
    }
    raw.finish();
    if (saveReplay)
    {
        body.setState(JSONRigidBody::STATE::NORMAL);
        const auto path=out.filePath(name+".bin");
        QString error;
        windRequire(ReplayLibrary::save(body,path,"EGLL",{},&error),"Wind BIN save failed");
        const auto info=FlightRecorder::inspect(path);
        windRequire(info && info->version==8 && body.loadRecorder(path.toStdString()),"Wind BIN load failed");
        body.setState(JSONRigidBody::STATE::PLAYBACK);
        windRequire(body.seekPlayback(4.5) && body.instrumentWindWorld() && body.seekPlayback(0.1) &&
                    body.instrumentWindWorld(),"Wind BIN seek failed");
        body.setState(JSONRigidBody::STATE::NORMAL);
    }
    QStringList row{name,status,normal ? "Normal" : "Direct",QString::number(autoTrim),QString::number(allocate)};
    numbers(row,{last,static_cast<double>(samples),peakWind,std::sqrt(sumWind/std::max(1,samples)),
        peakBank,std::sqrt(sumBank/std::max(1,samples)),peakTasChange,peakRate,peakNz});
    summary.row(row);
}
}

int FlightCalibration::runAtmosphereValidation(const QString& directory,bool fieldOnly)
{
    try
    {
        if (fieldOnly)
        {
            testAtmosphereField(nullptr);
            return 0;
        }
        const QDir out(directory);
        windRequire(!QFileInfo::exists(directory) && QDir().mkpath(directory),"New atmosphere result directory required");
        testAtmosphereField(&out);
        windPerformance(out);
        ValidationTable fixed(out,"FixedStateWindComparison",
            "aircraft,case,tas_mps,ias_proxy_mps,ground_speed_mps,mach,aoa_deg,beta_deg,q_pa,"
            "fx_n,fy_n,fz_n,mx_nm,my_nm,mz_nm,force_delta_n,moment_delta_nm");
        ValidationTable groups(out,"FixedStateForceGroups","aircraft,case,group,fx_n,fy_n,fz_n,mx_nm,my_nm,mz_nm");
        ValidationTable calm(out,"CalmAirRegression","case,status,aoa_deg,trim_deg,throttle_pct,lift_n,drag_n");
        ValidationTable dynamic(out,"WindResponseComparison",
            "case,status,law,auto_trim,independent_ailerons,duration_s,samples,peak_wind_mps,rms_wind_mps,"
            "peak_bank_deg,rms_bank_deg,peak_tas_change_mps,peak_angular_rate_radps,peak_load_delta_g");
        const std::array<DisturbanceCase,10> disturbances{{
            {"Calm",{}},{"Headwind",{0,0,8}},{"Tailwind",{0,0,-8}},{"LeftCrosswind",{6,0,0}},
            {"RightCrosswind",{-6,0,0}},{"Updraught",{0,4,0}},{"Downdraught",{0,-4,0}},
            {"SpatialFront",{8,2,0},0,true,true,true,35},
            {"LightTurbulence",{},.65,true,false,false},{"ModerateTurbulence",{},1.45,true,true,true}
        }};
        for (const auto aircraft:{Aircraft::A320,Aircraft::A380,Aircraft::SR22})
        {
            const auto refs=validationCases(aircraft);
            for (int index=0;index<4;++index)
            {
                const auto& ref=refs[index];
                auto result=run(ref.input,true,false);
                QStringList row{ref.id,result.trim.converged ? "Converged":"Non-converged"};
                if (result.sample)
                {
                    const auto& s=*result.sample;
                    numbers(row,{s.point.aoaDeg,s.point.trimDeg,s.point.throttlePercent,s.point.liftN,s.point.dragN});
                }
                else row<<QString()<<QString()<<QString()<<QString()<<QString();
                calm.row(row);
                if (!result.sample || !result.trim.converged)
                    continue;

                if (index==0)
                {
                    AerodynamicSnapshot baseline;
                    for (const auto& test:windCases)
                    {
                        auto airframe=create(aircraft);
                        auto& body=airframe->body();
                        auto& weather=airframe->testAtmosphere();
                        const auto& c=result.condition;
                        const auto& point=result.sample->point;
                        const GPSLocation origin(testOrigin,float(c.altitudeM));
                        auto settings=uniformTestWind(test.wind);
                        settings.parallelMean=test.matchAir;
                        weather.field().configure(settings,origin,0);
                        const auto wind=test.matchAir ? weather.windVelocityWorld(origin.position()) : Vector3D{};
                        setPose(body,c,point,origin,0,wind,{});
                        if (test.parked)
                        {
                            body.setVelocity({});
                            body.GSRigidBody::update(0);
                        }
                        windRequire(airframe->configure(c,point.throttlePercent),"Wind fixed-state configuration");
                        airframe->applyControls(solutionControls(aircraft,point),true);
                        airframe->step(0);
                        const auto& s=airframe->snapshot();
                        if (test.name==windCases.front().name) baseline=s;
                        writeWindFixed(fixed,groups,QString::fromLatin1(profile(aircraft).name),test,s,baseline);
                    }
                }
                for (const auto& scenario:disturbances)
                {
                    const bool save=index==0 && (QString::fromLatin1(scenario.name)=="SpatialFront" ||
                        QString::fromLatin1(scenario.name)=="ModerateTurbulence");
                    runWindFlight(out,dynamic,result,ref.id+"_"+scenario.name,scenario,save);
                }
                if (aircraft!=Aircraft::SR22)
                    runWindFlight(out,dynamic,result,ref.id+"_FrontDirect",{"FrontDirect",{8,2,0},0,false,false,false,35},false);
            }
        }
        AerodynamicSnapshot harrierBaseline;
        const GPSLocation harrierOrigin(testOrigin,1500);
        for (const auto& test:windCases)
        {
            HarrierWindProbe body;
            windRequire(body.initialiseForwardApproach(harrierOrigin,0,-3),"Harrier forward approach initialisation");
            auto& weather=body.world.atmosphere();
            auto settings=uniformTestWind(test.wind);
            settings.parallelMean=test.matchAir;
            weather.field().configure(settings,harrierOrigin,0);
            if (test.matchAir)
                body.setVelocity(body.velocity()+weather.windVelocityWorld(body.position()));
            if (test.parked)
                body.setVelocity({});
            body.GSRigidBody::update(0);
            advanceIsolatedFlightStep(body,0);
            const auto& snapshot=body.capture.snapshot;
            if (test.name==windCases.front().name) harrierBaseline=snapshot;
            writeWindFixed(fixed,groups,"Harrier",test,snapshot,harrierBaseline);
        }
        for (const auto& scenario : {disturbances[0],disturbances[3],disturbances[5],disturbances[9]})
        {
            HarrierWindProbe harrier;
            windRequire(harrier.initialiseForwardApproach(harrierOrigin,0,-3),"Harrier wind dynamic initialisation");
            auto settings=uniformTestWind({});
            settings.gust={scenario.gust,3,3,0};
            settings.turbulenceRms=scenario.turbulence;
            auto& weather=harrier.world.atmosphere();
            weather.field().configure(settings,harrierOrigin,0);
            const auto name=QStringLiteral("Harrier_Forward_")+scenario.name;
            ValidationTable raw(out,name,"seconds,tas_mps,ground_speed_mps,aoa_deg,beta_deg,pitch_deg,roll_deg,heading_deg,"
                "wx_radps,wy_radps,wz_radps,fx_n,fy_n,fz_n,mx_nm,my_nm,mz_nm");
            double completed=0, peakWind=0, peakBank=0, sumWind=0, sumBank=0, peakSpeed=0, peakRate=0;
            int count=0;
            QString status="Completed";
            const double tas=harrier.velocity().Magnitude();
            for (int i=0;i<=600;++i)
            {
                weather.advance(1./60.);
                advanceIsolatedFlightStep(harrier,1./60.);
                const auto& state=harrier.capture.snapshot;
                completed=i/60.;
                if (!std::isfinite(state.tas) || state.tas<18 || state.altitude<60 ||
                    !finite(state.rates) || state.rates.Magnitude()>2.)
                {
                    status="Flight guard";
                    break;
                }
                if (i%3) continue;
                QStringList row;
                numbers(row,{completed,state.tas,state.groundSpeed,state.aoa,state.sideslip,
                    state.attitudeDeg.x,state.attitudeDeg.y,state.attitudeDeg.z});
                vectorFields(row,state.rates);
                vectorFields(row,state.total.force);
                vectorFields(row,state.total.moment);
                raw.row(row);
                const double wind=weather.windVelocityWorld(harrier.position()).Magnitude();
                peakWind=std::max(peakWind,wind);
                peakBank=std::max(peakBank,std::abs(state.attitudeDeg.y));
                peakSpeed=std::max(peakSpeed,std::abs(tas-state.tas));
                peakRate=std::max(peakRate,state.rates.Magnitude());
                sumWind+=wind*wind;
                sumBank+=state.attitudeDeg.y*state.attitudeDeg.y;
                ++count;
            }
            raw.finish();
            QStringList row{name,status,"Direct","0","0"};
            numbers(row,{completed,double(count),peakWind,std::sqrt(sumWind/std::max(1,count)),peakBank,
                std::sqrt(sumBank/std::max(1,count)),peakSpeed,peakRate});
            row<<QString();
            dynamic.row(row);
        }
        for (const bool windy:{false,true})
        {
            const QString label=windy ? "Crosswind" : "Calm";
            const auto name="Ground_"+label;
            windRequire(out.mkdir(name),"Could not create ground test directory");
            const QDir dir(out.filePath(name));
            ValidationTable manifest(dir,"CrosswindSmokeTests",
                "case_id,aircraft,scenario,status,fixture_status,mass_kg,physics_hz,initial_speed_mps,sink_mps,final_speed_mps,"
                "minimum_speed_mps,distance_m,first_contact_s,airborne_after_contact_s,stopped_s,peak_normal_n,peak_stroke_m,end_altitude_msl_m");
            ValidationTable geometry(dir,"WheelGeometry","aircraft,wheel,x,y,z,unloaded_x,unloaded_y,unloaded_z,radius,stroke,stiffness,inertia,grip,rolling,brake");
            ValidationTable performance(dir,"Performance","case_id,samples,p50_ms,p95_ms,p99_ms");
            for (const auto aircraft:{Aircraft::A320,Aircraft::A380,Aircraft::SR22})
            {
                const auto cases=groundCases(aircraft);
                for (std::size_t i : {std::size_t(4),std::size_t(5),std::size_t(6)})
                {
                    auto settings=windy ? uniformTestWind({5,0,0}) : Atmosphere::Settings{};
                    if (windy) settings.gust={{3,0,0},4,3,0};
                    groundProbe(aircraft,cases[i],dir,false,manifest,geometry,performance,settings);
                }
                const auto touchdown=std::find_if(cases.begin(),cases.end(),
                    [](const auto& c) { return c.name=="Touchdown" && c.hz==60; });
                if (touchdown!=cases.end())
                {
                    auto settings=windy ? uniformTestWind({5,0,0}) : Atmosphere::Settings{};
                    if (windy) settings.gust={{2,0,0},1,2,0};
                    groundProbe(aircraft,*touchdown,dir,false,manifest,geometry,performance,settings);
                }
                const auto goAround=std::find_if(cases.begin(),cases.end(),
                    [](const auto& c) { return c.name=="Touchdown_go_around"; });
                if (goAround!=cases.end())
                {
                    auto test=*goAround;
                    test.normalLaw=true;
                    test.approachModes=true;
                    auto settings=windy ? uniformTestWind({5,0,0}) : Atmosphere::Settings{};
                    if (windy) settings.gust={{2,0,0},1,2,0};
                    groundProbe(aircraft,test,dir,false,manifest,geometry,performance,settings);
                }
            }
            manifest.finish();
            geometry.finish();
            performance.finish();
        }
        fixed.finish();
        groups.finish();
        calm.finish();
        dynamic.finish();
        return 0;
    }
    catch(const std::exception& error)
    {
        std::fprintf(stderr,"Atmosphere validation: %s\n",error.what());
        return 2;
    }
}
