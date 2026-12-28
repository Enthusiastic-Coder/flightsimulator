namespace
{
namespace mp=MassProperties;
using Table=std::unique_ptr<ValidationTable>;

Table massTable(const QDir* out,const char* name,const char* header)
{
    return out ? std::make_unique<ValidationTable>(*out,QString::fromLatin1(name),header) : nullptr;
}

void checked(ValidationTable* table,QStringList row,bool condition)
{
    if (table) table->row(row+QStringList{condition ? "Pass" : "Failed"});
    if (!condition) throw std::runtime_error((QStringLiteral("Mass property check failed: ")+row.join(", ")).toStdString());
}

void matrixFields(QStringList& row,const Matrix3x3D& a)
{
    numbers(row,{a.e11,a.e12,a.e13,a.e21,a.e22,a.e23,a.e31,a.e32,a.e33});
}

void stateFields(QStringList& row,const mp::State& state)
{
    row<<decimal(state.mass);
    vectorFields(row,state.cg);
    matrixFields(row,state.inertia);
}

void massMathTests(const QDir* out)
{
    auto algebra=massTable(out,"ParallelAxisTests","case,error,status");
    const auto property=[&](const char* label,double error,double limit=1e-10) {
        checked(algebra.get(),{QString::fromLatin1(label),decimal(error)},std::isfinite(error) && error<=limit);
    };
    const auto left=mp::box("Left",2,{-2,0,0},{1,2,3});
    const auto right=mp::box("Right",2,{2,0,0},{1,2,3});
    const std::array pair{left,right};
    const auto combined=mp::aggregate(pair);
    property("Symmetric loading",combined ? combined->cg.Magnitude() : 1.);
    property("Mass summation",combined ? std::abs(combined->mass-4) : 1.);
    property("Parallel axis Y",combined ? std::abs(combined->inertia.e22-2*left.localInertia.e22-16) : 1.);
    const std::array asymmetric{left,mp::box("Heavier right",6,{2,0,0},{1,2,3})};
    const auto shifted=mp::aggregate(asymmetric);
    property("Mass-weighted centre",shifted ? (shifted->cg-Vector3D(1,0,0)).Magnitude() : 1.);
    auto rotated=left;
    rotated.orientation={std::sqrt(.5),0,0,std::sqrt(.5)};
    const auto rotatedI=mp::rotatedInertia(rotated);
    property("Component rotation X/Y diagonal",std::abs(rotatedI.e11-left.localInertia.e22)+
        std::abs(rotatedI.e22-left.localInertia.e11)+std::abs(rotatedI.e12));
    property("Parallel axis products",std::abs(mp::parallelAxis({2,3,4},3).e12+18));
    auto invalid=left;
    invalid.mass=-1;
    property("Reject negative component mass",mp::aggregate(std::array{invalid,right}).has_value() ? 1. : 0.);
    invalid=left;
    invalid.orientation={2,0,0,0};
    property("Reject invalid component orientation",mp::aggregate(std::array{invalid,right}).has_value() ? 1. : 0.);
    invalid=left;
    invalid.localInertia=mp::diagonal({1,1,3});
    property("Reject impossible principal triangle",mp::aggregate(std::array{invalid,right}).has_value() ? 1. : 0.);
    const Matrix3x3D matrix{8,1,-.5,1,9,.3,-.5,.3,10};
    auto eig=mp::principal(matrix);
    property("Positive definite tensor accepted",eig && mp::realizable(*eig) ? 0. : 1.);
    if (eig)
        for (int i=0;i<3;++i)
            property("Principal eigenvector closure",(matrix*eig->axes[i]-eig->axes[i]*eig->moments[i]).Magnitude(),1e-9);
    property("Reject asymmetric tensor",mp::principal({8,1,0,0,9,0,0,0,10}).has_value() ? 1. : 0.);
    property("Reject nonpositive principal inertia",mp::realizable(*mp::principal(mp::diagonal({0,0,0}))) ? 1. : 0.);
    property("Reject heavy loading",mp::loading(mp::Aircraft::A380,800000,mp::Distribution::Nominal).state.has_value() ? 1. : 0.);
    property("Reject nonfinite loading",mp::loading(mp::Aircraft::SR22,std::numeric_limits<double>::infinity(),
        mp::Distribution::Nominal).state.has_value() ? 1. : 0.);
    if (algebra) algebra->finish();

    auto force=massTable(out,"RigidBodyForceResponse",
        "case,mass_kg,dt_s,expected_ax,expected_ay,expected_az,measured_ax,measured_ay,measured_az,abs_error_mps2,status");
    auto torque=massTable(out,"RigidBodyTorqueResponse",
        "case,dt_s,expected_ax,expected_ay,expected_az,measured_ax,measured_ay,measured_az,abs_error_rad_s2,relative_error,status");
    auto conservation=massTable(out,"AngularMomentumConservation",
        "rate_hz,duration_s,max_relative_energy_error,max_relative_world_momentum_error,max_quaternion_norm_error,status");
    struct LoadPoint : ForceGenerator { void onApplyForce(Particle*,double) override {} };
    constexpr std::array units{std::array{1.,0.,0.},std::array{0.,1.,0.},std::array{0.,0.,1.}};
    for (double dt : {1./60,1./240,1./960})
    {
        for (const auto& v : units)
        {
            const Vector3D direction(v[0],v[1],v[2]);
            RigidBody body;
            body.setOrientation({1,0,0,0});
            body.setInertiaMatrix(matrix);
            body.setMass(20);
            body.setForce(direction*60.);
            body.update(dt);
            const auto expected=direction*3.;
            const auto actual=body.velocity()/dt;
            QStringList row{"Single axis force",decimal(body.getMass()),decimal(dt)};
            vectorFields(row,expected); vectorFields(row,actual);
            const double err=(actual-expected).Magnitude();
            row<<decimal(err);
            checked(force.get(),row,err<1e-10);
        }
        const auto run=[&](const char* label,Vector3D initial,Vector3D expected,const Matrix3x3D& i) {
            RigidBody b;
            b.setOrientation({1,0,0,0});
            b.setMass(100);
            b.setInertiaMatrix(i);
            b.setAngularVelocity(initial);
            b.setTorque(i*expected+(initial^(i*initial)));
            b.update(dt);
            const auto measured=(b.angularVelocity()-initial)/dt;
            const double error=(measured-expected).Magnitude();
            QStringList row{QString::fromLatin1(label),decimal(dt)};
            vectorFields(row,expected); vectorFields(row,measured);
            numbers(row,{error,error/expected.Magnitude()});
            checked(torque.get(),row,error<1e-10);
        };
        for (const auto& v : units)
            run("Pure principal torque",{},Vector3D(v[0],v[1],v[2])*.19,mp::diagonal({8,9,10}));
        run("Combined torque",{},Vector3D(.3,-.17,.11),matrix);
        run("Combined torque with body rates and products",{.26,-.32,.4},{.3,-.17,.11},matrix);

        // Apply the same off-CG point load in either frame at non-identity attitude.
        LoadPoint applied;
        applied.setContactPoint({2,3,-1});
        for (bool world : {false,true})
        {
            RigidBody b;
            b.setOrientation(MathSupport<double>::MakeQ(21,37,-14));
            b.setCG({1,1,-2});
            if (world) b.setWorldFrame();
            const Vector3D local(4,-9,-14);
            applied.applyForce(&b,world ? b.toNonLocalFrame(local) : local);
            b.setBodyFrame();
            const auto expected=Vector3D(1,2,1)^local;
            const auto measured=b.getTorque();
            const double error=(expected-measured).Magnitude()+(local-b.getForce()).Magnitude();
            QStringList row{world ? "World-frame off-CG wrench" : "Body-frame off-CG wrench",decimal(dt)};
            vectorFields(row,expected); vectorFields(row,measured);
            numbers(row,{error,error/expected.Magnitude()});
            checked(torque.get(),row,error<1e-9);
        }
    }
    if (force) force->finish();
    if (torque) torque->finish();

    double previous=1.;
    for (int hz : {60,120,240,960})
    {
        RigidBody body;
        body.setOrientation(MathSupport<double>::MakeQ(-5,17,30));
        body.setMass(100.);
        body.setAngularVelocity({.27,.68,-.43});
        body.setInertiaMatrix(matrix);
        const auto h0=body.toNonLocalFrame(matrix*body.angularVelocity());
        const double e0=.5*(body.angularVelocity()*(matrix*body.angularVelocity()));
        double maxH=0,maxE=0,maxQ=0;
        for (int step=0;step<12*hz;++step)
        {
            body.update(1./hz);
            const auto h=matrix*body.angularVelocity();
            maxH=std::max(maxH,(body.toNonLocalFrame(h)-h0).Magnitude()/h0.Magnitude());
            maxE=std::max(maxE,std::abs(.5*(body.angularVelocity()*h)/e0-1));
            maxQ=std::max(maxQ,std::abs(body.getOrientation().Magnitude()-1));
        }
        checked(conservation.get(),{QString::number(hz),"12",decimal(maxE),decimal(maxH),decimal(maxQ)},
            maxQ<1e-12 && maxH<.05 && maxE<.05 && maxH<previous);
        previous=maxH;
    }
    if (conservation) conservation->finish();
}

mp::Aircraft massKind(Aircraft aircraft)
{
    if (aircraft==Aircraft::A320) return mp::Aircraft::A320;
    if (aircraft==Aircraft::A380) return mp::Aircraft::A380;
    return mp::Aircraft::SR22;
}

struct RestoreMassProperties
{
    RigidBody& body;
    mp::State saved=mp::read(body);
    ~RestoreMassProperties()
    {
        body.setMass(saved.mass);
        body.setCG(saved.cg);
        body.setInertiaMatrix(saved.inertia);
    }
};

void installMassProperties(RigidBody& body,const mp::State& state)
{
    body.setMass(state.mass);
    body.setCG(state.cg);
    body.setInertiaMatrix(state.inertia);
}

constexpr const char* propertyColumns="mass_kg,cg_x_m,cg_y_m,cg_z_m,Ixx,Ixy,Ixz,Iyx,Iyy,Iyz,Izx,Izy,Izz";

void exportLoading(const QDir& out,Aircraft aircraft,const mp::State& original,const std::optional<ProjectedMac>& mac)
{
    const auto type=massKind(aircraft);
    const auto& spec=mp::profile(type);
    const auto code=QString::fromLatin1(spec.name);
    const QDir dir(out.filePath(code));
    const auto stateHeader=(QStringLiteral("case,")+QString::fromLatin1(propertyColumns)).toLatin1();
    ValidationTable history(dir,"OriginalMassProperties",stateHeader.constData());
    ValidationTable unchanged(dir,"RevisedMassProperties",stateHeader.constData());
    for (auto* file : {&history,&unchanged})
    {
        QStringList row{code}; stateFields(row,original); file->row(row); file->finish();
    }
    ValidationTable audit(dir,"AircraftMassPropertyAudit","aircraft,original_reference_mass_kg,default_runtime_mass_kg,"
        "min_solver_kg,max_solver_kg,estimated_empty_kg,takeoff_reference_kg,landing_reference_kg,zero_fuel_reference_kg,"
        "fuel_max_kg,length_m,span_m,origin,reference_point,mass_policy,inertia_origin");
    audit.row({code,decimal(spec.authoredMass),decimal(original.mass),decimal(spec.minimumTestMass),decimal(spec.maximumTestMass),
        decimal(spec.estimatedEmpty),decimal(spec.takeoffReference),decimal(spec.landingReference),decimal(spec.zeroFuelReference),
        decimal(spec.wingFuel+spec.centreFuel+spec.trimFuel),decimal(spec.length),decimal(spec.span),"Authored model datum",
        "Authored CG", "Scalar mass only; fixed inertia and CG",
        QString(type==mp::Aircraft::SR22 ? "Explicit simulator tensor" : "Legacy mesh tensor including multiplier 3")});
    audit.finish();
    const auto loadingHeader=(QStringLiteral("case,distribution,status,requested_kg,fuel_kg,payload_kg,cg_percent_mac,landing_mass_check,")+
        QString::fromLatin1(propertyColumns)).toLatin1();
    ValidationTable loadingMatrix(dir,"LoadingMatrix",loadingHeader.constData());
    ValidationTable breakdown(dir,"MassComponentBreakdown","case,component,variable,mass_kg,x_m,y_m,z_m,local_Ixx,local_Ixy,local_Ixz,"
        "local_Iyx,local_Iyy,local_Iyz,local_Izx,local_Izy,local_Izz");
    ValidationTable axes(dir,"PrincipalAxes","case,principal_index,body_axis_x,body_axis_y,body_axis_z");
    ValidationTable moments(dir,"PrincipalMoments","case,principal_index,kg_m2,triangle_margin_kg_m2,native_determinant_proxy");
    ValidationTable radii(dir,"RadiusOfGyration","case,index,radius_m,fraction_of_span,fraction_of_length");
    ValidationTable tensors(dir,"InertiaTensorComparison","case,conventional_roll,conventional_pitch,conventional_yaw,"
        "conventional_Iroll_pitch,conventional_Iroll_yaw,conventional_Ipitch_yaw,"
        "delta_native_Ixx,delta_native_Ixy,delta_native_Ixz,delta_native_Iyx,delta_native_Iyy,delta_native_Iyz,"
        "delta_native_Izx,delta_native_Izy,delta_native_Izz");
    ValidationTable envelope(dir,"CGEnvelope","aircraft,policy,min_Z_m,max_Z_m,confidence,MAC_mapping,LEMAC_body_Z_m,MAC_m,accepted_percent_MAC");
    const QString message=mac ? "Projected simulator wing only" : "Unavailable";
    const double noValue=std::numeric_limits<double>::quiet_NaN();
    envelope.row({code,"Simulator estimate",decimal(spec.forwardZ),decimal(spec.aftZ),"Provisional screen only",message,
        decimal(mac ? mac->leadingEdgeZ : noValue),decimal(mac ? mac->chord : noValue),
        decimal(mac ? mac->percentage(original.cg.z) : noValue)});
    envelope.finish();
    ValidationTable uncertainty(dir,"MassPropertyUncertainty","case,variant,cg_x_m,cg_y_m,cg_z_m,roll_I,pitch_I,yaw_I,status");
    const auto axesAndInertia=[&](const QString& label,const mp::State& state) {
        const auto values=mp::principal(state.inertia);
        if (!values || !mp::realizable(*values)) throw std::runtime_error("Aircraft inertia is not realizable.");
        const auto& valuesSorted=values->moments;
        const auto conventional=mp::conventional(state.inertia);
        const double triangle=valuesSorted[0]+valuesSorted[1]-valuesSorted[2];
        for (int i=0;i<3;++i)
        {
            QStringList axis{label,QString::number(i+1)};
            vectorFields(axis,values->axes[i]); axes.row(axis);
            const double rad=std::sqrt(valuesSorted[i]/state.mass);
            QStringList r{label,QString::number(i+1)};
            numbers(r,{rad,rad/spec.span,rad/spec.length}); radii.row(r);
            QStringList m{label,QString::number(i+1)};
            numbers(m,{valuesSorted[i],triangle,valuesSorted[0]*valuesSorted[1]*valuesSorted[2]}); moments.row(m);
        }
        QStringList i{label};
        numbers(i,{conventional.e11,conventional.e22,conventional.e33,conventional.e12,conventional.e13,conventional.e23});
        matrixFields(i,state.inertia-original.inertia);
        tensors.row(i);
    };
    axesAndInertia(code+"_Accepted",original);
    for (const double kg : mp::testMasses(type))
        for (int preset=0;preset<5;++preset)
        {
            const auto distribution=static_cast<mp::Distribution>(preset);
            const auto scenario=mp::loading(type,kg,distribution);
            const auto label=code+"_"+QString::number(kg,'f',2)+"_"+QString::number(preset);
            QStringList row{label,QString::fromLatin1(mp::name(distribution)),QString::fromLatin1(scenario.status)};
            numbers(row,{kg,scenario.fuel,scenario.payload});
            row<<decimal(mac && scenario.state ? mac->percentage(scenario.state->cg.z) : noValue)<<(kg<=spec.landingReference ? "Within selected planning limit" : "Above selected planning landing mass");
            if (scenario.state)
            {
                stateFields(row,*scenario.state);
                axesAndInertia(label,*scenario.state);
                for (double sign : {-1.,1.})
                {
                    auto varied=scenario.components;
                    for (auto& entry : varied)
                        if (entry.variable)
                        {
                            entry.position.z+=sign*.015*spec.length;
                            entry.position.y+=sign*.007*spec.length;
                            entry.localInertia*=1+.2*sign;
                        }
                    const auto update=mp::aggregate(varied);
                    if (update)
                    {
                        QStringList u{label,sign<0 ? "Forward/lower and 20% smaller local inertia" :
                            "Aft/upper and 20% larger local inertia"};
                        vectorFields(u,update->cg);
                        numbers(u,{update->inertia.e33,update->inertia.e11,update->inertia.e22});
                        uncertainty.row(u+QStringList{"Sensitivity bound, not confidence interval"});
                    }
                }
            }
            loadingMatrix.row(row);
            for (const auto& c : scenario.components)
            {
                QStringList part{label,QString::fromLatin1(c.name),c.variable ? "Variable" : "Fixed",decimal(c.mass)};
                vectorFields(part,c.position); matrixFields(part,c.localInertia); breakdown.row(part);
            }
        }
    for (auto* f : {&loadingMatrix,&breakdown,&axes,&moments,&radii,&tensors,&uncertainty}) f->finish();
}
}
namespace
{
void forceReferenceAudit(const QDir& out,TestAirframe& plane,const ValidationCase& test,const mp::State& original)
{
    const auto suffix=test.input.test==A320TrimCase::Approach ? "Approach" : "";
    ValidationTable table(out,QStringLiteral("ForceApplicationPointAudit")+QString::fromLatin1(suffix),"case,scope,id,force_x,force_y,force_z,attachment_x,attachment_y,attachment_z,"
        "arm_x,arm_y,arm_z,baseline_Mx,baseline_My,baseline_Mz,shift_Mx,shift_My,shift_Mz,expected_Mx,expected_My,expected_Mz,"
        "intrinsic_Mx,intrinsic_My,intrinsic_Mz,force_delta_N,moment_prediction_error_Nm");
    ValidationTable restoration(out,QStringLiteral("StateRestoration")+QString::fromLatin1(suffix),"case,cg_error_m,mass_error_kg,force_error_N,moment_error_Nm,status");
    Evaluation eval(test.input.aircraft,plane);
    auto& body=plane.body();
    const auto condition=*conditionFor(test.input);
    const Controls controls{2.,-1.,3.,2.};
    const auto point=pointFor(condition,{4,controls.trim,56},controls);
    const auto delta=Vector3D(.037,.09,.18)*(test.input.aircraft==Aircraft::SR22 ? .3 : 1.);
    plane.captureSections(true);
    const auto baseline=eval.sample(condition,point,controls,{},true);
    auto panels=plane.sections();
    std::optional<Sample> shifted;
    {
        RestoreMassProperties restore{body};
        body.setCG(original.cg+delta);
        shifted=eval.sample(condition,point,controls,{},true);
    }
    if (!baseline || !shifted || panels.size()!=plane.sections().size())
        throw std::runtime_error("Force application audit sample unavailable.");
    const auto append=[&](QString scope,QString id,Vector3D pos,const DiagnosticWrench& a,const DiagnosticWrench& b,
        Vector3D intrinsic,Vector3D expected) {
        QStringList row{test.id,scope,id};
        vectorFields(row,a.force); vectorFields(row,pos); vectorFields(row,pos-original.cg);
        vectorFields(row,a.moment); vectorFields(row,b.moment-a.moment); vectorFields(row,expected);
        vectorFields(row,intrinsic);
        const double forceError=(b.force-a.force).Magnitude();
        const double momentError=(b.moment-a.moment-expected).Magnitude();
        numbers(row,{forceError,momentError});
        table.row(row);
        if (forceError>.1 || momentError>.3)
            throw std::runtime_error("CG movement changed a fixed-state force or failed the force-arm prediction.");
    };
    for (std::size_t i=0;i<panels.size();++i)
    {
        const auto& a=panels[i];
        const auto& b=plane.sections()[i];
        if (a.panel!=b.panel || (a.intrinsic-b.intrinsic).Magnitude()>.01)
            throw std::runtime_error("Intrinsic panel moments did not survive an isolated CG change.");
        append("Panel",QString::fromLatin1(forceGroupNames[static_cast<std::size_t>(a.group)])+" "+QString::number(i),
            a.panel->getContactPoint(),{a.force,a.armMoment+a.intrinsic},{b.force,b.armMoment+b.intrinsic},
            a.intrinsic,-(delta^a.force));
    }
    for (std::size_t i=0;i<forceGroupNames.size();++i)
    {
        const auto& a=baseline->loads.components[i];
        const auto& b=shifted->loads.components[i];
        const bool followsCg=i==static_cast<std::size_t>(ForceGroup::Gravity) ||
            (test.input.aircraft==Aircraft::A380 && i==static_cast<std::size_t>(ForceGroup::Parasite));
        // The calibrated A380 residual parasite is a force-only contribution
        // at the current CG. The SR22 residual uses a fixed authored station.
        const auto pos=followsCg ? original.cg : a.positionWeight>0 ? a.positionSum/a.positionWeight : Vector3D{};
        append(followsCg ? "CG-following group" : "Fixed group",QString::fromLatin1(forceGroupNames[i]),pos,
            a.wrench,b.wrench,a.intrinsicMoment,followsCg ? Vector3D{} : -(delta^a.wrench.force));
    }
    for (const auto& [label,fg] : body.forceGeneratorMap())
    {
        QStringList row{test.id,"Attachment",QString::fromStdString(label),{},{},{}};
        vectorFields(row,fg->getContactPoint()); vectorFields(row,fg->getContactPoint()-original.cg);
        table.row(row);
    }
    const auto restored=eval.sample(condition,point,controls,{},true);
    if (!restored) throw std::runtime_error("Could not resample state after restoring mass properties.");
    const auto difference=restored->loads.beforeIntegration-baseline->loads.beforeIntegration;
    const double cgError=(restored->loads.cg-original.cg).Magnitude();
    const double massError=std::abs(restored->loads.mass-baseline->loads.mass);
    const double forceError=difference.force.Magnitude(),momentError=difference.moment.Magnitude();
    QStringList row{test.id};
    numbers(row,{cgError,massError,forceError,momentError});
    checked(&restoration,row,cgError==0 && massError==0 && forceError<1e-6 && momentError<1e-6);
    table.finish();
    restoration.finish();
    plane.captureSections(false);
}

void inertiaAndMassSensitivity(const QDir& out,Aircraft aircraft,const mp::State& original)
{
    ValidationTable table(out,"MassScalingTests","aircraft,policy,mass_kg,dt_s,expected_linear_ax,actual_linear_ax,"
        "expected_pitch_accel,expected_yaw_accel,expected_roll_accel,actual_pitch_accel,actual_yaw_accel,actual_roll_accel,"
        "angular_absolute_error,angular_relative_error,status");
    const auto type=massKind(aircraft);
    const auto code=QString::fromLatin1(mp::profile(type).name);
    const Vector3D torque=Vector3D(.36,-.22,.52)*original.inertia.e33;
    constexpr double step=1./60;
    const auto run=[&](const QString& label,const mp::State& state) {
        const auto principal=mp::principal(state.inertia);
        if (!principal || !mp::realizable(*principal))
        {
            table.row({code,label,decimal(state.mass),decimal(step),{},{},{},{},{},{},{},{},{},{},"Rejected nonrealizable tensor"});
            return;
        }
        RigidBody b;
        b.setOrientation({1,0,0,0});
        installMassProperties(b,state);
        b.setTorque(torque);
        b.setForce({1e4,0,0});
        b.update(step);
        const auto predicted=state.inertia.Inverse()*torque;
        const auto measured=b.angularVelocity()/step;
        const double error=(predicted-measured).Magnitude();
        QStringList row{code,label};
        numbers(row,{state.mass,step,1e4/state.mass,b.velocity().x/step});
        vectorFields(row,predicted); vectorFields(row,measured);
        numbers(row,{error,error/predicted.Magnitude()});
        checked(&table,row,error<1e-10 && std::abs(b.velocity().x/step-1e4/state.mass)<1e-10);
    };
    for (double kg : mp::testMasses(type))
    {
        auto scalar=original; scalar.mass=kg;
        run("Scalar mass only",scalar);
        if (const auto candidate=mp::loading(type,kg,mp::Distribution::Nominal); candidate.state)
            run("Component estimate",*candidate.state);
    }
    for (int axis=0;axis<3;++axis)
        for (double scale : {.8,1.2})
        {
            auto modified=original;
            auto& i=modified.inertia;
            (axis==0 ? i.e11 : axis==1 ? i.e22 : i.e33)*=scale;
            run(QStringLiteral("Body axis %1 inertia × %2").arg(axis+1).arg(scale),modified);
        }
    table.finish();
}

void cgTrimSensitivity(const QDir& out,TestAirframe& plane,const ValidationCase& test,const mp::State& original)
{
    auto& body=plane.body();
    const auto aircraft=test.input.aircraft;
    Evaluation eval(aircraft,plane);
    const auto condition=*conditionFor(test.input);
    ValidationTable table(out,"CGSensitivity","case,axis,offset_m,trim_status,AoA_deg,trim_deg,elevator_deg,throttle_pct,"
        "along_N,normal_N,side_N,pitch_Nm,roll_Nm,yaw_Nm");
    const double size=mp::profile(massKind(aircraft)).length*.004;
    for (int axis=0;axis<3;++axis)
        for (const auto sign : {-1.,0.,1.})
        {
            if (axis>0 && sign==0) continue;
            RestoreMassProperties restore{body};
            Vector3D delta;
            (axis==0 ? delta.x : axis==1 ? delta.y : delta.z)=sign*size;
            body.setCG(original.cg+delta);
            const auto trim=measureTrim(eval,test,condition);
            QStringList row{test.id,QString::number(axis+1),decimal(sign*size),trim.status};
            if (trim.sample)
            {
                const auto& p=trim.sample->point;
                const auto lateral=lateralWrench(trim.sample->loads.beforeIntegration);
                numbers(row,{p.aoaDeg,p.trimDeg,p.elevatorDeg,p.throttlePercent,p.alongN,p.normalN,
                    lateral.x,p.pitchNm,lateral.y,lateral.z});
            }
            table.row(row);
        }
    table.finish();
}

void staticMassWheelProbe(const QDir& out,Aircraft aircraft,const ValidationCase& reference,const mp::State& original)
{
    ValidationTable table(out,"StaticWheelLoadComparison",
        "case,policy,elapsed_s,station,body_x_m,body_y_m,body_z_m,actual_normal_N,ideal_equal_main_share_N,"
        "ideal_total_N,actual_total_N,contact_pitch_Nm,contact_roll_Nm,bank_deg,pitch_deg,vertical_mps,status");
    for (bool estimate : {false,true})
    {
        auto plane=create(aircraft);
        auto& body=plane->body();
        auto c=*conditionFor(reference.input);
        const auto proposed=mp::loading(massKind(aircraft),c.massKg,mp::Distribution::Nominal);
        if (estimate && (!proposed.state || std::string_view(proposed.status)!="Valid diagnostic estimate"))
        {
            table.row({reference.id,"Component estimate",{},{},{},{},{},{},{},{},{},{},{},{},{},{},
                QString::fromLatin1(proposed.status)});
            continue;
        }
        auto state=estimate ? *proposed.state : original;
        state.mass=c.massKg;
        body.reset();
        installMassProperties(body,state);
        c.flightPathDeg=0;
        c.tasMps=0;
        c.gearDown=true;
        const auto pose=pointFor(c,{0,0,0},{});
        std::vector<std::pair<QString,WheelSpringForceGenerator*>> wheels;
        for (const auto& [label,f] : body.forceGeneratorMap())
            if (auto* wheel=dynamic_cast<WheelSpringForceGenerator*>(f))
                wheels.emplace_back(QString::fromStdString(label),wheel);
        auto nose=std::min_element(wheels.begin(),wheels.end(),[](const auto& l,const auto& r) {
            return l.second->getContactPoint().z<r.second->getContactPoint().z;
        });
        if (wheels.size()<3) throw std::runtime_error("Missing landing gear stations.");
        const double noseZ=nose->second->getContactPoint().z;
        double mainZ=0;
        for (auto pos=wheels.begin();pos!=wheels.end();++pos)
            if (pos!=nose) mainZ+=pos->second->getContactPoint().z/(wheels.size()-1);
        const double weight=c.massKg*gravity;
        const double idealNose=weight*(mainZ-state.cg.z)/(mainZ-noseZ);
        const double idealMain=(weight-idealNose)/(wheels.size()-1);
        setPose(body,c,pose,GPSLocation(testOrigin,0),0,{},{});
        if (!plane->configure(c,0)) throw std::runtime_error("The isolated ground pose could not be configured.");
        plane->applyControls({},true);
        double lowest=0;
        for (auto& [label,wheel] : wheels)
            lowest=std::min(lowest,static_cast<double>(GPSLocation(body.toNonLocalTranslateFrame(
                wheel->spring().equilibriumContactPosition(wheel->getContactPoint())))._height));
        setPose(body,c,pose,GPSLocation(testOrigin,-lowest+.025),0,{},{});
        for (int tick=0;tick<=15*validationHz;++tick)
        {
            plane->step(validationDt);
            const auto& s=plane->snapshot();
            if (!finite(s.total.force)||!finite(s.total.moment)||!std::isfinite(s.altitude)||std::abs(s.attitudeDeg.x)>25||
                std::abs(s.attitudeDeg.y)>25 || std::abs(s.altitude)>20)
            {
                table.row({reference.id,estimate ? "Component estimate" : "Accepted",decimal(tick*validationDt),
                    {},{},{},{},{},{},{},{},{},{},{},{},{},"Guard"});
                break;
            }
            if (tick%12) continue;
            const auto up=body.toLocalFrame(QVRotate(body.getQGps(),Vector3D(0,1,0)));
            double total=0;
            Vector3D moment;
            for (const auto& [label,wheel] : wheels)
                if (wheel->spring().isGroundContact())
                {
                    const auto force=wheel->spring().getBodyForce();
                    total+=std::max(0.,force*up);
                    moment+=(wheel->getContactPoint()-state.cg)^force;
                }
            for (auto pos=wheels.begin();pos!=wheels.end();++pos)
            {
                const auto& [label,wheel]=*pos;
                QStringList row{reference.id,estimate ? "Component estimate" : "Accepted",decimal((tick+1)*validationDt),label};
                vectorFields(row,wheel->getContactPoint());
                numbers(row,{wheel->spring().isGroundContact() ? std::max(0.,wheel->spring().getBodyForce()*up) : 0,
                    pos==nose ? idealNose : idealMain,weight,total,moment.x,-moment.z,s.attitudeDeg.y,s.attitudeDeg.x,s.verticalSpeedMps});
                row<<(wheel->spring().isGroundContact() ? "Contact" : "Clear");
                table.row(row);
            }
        }
    }
    table.finish();
}
}
namespace
{
void loadingDerivatives(const ValidationCase& test,Evaluation& eval,const A320TrimCondition& c,
                        const Sample& sample,const QString& model,ValidationTable& lateral,ValidationTable& longitudinal)
{
    const auto p=sample.point;
    const auto base=solutionControls(test.input.aircraft,p);
    const auto inertia=mp::conventional(eval.airframe.body().inertiaMatrix());
    const auto span=lateralSpan(test.input.aircraft);
    const auto mean=eval.model.referenceArea/span;
    const double qS=sample.loads.dynamicPressure*eval.model.referenceArea;
    for (const QString axis : {"Beta","p","r","Aileron","Rudder","AoA","q","Elevator","Speed"})
        for (const double step : {.25,.5})
        {
            const bool transverse=axis=="Beta" || axis=="p" || axis=="r" || axis=="Aileron" || axis=="Rudder";
            auto probe=[&](double direction) {
                auto point=p;
                auto condition=c;
                auto control=base;
                Perturbation disturbance{};
                const auto offset=step*direction;
                if (axis=="Beta") disturbance.beta=offset;
                if (axis=="p") disturbance.rates.z=-offset*radians;
                if (axis=="r") disturbance.rates.y=-offset*radians;
                if (axis=="q") disturbance.rates.x=offset*radians;
                if (axis=="Aileron") control.aileron+=offset;
                if (axis=="Rudder") control.rudder+=offset;
                if (axis=="Elevator") control.elevator+=offset;
                if (axis=="AoA") { point.aoaDeg+=offset; point.pitchDeg+=offset; }
                if (axis=="Speed") condition.tasMps+=offset;
                return eval.sample(condition,point,control,disturbance,true);
            };
            const auto low=probe(-1),high=probe(1);
            QStringList row{test.id,model,axis,decimal(step)};
            if (low && high)
            {
                const double denom=2*step*(axis=="Speed" ? 1. : radians);
                const auto derivative=high->loads.beforeIntegration-low->loads.beforeIntegration;
                const auto vector=lateralWrench(derivative)/denom;
                const double x=(high->point.alongN-low->point.alongN)/denom;
                const double z=(high->point.normalN-low->point.normalN)/denom;
                const double pitch=derivative.moment.x/denom;
                const double scale=axis=="p" || axis=="r" ? 2*c.tasMps/span : axis=="q" ? 2*c.tasMps/mean : 1;
                numbers(row,{c.massKg,c.tasMps,p.aoaDeg,p.pitchDeg,inertia.e11,inertia.e22,inertia.e33,
                    inertia.e12,inertia.e13,inertia.e23,vector.x,vector.y,vector.z,x,z,pitch,
                    vector.x*scale/qS,vector.y*scale/(qS*span),vector.z*scale/(qS*span),z*scale/qS,pitch*scale/(qS*mean)});
                row<<"Evaluated";
            }
            else
            {
                for (int i=0;i<21;++i) row<<QString();
                row<<"Unavailable";
            }
            (transverse ? lateral : longitudinal).row(row);
        }
}

void loadingFlightAudit(const QDir& out,Aircraft aircraft,const mp::State& original)
{
    if (!out.mkdir("Telemetry")) throw std::runtime_error("Could not create mass properties telemetry directory.");
    const QDir traces(out.filePath("Telemetry"));
    const auto& sk=mp::profile(massKind(aircraft));
    const auto code=QString::fromLatin1(sk.name);
    ValidationTable trimTable(out,code+"TrimComparison","case,model,mass_kg,altitude_m,IAS_proxy_kt,TAS_kt,configuration,"
        "status,detail,AoA_deg,pitch_deg,trim_deg,elevator_deg,throttle_pct,thrust_N,along_N,normal_N,side_N,"
        "pitch_Nm,roll_Nm,yaw_Nm,CL,CD,Cm,margin_AoA_deg,lateral_status,lateral_beta,lateral_aileron,lateral_rudder");
    ValidationTable motionTable(out,code+"DynamicComparison","case,model,manoeuvre,status,detail,duration_s,"
        "max_roll_rad_s,max_bank_deg,max_yaw_heading_deg,max_sideslip_deg,initial_body_z_accel_rad_s2,max_limiter_Nm");
    constexpr auto derivativeColumns="case,model,variable,step,mass_kg,TAS_mps,alpha_deg,pitch_deg,Iroll,Ipitch,Iyaw,"
        "Iroll_pitch,Iroll_yaw,Ipitch_yaw,dY_N,dL_Nm,dN_Nm,dAlong_N,dNormal_N,dPitch_Nm,CY,Cl,Cn,CL,Cm,status";
    ValidationTable lateral(out,"LateralStabilityDerivatives",derivativeColumns);
    ValidationTable longitudinal(out,"LongitudinalStabilityDerivatives",derivativeColumns);
    auto references=validationCases(aircraft);
    references.resize(4);
    if (aircraft==Aircraft::A320)
        references.push_back({"A320_REF_62250","Additional cruise",{aircraft,A320TrimCase::Cruise,62250,38000,.78,0,0,false}});
    if (aircraft==Aircraft::A380)
    {
        references.push_back({"A380_REF_276800","Additional cruise",{aircraft,A320TrimCase::Cruise,276800,35000,.85,0,0,false}});
        references.push_back({"A380_REF_300000","Additional approach",{aircraft,A320TrimCase::Approach,300000,1000,140,4,-3,true}});
    }
    if (aircraft==Aircraft::SR22)
    {
        for (float kg : {1400.f,1600.f})
            references.push_back({"SR22_75_UP_"+QString::number(kg),"Limit probe",{aircraft,A320TrimCase::Approach,kg,1000,75,0,-3,true}});
        references.push_back({"SR22_75_HALF_1600","Limit probe",{aircraft,A320TrimCase::Approach,1600,1000,75,1,-3,true}});
    }
    for (const auto& test : references)
    {
        auto plane=create(aircraft);
        if (!plane || !plane->ready()) throw std::runtime_error("Isolated aircraft geometry unavailable.");
        const auto condition=conditionFor(test.input);
        if (!condition) throw std::runtime_error("Reference condition is outside the accepted calibration bounds.");
        auto& body=plane->body();
        Evaluation eval(aircraft,*plane);
        for (const bool revised : {false,true})
        {
            RestoreMassProperties restore{body};
            const QString label=revised ? "Component estimate" : "Accepted";
            const auto loading=mp::loading(massKind(aircraft),condition->massKg,mp::Distribution::Nominal);
            auto properties=revised && loading.state ? *loading.state : original;
            properties.mass=condition->massKg;
            QStringList trimRow{test.id,label};
            numbers(trimRow,{condition->massKg,condition->altitudeM,condition->iasKnots,condition->tasMps/knot,
                static_cast<double>(condition->configuration)});
            if (revised && (!loading.state || std::string_view(loading.status)!="Valid diagnostic estimate"))
            {
                trimTable.row(trimRow+QStringList{"Rejected loading",QString::fromLatin1(loading.status)});
                motionTable.row({test.id,label,"All","Skipped","Loading did not pass the simulator CG/weight screen"});
                continue;
            }
            installMassProperties(body,properties);
            auto exact=measureTrim(eval,test,*condition);
            trimRow<<exact.status<<exact.note;
            if (!exact.sample)
            {
                trimTable.row(trimRow);
                motionTable.row({test.id,label,"All","Skipped","No physical sample"});
                continue;
            }
            const auto& p=exact.sample->point;
            const auto lat=lateralWrench(exact.sample->loads.beforeIntegration);
            numbers(trimRow,{p.aoaDeg,p.pitchDeg,p.trimDeg,p.elevatorDeg,p.throttlePercent,p.thrustN,p.alongN,p.normalN,
                lat.x,p.pitchNm,lat.y,lat.z,exact.sample->cl,exact.sample->cd,exact.sample->cm,
                exact.peakAngle ? *exact.peakAngle-p.aoaDeg : missing});
            const auto balance=exact.usable ? lateralTrim(eval,test,*condition,p,nullptr) : std::nullopt;
            trimRow<<(balance ? "Converged wings-level solve" : "Unresolved or longitudinal trim rejected");
            if (balance) numbers(trimRow,{balance->state[3],balance->state[4],balance->state[5]});
            trimTable.row(trimRow);
            if (exact.usable)
                loadingDerivatives(test,eval,*condition,*exact.sample,label,lateral,longitudinal);
            if (test.suite=="Limit probe") continue;
            auto airborne=*condition;
            const bool approach=test.input.test==A320TrimCase::Approach;
            if (approach)
            {
                airborne.altitudeM=3500*foot;
                airborne.tasMps=AirProperties::TAS(condition->iasKnots,airborne.altitudeM,0)*knot;
                airborne.mach=airborne.tasMps/AirProperties::SpeedOfSound(airborne.altitudeM,0);
            }
            const auto reTrim=approach ? measureTrim(eval,test,airborne) : exact;
            const auto lateralStart=reTrim.usable && reTrim.sample ? lateralTrim(eval,test,airborne,reTrim.sample->point,nullptr) : std::nullopt;
            for (int manoeuvre=0;manoeuvre<13;++manoeuvre)
            {
                static const std::array<QString,13> names{"Undisturbed","Balanced undisturbed","Elevator 2 deg","Elevator 6 deg",
                    "Roll 25 pct","Roll 50 pct","Roll 100 pct","Rudder pulse","Bank 5 deg","Roll rate 2 deg/s",
                    "Throttle to idle","Flap transition","Gear transition"};
                if (manoeuvre>=11 && !approach)
                    continue;
                if (manoeuvre==12 && aircraft==Aircraft::SR22)
                {
                    motionTable.row({test.id,label,names[manoeuvre],"Skipped","Fixed landing gear"});
                    continue;
                }
                auto trajectory=airborne;
                auto starting=reTrim;
                LateralMotion control;
                control.duration=manoeuvre<2 ? (approach ? 60 : 180) : 24;
                if (manoeuvre==1)
                {
                    if (!lateralStart)
                    {
                        motionTable.row({test.id,label,names[manoeuvre],"Skipped","No usable wings-level equilibrium"});
                        continue;
                    }
                    starting.sample=lateralStart->sample;
                    control.beta=lateralStart->state[3];
                    control.heldAileron=lateralStart->state[4];
                    control.heldRudder=lateralStart->state[5];
                    trajectory.flightPathDeg=starting.sample->point.pitchDeg-starting.sample->point.aoaDeg;
                }
                double roll=0;
                int flap=0;
                auto motion=ValidationMotion::Undisturbed;
                if (manoeuvre==2 || manoeuvre==3)
                {
                    motion=ValidationMotion::Elevator;
                    control.elevatorPulse=manoeuvre==2 ? 2. : 6.;
                }
                if (manoeuvre>=4 && manoeuvre<=6)
                {
                    roll=.25*std::pow(2.,manoeuvre-4);
                    motion=ValidationMotion::RollCommand;
                }
                if (manoeuvre==7) control.rudderPulse=5;
                if (manoeuvre==8) control.bank=5;
                if (manoeuvre==9) control.rollRate=2;
                if (manoeuvre==10) motion=ValidationMotion::Idle;
                if (manoeuvre==11) flap=-1;
                if (manoeuvre==12) motion=ValidationMotion::GearRetract;
                auto simulation=create(aircraft);
                installMassProperties(simulation->body(),properties);
                const auto id=test.id+(revised ? "_Estimate_" : "_Accepted_")+QString::number(manoeuvre);
                const auto m=validateMotion(traces,test,id,trajectory,starting,motion,roll,roll,false,
                    A380CleanAerodynamics::Stage::Final,{},false,flap,&control,std::move(simulation));
                QStringList row{test.id,label,names[manoeuvre],m.status,m.detail};
                numbers(row,{m.seconds,m.peakRoll,m.maxBank,m.maxYaw,m.maxBeta,m.initialRollAcceleration,m.maxLimiter});
                motionTable.row(row);
            }
        }
    }
    trimTable.finish(); motionTable.finish(); lateral.finish(); longitudinal.finish();
}
}

int FlightCalibration::runMassPropertiesBatch(const QString& directory,bool mathsOnly)
{
    try
    {
        if (mathsOnly)
        {
            massMathTests(nullptr);
            for (const auto aircraft : {Aircraft::A320,Aircraft::A380,Aircraft::SR22})
            {
                auto rig=create(aircraft);
                if (!rig || !rig->ready()) throw std::runtime_error("Authored mass restore fixture unavailable.");
                auto& body=rig->body();
                const auto authored=mp::read(body);
                const auto position=body.position();
                const auto velocity=body.velocity();
                body.setCG(authored.cg+Vector3D(.08,.16,-.30));
                body.setInertiaMatrix(authored.inertia*1.2);
                body.initialiseGeometry();
                const auto restored=mp::read(body);
                const auto diff=restored.inertia-authored.inertia;
                if ((restored.cg-authored.cg).Magnitude()!=0 || restored.mass!=authored.mass ||
                    (body.position()-position).Magnitude()!=0 || (body.velocity()-velocity).Magnitude()!=0 ||
                    diff.e11!=0 || diff.e22!=0 || diff.e33!=0 || diff.e12!=0 || diff.e13!=0 || diff.e23!=0)
                    throw std::runtime_error("Authored CG/inertia restore changed the pose or left replay mass properties active.");
            }
            return 0;
        }
        if (QFileInfo::exists(directory) || !QDir().mkpath(directory))
            throw std::runtime_error("A new mass-properties output directory is required.");
        const QDir out(directory);
        massMathTests(&out);
        for (const auto aircraft : {Aircraft::A320,Aircraft::A380,Aircraft::SR22})
        {
            const auto code=QString::fromLatin1(mp::profile(massKind(aircraft)).name);
            if (!out.mkdir(code)) throw std::runtime_error("Could not create mass-properties aircraft directory.");
            const QDir dir(out.filePath(code));
            auto plane=create(aircraft);
            if (!plane || !plane->ready()) throw std::runtime_error("Could not initialise isolated aircraft.");
            const auto state=mp::read(plane->body());
            const auto cases=validationCases(aircraft);
            exportLoading(out,aircraft,state,FlightCalibration::projectedMac(plane->body()));
            inertiaAndMassSensitivity(dir,aircraft,state);
            forceReferenceAudit(dir,*plane,cases.front(),state);
            forceReferenceAudit(dir,*plane,cases[2],state);
            cgTrimSensitivity(dir,*plane,cases[2],state);
            staticMassWheelProbe(dir,aircraft,cases[2],state);
            loadingFlightAudit(dir,aircraft,state);
            std::fprintf(stdout,"%s mass property probes complete.\n",mp::profile(massKind(aircraft)).name);
            std::fflush(stdout);
        }
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"Mass properties: %s\n",error.what());
        return 2;
    }
}
