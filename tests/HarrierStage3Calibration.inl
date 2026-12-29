#include <QTemporaryDir>

namespace
{
using HarrierState = std::array<double,6>;

struct HarrierCondition
{
    const char* name;
    double height, speed, gamma;
    int flap;
    HarrierState initial;
    float nozzle=0;
};

const std::array<HarrierCondition,10> harrierConditions{{
    {"Forward_CleanTrim",1500,100,0,0,{4.33757,-2.68309,9.34047}},
    {"Forward_ApproachTrim",1500,80.263466268564812,-3,1,{5.92336,-2.15255,11.05236}},
    {"Clean_60",1000,60,0,0,{7,-3,12}},
    {"Clean_80",1000,80,0,0,{6,-3,12}},
    {"Clean_150",3000,150,0,0,{1,-1,15}},
    {"Clean_200",6000,200,0,0,{0,0,20}},
    {"Approach_60",1000,60,-3,1,{7,-3,15}},
    {"Approach_70",1000,70,-3,1,{7,-3,13}},
    {"Approach_90",1000,90,-3,1,{3.01638,-2.04837,10.4514}},
    {"Deploy_62_Approach",1000,65,-3,2,{7,-4,20}}
}};

struct HarrierLateralProbe
{
    HarrierBaselineBody body;
    const Vector3D authored=body.cg();

    void command(const HarrierState& x, bool settle)
    {
        if (settle)
        {
            body._left_tail_wing.controlSurface0()->setDeflection(float(x[1]));
            body._right_tail_wing.controlSurface0()->setDeflection(float(x[1]));
            body._left_wing.element(0)->controlSurfaceN(0)->setDeflection(float(x[4]));
            body._right_wing.element(0)->controlSurfaceN(0)->setDeflection(float(-x[4]));
            body._vertical_tail.element(0)->controlSurfaceN(0)->setDeflection(float(x[5]));
        }
        body.controls(float(x[1]),float(x[4]),float(x[5]));
    }

    void initialise(const HarrierCondition& c,const HarrierState& x,double cgX,
                    Vector3D rates={},bool bankInsteadOfBeta=false,double bankDisturbance=0.)
    {
        body.setCG({cgX,authored.y,authored.z});
        body.world.atmosphere().field().configure(uniformTestWind({}),testOrigin,0);
        const double a=x[0]*radians;
        const double b=bankInsteadOfBeta ? 0. : x[3]*radians;
        const double bank=bankDisturbance+(bankInsteadOfBeta ? x[3] : 0.);
        const double pitch=x[0]+std::asin(std::sin(c.gamma*radians)/std::cos(b))/radians;
        body.seed(c.height,c.speed,pitch,c.gamma,x[2],c.nozzle,c.flap);
        if (c.flap==2)
            for (auto* wing : {&body._left_wing,&body._right_wing})
            {
                auto* flap=wing->element(1)->controlSurfaceN(0);
                flap->setDeflection(62);
                body.hydraulics().setDeflection(flap,62);
            }
        const auto orientation=body.getOrientation();
        const auto relative=c.speed*Vector3D(std::sin(b),-std::sin(a)*std::cos(b),-std::cos(a)*std::cos(b));
        const auto velocity=QVRotate(orientation,relative);
        const auto axis=velocity.Unit();
        body.setWorldFrame();
        body.setOrientation(MathSupport<double>::MakeQOrientation(axis*bank)*orientation);
        body.setVelocity(velocity);
        body.setAngularVelocity(rates.x,rates.y,rates.z);
        body.GSRigidBody::update(0);
        command(x,true);
    }

    std::shared_ptr<const AeroFlow::Frame> frame()
    {
        body.requestFlowFrame();
        body.advance(0);
        const auto result=body.flowFrame();
        windRequire(result && finite(result->totalForce) && finite(result->totalMoment),"Invalid Harrier wrench");
        return result;
    }

    std::shared_ptr<const AeroFlow::Frame> evaluate(const HarrierCondition& c,const HarrierState& x,
        double cgX,Vector3D rates={},bool bank=false)
    {
        initialise(c,x,cgX,rates,bank);
        return frame();
    }
};

HarrierState components(const AeroFlow::Frame& f)
{
    return {f.totalForce.x,f.totalForce.y,f.totalForce.z,
        f.totalMoment.x,f.totalMoment.y,f.totalMoment.z};
}

struct HarrierBalance
{
    HarrierState x{}, loads{};
    int iterations=0;
    double norm=0;
    bool converged=false;
};

double harrierResidualNorm(const HarrierState& v)
{
    double sum=0;
    for (const auto x:v) sum+=x*x;
    return std::sqrt(sum);
}

bool harrierLinearSolve(std::array<std::array<double,7>,6> rows,HarrierState& result)
{
    for (unsigned k=0;k<6;++k)
    {
        unsigned pivot=k;
        for (unsigned i=k+1;i<6;++i)
            if (std::abs(rows[i][k])>std::abs(rows[pivot][k])) pivot=i;
        std::swap(rows[k],rows[pivot]);
        if (std::abs(rows[k][k])<1.e-7) return false;
        for (unsigned i=k+1;i<6;++i)
        {
            const double ratio=rows[i][k]/rows[k][k];
            for (unsigned j=k;j<7;++j) rows[i][j]-=ratio*rows[k][j];
        }
    }
    for (int i=5;i>=0;--i)
    {
        double rhs=rows[i][6];
        for (int j=i+1;j<6;++j) rhs-=rows[i][j]*result[j];
        result[i]=rhs/rows[i][i];
    }
    return true;
}

HarrierBalance solveHarrier(HarrierLateralProbe& probe,const HarrierCondition& c,double cg,bool bank=false)
{
    // Fixed bank (or fixed zero sideslip), speed, altitude, flight-path angle,
    // zero body rates. Bounds are existing controls and the attached-flow search.
    constexpr HarrierState lower{-10,-20,0,-12,-5,-15},upper{14,20,100,12,5,15};
    HarrierBalance result;
    result.x=c.initial;
    auto eval=[&](const HarrierState& x) { return components(*probe.evaluate(c,x,cg,{},bank)); };
    result.loads=eval(result.x);
    result.norm=harrierResidualNorm(result.loads);
    for (;result.iterations<35;++result.iterations)
    {
        result.converged=true;
        for (unsigned i=0;i<6;++i)
            result.converged &= std::abs(result.loads[i])< (i<3 ? 2. : 3.);
        if (result.converged) break;
        std::array<std::array<double,7>,6> matrix{};
        for (unsigned j=0;j<6;++j)
        {
            auto low=result.x,high=result.x;
            low[j]=std::max(lower[j],low[j]-.025);
            high[j]=std::min(upper[j],high[j]+.025);
            const auto a=eval(low),b=eval(high);
            for (unsigned i=0;i<6;++i)
                matrix[i][j]=(b[i]-a[i])/(high[j]-low[j]);
        }
        for (unsigned i=0;i<6;++i) matrix[i][6]=-result.loads[i];
        HarrierState step{};
        if (!harrierLinearSolve(matrix,step)) break;
        bool accepted=false;
        for (double scale=1.;scale>=1./128;scale*=.5)
        {
            auto candidate=result.x;
            for (unsigned i=0;i<6;++i)
                candidate[i]=std::clamp(candidate[i]+scale*step[i],lower[i],upper[i]);
            const auto residual=eval(candidate);
            const double norm=harrierResidualNorm(residual);
            if (norm>=result.norm) continue;
            result.x=candidate;
            result.loads=residual;
            result.norm=norm;
            accepted=true;
            break;
        }
        if (!accepted) break;
    }
    return result;
}

HarrierState harrierCoefficients(const AeroFlow::Frame& f,const HarrierCondition& c,const HarrierState& state)
{
    const double qS=.5*f.density*c.speed*c.speed*HarrierConventionalAerodynamics::referenceArea;
    const auto& v=f.aerodynamicForce;
    const auto& m=f.aerodynamicMoment;
    const double a=state[0]*radians,b=state[3]*radians;
    const Vector3D along(std::sin(b),-std::sin(a)*std::cos(b),-std::cos(a)*std::cos(b));
    const Vector3D up(0,std::cos(a),-std::sin(a));
    const double span=HarrierConventionalAerodynamics::referenceSpan;
    const double chord=HarrierConventionalAerodynamics::referenceChord;
    return {v.x/qS,-m.z/(qS*span),-m.y/(qS*span),(v*up)/qS,-(v*along)/qS,m.x/(qS*chord)};
}

void writeHarrierBalance(ValidationTable& out,const HarrierCondition& c,const QString& mode,const HarrierBalance& solution)
{
    QStringList row{c.name,mode,solution.converged?"Converged":"Residual outside tolerance"};
    numbers(row,{c.height,c.speed,c.gamma,double(c.flap),double(solution.iterations),solution.norm});
    for (auto value:c.initial) row<<decimal(value);
    for (auto value:solution.x) row<<decimal(value);
    for (auto value:solution.loads) row<<decimal(value);
    numbers(row,{5-std::abs(solution.x[4]),15-std::abs(solution.x[5]),20-std::abs(solution.x[1])});
    out.row(row);
}

struct HarrierDisturbance
{
    const char* name;
    double bank=0,beta=0,p=0,r=0,aileron=0,rudder=0,stabilator=0,alpha=0,speed=0,q=0,throttle=0;
    int wind=0,hz=60;
};

void flyHarrierBalance(const QDir& out,ValidationTable& summary,HarrierLateralProbe& probe,
    HarrierCondition c,const HarrierBalance& solution,const HarrierDisturbance& d)
{
    const int seconds=QString(d.name).startsWith("Undisturbed") ? (c.gamma==0?180:60) : 24;
    const QString stem=QString(c.name)+"_"+d.name;
    QStringList row{c.name,d.name,QString::number(d.hz)};
    if (!solution.converged)
    {
        row<<"Skipped: equilibrium outside tolerance";
        for (int i=0;i<12;++i) row<<QString();
        summary.row(row);
        return;
    }
    auto initial=solution.x;
    initial[0]+=d.alpha;
    initial[3]+=d.beta;
    c.speed+=d.speed;
    probe.initialise(c,initial,probe.authored.x,{d.q, -d.r, -d.p},false,d.bank);
    auto& body=probe.body;
    auto settings=uniformTestWind({d.wind==1?6.:d.wind==2?-6.:0.,0,0});
    if (d.wind==3) settings.gust={{2,3,0},3,5,0};
    if (d.wind==4) { settings.seed=72431; settings.turbulenceRms=1.4; }
    body.world.atmosphere().field().configure(settings,testOrigin,0);
    ValidationTable trace(out,stem,"t_s,alt_m,tas_mps,roll_deg,heading_deg,track_deg,beta_deg,alpha_deg,pitch_deg,gamma_deg,p_radps,r_radps,q_radps,stabilator_deg,left_aileron_deg,right_aileron_deg,rudder_deg,thrust_n,aero_fx_n,aero_fy_n,aero_fz_n,aero_mx_nm,aero_my_nm,aero_mz_nm,prop_fx_n,prop_fy_n,prop_fz_n,prop_mx_nm,prop_my_nm,prop_mz_nm,p_dot_radps2,r_dot_radps2,q_dot_radps2,total_force_n,total_moment_nm");
    probe.frame();
    const auto inertia=static_cast<const JSONRigidBody&>(body).physicalInertia().toDouble();
    const auto inverse=inertia.Inverse();
    const auto start=body.capture.snapshot;
    int frame=0;
    double bank=0,beta=0,peakP=0,peakR=0,maxForce=0,maxMoment=0;
    QString status="Completed";
    for (;frame<=seconds*d.hz;++frame)
    {
        const bool record=frame%(d.hz/20)==0;
        if (frame)
        {
            auto control=solution.x;
            const bool pulse=frame>=d.hz && frame<2*d.hz;
            if (pulse)
            {
                control[1]=std::clamp(control[1]+d.stabilator,-20.,20.);
                control[4]=std::clamp(control[4]+d.aileron,-5.,5.);
                control[5]=std::clamp(control[5]+d.rudder,-15.,15.);
            }
            probe.command(control,false);
            if (frame==d.hz && d.throttle) body.setPower(float(std::clamp(control[2]+d.throttle,0.,100.)));
            if (record) body.requestFlowFrame();
            body.advance(1./d.hz);
        }
        const auto& s=body.capture.snapshot;
        const double p=-s.rates.z,r=-s.rates.y;
        bank=std::max(bank,std::abs(s.attitudeDeg.y));
        beta=std::max(beta,std::abs(s.sideslip));
        peakP=std::max(peakP,std::abs(p));
        peakR=std::max(peakR,std::abs(r));
        if (record)
        {
            const auto f=body.flowFrame();
            const auto tangent=QVRotate(~body.getQGps(),body.velocity());
            const auto prop=load(s,ForceGroup::LeftEngine).wrench;
            const auto angular=inverse*(f->totalMoment-(s.rates^(inertia*s.rates)));
            maxForce=std::max(maxForce,f->totalForce.Magnitude());
            maxMoment=std::max(maxMoment,f->totalMoment.Magnitude());
            QStringList data;
            numbers(data,{double(frame)/d.hz,s.altitude,s.tas,s.attitudeDeg.y,s.attitudeDeg.z,
                RadiansToDegrees(std::atan2(tangent.x,-tangent.z)),s.sideslip,s.aoa,s.attitudeDeg.x,s.flightPathDeg,
                p,r,s.rates.x,body._left_tail_wing.controlSurface0()->getDeflection(),
                body._left_wing.element(0)->controlSurfaceN(0)->getDeflection(),
                body._right_wing.element(0)->controlSurfaceN(0)->getDeflection(),
                body._vertical_tail.element(0)->controlSurfaceN(0)->getDeflection(),
                body.engineState(false).thrustNewtons});
            vectorFields(data,f->aerodynamicForce); vectorFields(data,f->aerodynamicMoment);
            vectorFields(data,prop.force); vectorFields(data,prop.moment);
            numbers(data,{-angular.z,-angular.y,angular.x,f->totalForce.Magnitude(),f->totalMoment.Magnitude()});
            trace.row(data);
        }
        if (!std::isfinite(s.tas) || !finite(s.rates)) { status="Numerical guard"; break; }
        if (s.altitude<70) { status="Ground-clearance guard"; break; }
        if (std::abs(s.attitudeDeg.y)>80 || std::abs(s.attitudeDeg.x)>70) { status="Attitude guard"; break; }
    }
    trace.finish();
    const auto& end=body.capture.snapshot;
    row<<status;
    numbers(row,{double(seconds),double(std::min(frame,seconds*d.hz))/d.hz,bank,beta,peakP,peakR,
        std::remainder(end.attitudeDeg.z-start.attitudeDeg.z,360.),end.tas-start.tas,
        end.attitudeDeg.x-start.attitudeDeg.x,end.altitude-start.altitude,maxForce,maxMoment});
    summary.row(row);
}

void harrierModalMatrices(ValidationTable& table,HarrierLateralProbe& probe,const HarrierCondition& c,
    const HarrierBalance& solution)
{
    const auto inertia=static_cast<const JSONRigidBody&>(probe.body).physicalInertia().toDouble();
    const auto inverse=inertia.Inverse();
    const double mass=probe.body.getMass();
    for (const bool lateral:{true,false})
        for (const double multiplier:{.5,1.,2.})
        {
            const auto evaluate=[&](unsigned column,double step) {
                auto state=solution.x;
                auto condition=c;
                Vector3D w;
                double bank=0;
                if (lateral)
                {
                    if (column==0) state[3]+=step/radians;
                    if (column==1) w.z=-step;
                    if (column==2) w.y=-step;
                    if (column==3) bank=step/radians;
                }
                else
                {
                    if (column==0) condition.speed+=step;
                    if (column==1) state[0]+=step/radians;
                    if (column==2) w.x=step;
                    if (column==3) condition.gamma+=step/radians;
                }
                probe.initialise(condition,state,probe.authored.x,w,false,bank);
                const auto f=probe.frame();
                const auto v=probe.body.velocityBody();
                const auto derivative=f->totalForce/mass-(w^v);
                const auto angular=inverse*(f->totalMoment-(w^(inertia*w)));
                const double pitch=(state[0]+condition.gamma)*radians;
                if (lateral)
                    return std::array<double,4>{
                        (derivative.x-v.x*(v.Unit()*derivative)/condition.speed)/(condition.speed*std::cos(state[3]*radians)),
                        -angular.z,-angular.y,-w.z-w.y*std::tan(pitch)};
                return std::array<double,4>{v.Unit()*derivative,(v.z*derivative.y-v.y*derivative.z)/
                    (v.y*v.y+v.z*v.z),angular.x,w.x};
            };
            for (unsigned column=0;column<4;++column)
            {
                const double h=multiplier*(!lateral && column==0?.25:.001);
                const auto a=evaluate(column,-h),b=evaluate(column,h);
                for (unsigned i=0;i<4;++i)
                {
                    QStringList row{c.name,lateral?"Lateral":"Longitudinal"};
                    numbers(row,{multiplier,double(i),double(column),(b[i]-a[i])/(2*h)});
                    table.row(row);
                }
            }
        }
}

void harrierLateralBatch(const QDir& out,bool regression)
{
    HarrierLateralProbe probe;
    ValidationTable equilibrium(out,"SixDOFEquilibrium","case,mode,status,alt_m,tas_mps,gamma_deg,flap_detent,iterations,residual_norm,seed_alpha_deg,seed_stab_deg,seed_throttle_pct,seed_beta_or_bank_deg,seed_aileron_deg,seed_rudder_deg,alpha_deg,stabilator_deg,throttle_pct,beta_or_bank_deg,aileron_deg,rudder_deg,fx_n,fy_n,fz_n,mx_nm,my_nm,mz_nm,remaining_aileron_deg,remaining_rudder_deg,remaining_stabilator_deg");
    ValidationTable cg(out,"CGSensitivityTests","case,cg_x_m,fx_n,fy_n,fz_n,mx_nm,my_nm,mz_nm,shift_error_nm,profile_reconciliation_n,accumulator_reconciliation_nm");
    ValidationTable groups(out,"CGMomentBreakdown","case,cg_x_m,group,x_m,y_m,z_m,fx_n,fy_n,fz_n,mx_nm,my_nm,mz_nm");
    ValidationTable init(out,"EquilibriumInitialisation","case,force_error_n,moment_error_nm,fresh_vs_reused_norm");
    ValidationTable lateral(out,"LateralStabilityDerivatives","case,origin,variable,step,units,dCY,dCl_roll,dCn,dCL,dCD,dCm");
    ValidationTable longitudinal(out,"EquilibriumDerivatives","case,origin,variable,step,units,dCY,dCl_roll,dCn,dCL,dCD,dCm");
    ValidationTable parity(out,"WingGeometryParity","case,group,left_panel,right_panel,area_difference_m2,position_parity_m,normal_parity,chord_parity,force_difference_n,centred_arm_moment_difference_nm,downwash_difference_mps");
    ValidationTable controls(out,"ControlAuthority","case,surface,command_fraction,left_actual_deg,right_actual_deg,rudder_actual_deg,side_n,roll_nm,yaw_nm,left_wing_lift_n,right_wing_lift_n,force_residual_n,moment_residual_nm");
    ValidationTable dynamics(out,"LateralDynamicCaseSummary","case,disturbance,hz,status,planned_s,elapsed_s,peak_bank_deg,peak_beta_deg,peak_p_radps,peak_r_radps,heading_change_deg,tas_change_mps,pitch_change_deg,alt_change_m,max_force_n,max_moment_nm");
    ValidationTable matrices(out,"ModalMatrices","case,axis,step_multiplier,row,column,derivative");
    ValidationTable order(out,"SolverOrder","case,mode,control_difference_norm,wrench_difference_norm,status_match");
    ValidationTable neutral(out,"ControlNeutralReturn","case,normal_error,chord_error,position_error_m,force_error_n,moment_error_nm,actual_aileron_after_1_60_s_deg,actual_rudder_after_1_60_s_deg");
    ValidationTable sweeps(out,"LateralCoefficientSweeps","case,beta_deg,cy,cl_roll,cn,cl,cd,cm,roll_nm,yaw_nm");
    ValidationTable timing(out,"EvaluationTiming","case,repeat,force_us,snapshot_us,tunnel_us,equilibrium_us");
    ValidationTable mass(out,"MassInertiaConsistency","mass_kg,cg_x_m,cg_y_m,cg_z_m,ixx,ixy,ixz,iyx,iyy,iyz,izx,izy,izz");
    QStringList properties;
    numbers(properties,{probe.body.getMass()});
    vectorFields(properties,probe.authored);
    const auto inertia=static_cast<const JSONRigidBody&>(probe.body).physicalInertia().toDouble();
    for (const Vector3D axis:{Vector3D(1,0,0),Vector3D(0,1,0),Vector3D(0,0,1)}) vectorFields(properties,inertia*axis);
    mass.row(properties);
    struct OrderedSolution { const HarrierCondition* condition; bool bank; HarrierBalance balance; };
    std::vector<OrderedSolution> forwardOrder;
    for (const auto& c:harrierConditions)
    {
        if (regression && c.speed!=100 && c.speed!=90) continue;
        const auto wingsLevel=solveHarrier(probe,c,probe.authored.x);
        writeHarrierBalance(equilibrium,c,"Wings level",wingsLevel);
        forwardOrder.push_back({&c,false,wingsLevel});
        if (c.speed!=100 && c.speed!=90) continue;
        const auto zeroSideslip=solveHarrier(probe,c,probe.authored.x,true);
        writeHarrierBalance(equilibrium,c,"Zero sideslip",zeroSideslip);
        forwardOrder.push_back({&c,true,zeroSideslip});
        const bool useBank=!wingsLevel.converged && zeroSideslip.converged;
        const auto& solved=useBank ? zeroSideslip : wingsLevel;
        windRequire(!regression || solved.converged,"Representative Harrier equilibrium did not converge");
        const auto sensitivity=[&](const QString& name,const auto& sample)
        {
            const auto centre=sample(0.);
            const auto supportedForce=centre->totalForce-load(probe.body.capture.snapshot,ForceGroup::Gravity).wrench.force;
            for (const double x:{-.1,-.05,-.025,probe.authored.x,0.,-probe.authored.x,.025,.05,.1})
            {
                const auto f=sample(x);
                const auto delta=Vector3D(-x,0,0)^supportedForce;
                const double error=(f->totalMoment-centre->totalMoment-delta).Magnitude();
                QStringList row{name};
                numbers(row,{x});
                vectorFields(row,f->totalForce);
                vectorFields(row,f->totalMoment);
                numbers(row,{error,f->forceResidual.Magnitude(),f->momentResidual.Magnitude()});
                cg.row(row);
                for (const auto& l:f->loads)
                {
                    QStringList data{name};
                    numbers(data,{x,double(l.group)});
                    vectorFields(data,l.position);
                    vectorFields(data,l.force);
                    vectorFields(data,l.moment);
                    groups.row(data);
                }
                windRequire(error<.05,"Harrier CG shift did not reconcile");
            }
            return centre;
        };
        if (c.speed==100)
            sensitivity("Hover300",[&](double x) {
                probe.body.setCG({x,probe.authored.y,probe.authored.z});
                probe.body.seed(300,0,0,0,hoverThrottle(300),90,2);
                probe.command({},true);
                return probe.frame();
            });
        const auto centre=sensitivity(c.name,[&](double x) { return probe.evaluate(c,c.initial,x); });
        const auto start=probe.evaluate(c,c.initial,probe.authored.x);
        auto moved=c.initial;
        moved[1]=12; moved[4]=5; moved[5]=12;
        probe.command(moved,false);
        probe.body.advance(1./60);
        const double stepAileron=probe.body._left_wing.element(0)->controlSurfaceN(0)->getDeflection();
        const double stepRudder=probe.body._vertical_tail.element(0)->controlSurfaceN(0)->getDeflection();
        probe.command(moved,true);
        auto alternate=c;
        alternate.flap=c.flap==0?1:0;
        probe.evaluate(alternate,moved,probe.authored.x);
        const auto restored=probe.evaluate(c,c.initial,probe.authored.x);
        double normal=0,chord=0,position=0;
        for (std::size_t i=0;i<start->panels.size();++i)
        {
            normal=std::max(normal,(start->panels[i].normal-restored->panels[i].normal).Magnitude());
            chord=std::max(chord,(start->panels[i].chord-restored->panels[i].chord).Magnitude());
            position=std::max(position,(start->panels[i].position-restored->panels[i].position).Magnitude());
        }
        const double force=(start->totalForce-restored->totalForce).Magnitude();
        const double moment=(start->totalMoment-restored->totalMoment).Magnitude();
        QStringList neutrality{c.name};
        numbers(neutrality,{normal,chord,position,force,moment,stepAileron,stepRudder});
        neutral.row(neutrality);
        windRequire(normal<1.e-7 && chord<1.e-7 && position<1.e-7 && force<1.e-6 && moment<1.e-6,
                    "Harrier geometry or loads did not return after control cycle");
        windRequire(stepAileron>0 && stepAileron<5 && stepRudder>0 && stepRudder<12,"Harrier hydraulic rates invalid");
        for (double beta:{-25.,-15.,-8.,-4.,-1.,-.01,0.,.01,1.,4.,8.,15.,25.})
        {
            auto x=c.initial;
            x[3]=beta;
            const auto f=probe.evaluate(c,x,probe.authored.x);
            const auto v=harrierCoefficients(*f,c,x);
            QStringList row{c.name,decimal(beta)};
            for (double value:v) row<<decimal(value);
            numbers(row,{-f->aerodynamicMoment.z,-f->aerodynamicMoment.y});
            sweeps.row(row);
        }
        const auto mirror=[](Vector3D v) { return Vector3D(-v.x,v.y,v.z); };
        for (int g:{0,2})
            for (const auto& left:centre->panels)
            {
                if (left.group!=g) continue;
                const AeroFlow::Panel* match=nullptr;
                double distance=100;
                for (const auto& p:centre->panels)
                    if (p.group==g+1 && (p.position-mirror(left.position)).Magnitude()<distance)
                    {
                        distance=(p.position-mirror(left.position)).Magnitude();
                        match=&p;
                    }
                windRequire(match,"Missing lateral panel pair");
                const auto& right=*match;
                QStringList row{c.name};
                numbers(row,{double(g),double(left.id),double(right.id),right.area-left.area,distance,
                    (right.normal-mirror(left.normal)).Magnitude(),(right.chord-mirror(left.chord)).Magnitude(),
                    (right.lift+right.drag-mirror(left.lift+left.drag)).Magnitude(),
                    (right.armMoment+mirror(left.armMoment)).Magnitude(),
                    (right.downwash-mirror(left.downwash)).Magnitude()});
                parity.row(row);
            }
        for (const auto& channel:{QString("aileron"),QString("rudder"),QString("stabilator"),QString("symmetric aileron")})
            for (double fraction:{0.,-.05,.05,-.1,.1,-.25,.25,-.5,.5,-.75,.75,-1.,1.,0.})
            {
                auto x=c.initial;
                const double rudderLimit=15.; // Direct actuator request, independent of pilot-input routing.
                if (channel=="aileron"||channel=="symmetric aileron") x[4]=5*fraction;
                if (channel=="rudder") x[5]=rudderLimit*fraction;
                if (channel=="stabilator") x[1]=20*fraction;
                probe.initialise(c,x,probe.authored.x);
                auto* left=probe.body._left_wing.element(0)->controlSurfaceN(0);
                auto* right=probe.body._right_wing.element(0)->controlSurfaceN(0);
                auto* rudder=probe.body._vertical_tail.element(0)->controlSurfaceN(0);
                if (channel=="symmetric aileron")
                {
                    right->setDeflection(float(x[4]));
                    probe.body.hydraulics().setDeflection(right,float(x[4]));
                }
                const auto f=probe.frame();
                double ll=0,rl=0;
                for (const auto& p:f->panels)
                {
                    if (p.group==0) ll+=p.lift.y;
                    if (p.group==1) rl+=p.lift.y;
                }
                QStringList row{c.name,channel};
                numbers(row,{fraction,left->getDeflection(),right->getDeflection(),rudder->getDeflection(),
                    f->aerodynamicForce.x,-f->aerodynamicMoment.z,-f->aerodynamicMoment.y,ll,rl,
                    f->forceResidual.Magnitude(),f->momentResidual.Magnitude()});
                controls.row(row);
            }
        HarrierLateralProbe fresh;
        if (solved.converged)
        {
            const auto applied=components(*probe.evaluate(c,solved.x,probe.authored.x,{},useBank));
            const auto freshApplied=components(*fresh.evaluate(c,solved.x,probe.authored.x,{},useBank));
            HarrierState error{},reused{};
            for (unsigned i=0;i<6;++i) { error[i]=applied[i]-solved.loads[i]; reused[i]=applied[i]-freshApplied[i]; }
            QStringList row{c.name};
            numbers(row,{Vector3D(error[0],error[1],error[2]).Magnitude(),
                Vector3D(error[3],error[4],error[5]).Magnitude(),harrierResidualNorm(reused)});
            init.row(row);
            windRequire(harrierResidualNorm(error)<1.e-5 && harrierResidualNorm(reused)<1.e-5,"Reapplied trim mismatch");
            if (!useBank) harrierModalMatrices(matrices,probe,c,solved);
        }
        auto state=solved.converged ? solved.x : c.initial;
        const double equilibriumBank=useBank?state[3]:0.;
        if (useBank) state[3]=0;
        for (const auto& var:{QString("beta"),QString("p"),QString("r"),QString("aileron"),QString("rudder"),
                             QString("alpha"),QString("q"),QString("stabilator")})
            for (double angle:{.05,.25,1.})
            {
                const bool rate=var=="p"||var=="q"||var=="r";
                const double step=angle*radians;
                auto a=state,b=state;
                Vector3D w;
                if (var=="p") w.z=-step;
                else if (var=="q") w.x=step;
                else if (var=="r") w.y=-step;
                else
                {
                    const unsigned j=var=="alpha"?0:var=="stabilator"?1:var=="beta"?3:var=="aileron"?4:5;
                    a[j]-=angle;
                    b[j]+=angle;
                }
                probe.initialise(c,a,probe.authored.x,-w,false,equilibriumBank);
                const auto k=harrierCoefficients(*probe.frame(),c,a);
                probe.initialise(c,b,probe.authored.x,w,false,equilibriumBank);
                const auto l=harrierCoefficients(*probe.frame(),c,b);
                const bool isLongitudinal=var=="alpha"||var=="q"||var=="stabilator";
                QStringList row{c.name,solved.converged?"Equilibrium":"Candidate",var,decimal(step),
                    rate?"per rad/s":"per rad"};
                for (unsigned j=0;j<6;++j) row<<decimal((l[j]-k[j])/(2*step));
                (isLongitudinal?longitudinal:lateral).row(row);
            }
        if (!regression)
        {
            const HarrierDisturbance disturbances[]{
                {"Undisturbed"},{"BankPlus",2},{"BankMinus",-2},{"BetaPlus",0,2},{"BetaMinus",0,-2},
                {"RollRate",0,0,.08},{"YawRate",0,0,0,.06},{"SmallAileron",0,0,0,0,.75},
                {"ModerateAileron",0,0,0,0,2.5},{"FullAileron",0,0,0,0,10},
                {"SmallRudder",0,0,0,0,0,2},{"ModerateRudder",0,0,0,0,0,7},
                {"Combined",0,0,0,0,2.5,4},{"SmallStabilator",0,0,0,0,0,0,1},
                {"ModerateStabilator",0,0,0,0,0,0,3},{"Alpha",0,0,0,0,0,0,0,1},
                {"Speed",0,0,0,0,0,0,0,0,3},{"PitchRate",0,0,0,0,0,0,0,0,0,.06},
                {"Throttle",0,0,0,0,0,0,0,0,0,0,5},{"CrosswindLeft",0,0,0,0,0,0,0,0,0,0,0,1},
                {"CrosswindRight",0,0,0,0,0,0,0,0,0,0,0,2},{"Gust",0,0,0,0,0,0,0,0,0,0,0,3},
                {"Turbulence",0,0,0,0,0,0,0,0,0,0,0,4},
                {"Undisturbed120",0,0,0,0,0,0,0,0,0,0,0,0,120},
                {"Undisturbed240",0,0,0,0,0,0,0,0,0,0,0,0,240}
            };
            for (const auto& d:disturbances)
            {
                auto seed=solved;
                auto script=d;
                if (useBank)
                {
                    script.bank+=seed.x[3];
                    seed.x[3]=0;
                }
                flyHarrierBalance(out,dynamics,probe,c,seed,script);
            }
            AeroFlow::Tunnel tunnel;
            AeroFlow::Condition condition;
            condition.aircraft=AeroFlow::Aircraft::Harrier;
            condition.height=c.height; condition.speed=c.speed; condition.alpha=c.initial[0];
            condition.configuration=c.flap; condition.elevator=c.initial[1]; condition.throttle=c.initial[2];
            const auto measure=[](int count,const auto& action) {
                const auto begin=std::chrono::steady_clock::now();
                for (int i=0;i<count;++i) action();
                return std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-begin).count()/count;
            };
            for (int i=0;i<5;++i)
            {
                probe.initialise(c,c.initial,probe.authored.x);
                const double forceUs=measure(250,[&] { probe.body.advance(0); });
                const double snapUs=measure(250,[&] { probe.frame(); });
                const double tunnelUs=measure(25,[&] { windRequire(bool(tunnel.evaluate(condition).frame),"Tunnel unavailable"); });
                const double solveUs=measure(5,[&] { solveHarrier(probe,c,probe.authored.x); });
                QStringList row{c.name};
                numbers(row,{double(i),forceUs,snapUs,tunnelUs,solveUs});
                timing.row(row);
            }
        }
    }
    for (auto i=forwardOrder.rbegin();i!=forwardOrder.rend();++i)
    {
        const auto reversed=solveHarrier(probe,*i->condition,probe.authored.x,i->bank);
        HarrierState commands{},wrench{};
        for (unsigned j=0;j<commands.size();++j)
        {
            commands[j]=reversed.x[j]-i->balance.x[j];
            wrench[j]=reversed.loads[j]-i->balance.loads[j];
        }
        const bool status=reversed.converged==i->balance.converged &&
                          reversed.iterations==i->balance.iterations;
        const double controlsError=harrierResidualNorm(commands),wrenchError=harrierResidualNorm(wrench);
        QStringList row{i->condition->name,i->bank?"Zero sideslip":"Wings level"};
        numbers(row,{controlsError,wrenchError,double(status)});
        order.row(row);
        windRequire(status && controlsError<1.e-8 && wrenchError<1.e-5,"Harrier reverse-order equilibrium differs");
    }
    order.finish();
    equilibrium.finish(); cg.finish(); groups.finish(); init.finish();
    lateral.finish(); longitudinal.finish(); parity.finish(); controls.finish();
    dynamics.finish(); matrices.finish();
    neutral.finish(); sweeps.finish(); mass.finish(); timing.finish();
}
}

int FlightCalibration::runHarrierStage3(const QString& directory)
{
    try
    {
        windRequire(!QFileInfo::exists(directory) && QDir().mkpath(directory),"New Stage 3 result directory required");
        harrierLateralBatch(QDir(directory),false);
        return 0;
    }
    catch(const std::exception& error)
    {
        std::fprintf(stderr,"Harrier Stage 3: %s\n",error.what());
        return 1;
    }
}

int FlightCalibration::testHarrierLateralEquilibrium()
{
    try
    {
        QTemporaryDir target;
        windRequire(target.isValid(),"Harrier temporary directory unavailable");
        harrierLateralBatch(QDir(target.path()),true);
        return 0;
    }
    catch(const std::exception& error)
    {
        std::fprintf(stderr,"Harrier lateral regression: %s\n",error.what());
        return 1;
    }
}
