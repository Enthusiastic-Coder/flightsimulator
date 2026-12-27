namespace
{
void a380GearSensitivity(const QDir& dir, ValidationTable& manifest)
{
    ValidationTable table(dir,"GearDragCandidateComparison","case_id,reference_case_id,configuration,mass_kg,IAS_proxy_kt,"
        "delta_CD,effective_area_m2,status,gear_drag_N,nose_drag_N,left_wing_drag_N,right_wing_drag_N,left_body_drag_N,right_body_drag_N,"
        "total_drag_N,L_D,thrust_N,required_along_N,idle_along_N,margin_above_idle_N,margin_below_maximum_N,throttle_pct,mean_N1_pct,"
        "pitch_deg,trim_deg,gear_pitch_Nm,pitch_residual_Nm");
    for (const auto& test:{highLiftApproach(400000,150,3,"A380_REF_CONF2"),highLiftApproach(400000,150,4,"A380_REF_CONF3"),
                          highLiftApproach(400000,150,5,"A380_REF_FULL"),highLiftApproach(300000,165,3,"A380_REF_LIGHT")})
    {
        const auto c=*conditionFor(test.input);
        int index=0;
        for (const double cd:{-1.,.005,.010,.012,.015,.020,.025})
        {
            auto effects=A380CleanAerodynamics::productionEffects;
            effects.gearCd=cd;
            auto body=create(Aircraft::A380,CleanStage::Final,effects);
            Evaluation eval(Aircraft::A380,*body);
            const auto trim=measureTrim(eval,test,c);
            const auto id=test.id+QStringLiteral("_GEAR_%1").arg(index++);
            const auto effectiveCd=cd<0 ? A380GearAerodynamics::legacyCoefficient : cd;
            QStringList row{id,test.id,QString::fromLatin1(a380.configurations[c.configuration].label)};
            numbers(row,{c.massKg,c.iasKnots,effectiveCd,effectiveCd*A380CleanAerodynamics::referenceArea});
            row<<trim.status;
            if (trim.sample)
            {
                const auto& s=*trim.sample;
                const auto& p=s.point;
                const auto along=pathAlong(s.loads);
                const auto& gear=load(s.loads,ForceGroup::GearDrag).wrench;
                const auto& basis=trim.idleBalanced ? *trim.idleBalanced : s;
                const auto basisAlong=pathAlong(basis.loads);
                const auto settledIdle=trim.idleBalanced ? trim.idleBalanced : trim.idle;
                const double thrust=propulsion(basis.loads)*basisAlong-basis.point.alongN;
                const double idle=settledIdle ? propulsion(settledIdle->loads)*basisAlong : missing;
                const double max=trim.maximum ? propulsion(trim.maximum->loads)*basisAlong : missing;
                row<<decimal(s.gearDrag);
                for (const auto& leg:s.loads.gearLegWrenches) row<<decimal(-(leg.force*along));
                double n1=0;
                for (const auto& engine:s.engines) n1+=engine.n1.value_or(0);
                numbers(row,{p.dragN,p.liftN/p.dragN,p.thrustN,thrust,idle,thrust-idle,max-thrust,p.throttlePercent,n1/s.engines.size(),
                            p.pitchDeg,p.trimDeg,gear.moment.x,p.pitchNm});
            }
            table.row(row);
            auto fields=caseFields(test);
            fields[0]=id;
            fields[1]="Gear sensitivity";
            manifest.row(fields+QStringList{trim.status,trim.note});
        }
    }
    table.finish();
}
}

#include "A380GearProbes.inl"

int FlightCalibration::runA380GearBatch(const QString& directory, bool sensitivityOnly)
{
    try
    {
        if (QFileInfo::exists(directory) || !QDir().mkpath(directory))
            throw std::runtime_error("A new calibration output directory is required.");
        const QDir folder(directory);
        ValidationTable manifest(folder,"DiagnosticManifest",(QString::fromLatin1(caseHeader)+",status,detail").toLatin1().constData());
        a380GearSensitivity(folder,manifest);
        if (!sensitivityOnly) runA380GearProbes(folder,manifest);
        manifest.finish();
        return 0;
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr,"A380 gear drag: %s\n",error.what());
        return 2;
    }
}
