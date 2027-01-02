#pragma once
#include "FeedbackShadow.h"
// Per-run observer. Keep the input interval distinct from the interval
// just integrated. No shadow feedback value is written to a controller.
struct ForceMeasurementTrace
{
    ForceMeasurement::Sample prior{};
    double legacy=0;
    void before(const TrackerAirbusRigidBody& body)
    {
        FeedbackShadow::current={};
        prior=body.forceSample();
        if (prior.valid)
            legacy=(body.legacyControllerForce()/prior.mass+body.toLocalFrame(body.position().Unit()*body.gravity().Magnitude())).y/ForceMeasurement::g0;
    }
    static void header(QString& h,bool detail)
    {
        h+=",input_valid,input_step,input_end_s,input_age_s,legacy_g,branch_g,end_g,start_g,chosen_g,filter_g,step_valid,step_id,end_s,step_dt,leaves,last_dt,branch_qw,branch_qx,branch_qy,branch_qz";
        for (auto field:{"last_world_N","last_body_N","last_world_Nm","last_body_Nm","applied_body_Nm","specific_branch","specific_end","accel_world","integral_Ns","residual_Ns"})
            for (auto axis:{"x","y","z"}) h+=QString(",%1_%2").arg(field,axis);
        // Phase ledgers already contain instantaneous force columns with similar names.
        const bool phase=h.contains(",gravity_x,");
        h+=",input_leaf_g,input_sensor_g,input_clean,accepted,leaf_x,leaf_y,leaf_z";
        h+=phase ? ",mean_engine_y,mean_aero_y,support_y,contact,interval_mass_kg,last_gravity_x,last_gravity_y,last_gravity_z"
                 : ",engine_y,aero_y,support_y,contact,interval_mass_kg,gravity_x,gravity_y,gravity_z";
        h+=",shadow_valid,pitch_F0,pitch_F4,pitch_F5";
        if (detail)
            for (int i=0;i<8;++i)
            {
                h+=QString(",b%1_dt").arg(i);
                for (auto field:{"F","M","applied","spring","deltaL","gyro","angular_error"})
                    for (auto axis:{"x","y","z"}) h+=QString(",b%1_%2_%3").arg(i).arg(field,axis);
            }
    }
    void append(QStringList& row,const TrackerAirbusRigidBody& body,const StepImpulseAudit* audit) const
    {
        const auto& s=body.forceSample();
        const auto& m=body.flightControlMeasurements();
        const auto& q=s.branchQ;
        const double g=ForceMeasurement::g0;
        auto vec=[&](const Vector3D& v){ numbers(row,{v.x,v.y,v.z}); };
        numbers(row,{double(prior.valid),double(prior.step),prior.end,prior.dt*.5,prior.valid ? legacy : 0.,
            prior.specificBranch.y/g,prior.specificEnd.y/g,prior.specificStart.y/g,m.nz,
            body.flightControlDiagnostic().nzFiltered,double(s.valid),double(s.step),s.end,s.dt,
            double(s.branches),s.branchDt,q.n,q.v.x,q.v.y,q.v.z});
        vec(s.branch.force); vec(s.body.force); vec(s.branch.moment); vec(s.body.moment); vec(s.appliedMoment);
        vec(s.specificBranch); vec(s.specificEnd); vec(s.acceleration); vec(s.impulse); vec(s.residual);
        numbers(row,{prior.leafMean.y/g,prior.filtered.y/g,double(prior.clean),double(m.loadMeasured)});
        vec(s.leafMean);
        numbers(row,{s.contributions.propulsion.y,s.contributions.aero.y,s.contributions.support.y,
                     double(s.contributions.contact),s.mass});
        vec(s.gravity);
        const auto& p=FeedbackShadow::current;
        numbers(row,{double(p.valid),p.pitch[0],p.pitch[1],p.pitch[2]});
        if (audit && audit->branches>8 && !audit->complete())
            throw std::runtime_error("4E preview overflow without full leaf stream");
        if (audit)
            for (const auto& b:audit->detail)
            {
                numbers(row,{b.dt});
                vec(b.force); vec(b.torque); vec(b.applied); vec(b.spring);
                vec(b.angularChange); vec(b.gyro); vec(b.error);
            }
    }
};
