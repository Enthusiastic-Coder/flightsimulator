#include "stdafx.h"
#include "VirtualWindTunnelTests.h"
#include "VirtualWindTunnel.h"

#include <QDir>
#include <QFile>
#include <QString>
#include <QTextStream>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

int runVirtualWindTunnelTests(const QString& directory)
{
    using namespace AeroFlow;
    QDir output(directory);
    bool passed=true;
    auto check=[&](const char* name,bool condition) {
        std::printf("%s: %s\n",name,condition?"PASS":"FAIL");
        passed&=condition;
    };
    if (!directory.isEmpty() && !QDir().mkpath(output.absolutePath())) return 2;
    QFile coordinate, panelData, nonInterference, loading, sweeps, integration;
    if (!directory.isEmpty())
    {
        coordinate.setFileName(output.filePath(QStringLiteral("CoordinateConsistency.csv")));
        panelData.setFileName(output.filePath(QStringLiteral("PanelDiagnosticComparison.csv")));
        nonInterference.setFileName(output.filePath(QStringLiteral("PhysicsNonInterference.csv")));
        loading.setFileName(output.filePath(QStringLiteral("WingSpanLoading.csv")));
        sweeps.setFileName(output.filePath(QStringLiteral("WindTunnelSweeps.csv")));
        integration.setFileName(output.filePath(QStringLiteral("IntegrationAnalyticTests.csv")));
        for (auto* f : {&loading,&sweeps,&integration})
            if (!f->open(QIODevice::WriteOnly|QIODevice::NewOnly|QIODevice::Text)) return 2;
        if (!nonInterference.open(QIODevice::WriteOnly|QIODevice::NewOnly|QIODevice::Text) || !coordinate.open(QIODevice::WriteOnly|QIODevice::NewOnly|QIODevice::Text) ||
            !panelData.open(QIODevice::WriteOnly|QIODevice::NewOnly|QIODevice::Text)) return 2;
    }
    QTextStream coord(&coordinate), panels(&panelData), noninterference(&nonInterference);
    QTextStream loads(&loading), sweep(&sweeps), analytic(&integration);
    if (loading.isOpen()) loads<<"aircraft,configuration,throttle_pct,panel_id,group,aileron_id,x_m,y_m,z_m,area_m2,span_m,aoa_deg,beta_deg,q_pa,cl,cd,cm,lift_x_n,lift_y_n,lift_z_n,drag_x_n,drag_y_n,drag_z_n,downwash_y_mps,slipstream_z_mps,deflection_deg,spoiler_lift_loss,spoiler_profile_drag_n\n";
    if (sweeps.isOpen()) sweep<<"aircraft,alpha_deg,tas_mps,altitude_m,status,cl,cd,cm,cl_body_z,cn_body_y,l_over_d,cy,aero_total_force_x_all_n,aero_total_force_y_all_n,aero_total_force_z_all_n\n";
    if (integration.isOpen()) analytic<<"test,residual,tolerance,status\n";
    if (nonInterference.isOpen()) noninterference<<"aircraft,layers,steps,double_count,byte_equal\n";
    if (coordinate.isOpen()) coord<<"heading_deg,wind_case,residual_mps,read_order_residual_mps\n";
    if (panelData.isOpen()) panels<<"aircraft,configuration,throttle_pct,panels,force_reconciliation_n,moment_reconciliation_nm,relative_check_mps,panel_force_error_n,panel_torque_error_nm,slipstream_panels,downwash_panels,aileron_mask\n";

    bool transforms=true;
    for (double heading : {0.,87.,196.,-123.})
        for (const auto wind : {Vector3D{},Vector3D(0,0,15),Vector3D(0,0,-15),Vector3D(9,0,0),
             Vector3D(-9,0,0),Vector3D(0,6,0),Vector3D(0,-6,0),Vector3D(3,4,-9)})
        {
            const GPSLocation position(51.45,-.45,1500);
            Frame f;
            f.worldCG=position.position(); f.bodyToWorld=position.makeQOrientation()*MathSupport<double>::MakeQOrientation(7.,heading,22.);
            f.cg={.15,1.5,-.53}; f.velocity={3,-4,-65}; f.rates={.12,-.2,.16};
            Atmosphere::Settings settings;
            settings.source=Atmosphere::Source::Manual; settings.layerCount=2;
            settings.layers[0]={0,wind}; settings.layers[1]={4000,wind*1.5};
            settings.gust={{4,2,1},0,10,18};
            settings.turbulenceRms=.8;
            f.atmosphere.configure(settings,position,0);
            const Vector3D p{8,1,5}, q{-6,0,-3};
            const auto r=p-f.cg;
            const auto world=position.position()+QVRotate(f.bodyToWorld,r);
            const double t=4.25;
            const auto w=f.atmosphere.sample(world,t).total();
            const auto direct= w-QVRotate(f.bodyToWorld,f.velocity)-(QVRotate(f.bodyToWorld,f.rates)^QVRotate(f.bodyToWorld,r));
            const auto a=sample(f,p,t);
            sample(f,q,6.5);
            const auto b=sample(f,p,t);
            const auto error=(QVRotate(f.bodyToWorld,a.incoming)-direct).Magnitude();
            const auto ordering=(a.incoming-b.incoming).Magnitude();
            transforms&=a.valid&&error<1e-10&&ordering==0;
            if (coordinate.isOpen()) coord<<heading<<','<<wind.x<<':'<<wind.y<<':'<<wind.z<<','<<error<<','<<ordering<<'\n';
        }
    check("ECEF positions, attitudes, offset rates, profile/gust/turbulence and sample order",transforms);
    const Vector3D start{5,8,13},v{4,-6,2};
    auto a=start,b=start;
    for (int i=0;i<50;++i)
    {
        a=midpoint(a,v,v,.02,true);
        b=midpoint(b,v,v,.02,false);
    }
    const auto streamError=(a-start-v.Unit()).Magnitude(), particleError=(b-start-v).Magnitude();
    check("Uniform streamline analytic distance",streamError<1e-11);
    check("Uniform particle analytic displacement",particleError<1e-11);
    if (integration.isOpen())
        analytic<<"streamline,"<<streamError<<",1e-11,"<<(streamError<1e-11)<<"\nparticle,"<<particleError<<",1e-11,"<<(particleError<1e-11)<<'\n';
    check("Invalid and zero flow bounded",midpoint(start,{},v,.5,true)==start &&
       midpoint(start,v,{std::numeric_limits<double>::quiet_NaN(),0,0},1,false)==start);
    Frame historical;
    historical.recorded=true; historical.ambientAvailable=false;
    check("Legacy replay does not invent wind",!sample(historical,start,10).valid);
    historical.ambientAvailable=true; historical.recordedAmbient={3,1,-4};
    historical.bodyToWorld={1,0,0,0};
    check("V8 replay reads recorded uniform wind",sample(historical,start,10).incoming==historical.recordedAmbient);

    Tunnel tunnel, otherTunnel;
    for (auto type : {Aircraft::A320,Aircraft::A380,Aircraft::SR22,Aircraft::Harrier})
    {
        Condition condition;
        condition.aircraft=type; condition.speed=type==Aircraft::SR22 ? 62 : 92;
        condition.throttle=45; condition.wind=12; condition.from=263; condition.alpha=4; condition.beta=3;
        condition.rates={.051,-.043,.071}; condition.seconds=4;
        condition.turbulence=.3; condition.gust=6; condition.vertical=2;
        const auto original=otherTunnel.evaluate(condition);
        check("Independent baseline frame available",bool(original.frame));
        const int configurations=type==Aircraft::A320||type==Aircraft::A380?6:3;
        for (int config=0;config<configurations;++config)
        {
            auto q=condition;
            q.configuration=config; q.gearDown=config>0;
            q.throttle=config==0?0:65;
            q.nozzle=config==2?45:0;
            q.spoilerLeft=config==3?.6:0; q.spoilerRight=config==4?.7:0;
            q.independentAilerons=type==Aircraft::A380;
            q.ailerons={-1,-3,-5,1,3,5};
            q.elevator=2; q.aileron=3; q.trim=1; q.rudder=-1;
            const auto result=tunnel.evaluate(q);
            if (!result.frame)
            {
                std::fprintf(stderr,"type=%d config=%d: %s\n",int(type),config,qPrintable(result.issue));
                check("Isolated frame valid",false);
                continue;
            }
            const auto& frame=*result.frame;
            std::array<Vector3D,5> panelForce{},panelMoment{},loadsForce{},loadsMoment{};
            double flowError=0;
            int slipstream=0, wake=0;
            unsigned ailerons=0;
            for (const auto& p:frame.panels)
            {
                if (p.group>=0 && p.group<5)
                {
                    panelForce[p.group]+=p.lift+p.drag;
                    panelMoment[p.group]+=p.armMoment+p.intrinsic;
                }
                flowError=std::max(flowError,(p.relative-(p.pointVelocity-p.ambient-p.downwash-p.slipstream)).Magnitude());
                if (p.slipstream.Magnitude()>.001) ++slipstream;
                if (p.downwash.Magnitude()>.001) ++wake;
                if (p.surface>=0) ailerons|=1u<<p.surface;
                if (loading.isOpen())
                    loads<<int(type)<<','<<config<<','<<q.throttle<<','<<p.id<<','<<p.group<<','<<p.surface<<','
                         <<p.position.x<<','<<p.position.y<<','<<p.position.z<<','<<p.area<<','<<p.span<<','
                         <<p.aoa<<','<<p.beta<<','<<p.q<<','<<p.cl<<','<<p.cd<<','<<p.cm<<','
                         <<p.lift.x<<','<<p.lift.y<<','<<p.lift.z<<','<<p.drag.x<<','<<p.drag.y<<','<<p.drag.z<<','
                         <<p.downwash.y<<','<<p.slipstream.z<<','<<p.deflection<<','<<p.spoilerLiftLoss<<','<<p.spoilerPressureDrag<<'\n';
            }
            for (const auto& l:frame.loads)
                if (l.group>=0 && l.group<5) { loadsForce[l.group]+=l.force; loadsMoment[l.group]+=l.moment; }
            double forceError=0,momentError=0;
            for (unsigned j=0;j<5;++j)
            {
                forceError=std::max(forceError,(panelForce[j]-loadsForce[j]).Magnitude());
                momentError=std::max(momentError,(panelMoment[j]-loadsMoment[j]).Magnitude());
            }
            check("Production relative airflow and panel wrench",frame.panels.size()>10 &&
                flowError<1.e-8 && forceError<.25 && momentError<1.0 &&
                frame.forceResidual.Magnitude()<1.0 && frame.momentResidual.Magnitude()<3.0);
            if (panels.device()->isOpen())
                panels<<int(type)<<','<<config<<','<<q.throttle<<','<<frame.panels.size()<<','
                      <<frame.forceResidual.Magnitude()<<','<<frame.momentResidual.Magnitude()<<','<<flowError<<','
                      <<forceError<<','<<momentError<<','<<slipstream<<','<<wake<<','<<ailerons<<'\n';
        }
        if (sweeps.isOpen())
            for (int alpha=-6;alpha<=16;++alpha)
            {
                auto q=condition;
                q.alpha=alpha; q.beta=0; q.rates={}; q.wind=q.turbulence=q.gust=q.vertical=0;
                const auto point=tunnel.evaluate(q);
                sweep<<int(type)<<','<<alpha<<','<<q.speed<<','<<q.height<<',';
                if (!point.frame) { sweep<<"rejected,,,,,,,,,,\n"; continue; }
                const auto values=coefficients(*point.frame,q);
                sweep<<(values?"valid":"coefficients unavailable");
                if (values) for (const auto value : *values) sweep<<','<<value;
                else sweep<<",,,,,,,";
                const auto& total=point.frame->totalForce;
                sweep<<','<<total.x<<','<<total.y<<','<<total.z<<'\n';
            }
        Tunnel reference;
        const auto trajectory=reference.diagnosticTrajectory(condition,0);
        for (unsigned layers : {unsigned(LocalVectors),unsigned(Streams),unsigned(Particles),unsigned(0x7fff)})
        {
            Tunnel comparison;
            const auto variant=comparison.diagnosticTrajectory(condition,layers);
            const bool same=!trajectory.empty() && trajectory.size()==variant.size() &&
                std::memcmp(trajectory.data(),variant.data(),trajectory.size()*sizeof(double))==0;
            check("Production trajectory unaffected by capture and flow queries",same);
            if (nonInterference.isOpen()) noninterference<<int(type)<<','<<layers<<",120,"<<variant.size()<<','<<same<<'\n';
        }
        const auto repeat=otherTunnel.evaluate(condition);
        check("Separate tunnel evaluation remains invariant",original.frame && repeat.frame &&
              (original.frame->totalForce-repeat.frame->totalForce).Magnitude()<1e-7 &&
              (original.frame->totalMoment-repeat.frame->totalMoment).Magnitude()<1e-6);
    }
    return passed?0:1;
}
