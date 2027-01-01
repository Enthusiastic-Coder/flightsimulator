#include <chrono>
namespace Proving {
// Separate diagnostic contact response. Only the selected Audi in the
// elevated laboratory uses these forces. All torques use the patch arm.
static bool contact(GSRigidBody& body,SpringModel& s,V mount,double h){
    auto& l=lab;
    const V cg=local(body.toNonLocalTranslateFrame(body.cg()));
    if(!l.visible || std::abs(cg.x)>520 || std::abs(cg.z)>1050 || cg.y< -16 || h<=0)return false;
    const auto q=~origin().makeQOrientation()*body.getOrientation();
    const V axis=QVRotate(q,s.suspensionAxis());
    const V attach=cg+QVRotate(q,mount-body.cg());
    Hit hit;
    const bool wheel=s.hasWheels();
    const double r=wheel?s.getWheelRadius():0;
    const double rest=s.unloadedLength(),stroke=s.aircraftStroke();
    // Audi mesh hubs are a radius above the zero plane at static trim.
    const V top=attach-axis*(r+.20);
    using Clock=std::chrono::steady_clock;
    auto begin=l.profile && wheel?Clock::now():Clock::time_point{};
    const int corner=(mount.z>0?2:0)+(mount.x>0);
    const auto& prior=l.wheel[corner];
    double shortest=rest-stroke;
    if(wheel && l.filtered){
        // First placement must fit within the strut. Subsequently bound
        // newly encountered surface height by prior reach and swept travel.
        const auto displacement=body.getTotalBodyVelocityCG(mount-body.cg()).Magnitude()*h;
        shortest=(prior.face>=0?prior.travel:(l.time>0?rest:rest-stroke))-displacement-.002;
    }
    int hull=0;
    V sweep{};
    if(l.swept && !wheel){
        for(;hull<l.hullCount && l.hullId[hull]!=&s;++hull){}
        if(hull==l.hullCount){
            if(hull>=32)throw std::runtime_error("hull history capacity");
            l.hullId[hull]=&s;l.hullFace[hull]=-1;++l.hullCount;
        }
        sweep=QVRotate(q,body.getTotalBodyVelocityCG(mount-body.cg()))*h;
    }
    const bool found=wheel?l.track.query(top,axis,hit,r-.19,r+rest+.08,false,l.filtered?r:0,shortest,prior.face,l.swept?(prior.face>=0?prior.travel:.20):-1)
                          :l.track.query(attach,axis,hit,-.45,.08,true,0,-1e9,l.swept?l.hullFace[hull]:-1,l.swept?0:-1,sweep);
    if(l.swept && !wheel)l.hullFace[hull]=hit.index;
    if(l.profile && wheel){
        l.queryNs+=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-begin).count();
        ++l.queries;
    }
    double normal=0,travel=rest,slip=0;
    V f{};
    // The finite study also integrates free spin during flight.
    WheelDynamics::Patch* patch=nullptr;
    if(wheel && WheelDynamics::active){
        auto& set=*WheelDynamics::active;
        patch=&set.append();
        patch->spring=&s;
        patch->radius=r;patch->inertia=2*set.scale;
        patch->omega=-s.getWheelSpeed()/r;
        patch->mu=s.groundFrictionCoefficient();
        patch->drive=.25*body.getMass()*set.acceleration*r;
        patch->arm=mount-body.cg();patch->t={0,0,-1};patch->s={1,0,0};
    }
    if(found){
        const V n=QVRotate(~q,hit.normal);
        const double projection=wheel?-(n*s.suspensionAxis()):1.;
        const double distance=wheel?hit.travel-r/projection:hit.travel;
        travel=std::clamp(distance,rest-stroke,rest);
        const double x=wheel?rest-distance:.055-distance;
        const double bottom=std::max(0.,x-(wheel?stroke:0.));
        const V arm=QVRotate(~q,hit.point-cg);
        const V v=body.getTotalBodyVelocityCG(arm);
        const double vn=n*v;
        if(x>0 && arm*n<0){
            if(auto* joint=JointLab::active; joint && joint->road){
                auto& row=joint->add();
                row.n=n;row.v=v;row.r=arm;row.depth=x;
                row.k=wheel?s.aircraftSpringStiffness():9e5;
                row.c=s.aircraftDamping()+(bottom>0?14000.:0.);
                if(joint->hardRoad){
                    // Parallel unilateral end stop, normal only. The wheel
                    // keeps its authored spring and finite tyre response.
                    if(wheel && x-h*vn>=stroke){
                        auto& stop=joint->add();
                        stop.n=n;stop.v=v;stop.r=arm;
                        stop.target=-std::max(0.,stroke-x)/h;
                    }
                    if(!wheel)row.k=row.c=0;
                }
                row.onset=stroke;row.bump=wheel?1.4e6/.05:0;
                row.basis(QVRotate(MathSupport<double>::MakeQHeading(s.getSteeringAngle()),V(0,0,-1)));
                if(wheel){
                    row.inertia=joint->roadInertia;row.spin=-s.getWheelSpeed()/r;
                    row.radius=r;row.mu=s.groundFrictionCoefficient();
                    row.spring=&s;row.corner=corner;
                    slip=std::hypot(v*row.t-r*(row.spin+body.angularVelocity()*row.side),v*row.side);
                    l.stopJ+=row.energy(x)-.5*row.k*std::min(stroke,x)*std::min(stroke,x);
                }else l.stopJ+=row.energy(x);
                l.penetration=std::max(l.penetration,bottom);
            }else{
            const double k=wheel?s.aircraftSpringStiffness():0.;
            const double elastic=k*x+bottom*(wheel?1.4e6:9e5);
            const double damp=s.aircraftDamping()+(bottom>0?14000.:0.);
            normal=std::max(0.,elastic-damp*vn);
            l.stopJ+=.5*(wheel?1.4e6:9e5)*bottom*bottom;
            if(wheel)l.stopJ+=.5*k*(x*x-std::min(stroke,x)*std::min(stroke,x));
            l.damping+=(normal-elastic)*vn*h;
            l.penetration=std::max(l.penetration,bottom);
            f=n*normal;
            if(!wheel)l.structure+=normal*h;
            else if(patch){
                const auto dir=QVRotate(MathSupport<double>::MakeQHeading(s.getSteeringAngle()),V(0,0,-1));
                patch->t=(dir-n*(dir*n)).Unit();patch->s=patch->t^n;
                patch->arm=arm;patch->velocity=v;patch->normal=normal;
                slip=std::hypot(v*patch->t-r*patch->omega,v*patch->s);
            }
            else {
                const auto heading=MathSupport<double>::MakeQHeading(s.getSteeringAngle());
                auto dir=QVRotate(heading,V(0,0,-1));
                auto t=(dir-n*(dir*n)).Unit(),side=t^n;
                const double spinMass=.5*s.springMass();
                const bool lock=s.getDrivingState()==SpringModel::DrivingState::BRAKE;
                double rim=-s.getWheelSpeed();
                if(lock){l.brake-=.5*spinMass*rim*rim;rim=0;}
                const double u=v*t-rim,w=v*side;
                slip=std::hypot(u,w);
                // One bounded velocity response. Share the effective mass
                // across simultaneous patches instead of cancelling each
                // wheel's full chassis slip independently.
                double mass=s.channelMass();
                double fx=-u/(h*(2/mass+(lock?0:1/spinMass)));
                double fy=-w*mass/(2*h);
                double scale=std::min(1.,normal*s.groundFrictionCoefficient()/std::max(1.e-12,std::hypot(fx,fy)));
                if(scale<1)++l.saturated;
                fx*=scale;fy*=scale;
                if(!lock)rim-=fx*h/spinMass;
                s.setWheelSpeed(-rim);
                l.tyre+=(fx*u+fy*w)*h;
                f+=t*fx+side*fy;
            }
            body.setBodyFrame();
            body.applyForce(arm,f);
            }
        }
        s.getHeightData().setData(float(.15+distance-travel),CircularSurface::contactFrame(QVRotate(body.getGroundOrientation()*~q,hit.normal)));
    }else s.getHeightData().setData(5);
    if(wheel){
        int id=(mount.z>0?2:0)+(mount.x>0);
        l.wheel[id]={top,found?hit.point:top+axis*(rest+r),hit.normal,normal,travel,slip,-s.getWheelSpeed(),0,hit.index};
    }
    s.roadState(travel,f,normal*s.groundFrictionCoefficient(),h);
    return true;
}
}
