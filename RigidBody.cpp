#include "StdAfx.h"
#include "RigidBody.h"
#include "CoupledImpact.h"
#include "ImpactExperiment.h"
#include "RotationStudy.h"
#include "PhysicsKernel.h"


Particle::Particle() 
	: _mass(0.0f) 
{}

void Particle::setMass(double mass)
{
	_mass = mass;
}

double Particle::getMass() const
{
	return _mass;
}

void Particle::setPosition( double x, double y, double z)
{
	setPosition(Vector3D(x,y,z));
}

void Particle::setPosition( const Vector3D &v )
{
	_position = v;
}

void Particle::setVelocity( double x, double y, double z )
{
	setVelocity( Vector3D(x,y,z) );
}

void Particle::setVelocity( const Vector3D &v )
{
	_velocity = v;
}

const Vector3D& Particle::velocity() const
{
	return _velocity;
}

const Vector3D& Particle::position() const
{
	return _position;
}

const Vector3D& Particle::getForce() const
{
	return _force;
}

void Particle::setForce( const Vector3D& force )
{
	_force = force;
}

void Particle::applyForce( const Vector3D &r, const Vector3D &f )
{
	applyForce( f );
}

void Particle::applyForce(const Vector3D& f)
{
    if(PhysicsMath::active()==PhysicsMath::Backend::GLM)
        _force=PhysicsMath::sdk(PhysicsMath::toGL(_force)+PhysicsMath::toGL(f));
    else _force += f;
}

void Particle::update(double dt)
{
    if(PhysicsMath::active()==PhysicsMath::Backend::GLM){
        using namespace PhysicsMath;
        V v=toGL(_velocity)+toGL(_force)/_mass*dt;
        V x=toGL(_position)+v*dt;
        if(!finite(v)||!finite(x))throw std::domain_error("Invalid particle state");
        _velocity=sdk(v);_position=sdk(x);
        return;
    }
	_velocity += _force / _mass * dt;
	_position += _velocity * dt;
}

void Particle::reset()
{
	_force.Reset();
	_velocity.Reset();
}

bool Particle::isParticle()
{
	return true;
}

//////////////////////////////////////////////////////////////////////////////


bool RigidBody::setInertiaMatrix(const Matrix3x3D& inertia)
{
    using namespace PhysicsMath;
    const auto result=invert(toGL(inertia));
    const bool legacy=active()==Backend::Legacy;
    if(!legacy && !result.ok()){
        _inertiaStatus=label(result.status);
        std::fprintf(stderr,"Rejected inertia %s condition %.17g (%s)\n",
                     _inertiaStatus,result.condition,_hasInertia?"prior retained":"body inactive");
        return false;
    }
    const auto checked=legacy?inertia.Inverse():sdk(result.inverse);
    _inertia=inertia;
    _inverse_inertia=checked;
    _inertiaCondition=result.condition;
    _inertiaStatus=legacy?"Legacy":label(result.status);
    _hasInertia=true;
    return true;
}

bool RigidBody::setMassProperties(double mass,const Vector3D& centre,const Matrix3x3D& inertia)
{
    if(!std::isfinite(mass) || mass<=0 || !PhysicsMath::finite(PhysicsMath::toGL(centre))){
        _inertiaStatus="Invalid mass/CG";
        std::fprintf(stderr,"Rejected invalid mass or centre of gravity\n");
        return false;
    }
    if(!setInertiaMatrix(inertia))return false;
    setMass(mass);
    setCG(centre);
    return true;
}

void RigidBody::setAngularVelocity(const Vector3D &v)
{
    setAngularVelocity(v.x, v.y, v.z);
}

void RigidBody::setAngularVelocity( double x, double y, double z)
{
	_angular_vel = Vector3D(x,y,z);
}

void RigidBody::setTorque( const Vector3D &rhs ) 
{ 
	_torque = rhs; 
}

void RigidBody::reset()
{
	Particle::reset();
    _angularClips=0;
	_torque.Reset();
	_angular_vel.Reset();
}

const Vector3D& RigidBody::angularVelocity() const
{
	return _angular_vel;
}

void RigidBody::applyForce( const Vector3D &r, const Vector3D &f )
{
	Particle::applyForce(f);
    if(PhysicsMath::active()==PhysicsMath::Backend::GLM){
        using namespace PhysicsMath;
        _torque=sdk(toGL(_torque)+glm::cross(toGL(r),toGL(f)));
    }else _torque += r ^ f;
}

bool RigidBody::isParticle() 
{	
	return false;
}

void RigidBody::onToggleFrame(const QuarternionD& q)
{
    if(PhysicsMath::active()==PhysicsMath::Backend::GLM){
        using namespace PhysicsMath;
        if(productionKernel()){
            const Q rotation=toGL(q);
            _force=sdk(rotateFrame(rotation,toGL(_force)));
            _torque=sdk(rotateFrame(rotation,toGL(_torque)));
            return;
        }
        _force=sdk(toGL(q)*toGL(_force));
        _torque=sdk(toGL(q)*toGL(_torque));
        return;
    }
	_force = QVRotate( q, _force );
	_torque = QVRotate( q, _torque );
}

const Vector3D& RigidBody::getTorque() const
{
	return _torque;
}

void RigidBody::update(double dt)
{
    if(!_hasInertia && PhysicsMath::active()!=PhysicsMath::Backend::Legacy)return;

	setWorldFrame();
	Particle::update(dt);
	setBodyFrame();

	double MAX_FORCE = 8e8;

	MAX_FORCE = 1e8; // Configurable setting per Body
    // Only split lab runs supply an impact. The raw wrench already
    // contains J/h. Limit continuous torque, then restore the impact once.
    const auto* impact=ImpactLab::active;
    const bool split=impact && impact->count && StructuralContact::study>=StructuralContact::Study::Split;
    if (split) _torque -= impact->angular/dt;

    if(PhysicsMath::monitor){
        auto& c=PhysicsMath::counts;
        ++c.steps;c.torqueMax=std::max(c.torqueMax,_torque.Magnitude());
    }
	if(ImpactExperiment::unrestricted()){
        // dt==0 is a placement refresh, never a contact solve.
        if(!(dt>=0 && std::isfinite(dt) && std::isfinite(_torque.Magnitude())))throw std::domain_error("invalid continuous load");
    }else if( fabs(_torque.x) > MAX_FORCE || fabs(_torque.y) > MAX_FORCE || fabs(_torque.z) > MAX_FORCE)
    {
        ++_angularClips;
        if(RotationStudy::sample)RotationStudy::sample->torqueLimit=true;
        if(PhysicsMath::monitor){
            ++PhysicsMath::counts.torqueHits;
            PhysicsMath::counts.event('T',_torque,_torque.Unit()*MAX_FORCE,dt,getMass());
        }
        _torque = _torque.Unit() * MAX_FORCE;
    }

	if (split) _torque += impact->angular/dt;
    if(PhysicsMath::active()==PhysicsMath::Backend::GLM){
        using namespace PhysicsMath;
        RotationStudy::Step localStep;
        auto& info=RotationStudy::sample?*RotationStudy::sample:localStep;
        const Q q=toGL(getOrientation());
        // L3 integrates continuous torque and inserts the impulse once.
        const bool separate=split && ImpactExperiment::unrestricted();
        const V J=separate?toGL(impact->angular):V(0.);
        auto out=advance(RotationStudy::method,toGL(_angular_vel),q,toGL(_inertia),
                         toGL(_inverse_inertia),separate?toGL(_torque)-J/dt:toGL(_torque),dt,info);
        if(separate){
            if(RotationStudy::method==0){
                out.w+=toGL(_inverse_inertia)*J;
                out.q=q+(q*Q(0.,out.w))*(dt*.5);
            }else{
                // End kick transported from the leaf-start world frame.
                out.w+=toGL(_inverse_inertia)*(glm::conjugate(glm::normalize(out.q))*(q*J));
            }
        }
        if(ImpactExperiment::unrestricted() && info.failed)throw std::domain_error("rotation convergence");
        if(!finite(out.w))throw std::domain_error("Invalid angular rate");
        if(monitor)counts.rateMax=std::max(counts.rateMax,glm::length(out.w));
        if(!ImpactExperiment::unrestricted() && norm(out.w)>MAX_FORCE){
            if(monitor){
                ++counts.rateHits;counts.event('W',sdk(out.w),sdk(glm::normalize(out.w)*MAX_FORCE),dt,getMass());
            }
            info.rateLimit=true;
            out.w=glm::normalize(out.w)*MAX_FORCE;
            out.q=q+(q*Q(0.,out.w))*(dt*.5);
        }
        info.rawNorm=glm::length(out.q);
        Q checked;
        if(!unitQuaternion(out.q,checked))
            throw std::domain_error("Invalid rotation");
        _angular_vel=sdk(out.w);
        // ReferenceFrame already normalises on assignment. Avoid an extra
        // round-trip through the unit sphere on the ordinary path.
        setOrientation(sdk(productionKernel()?out.q:checked));
        return;
    }
    if(RotationStudy::method){
        RotationStudy::Step local;
        auto& info=RotationStudy::sample?*RotationStudy::sample:local;
        auto result=RotationStudy::advance(RotationStudy::method,{_angular_vel,getOrientation()},
            _inertia,_inverse_inertia,_torque,dt,info);
        _angular_vel=result.w;
        if(PhysicsMath::monitor)PhysicsMath::counts.rateMax=std::max(PhysicsMath::counts.rateMax,_angular_vel.Magnitude());
        if(fabs(_angular_vel.x)>MAX_FORCE || fabs(_angular_vel.y)>MAX_FORCE || fabs(_angular_vel.z)>MAX_FORCE){
            if(PhysicsMath::monitor){
                ++PhysicsMath::counts.rateHits;
                PhysicsMath::counts.event('W',_angular_vel,_angular_vel.Unit()*MAX_FORCE,dt,getMass());
            }
            info.rateLimit=true;
            _angular_vel=_angular_vel.Unit()*MAX_FORCE;
            result.q=getOrientation()+getOrientation()*_angular_vel*dt/2.;
        }
        if(RotationStudy::sample)info.rawNorm=result.q.Magnitude();
        setOrientation(result.q);
        return;
    }
    _angular_vel += (_inverse_inertia * ( _torque - (_angular_vel  ^ (_inertia * _angular_vel ) ) ) ) * dt;

    if(PhysicsMath::monitor)PhysicsMath::counts.rateMax=std::max(PhysicsMath::counts.rateMax,_angular_vel.Magnitude());
	if( fabs(_angular_vel.x) > MAX_FORCE || fabs(_angular_vel.y) > MAX_FORCE || fabs(_angular_vel.z) > MAX_FORCE)
    {
        if(PhysicsMath::monitor){
            ++PhysicsMath::counts.rateHits;
            PhysicsMath::counts.event('W',_angular_vel,_angular_vel.Unit()*MAX_FORCE,dt,getMass());
        }
        if(RotationStudy::sample)RotationStudy::sample->rateLimit=true;
        _angular_vel = _angular_vel.Unit() * MAX_FORCE;
    }
    if(RotationStudy::sample)
        RotationStudy::sample->rawNorm=(getOrientation()+getOrientation()*_angular_vel*dt/2.).Magnitude();

	setOrientation( getOrientation() + getOrientation() * _angular_vel * dt / 2.0);
}
