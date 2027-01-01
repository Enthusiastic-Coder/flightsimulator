#include "stdafx.h"
#include "SpringModel.h"
#include "ImpactExperiment.h"
#include "SuspensionClock.h"
#include "GroundExperiment.h"
#include "WheelStudy.h"
#include "WheelDynamics.h"
#include "StaticSupport.h"
#include <algorithm>

SpringModel::SpringModel()
{
	_channel_mass = 0.0;
	_spring_mass = 0.0;
	_restitution = 0.0;
	_spring_friction = 0.0;
	_spring_minimum = 0.0;
	_spring_equilibrium = 0.0;
	_spring_length = 0.0;
	_spring_constant = 0.0;
	_separator_velocity = 0.0;
	_separator_distance = 0.0;
	_resting_mass_velocity = 0.0;
	_normalMass = 0.0;
	_ground_friction_coeff = 0.0;
	_dMaxFriction = 0.0;
	_spring_normal = Vector3D(0, -1.0, 0);
	_bHasWheels = false;
	_qSteering = QuarternionD::Q0();
	_steering_angle = 0.0;
	_wheel_linear_velocity = 0.0;
	_wheel_radius = 0.0;
	_wheel_angle_position = 0.0;
	_DrivingState = DrivingState::BRAKE;
}

void SpringModel::reset()
{
    _tyreContact = {};
    _aircraftContact = {};
    _aircraftBrake = -1;
    _aircraftSteering = 0;
	_separator_velocity = 0.0;
	_separator_distance = _spring_equilibrium;
	_resting_mass_velocity = 0.0;
	_dMaxFriction = 0.0;
	_normalMass = 0.0;
	_springForce = 0.0;
	_velocityBody.Reset();
	_wheel_linear_velocity = 0.0;
	_wheel_angle_position = 0.0;
	_steering_angle = 0.0;
	_qSteering = QuarternionD::Q0();
	_DrivingState = DrivingState::BRAKE;
}

void SpringModel::setChannelMass(double v)
{
	_channel_mass = v;
}

void SpringModel::setSpringMass(double v)
{
	_spring_mass = v;
}

void SpringModel::setMinimumDistance(double v)
{
	_spring_minimum = v;
}

void SpringModel::setEquilibriumDistance(double v)
{
	_spring_equilibrium = v;
	_separator_distance = v;
}

void SpringModel::setLength(double v)
{
	_spring_length = v;
}

void SpringModel::setMinEqLen(double min, double eq, double dx)
{
	setMinimumDistance(min);
	setEquilibriumDistance(eq);
	setLength(eq + dx);
}

void SpringModel::setRestitution(double v)
{
	_restitution = v;
}

void SpringModel::setContactFrictionCoefficient(double v)
{
	_ground_friction_coeff = tan(DegreesToRadians(v));
}

void SpringModel::setSpringFriction(double v)
{
	_spring_friction = v;
}

void SpringModel::calculateSpringConstant()
{
	_spring_constant = _channel_mass * 9.80665 / fabs(_spring_length - _spring_equilibrium);
}

double SpringModel::normalMass() const
{
	return _normalMass;
}

double SpringModel::channelMass() const
{
	return _channel_mass;
}

double SpringModel::springMass() const
{
	return _spring_mass;
}

double SpringModel::springForce() const
{
	return _springForce;
}

double SpringModel::staticCompressionLoad() const
{
    return std::max(0.0, _spring_constant * (_spring_length - _separator_distance));
}

double SpringModel::getMaxFrictionForce() const
{
	return _dMaxFriction;
}

double SpringModel::groundFrictionCoefficient() const
{
	return _ground_friction_coeff;
}

void SpringModel::setSpringNormal(Vector3D n)
{
	_spring_normal = n;
}

void SpringModel::setRecorderHook(FlightRecorder& a)
{
	a.addDataRef(_separator_distance);
	a.addDataRef(_steering_angle);
	a.addDataRef(_wheel_angle_position);
}

void SpringModel::resetSpringForces()
{
	_qGround = _qSteering * ~(_heightData.qNormal().toDouble()) * _qBodyOrient;
	_velocityBodyGroundFrame = QVRotate(_qGround, _velocityBody);
	double velocity = -_velocityBodyGroundFrame * _spring_normal;
	_springForce = 0.0;
	_separator_velocity += velocity - _resting_mass_velocity;
	_resting_mass_velocity = velocity;
	_forceBody.Reset();
}

void SpringModel::applySpringForce(double dt)
{
	double dx = _spring_length - _separator_distance;
	double factor = dt / _spring_mass;
	double tension = _spring_constant * dx;

	_separator_velocity += factor * tension;
	double dvel = factor * _spring_friction * _separator_velocity;

	_separator_velocity -= fabs(dvel) > fabs(_separator_velocity) ? _separator_velocity : dvel;
	_separator_distance += _separator_velocity * dt;

	double friction = _spring_friction * _resting_mass_velocity;
    const double elastic=tension;
	tension -= fabs(friction) > fabs(tension) ? tension : friction;
    if (_legacyLoadSample)
    {
        _legacyLoadSample->spring=elastic;
        _legacyLoadSample->damper=tension-elastic;
        _legacyLoadSample->rate=_resting_mass_velocity;
    }

	if (tension > 0)
		_springForce += tension;
}

void SpringModel::applyGravity(double dt)
{
	_separator_velocity -= QVRotate(~(_heightData.qNormal().toDouble()), -_gravity).y * dt;
	_separator_distance += _separator_velocity * dt;
}

void SpringModel::applyConstraints(double dt, double calibrationStopMass)
{
	if (_separator_distance < _spring_minimum)
	{
		double tension = -(_restitution + 1) * _channel_mass * _spring_mass
			*  _separator_velocity
			/ (_channel_mass + _spring_mass) / dt;

		if (tension > 0)
        {
			_springForce += tension;
            if (_legacyLoadSample) _legacyLoadSample->strutStop=tension;
        }

		_separator_velocity += tension / _spring_mass * dt;
		_separator_distance += _separator_velocity * dt;
	}

    double dMaxSepDist = std::min(_spring_length, _heightData.Height() + _separator_distance);

	if (_separator_distance > dMaxSepDist)
	{
		_separator_velocity = 0;
		_separator_distance = dMaxSepDist;
	}

	if (_separator_distance < _spring_minimum)
	{
		_separator_distance = _spring_minimum;

		if (_separator_velocity  < 0)
			_separator_velocity = 0.0f;

		// _resting_mass is calculated by JSONRigidBody distribution algorithm
		double tension = -(_restitution + 1) * (calibrationStopMass>0 ? calibrationStopMass : _channel_mass) * _resting_mass_velocity / dt;

		if (tension > 0)
        {
			_springForce += tension;
            if (_legacyLoadSample) _legacyLoadSample->bodyStop=tension;
        }
	}
}

double SpringModel::separatorDistance() const
{
	return _separator_distance;
}

double SpringModel::displacementDistance() const
{
	return _separator_distance - _spring_equilibrium;
}

// ************ Simulation in RealTime ******************
void SpringModel::update(double dt, double calibrationStopMass)
{
    if (_legacyLoadSample) *_legacyLoadSample={dt,_spring_length-_separator_distance};
	// Normal Force Y
	resetSpringForces();
    if(auto* p=SuspensionStudy::probe){++p->springs;++p->dampers;}
	applyGravity(dt);
	applySpringForce(dt);
    const double beforeStop=SuspensionStudy::probe?_springForce:0;
	applyConstraints(dt,calibrationStopMass);
    if(auto* p=SuspensionStudy::probe)
        p->sample(dt,_springForce,_spring_length-_separator_distance,_springForce-beforeStop,_bHasWheels);

	// Ground X-Z Friction + use of Normal Y force
	if (isGroundContact()) {
        if(SuspensionStudy::probe && _bHasWheels)++SuspensionStudy::probe->tyres;
        const double before=-_wheel_linear_velocity;
        if (_bHasWheels && (WheelDynamics::active || StaticSupport::active)) {
            // The leaf solver owns both tangent components and spin.
            const auto n=QVRotate(~_qBodyOrient,QVRotate(_heightData.qNormal().toDouble(),Vector3D(0,1,0))).Unit();
            _forceBody=QVRotate(_qGround,n*std::max(0.,_springForce));
        } else applyGroundForce(dt);
        if (_bHasWheels && WheelStudy::observer) {
            WheelStudy::Basis frame(QVRotate(~_qBodyOrient,QVRotate(_heightData.qNormal().toDouble(),Vector3D(0,1,0))),
                QVRotate(MathSupport<double>::MakeQHeading(_steering_angle),Vector3D(0,0,-1)));
            const auto force=getBodyForce();
            const auto spinMass=.5*_spring_mass;
            const double locked=WheelStudy::mode==WheelStudy::Coupled && _DrivingState==DrivingState::BRAKE?
                .5*spinMass*before*before:0.;
            WheelStudy::observer(this,{dt,_velocityBody*frame.t,_velocityBody*frame.s,_velocityBody*frame.n,
                before,-_wheel_linear_velocity,force*frame.t,force*frame.s,force*frame.n,_dMaxFriction,
                spinMass,.5*_spring_constant*std::pow(_spring_length-_separator_distance,2),locked});
        }
    }

	onUpdateWheelRotation(dt);
}

void SpringModel::setBodyOrientation(const QuarternionD& qOrient)
{
	_qBodyOrient = qOrient;
}

void SpringModel::setSteeringOrientation(const QuarternionD& qSteering)
{
	_qSteering = qSteering;
}

void SpringModel::setVelocityBody(const Vector3D& velocityBody)
{
	_velocityBody = velocityBody;
}

void SpringModel::setGravity(const Vector3D& gravity)
{
	_gravity = gravity;
}

void SpringModel::setWheelRadius(double r)
{
	_wheel_radius = r;
}

void SpringModel::setHasWheels(bool bHasWheels)
{
	_bHasWheels = bHasWheels;
}

void SpringModel::setDrivingState(SpringModel::DrivingState d)
{
    _DrivingState = d;
}

void SpringModel::setSteeringAngle(double v)
{
    if (usesAircraftWheelContact())
        _aircraftSteering = v;
    else
        _steering_angle = v;
}

void SpringModel::incrSteeringAngle(double diff)
{
    if (usesAircraftWheelContact())
        _aircraftSteering += diff;
    else
        _steering_angle += diff;
}

void SpringModel::setWheelSpeed(double v)
{
    _wheel_linear_velocity = v;
}

void SpringModel::incrWheelSpeed(double diff)
{
    _wheel_linear_velocity += diff;
}

bool SpringModel::hasWheels()
{
	return _bHasWheels;
}

double SpringModel::getWheelRadius()
{
	return _wheel_radius;
}

const Vector3D& SpringModel::getAppliedForce() const
{
	return _forceBody;
}

Vector3D SpringModel::getBodyForce()
{
	return usesAircraftWheelContact() ? _forceBody : QVRotate(~_qGround, _forceBody);
}

HeightData& SpringModel::getHeightData()
{
	return _heightData;
}

const Vector3D& SpringModel::getGravity() const
{
	return _gravity;
}

const Vector3D& SpringModel::getVelocityBody() const
{
	return _velocityBody;
}

SpringModel::DrivingState SpringModel::getDrivingState()
{
	return _DrivingState;
}

double SpringModel::getWheelSpeed()
{
	return _wheel_linear_velocity;
}

double SpringModel::getSteeringAngle()
{
	return _steering_angle;
}

bool SpringModel::isGroundContact()
{
    return usesAircraftWheelContact() ? _aircraftContact.normal > 0.01 * _channel_mass * 9.80665
                                      : getHeightData().Height() <= 0.1;
}

SpringModel::TyreContact SpringModel::takeTyreContact()
{
    const auto contact = _tyreContact;
    _tyreContact = {};
    return contact;
}

Vector3D SpringModel::separatorPosition(const Vector3D& contactPos) const
{
	// Local Model coordinates
	return contactPos + _separator_distance * _spring_normal;
}

Vector3D SpringModel::equilibriumContactPosition(const Vector3D& attachment) const
{
    return attachment + _spring_equilibrium * _spring_normal;
}

void SpringModel::applyGroundForce(double dt)
{
	_normalMass = _springForce / _gravity.y;
	_dMaxFriction = fabs(groundFrictionCoefficient() * _springForce);

	const auto mode=WheelStudy::mode;
    if (_bHasWheels && mode!=WheelStudy::Reference && mode!=WheelStudy::DiskOnly) {
        const WheelStudy::Basis frame(QVRotate(~_qBodyOrient,QVRotate(_heightData.qNormal().toDouble(),Vector3D(0,1,0))),
            QVRotate(MathSupport<double>::MakeQHeading(_steering_angle),Vector3D(0,0,-1)));
        const auto solution=WheelStudy::solve(_velocityBody*frame.t,_velocityBody*frame.s,-_wheel_linear_velocity,
            _springForce,frame.valid?groundFrictionCoefficient():0.,dt,.5*_spring_mass,_DrivingState==DrivingState::BRAKE,mode);
        _wheel_linear_velocity=-solution.u;
        _forceBody=QVRotate(_qGround,frame.n*_springForce+frame.t*solution.x+frame.s*solution.y);
        return;
    }
    _forceBody = _velocityBodyGroundFrame * _normalMass / dt;
    _forceBody.x = (_forceBody.x > 0 ? -1 : 1) * std::min(fabs(_forceBody.x), _dMaxFriction);
	_forceBody.y = _springForce;
    _forceBody.z = (_forceBody.z > 0 ? -1 : 1) * std::min(fabs(_forceBody.z), _dMaxFriction);

    if (_bHasWheels) {
        onApplySteeringForce(dt);
        // Isolated Audi A/B probe only. Never change the live friction law.
        const auto* study=GroundExperiment::driver;
        if ((study && study->circularGrip) || mode==WheelStudy::DiskOnly) {
            const auto magnitude=std::hypot(_forceBody.x,_forceBody.z);
            if (magnitude>_dMaxFriction) {
                _forceBody.x*=_dMaxFriction/magnitude;
                _forceBody.z*=_dMaxFriction/magnitude;
            }
        }
    }
}

void SpringModel::onApplySteeringForce(double dt)
{
	double fMaxLinearAcceleration = groundFrictionCoefficient() * getGravity().y * dt;
	const auto* study=GroundExperiment::driver;
    double fDv = (study && study->tangentSlip ? _velocityBodyGroundFrame.z : getVelocityBody().z) - _wheel_linear_velocity;
    // Capture the peak visual sample before the existing friction step spins up the tyre.
    const TyreContact contact{std::abs(fDv), std::abs(_velocityBodyGroundFrame.z), _springForce};
    if (contact.slip * contact.speed * contact.load > _tyreContact.slip * _tyreContact.speed * _tyreContact.load)
        _tyreContact = contact;
	double fMaxRotDv = 2.0 * _normalMass / _spring_mass * fMaxLinearAcceleration;

	// Wheel is Slave to friction
	if (fabs(fDv) < fMaxRotDv)
	{
		_wheel_linear_velocity += fDv;
	}
	else if (fDv>0)
	{
		_wheel_linear_velocity += fMaxRotDv;
	}
	else
	{
		_wheel_linear_velocity -= fMaxRotDv;
	}

	if (_DrivingState == DrivingState::BRAKE)
		return;

	double dReactiveRestingMassForce = fabs(_normalMass * fDv / dt);

	if (_DrivingState == DrivingState::POWERED)
        _forceBody.z = std::min(dReactiveRestingMassForce, getMaxFrictionForce());
	else
        _forceBody.z = std::min(dReactiveRestingMassForce, fabs(_forceBody.z));

	if (fDv > 0)
		_forceBody.z = -_forceBody.z;
}

void SpringModel::onUpdateWheelRotation(double dt)
{
	if (_bHasWheels)
	{
		_wheel_angle_position += _wheel_linear_velocity / getWheelRadius() * dt;

		if (_wheel_angle_position > 360)
			_wheel_angle_position -= 360;

		if (_wheel_angle_position < -360)
			_wheel_angle_position += 360;
	}
}

double SpringModel::wheelAnglePosition() const
{
	return RadiansToDegrees(_wheel_angle_position);
}

double SpringModel::getLocalSteeringDirection()
{
	return -_steering_angle;
}

//////////////////////////////////////////////////////////


void SpringModel::configureAircraftWheel(const AircraftWheel::Parameters& parameters)
{
    _aircraftWheel = parameters;
}

Vector3D SpringModel::aircraftUnloadedPoint(const Vector3D& attachment) const
{
    return attachment + _spring_normal * _spring_length;
}

double SpringModel::aircraftStaticLoad(double compression) const
{
    if (_aircraftWheel.compliantTravelStop)
        return AircraftWheel::compliantLoad(compression,aircraftStroke(),0.,_spring_constant,0.).normal();
    return AircraftWheel::normalLoad(compression,aircraftStroke(),0.,_spring_constant,0.,9.80665*_channel_mass);
}

Vector3D SpringModel::aircraftPatch(const Vector3D& attachment, double clearance,
                                    const Vector3D& normal) const
{
    const double projection = -(_spring_normal * normal);
    const double compression = projection > 0.2
        ? std::clamp(-clearance / projection, 0.0, aircraftStroke()) : 0.0;
    return aircraftUnloadedPoint(attachment) - _spring_normal * compression;
}

void SpringModel::clearAircraftContact()
{
    _springForce = _normalMass = _dMaxFriction = 0;
    _aircraftContact = {};
    _forceBody.Reset();
    _tyreContact = {};
}

Vector3D SpringModel::updateAircraftContact(double dt, double clearance, const Vector3D& normal,
                                             const Vector3D& velocity)
{
    if(SuspensionStudy::probe)++SuspensionStudy::probe->springs;
    auto& contact = _aircraftContact;
    const double projection = -(_spring_normal * normal);
    contact.compression = projection > 0.2 ? std::max(0.0, -clearance / projection) : 0.0;
    if(ImpactExperiment::bottom>0)
        contact.compression=std::min(contact.compression,aircraftStroke());
    contact.compressionRate = -(velocity * normal);
    if(auto* p=SuspensionStudy::probe){++p->dampers;if(contact.compression>0)++p->tyres;}
    const double designLoad = 9.80665 * _channel_mass;
    if (_aircraftWheel.compliantTravelStop)
    {
        const auto load=AircraftWheel::compliantLoad(contact.compression*projection,
            aircraftStroke(),contact.compressionRate,_spring_constant,_spring_friction);
        contact.normal=load.normal();
        contact.spring=load.spring;
        contact.damper=load.damper;
        contact.bumpStop=load.bumpStop;
    }
    else
        contact.normal = AircraftWheel::normalLoad(contact.compression * projection,
            aircraftStroke(), contact.compressionRate, _spring_constant, _spring_friction, designLoad);
    _separator_distance = _spring_length - std::min(contact.compression, aircraftStroke());
    if(auto* p=SuspensionStudy::probe)
        p->sample(dt,contact.normal,contact.compression,contact.bumpStop,true);
    _springForce = contact.normal;
    _normalMass = contact.normal / 9.80665;
    contact.surfaceFriction = _aircraftWheel.friction * _surfaceGrip;
    _dMaxFriction = contact.surfaceFriction * contact.normal;
    const double forwardSpeed = -velocity.z;
    if (_aircraftWheel.casterLimit == 0)
    {
        // Steering range tapers at runway speed; the rudder control path is
        // unchanged. Fixed main assemblies receive a zero steering request.
        const double blend = std::clamp((std::abs(forwardSpeed) - 5) / 27, 0.0, 1.0);
        const double travel = 75 - 69 * blend;
        const double target = std::clamp(_aircraftSteering, -travel, travel);
        _steering_angle += std::clamp(target - _steering_angle, -65 * dt, 65 * dt);
    }
    else
    {
        // The free-castering nose wheel aligns to local motion. It trails
        // straight as the aircraft slows; pilot rudder input doesn't steer it.
        const double target = contact.normal > 0 && forwardSpeed > 0.3
            ? std::clamp(RadiansToDegrees(std::atan2(velocity.x, forwardSpeed)),
                -_aircraftWheel.casterLimit, _aircraftWheel.casterLimit) : 0;
        _steering_angle += std::clamp(target - _steering_angle, -85 * dt, 85 * dt);
    }
    const auto heading = MathSupport<double>::MakeQHeading(_steering_angle);
    const auto direction = QVRotate(heading, Vector3D(0, 0, -1));
    const auto forward = (direction - normal * (direction * normal)).Unit();
    const auto right = forward ^ normal;
    contact.speed = velocity * forward;
    contact.lateralSpeed = velocity * right;
    contact.omega = -_wheel_linear_velocity / _wheel_radius;
    contact.brakeRequest = _aircraftBrake >= 0 ? _aircraftBrake : (_DrivingState == DrivingState::BRAKE);
    const double preSpin=-_wheel_linear_velocity;
    if (auto* lab=StaticSupport::active) {
        auto& p=lab->append();
        p.spring=this;p.contact=&contact;
        p.t=forward;p.s=right;p.free=velocity;
        p.normal=contact.normal;p.mu=contact.surfaceFriction;
        p.radius=_wheel_radius;p.inertia=_aircraftWheel.inertia;p.omega=contact.omega;
        contact.brakeRequest=lab->demand;
        p.brake=lab->demand*_aircraftWheel.brakeForcePerDesignLoad*designLoad*p.radius;
        contact.brakeTorque=contact.longitudinal=contact.lateral=0;
        _velocityBody=velocity;
        _forceBody=normal*contact.normal;
        onUpdateWheelRotation(dt);
        return _forceBody;
    }
    AircraftWheel::resolveTyre(contact, _aircraftWheel, dt, _wheel_radius, designLoad, _antiSkidEnabled);
    _wheel_linear_velocity = -contact.omega * _wheel_radius;
    onUpdateWheelRotation(dt);
    const TyreContact visual{std::abs(contact.slip) * std::max(2.0, std::abs(contact.speed)),
                             std::abs(contact.speed), contact.normal};
    if (visual.slip * visual.speed * visual.load > _tyreContact.slip * _tyreContact.speed * _tyreContact.load)
        _tyreContact = visual;
    _velocityBody = velocity;
    _forceBody = normal * contact.normal + forward * contact.longitudinal + right * contact.lateral;
    if (WheelStudy::observer) {
        const double depth=contact.compression*projection;
        const double bump=std::max(0.,depth-.8*aircraftStroke());
        const double storage=_spring_constant*(.5*depth*depth+bump*bump*bump/aircraftStroke());
        WheelStudy::observer(this,{dt,contact.speed,contact.lateralSpeed,velocity*normal,preSpin,-_wheel_linear_velocity,
            contact.longitudinal,contact.lateral,contact.normal,_dMaxFriction,
            _aircraftWheel.inertia/(_wheel_radius*_wheel_radius),storage});
    }
    return _forceBody;
}
