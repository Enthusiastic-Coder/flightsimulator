#pragma once

#include "interfaces.h"
#include "AircraftWheelContact.h"
#include "FlightRecorder.h"
#include <HeightData.h>
#include <jibbs/vector/vector3.h>
#include <jibbs/math/Quarternion.h>

class SpringModel : public IDataRecordable<FlightRecorder>
{
public:

	enum class DrivingState { BRAKE, NEUTRAL, POWERED };

	SpringModel();

	void reset();
    void roadState(double extension, Vector3D force, double limit, double dt) {
        _separator_distance=extension;
        _qGround=QuarternionD::Q0();
        _forceBody=force;
        _dMaxFriction=limit;
        onUpdateWheelRotation(dt);
    }
	void setChannelMass(double v);
	void setSpringMass(double v);

	void setMinimumDistance(double v);
	void setEquilibriumDistance(double v);
	void setLength(double v);

	void setMinEqLen(double min, double eq, double dx);

	void setRestitution(double v);
	void setSpringFriction(double v);
	void setContactFrictionCoefficient(double v);
	void setSpringNormal(Vector3D n);

	void calculateSpringConstant();

	double separatorDistance() const;
	double displacementDistance() const;

	double channelMass() const;
	double normalMass() const;
	double springMass() const;
	double springForce() const;
    double staticCompressionLoad() const;
    struct LegacyLoadSample
    {
        double step=0, compression=0, rate=0, spring=0, damper=0, strutStop=0, bodyStop=0;
    };
    void setLegacyLoadSample(LegacyLoadSample* sample) { _legacyLoadSample=sample; }
    double unloadedLength() const { return _spring_length; }
    const Vector3D& suspensionAxis() const { return _spring_normal; }
	double getMaxFrictionForce() const;
	double groundFrictionCoefficient() const;

	// ************ Simulation in RealTime ******************
	double restitution() const { return _restitution; }
    LegacyLoadSample* legacyTap() const { return _legacyLoadSample; }
    void update(double dt, double calibrationStopMass=0);
	void setRecorderHook(FlightRecorder& a) override;

	void setBodyOrientation(const QuarternionD& qOrient);
	void setSteeringOrientation(const QuarternionD& qSteering);
	void setVelocityBody(const Vector3D& velocityBody);
	void setGravity(const Vector3D& gravity);
	void setWheelRadius(double r);
	void setHasWheels(bool bHasWheels);
	void setDrivingState(DrivingState d);
    void setSteeringAngle(double v);
    void incrSteeringAngle(double diff);
    void setWheelSpeed(double v);
    void incrWheelSpeed(double diff);

    bool hasWheels();
	double getWheelRadius();
	const Vector3D& getAppliedForce() const;
	Vector3D getBodyForce();
	HeightData& getHeightData();
	const Vector3D& getGravity() const;
	const Vector3D& getVelocityBody() const;
	DrivingState getDrivingState();
    double getWheelSpeed();
    double getSteeringAngle();
	bool isGroundContact();
    struct TyreContact
    {
        double slip = 0, speed = 0, load = 0;
    };
    TyreContact takeTyreContact();
    void configureAircraftWheel(const AircraftWheel::Parameters& parameters);
    bool usesAircraftWheelContact() const { return _aircraftWheel.inertia > 0; }
    void jointReadback(double spin,double load,double fx,double fy,double brake) {
        _wheel_linear_velocity=-spin*_wheel_radius;
        _aircraftContact.omega=spin;_aircraftContact.normal=load;
        _aircraftContact.longitudinal=fx;_aircraftContact.lateral=fy;
        _aircraftContact.brakeTorque=brake;
        _normalMass=load/9.80665;
    }
    const AircraftWheel::Contact& aircraftContact() const { return _aircraftContact; }
    const AircraftWheel::Parameters& aircraftWheelParameters() const { return _aircraftWheel; }
    bool aircraftAntiSkidEnabled() const { return _antiSkidEnabled; }
    double aircraftSteeringRequest() const { return _aircraftSteering; }
    void setAircraftBrake(double amount) { _aircraftBrake = std::clamp(amount, 0.0, 1.0); }
    void setAircraftSurfaceGrip(double multiplier) { _surfaceGrip = std::clamp(multiplier, 0.05, 1.0); }
    void setAircraftAntiSkid(bool enabled) { _antiSkidEnabled = enabled; }
    Vector3D aircraftUnloadedPoint(const Vector3D& attachment) const;
    Vector3D aircraftPatch(const Vector3D& attachment, double clearance, const Vector3D& normal) const;
    Vector3D updateAircraftContact(double dt, double clearance, const Vector3D& normal,
                                    const Vector3D& velocity);
    void clearAircraftContact();
    double aircraftSpringStiffness() const { return _spring_constant; }
    double aircraftStroke() const { return _spring_length - _spring_minimum; }
    double aircraftDamping() const { return _spring_friction; }
    double aircraftStaticLoad(double compression) const;
	Vector3D separatorPosition(const Vector3D& contactPos) const;
    Vector3D equilibriumContactPosition(const Vector3D& attachment) const;

	double wheelAnglePosition() const;
	double getLocalSteeringDirection();


protected:
	void resetSpringForces();
	void applyGravity(double dt);
	void applySpringForce(double dt);
	void applyConstraints(double dt, double calibrationStopMass);
	void applyGroundForce(double dt);
	void onApplySteeringForce(double dt);
	void onUpdateWheelRotation(double dt);

private:
    LegacyLoadSample* _legacyLoadSample=nullptr;
    TyreContact _tyreContact;
    AircraftWheel::Parameters _aircraftWheel;
    AircraftWheel::Contact _aircraftContact;
    double _aircraftBrake = -1;
    double _aircraftSteering = 0;
    double _surfaceGrip = 1;
    bool _antiSkidEnabled = true;
	bool _bHasWheels;
	double _channel_mass;
	double _restitution;
	double _spring_mass;
	double _spring_friction;
	double _spring_minimum;
	double _spring_equilibrium;
	double _spring_length;
	double _spring_constant;
	double _separator_distance;
	double _separator_velocity;
	double _springForce;
	double _resting_mass_velocity;
	double _ground_friction_coeff;

	double _dMaxFriction;
	double _normalMass;

	DrivingState _DrivingState;
	Vector3D _velocityBodyGroundFrame;
	Vector3D _velocityBody;

	Vector3D _gravity;
	Vector3D _spring_normal;
	QuarternionD _qBodyOrient;
	QuarternionD _qSteering;
	QuarternionD _qGround;

	double _wheel_angle_position;
	double _wheel_radius;
	double _wheel_linear_velocity;
	double _steering_angle;

	HeightData _heightData;
	Vector3D _forceBody;
};
