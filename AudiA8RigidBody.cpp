#include "stdafx.h"
#include "AudiA8RigidBody.h"
#include "WheelDynamics.h"
#include "GroundExperiment.h"
#include "StuntRoad.h"
#include "WorldSystem.h"

#include <QCursor>
#include <QGuiApplication>
#include "QtGameLoop.h"
#include <QWindow>
#include <algorithm>
#include <cmath>

namespace
{
const Vector3D centreOfGravity(0.0, 0.6, -0.4 + 0.11);
const Matrix3x3D bodyInertia(3612.6822, 0, 0,
                           0, 4784.15374, 0,
                           0, 0, 1171.47155);

class SteeringWheelPivot final : public GSForceGenerator::PivotObject
{
public:
    explicit SteeringWheelPivot(SpringModel& spring) : _spring(spring) {}

    void applyTransform(unsigned int cam) override
    {
        auto& model = OpenGLPipeline::Get(cam).GetModel().Top();
        constexpr double wheelTilt = 9.88;
        constexpr double steeringRatio = 8.0;
        model.Translate(getT());
        model.RotateModel(wheelTilt, 0, 0);
        model.RotateModel(0, 0, -steeringRatio * _spring.getSteeringAngle());
        model.RotateModel(-wheelTilt, 0, 0);
        model.Translate(-getT());
    }

private:
    SpringModel& _spring;
};
}

AudiA8RigidBody::AudiA8RigidBody()
    : ObjMeshRigidBody("AudiA8", QStringLiteral("audi_a8.obj"),
        {centreOfGravity.toFloat(), Matrix3x3D(bodyInertia).toFloat(),
         {{-1.10f, -0.40f, -2.50f}, {1.10f, 1.43f, 2.50f}}})
{
    setMass(1833.5);
    setInertiaMatrix(bodyInertia);
    setCG(centreOfGravity);

    setUpForceGenerators();
    setUpVisualPivots();
    reset();
}

void AudiA8RigidBody::initialiseGeometry()
{
    loadVisualMesh();
}

void AudiA8RigidBody::reset()
{
    if(Proving::lab.car==this)Proving::lab.car=nullptr;
    JSONRigidBody::reset();
    applyBrakes(false);
}

std::array<SpringModel*, 4> AudiA8RigidBody::driveWheels()
{
    return {&_leftFrontWheel.spring(), &_rightFrontWheel.spring(),
            &_leftRearWheel.spring(), &_rightRearWheel.spring()};
}

void AudiA8RigidBody::applyBrakes(bool enabled)
{
    _brakesSelected = enabled;
    clearDriveInput();
}

void AudiA8RigidBody::clearDriveInput()
{
    _mouseDriveArmed = false;
    _accelerator = 0.0;
    _brakeInput = _brakesSelected ? BrakeInput::Full : BrakeInput::Off;
    _leftFrontWheel.spring().setSteeringAngle(0);
    _rightFrontWheel.spring().setSteeringAngle(0);
    for (auto* wheel : driveWheels())
        wheel->setDrivingState(_brakesSelected ? SpringModel::DrivingState::BRAKE : SpringModel::DrivingState::NEUTRAL);
}

bool AudiA8RigidBody::mouseNeutralRegion(const QPointF& displacement)
{
    return std::abs(displacement.x()) <= 50.0 && std::abs(displacement.y()) <= 36.0;
}

AudiA8RigidBody::DriverState AudiA8RigidBody::driverState()
{
    const auto groundVelocity = QVRotate(~getQGps(), velocity());
    return {groundVelocity.MagnitudeXZ(), -toLocalFrame(velocity()).z,
            _leftFrontWheel.spring().getSteeringAngle(), _accelerator, _brakeInput};
}

void AudiA8RigidBody::updateCameraView()
{
    if (curViewIdx() != CockpitForwards)
    {
        JSONRigidBody::updateCameraView();
        return;
    }

    auto* view = getCameraView();
    // The OBJ faces -Z. Raising the eye above the seat back leaves room to move aft.
    const Vector3D driverEye(-0.38, 1.20, 0.09);
    const auto lookDown = MathSupport<double>::MakeQ(-8.0, 0.0, 0.0);
    view->setPosition(toNonLocalTranslateFrame(driverEye));
    const auto orientation = getGroundOrientation() * lookDown;
    view->setOrientation((-MathSupport<double>::MakeEuler(orientation)).toFloat());
    view->setDescription("AudiA8:Driver");
    view->setSmoothMode(false);
    view->setFixedTrackingMode(false);
}

void AudiA8RigidBody::setUpForceGenerators()
{
	double dLength = 0.26;
	double dEquib = 0.20;//0.15;
	double dMin = 0.1;
	double dSpringFriction = 8000.0;
	double dWheelRadius = 0.35577;//0.36;
	double dRest = 0.3;
	double dContactFriction = 15.0;

	_leftFrontWheel.spring().setChannelMass( 510 );
	_leftFrontWheel.setContactPoint( Vector3D(-0.80184, 0, -1.489 ));
	_leftFrontWheel.spring().setMinimumDistance( dMin );
	_leftFrontWheel.spring().setEquilibriumDistance( dEquib );
	_leftFrontWheel.spring().setLength( dLength );
	_leftFrontWheel.spring().setRestitution( dRest );

	_leftFrontWheel.spring().setSpringFriction( dSpringFriction*2 );
	_leftFrontWheel.spring().setSpringMass( 358 );
	_leftFrontWheel.spring().setContactFrictionCoefficient( dContactFriction );
	_leftFrontWheel.spring().calculateSpringConstant();
	_leftFrontWheel.spring().setWheelRadius( dWheelRadius );

	//////////////////////////////////////////////////////

	_rightFrontWheel.spring().setChannelMass( 565 );
	_rightFrontWheel.setContactPoint( Vector3D(0.80184, 0, -1.489 ));
	_rightFrontWheel.spring().setMinimumDistance( dMin );
	_rightFrontWheel.spring().setEquilibriumDistance( dEquib );
	_rightFrontWheel.spring().setLength( dLength );
	_rightFrontWheel.spring().setRestitution( dRest );

	_rightFrontWheel.spring().setSpringFriction( dSpringFriction*2 );
	_rightFrontWheel.spring().setSpringMass( 358 );
	_rightFrontWheel.spring().setContactFrictionCoefficient( dContactFriction );
	_rightFrontWheel.spring().calculateSpringConstant();
	_rightFrontWheel.spring().setWheelRadius( dWheelRadius );

	//////////////////////////////////////////////////////

	_leftRearWheel.spring().setChannelMass( 370 );
	_leftRearWheel.setContactPoint( Vector3D(-0.80184, 0, 1.36414 ));
	_leftRearWheel.spring().setMinimumDistance( dMin );
	_leftRearWheel.spring().setEquilibriumDistance( dEquib );
	_leftRearWheel.spring().setLength( dLength );
	_leftRearWheel.spring().setRestitution( dRest );

	_leftRearWheel.spring().setSpringFriction( dSpringFriction );
	_leftRearWheel.spring().setSpringMass( 231 );
	_leftRearWheel.spring().setContactFrictionCoefficient( dContactFriction );
	_leftRearWheel.spring().calculateSpringConstant();
	_leftRearWheel.spring().setWheelRadius( dWheelRadius );


	//////////////////////////////////////////////////////

	_rightRearWheel.spring().setChannelMass( 389 );
	_rightRearWheel.setContactPoint( Vector3D(0.80184, 0, 1.36414 ));
	_rightRearWheel.spring().setMinimumDistance( dMin );
	_rightRearWheel.spring().setEquilibriumDistance( dEquib );
	_rightRearWheel.spring().setLength( dLength );
	_rightRearWheel.spring().setRestitution( dRest );

	_rightRearWheel.spring().setSpringFriction( dSpringFriction );
	_rightRearWheel.spring().setSpringMass( 243 );
	_rightRearWheel.spring().setContactFrictionCoefficient( dContactFriction );
	_rightRearWheel.spring().calculateSpringConstant();
	_rightRearWheel.spring().setWheelRadius( dWheelRadius );


	///////////////////////////////////////////////////////////////////

	float fMass = 100;
	float fSpringMass = 50.0;
	float fRst = 0.05f;
	float fSpringFriction = 18000.0;

	_frontLeft.spring().setChannelMass(fMass);
	_frontLeft.setContactPoint( Vector3D(-0.63, 0.53, -2.41 ));
	_frontLeft.spring().setMinimumDistance( dMin );
	_frontLeft.spring().setEquilibriumDistance( dRest );
	_frontLeft.spring().setLength(dLength);
	_frontLeft.spring().setRestitution( fRst );
	_frontLeft.spring().setSpringFriction( fSpringFriction );
	_frontLeft.spring().setSpringMass( fSpringMass );
	_frontLeft.spring().setContactFrictionCoefficient( 30.0f );
	_frontLeft.spring().calculateSpringConstant();

	_frontRight.spring().setChannelMass(fMass);
	_frontRight.setContactPoint( Vector3D(0.63, 0.53, -2.41 ));
	_frontRight.spring().setMinimumDistance( dMin );
	_frontRight.spring().setEquilibriumDistance( dRest );
	_frontRight.spring().setLength(0.40f);
	_frontRight.spring().setRestitution( fRst );
	_frontRight.spring().setSpringFriction( fSpringFriction );
	_frontRight.spring().setSpringMass( fSpringMass );
	_frontRight.spring().setContactFrictionCoefficient( 30.0f );
	_frontRight.spring().calculateSpringConstant();

	_frontLeftCeiling.spring().setChannelMass(fMass);
	_frontLeftCeiling.setContactPoint( Vector3D(-0.68, 1.36, -0.4172 ));
	_frontLeftCeiling.spring().setMinimumDistance( dMin );
	_frontLeftCeiling.spring().setEquilibriumDistance( dRest );
	_frontLeftCeiling.spring().setLength(dLength);
	_frontLeftCeiling.spring().setRestitution( fRst );
	_frontLeftCeiling.spring().setSpringFriction( fSpringFriction );
	_frontLeftCeiling.spring().setSpringMass( fSpringMass );
	_frontLeftCeiling.spring().setContactFrictionCoefficient( 30.0f );
	_frontLeftCeiling.spring().calculateSpringConstant();

	_frontRightCeiling.spring().setChannelMass(fMass);
	_frontRightCeiling.setContactPoint( Vector3D(0.68, 1.36, -0.4172 ));
	_frontRightCeiling.spring().setMinimumDistance( dMin );
	_frontRightCeiling.spring().setEquilibriumDistance( dRest );
	_frontRightCeiling.spring().setLength(dLength);
	_frontRightCeiling.spring().setRestitution( 0.1f );
	_frontRightCeiling.spring().setSpringFriction( fSpringFriction );
	_frontRightCeiling.spring().setSpringMass( fSpringMass );
	_frontRightCeiling.spring().setContactFrictionCoefficient( 30.0f );
	_frontRightCeiling.spring().calculateSpringConstant();

	_rearLeftCeiling.spring().setChannelMass(fMass);
	_rearLeftCeiling.setContactPoint( Vector3D(-0.62, 1.4, 0.86 ));
	_rearLeftCeiling.spring().setMinimumDistance( dMin );
	_rearLeftCeiling.spring().setEquilibriumDistance( dRest );
	_rearLeftCeiling.spring().setLength(dLength);
	_rearLeftCeiling.spring().setRestitution( fRst );
	_rearLeftCeiling.spring().setSpringFriction( fSpringFriction );
	_rearLeftCeiling.spring().setSpringMass( fSpringMass );
	_rearLeftCeiling.spring().setContactFrictionCoefficient( 30.0f );
	_rearLeftCeiling.spring().calculateSpringConstant();

	_rearRightCeiling.spring().setChannelMass(fMass);
	_rearRightCeiling.setContactPoint( Vector3D(0.62, 1.4, 0.86 ));
	_rearRightCeiling.spring().setMinimumDistance( dMin );
	_rearRightCeiling.spring().setEquilibriumDistance( dRest );
	_rearRightCeiling.spring().setLength(dLength);
	_rearRightCeiling.spring().setRestitution( fRst );
	_rearRightCeiling.spring().setSpringFriction( fSpringFriction );
	_rearRightCeiling.spring().setSpringMass( fSpringMass );
	_rearRightCeiling.spring().setContactFrictionCoefficient( 30.0f );
	_rearRightCeiling.spring().calculateSpringConstant();

	_rearLeft.spring().setChannelMass(fMass);
	_rearLeft.setContactPoint( Vector3D(-0.74, 0.56, 2.44 ));
	_rearLeft.spring().setMinimumDistance( dMin );
	_rearLeft.spring().setEquilibriumDistance( dRest );
	_rearLeft.spring().setLength(dLength);
	_rearLeft.spring().setRestitution( fRst );
	_rearLeft.spring().setSpringFriction( fSpringFriction );
	_rearLeft.spring().setSpringMass( fSpringMass );
	_rearLeft.spring().setContactFrictionCoefficient( 30.0f );
	_rearLeft.spring().calculateSpringConstant();

	_rearRight.spring().setChannelMass(fMass);
	_rearRight.setContactPoint( Vector3D(0.74, 0.56, 2.44 ));
	_rearRight.spring().setMinimumDistance( dMin );
	_rearRight.spring().setEquilibriumDistance( dRest );
	_rearRight.spring().setLength(dLength);
	_rearRight.spring().setRestitution( fRst );
	_rearRight.spring().setSpringFriction( fSpringFriction );
	_rearRight.spring().setSpringMass( fSpringMass );
	_rearRight.spring().setContactFrictionCoefficient( 30.0f );
	_rearRight.spring().calculateSpringConstant();

    addForceGenerator("Gravity", &_gravityFG, 15);
    addForceGenerator("DriveControls", &_custom_fg);

    constexpr int suspensionRate = 150;
    addForceGenerator("LeftFrontWheel", &_leftFrontWheel, suspensionRate);
    addForceGenerator("RightFrontWheel", &_rightFrontWheel, suspensionRate);
    addForceGenerator("LeftRearWheel", &_leftRearWheel, suspensionRate);
    addForceGenerator("RightRearWheel", &_rightRearWheel, suspensionRate);
    addForceGenerator("FrontLeft", &_frontLeft, suspensionRate);
    addForceGenerator("FrontRight", &_frontRight, suspensionRate);
    addForceGenerator("FrontLeftCeiling", &_frontLeftCeiling, suspensionRate);
    addForceGenerator("FrontRightCeiling", &_frontRightCeiling, suspensionRate);
    addForceGenerator("RearLeftCeiling", &_rearLeftCeiling, suspensionRate);
    addForceGenerator("RearRightCeiling", &_rearRightCeiling, suspensionRate);
    addForceGenerator("RearLeft", &_rearLeft, suspensionRate);
    addForceGenerator("RearRight", &_rearRight, suspensionRate);
}

void AudiA8RigidBody::setUpVisualPivots()
{
    const auto bindWheel = [this](const char* name, WheelSpringForceGenerator& wheel, Vector3F hub)
    {
        auto* pivot = new WheelSpringForceGenerator::WheelSpringPivotObject(wheel.spring());
        // The existing spring pivot expects a point one radius below the authored hub.
        hub.y -= static_cast<float>(wheel.spring().getWheelRadius());
        pivot->setPivot(hub, {});
        wheel.addPivotObject(pivot);
        pivots().add(name, pivot);
    };

    bindWheel("WheelFrontLeft", _leftFrontWheel, {-0.79705404f, 0.35364526f, -1.48963160f});
    bindWheel("WheelFrontRight", _rightFrontWheel, {0.80348623f, 0.35364526f, -1.48963206f});
    bindWheel("WheelRearLeft", _leftRearWheel, {-0.79705305f, 0.35364526f, 1.35602225f});
    bindWheel("WheelRearRight", _rightRearWheel, {0.80348676f, 0.35364526f, 1.35602180f});

    auto* steering = new SteeringWheelPivot(_leftFrontWheel.spring());
    steering->setPivot({-0.40420522f, 0.87745884f, -0.51280260f}, {});
    _custom_fg.addPivotObject(steering);
    pivots().add("SteeringWheel", steering);
}

void AudiA8RigidBody::DriveControls::onApplyForce(Particle*, double dt)
{
    const auto* script=GroundExperiment::driver;
    double acceleration=0;
    bool braking=false,fullBrake=false;
    if (script) {
        const double angle=std::clamp(script->steer,-25.,25.);
        _body._leftFrontWheel.spring().setSteeringAngle(angle);
        _body._rightFrontWheel.spring().setSteeringAngle(angle);
        braking=script->progressive;
        fullBrake=_body._brakesSelected;
        if (!braking && !fullBrake) acceleration=std::clamp(script->accelerator,-18.,18.);
        _body._accelerator=std::abs(acceleration)/18.;
    } else {
        const auto* window = dynamic_cast<const QtGameLoop*>(QGuiApplication::focusWindow());
        if (getWorld()->focusedRigidBody() != &_body || !window || !window->isActive())
        {
            _body.clearDriveInput();
            return;
        }

        _body.setBodyFrame();
        constexpr double debugForce = 10000.0;
        if (window->isKeyDown(Qt::Key_L))
            _body.applyForce(Vector3D(), _body.toLocalGroundFrame(Vector3D(0, debugForce * 3, 0)));
        if (window->isKeyDown(Qt::Key_J))
            _body.applyForce(Vector3D(0, 1, 2), Vector3D(debugForce, 0, 0));
        if (window->isKeyDown(Qt::Key_K))
            _body.applyForce(Vector3D(0, 1, 2), Vector3D(-debugForce, 0, 0));

        constexpr double keyboardAcceleration = 6.0;
        constexpr double mouseAccelerationLimit = 18.0;
        const QPoint mouse = window->mapFromGlobal(QCursor::pos()) - QPoint(window->width() / 2, window->height() / 2);
        // After focus loss or a toolbar brake change, wait for a deliberate return to centre.
        if (!_body.isUsingMouse())
            _body._mouseDriveArmed = false;
        else if (mouseNeutralRegion(mouse))
            _body._mouseDriveArmed = true;
        const bool mouseDrive = _body._mouseDriveArmed && !window->mouseControlNeutral();
        const double steering = mouseDrive ? std::clamp(mouse.x() / 32.0, -25.0, 25.0) : 0.0;
        _body._leftFrontWheel.spring().setSteeringAngle(steering);
        _body._rightFrontWheel.spring().setSteeringAngle(steering);

        const bool forward = window->isKeyDown(Qt::Key_I);
        const bool reverse = window->isKeyDown(Qt::Key_M);
        const bool keyboardDrive = forward || reverse;
        braking = window->isKeyDown(Qt::Key_B);
        fullBrake = _body._brakesSelected || (braking && window->isKeyDown(Qt::Key_Shift));

        if (!braking && !fullBrake)
        {
            if (keyboardDrive)
                acceleration = (static_cast<int>(forward) - static_cast<int>(reverse)) * keyboardAcceleration;
            else if (mouseDrive && std::abs(mouse.y()) >= 5)
                acceleration = std::clamp(-mouse.y() / 40.0, -mouseAccelerationLimit, mouseAccelerationLimit);
        }
        _body._accelerator = std::abs(acceleration) / (keyboardDrive ? keyboardAcceleration : mouseAccelerationLimit);

    }
    _body._brakeInput = fullBrake ? BrakeInput::Full : braking ? BrakeInput::Progressive : BrakeInput::Off;
    using WheelMode = SpringModel::DrivingState;
    const auto mode = fullBrake ? WheelMode::BRAKE
        : braking || acceleration != 0.0 ? WheelMode::POWERED : WheelMode::NEUTRAL;
    for (auto* wheel : _body.driveWheels())
    {
        wheel->setDrivingState(mode);
        if (WheelDynamics::active) {
            WheelDynamics::active->acceleration=acceleration;
            continue;
        }
        const double before=wheel->getWheelSpeed();
        if (_body._brakeInput == BrakeInput::Progressive)
        {
            const double speed = wheel->getWheelSpeed();
            const double brakingStep = std::min(6.0 * dt, std::abs(speed));
            wheel->incrWheelSpeed(-std::copysign(brakingStep, speed));
        }
        else if (acceleration != 0.0)
            wheel->incrWheelSpeed(-acceleration * dt);
        if(Proving::lab.car==&_body){
            const double after=wheel->getWheelSpeed();
            const double work=.25*wheel->springMass()*(after*after-before*before);
            (braking?Proving::lab.brake:Proving::lab.drive)+=work;
        }
    }
}
