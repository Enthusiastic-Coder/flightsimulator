#include "stdafx.h"
#include "AerodynamicDiagnostics.h"
#include "AirProperties.h"
#include "A380HighLiftAerodynamics.h"
#include "AeroSectionElementForceGenerator.h"
#include "AeroSectionSubElementForceGenerator.h"
#include "QtKeyState.h"
#include "BA380RigidBody.h"
#include "JSONRigidBodyBuilder.h"
#include <iostream>
#include "WorldSystem.h"
#include <HeightData.h>
#include <algorithm>
#include <array>
#include <cmath>

namespace
{
constexpr float mouseAileronLimit = 25.0f;
}

void A380HighLiftWing::onApplyForce(Particle* particle, double dt)
{
    AeroForceGenerator::onApplyForce(particle, dt);
    _additionalWake.Reset();
    _cleanWake.Reset();
    if (!hasPanelPolarCorrection())
        return;
    double area = 0;
    for (std::size_t section = 0; section < size(); ++section)
        for (std::size_t strip = 0; strip < element(section)->size(); ++strip)
        {
            auto* elementStrip = element(section)->element(strip);
            for (std::size_t index = 0; index < elementStrip->size(); ++index)
            {
                const auto* panel = elementStrip->element(index);
                const auto& wake = panel->additionalDownwash();
                if (std::isfinite(wake.x) && std::isfinite(wake.y) && std::isfinite(wake.z))
                {
                    _additionalWake += wake * static_cast<double>(panel->getArea());
                    if (_cleanWakeEnabled)
                    {
                        const auto clean = panel->getDownWash()-wake;
                        if (std::isfinite(clean.x) && std::isfinite(clean.y) && std::isfinite(clean.z))
                            _cleanWake += clean * static_cast<double>(panel->getArea());
                    }
                    area += panel->getArea();
                }
            }
        }
    if (area > 0)
    {
        _additionalWake /= area;
        _cleanWake /= area;
    }
}

BAAirbus380CustomForceGenerator::BAAirbus380CustomForceGenerator() {}

void BAAirbus380CustomForceGenerator::onApplyForce(Particle *p, double dt)
{	
	float goodForce = 1000000.0f;
	JSONRigidBody& body = *reinterpret_cast<JSONRigidBody*>(p);

    // The aggregate omitted drag acts through the CG. No centre-of-drag
    // data support an additional pitching or lateral moment.
    if (parasiteCd > 0.0)
    {
        const auto flow = body.relativeAirflow(getWeather(), body.cg());
        const double speed = flow.Magnitude();
        const double density = AirProperties::Density(body.Height());
        if (std::isfinite(speed) && speed > 0.0 && std::isfinite(density) && density > 0.0)
        {
            body.setBodyFrame();
            body.applyForce({}, (-0.5 * density * speed * A380CleanAerodynamics::referenceArea * parasiteCd) * flow);
        }
    }

    if (getWorld()->focusedRigidBody() != p)
        return;

	body.setBodyFrame();

	auto *pFW = body.forceGenerator( std::string("front_wheel") );
	auto *pLW = body.forceGenerator( std::string("left_front_wheel") );
	auto *pRW = body.forceGenerator( std::string("right_front_wheel") );

	// Timing
	// debug 0.05 ms  60 queries a millisecond
	// release 0.01 ms 300 queries a millisecond.

	if( simulatorKeyDown(Qt::Key_L) )
		body.applyForce( Vector3D(0,0,0), body.toLocalGroundFrame(Vector3D(0, goodForce*4 ,0)));

	if( simulatorKeyDown(Qt::Key_NumberSign) )
		body.applyForce( pFW->getContactPointCG(body.cg()), Vector3D(0,goodForce,0));

	if( simulatorKeyDown(Qt::Key_1) )
		body.applyForce( pLW->getContactPointCG(body.cg()), Vector3D(0,goodForce*2,0));

	if( simulatorKeyDown(Qt::Key_2) )
		body.applyForce( pRW->getContactPointCG(body.cg()), Vector3D(0,goodForce*2,0));

	if( simulatorKeyDown(Qt::Key_J) )
		body.applyForce( Vector3D(0,2.74f,-28.25f), Vector3D(-goodForce, 0 ,0));

	if( simulatorKeyDown(Qt::Key_K) )
		body.applyForce( Vector3D(0,2.74f,-28.25f), Vector3D(goodForce, 0 ,0));

	if( simulatorKeyDown(Qt::Key_I) )
	{
		body.applyForce( Vector3D(-5.86f,-1.75,-1.1f), Vector3D(0, 0,-goodForce));
		body.applyForce( Vector3D(5.86f,-1.75,-1.1f), Vector3D(0, 0,-goodForce));
	}

	if( simulatorKeyDown(Qt::Key_M) )
	{
		body.applyForce( Vector3D(-3.74f,0,0.32f), Vector3D(0, 0, goodForce));
		body.applyForce( Vector3D(3.74f,0,0.32f), Vector3D(0, 0, goodForce));
	}
}


BAAirbus380JSONRigidBody::BAAirbus380JSONRigidBody(std::string name, const std::string& calibrationGeometry) :
	TrackerAirbusRigidBody(name, TrackerAircraftExterior::Type::A380),
//    _windTunnel(_left_wing,_right_wing),
	_vertical_tail(&_rudderAoaData),
	_left_wing(&_wingAoaData,true),
	_right_wing(&_wingAoaData, true),
	_left_tail_wing(&_elevatorAoaData),
	_right_tail_wing(&_elevatorAoaData)
{
	setMass( 276800.0f );
	float springfricton = 140000.0f;

#pragma region CONTACTS CONFIGURATION
	_front_wheel.spring().setChannelMass(72226.5);
	_front_wheel.setContactPoint( Vector3D(0, 0.76, -31.06 ));
	_front_wheel.spring().setMinimumDistance( 0.36f );
	_front_wheel.spring().setEquilibriumDistance( 0.56f );
	_front_wheel.spring().setLength( 0.77f);
	_front_wheel.spring().setRestitution( 0.1f );

	_front_wheel.spring().setSpringFriction(springfricton);
	_front_wheel.spring().setSpringMass( 3000.0f );
	_front_wheel.spring().setContactFrictionCoefficient(35.0f);
	_front_wheel.spring().setWheelRadius(0.6f);
	_front_wheel.spring().calculateSpringConstant();
	

//////////////////////////////////////////////////////////
	_left_front_wheel.spring().setChannelMass( 56790.4 );
	_left_front_wheel.setContactPoint(Vector3D(-6.46, 0.76, -3));
	_left_front_wheel.spring().setMinimumDistance(0.56f);
	_left_front_wheel.spring().setEquilibriumDistance(0.76f);
	_left_front_wheel.spring().setLength(0.97f);
	_left_front_wheel.spring().setRestitution(0.85f);
	_left_front_wheel.spring().setSpringFriction(springfricton);
	_left_front_wheel.spring().setSpringMass(3000.0f);
	_left_front_wheel.spring().setContactFrictionCoefficient(15);

	_left_front_wheel.spring().setRestitution(0.1f);
	_left_front_wheel.spring().setWheelRadius(0.62);

	_left_front_wheel.spring().calculateSpringConstant();

///////////////////////////////////////////////////////////////////////


	_left_back_wheel.spring().setChannelMass(45494.2);
	_left_back_wheel.setContactPoint(Vector3D(-3.46, 0.76, 5.5));
	_left_back_wheel.spring().setMinimumDistance(0.56f);
	_left_back_wheel.spring().setEquilibriumDistance(0.76f);
	_left_back_wheel.spring().setLength(0.97f);
	_left_back_wheel.spring().setRestitution(0.85f);
	_left_back_wheel.spring().setSpringFriction(springfricton);
	_left_back_wheel.spring().setSpringMass(3000.0f);
	_left_back_wheel.spring().setContactFrictionCoefficient(15);

	_left_back_wheel.spring().setRestitution(0.1f);
	_left_back_wheel.spring().setWheelRadius(0.62);

	_left_back_wheel.spring().calculateSpringConstant();

///////////////////////////////////////////////////////////////////////
	_right_front_wheel.spring().setChannelMass(56790.4);
	_right_front_wheel.setContactPoint(Vector3D(6.46, 0.76, -3));
	_right_front_wheel.spring().setMinimumDistance(0.56f);
	_right_front_wheel.spring().setEquilibriumDistance(0.76f);
	_right_front_wheel.spring().setLength(0.97f);
	_right_front_wheel.spring().setRestitution(0.85f);
	_right_front_wheel.spring().setSpringFriction(springfricton);
	_right_front_wheel.spring().setSpringMass(3000.0f);
	_right_front_wheel.spring().setContactFrictionCoefficient(15);
	_right_front_wheel.spring().setRestitution(0.1f);
	_right_front_wheel.spring().setWheelRadius(0.62);
	_right_front_wheel.spring().calculateSpringConstant();
	

///////////////////////////////////////////////////////////////////////
	_right_back_wheel.spring().setChannelMass(45494.2);
	_right_back_wheel.setContactPoint(Vector3D(3.46, 0.76, 5.5));
	_right_back_wheel.spring().setMinimumDistance(0.56f);
	_right_back_wheel.spring().setEquilibriumDistance(0.76f);
	_right_back_wheel.spring().setLength(0.97f);
	_right_back_wheel.spring().setRestitution(0.85f);
	_right_back_wheel.spring().setSpringFriction(springfricton);
	_right_back_wheel.spring().setSpringMass(3000.0f);
	_right_back_wheel.spring().setContactFrictionCoefficient(15);
	_right_back_wheel.spring().setRestitution(0.1f);
	_right_back_wheel.spring().setWheelRadius(0.62);
	_right_back_wheel.spring().calculateSpringConstant();
    _front_wheel.spring().configureAircraftWheel({45, 0.74, 0.013, 0, 0, false});
    for (auto* gear : {&_left_front_wheel, &_right_front_wheel})
        gear->spring().configureAircraftWheel({145, 0.74, 0.013, 1.2, 0, true});
    for (auto* gear : {&_left_back_wheel, &_right_back_wheel})
        gear->spring().configureAircraftWheel({215, 0.74, 0.013, 1.2, 0, true});
    configureGearDrag(_airframeEffects.gearCd);


	//////////////////////////////////////////////
	Vector3D enginePos[4];
	enginePos[0] = Vector3D(-26.4, 2.33, -1.83);
	enginePos[1] = Vector3D(-14.8, 1.18, -10.72);
	enginePos[2] = Vector3D(14.8, 1.18, -10.72);
	enginePos[3] = Vector3D(26.4, 2.33, -1.83);

	for (int i = 0; i < 4; ++i)
	{
		_under_engine_pod[i].setContactPoint(enginePos[i]);

		_under_engine_pod[i].spring().setChannelMass(getMass() / 2);
		_under_engine_pod[i].spring().setMinimumDistance(0.2f);
		_under_engine_pod[i].spring().setEquilibriumDistance(0.4f);
		_under_engine_pod[i].spring().setLength(0.6f);

		_under_engine_pod[i].spring().setMinimumDistance(0.1);
		_under_engine_pod[i].spring().setEquilibriumDistance(0.15);
		_under_engine_pod[i].spring().setLength(0.2);

		_under_engine_pod[i].spring().setSpringMass(300.0f);
		_under_engine_pod[i].spring().setContactFrictionCoefficient(20.0f);
		_under_engine_pod[i].spring().calculateSpringConstant();
	}


	// Rear Body
	_lower_rear_body.spring().setChannelMass(getMass() / 4);
	_lower_rear_body.setContactPoint( Vector3D(0.0f,3.55f, 21.0) );
	_lower_rear_body.spring().setMinimumDistance( 0.2f );
	_lower_rear_body.spring().setEquilibriumDistance( 0.4f );
	_lower_rear_body.spring().setLength( 0.8f );
	_lower_rear_body.spring().setSpringMass( 300.0f );
	_lower_rear_body.spring().setContactFrictionCoefficient( 20.0f );
	_lower_rear_body.spring().calculateSpringConstant();

	//////////////////////////////////////////
	float m = getMass() / 20;
	_left_wing_horiz.spring().setChannelMass(m);
	_left_wing_horiz.setContactPoint(Vector3D(-40.58f, 7.0f, 15.0f));
	_left_wing_horiz.spring().setMinimumDistance( 0.1f );
	_left_wing_horiz.spring().setEquilibriumDistance( 0.2f );
	_left_wing_horiz.spring().setLength( 0.8f);
	_left_wing_horiz.spring().setSpringMass( 300.0f );
	_left_wing_horiz.spring().setContactFrictionCoefficient( 20.0f );
	_left_wing_horiz.spring().calculateSpringConstant();

	_right_wing_horiz.spring().setChannelMass(m);
	_right_wing_horiz.setContactPoint(Vector3D(40.58f, 7.0f, 15.0f));
	_right_wing_horiz.spring().setMinimumDistance( 0.1f );
	_right_wing_horiz.spring().setEquilibriumDistance( 0.2f );
	_right_wing_horiz.spring().setLength( 0.8f);
	_right_wing_horiz.spring().setSpringMass( 300.0f );
	_right_wing_horiz.spring().setContactFrictionCoefficient( 20.0f );
	_right_wing_horiz.spring().calculateSpringConstant();

	//////////////////////////////////////////

	//////////////////////////////////////////
	_left_tail_horiz.spring().setChannelMass(getMass()/8);
	_left_tail_horiz.setContactPoint( Vector3D(-15.44f, 8.75f, 38.0f) );
	_left_tail_horiz.spring().setMinimumDistance( 0.5f );
	_left_tail_horiz.spring().setEquilibriumDistance( 0.6f );
	_left_tail_horiz.spring().setLength( 0.8f);
	_left_tail_horiz.spring().setSpringMass( 300.0f );
	_left_tail_horiz.spring().setContactFrictionCoefficient( 20.0f );
	_left_tail_horiz.spring().calculateSpringConstant();

	_right_tail_horiz.spring().setChannelMass(getMass() / 8);
	_right_tail_horiz.setContactPoint( Vector3D(15.44f, 8.75f, 38.0f) );
	_right_tail_horiz.spring().setMinimumDistance( 0.5f );
	_right_tail_horiz.spring().setEquilibriumDistance( 0.6f );
	_right_tail_horiz.spring().setLength( 0.8f);
	_right_tail_horiz.spring().setSpringMass( 300.0f );
	_right_tail_horiz.spring().setContactFrictionCoefficient( 20.0f );
	_right_tail_horiz.spring().calculateSpringConstant();

	//////////////////////////////////////////

	_above_nose.spring().setChannelMass(getMass()/4.0f);
	_above_nose.setContactPoint( Vector3D(0.0f,11.3f,-24.0f) );
	_above_nose.spring().setMinimumDistance( 0.2f );
	_above_nose.spring().setEquilibriumDistance( 0.6f );
	_above_nose.spring().setLength( 0.8f);
	_above_nose.spring().setSpringMass( 300.0f );
	_above_nose.spring().setContactFrictionCoefficient( 20.0f );
	_above_nose.spring().calculateSpringConstant();

	_front_nose.spring().setChannelMass(getMass() / 8);
	_front_nose.setContactPoint( Vector3D(0.0f, 5.26f,-36.55f) );
	_front_nose.spring().setMinimumDistance( 0.2f );
	_front_nose.spring().setEquilibriumDistance( 0.6f );
	_front_nose.spring().setLength( 0.8f);
	_front_nose.spring().setSpringMass( 300.0f );
	_front_nose.spring().setContactFrictionCoefficient( 20.0f );
	_front_nose.spring().calculateSpringConstant();

	_rear_body.spring().setChannelMass(getMass() / 8);
	_rear_body.setContactPoint( Vector3D(0.0f,9.0f,37.0f) );
	_rear_body.spring().setMinimumDistance( 0.2f );
	_rear_body.spring().setEquilibriumDistance( 0.6f );
	_rear_body.spring().setLength( 0.8f);
	_rear_body.spring().setSpringMass( 300.0f );
	_rear_body.spring().setContactFrictionCoefficient( 20.0f );
	_rear_body.spring().calculateSpringConstant();

	_above_vtail.spring().setChannelMass(getMass()/6.0f);
	_above_vtail.setContactPoint( Vector3D(0.0f,25.0f,38.38) );
	_above_vtail.spring().setMinimumDistance( 0.2f );
	_above_vtail.spring().setEquilibriumDistance( 0.4f );
	_above_vtail.spring().setLength( 0.6f);
	_above_vtail.spring().setSpringMass( 300 );
	_above_vtail.spring().setContactFrictionCoefficient( 20.0f );
	_above_vtail.spring().calculateSpringConstant();

	_engine[0].setContactPoint(Vector3D(-26.42, 4.4, -4.85));
	_engine[1].setContactPoint(Vector3D(-14.85, 3.25, -4.85));
	_engine[2].setContactPoint(Vector3D(14.85, 3.25, -4.85));
	_engine[3].setContactPoint(Vector3D(26.42, 4.4, -4.85));

	_front_wheel.spring().setDrivingState( SpringModel::DrivingState::NEUTRAL );
#pragma endregion

	addForceGenerators(calibrationGeometry);
}

void BAAirbus380JSONRigidBody::applyBrakes(bool enabled)
{
    _parkingBrake = enabled;
    for (auto* main : {&_left_front_wheel, &_left_back_wheel, &_right_front_wheel, &_right_back_wheel})
        main->spring().setAircraftBrake(enabled);
}

bool BAAirbus380JSONRigidBody::onAsyncKeyPress(IScreenMouseInfo* scrn, float dt)
{
    IJoystick *joy = _custom_fg.getJoystick();
    const bool normal=normalFlightControl();
    AirbusFBW::Pilot pilot;
    const auto directTarget=[&](AeroControlSurface* surface,float angle,float tolerance=Hydraulics::defaultTolerance) {
        if (!normal)
            hydraulics().setDeflection(surface,angle,tolerance);
    };

    double brake = _parkingBrake ? 1.0 : 0.0;


    /////////////TEST CODE///////////////////////
#if defined DANGEROUS_CG_CHANGE
    if( Height() > 100/3.2808 )
    {
        static Vector3D shift(0,0,0);
        shift.z += 0.1 * dt;
        if( shift.z > 4.0 )
            shift.z = 4.0;

        setCG(Vector3D(0,3.34,-1.75)+ shift);
    }
#endif
    //////////////////////////////////////

    if( joy && joy->isAvailable() )
    {
        float fAileron(0.0f);
        float fPitch(0.0f);
        float fYaw(0.0f);
        float fThrust(0.0f);

        fAileron = joy->joyGetZ();
        setSpoilerRollInputRange(15);
        fPitch = joy->joyGetR();
        fYaw = joy->joyGetX();
        fThrust = std::fabs(joy->joyGetY()) > 0.2f ? joy->joyGetY() : 0.0f;
        _engine[0]._thrust_percent -= fThrust;

        fThrust = _engine[0]._thrust_percent;

        pilot.raw=pilot.processed={fPitch,fAileron,fYaw};
        _front_wheel.spring().setSteeringAngle(fYaw * 55.0f);
        directTarget(_vertical_tail.element(0)->controlSurfaceN(0), fYaw * 15.0f );
        _engine[0]._thrust_percent = fThrust;

        if (!normal)
            commandLinkedAilerons(fAileron*15.f,-fAileron*15.f,Hydraulics::defaultTolerance);

        directTarget( _left_tail_wing.element(0)->controlSurfaceN(0), -fPitch * 20.0f );
        directTarget( _right_tail_wing.element(0)->controlSurfaceN(0), -fPitch * 20.0f );


        float deflection_l = _left_tail_wing.controlSurface0()->getDeflection();
        deflection_l -= dt * fPitch;

        float MAX_DEFL = 10;
        if( deflection_l < -MAX_DEFL )
            deflection_l = -MAX_DEFL;

        if (!normal)
        {
            _left_tail_wing.controlSurface0()->setDeflection(deflection_l);
            _right_tail_wing.controlSurface0()->setDeflection(deflection_l);
        }


        if( _engine[0]._thrust_percent > 100 )
            _engine[0]._thrust_percent  = 100;

        if( _engine[0]._thrust_percent < 0 )
            _engine[0]._thrust_percent = 0;

        _engine[1]._thrust_percent = _engine[0]._thrust_percent;
        _engine[2]._thrust_percent = _engine[0]._thrust_percent;
        _engine[3]._thrust_percent = _engine[0]._thrust_percent;

        const int buttons = joy->buttonFlagPressed();

        //128(down) - 32 (up)
        if( buttons == 8 || buttons == 4 )
        {
            float diff = (buttons==4? 1 : -1) * 0.5f;
            float MAX_DEFL = 15;
            //float deflection_l = _left_tail_wing.controlSurface0()->getDeflection();
            //if( deflection_l < -MAX_DEFL )	deflection_l = -MAX_DEFL;
            //if( deflection_l > MAX_DEFL )	deflection_l = MAX_DEFL;
            //directTarget(_left_tail_wing.controlSurface0(), deflection_l+diff );

            //float deflection_r = _right_tail_wing.controlSurface0()->getDeflection();
            //if( deflection_r < -MAX_DEFL )	deflection_r = -MAX_DEFL;
            //if( deflection_r > MAX_DEFL )	deflection_r  = MAX_DEFL;
            //directTarget( _right_tail_wing.controlSurface0(), deflection_r+diff );
        }

        if (buttons & 2)
            brake = std::max(brake, 0.45);
    }

    if( !normal && simulatorKeyDown(Qt::Key_3) )
    {
        if( !simulatorKeyDown(Qt::Key_Control) )
        {
            //float deflection_l = _left_tail_wing.element(0)->controlSurfaceN(0)->getDeflection();
            //deflection_l -= dt * 30;
            //if( deflection_l < -25 )
                //deflection_l = -25;
            //_left_tail_wing.element(0)->controlSurfaceN(0)->setDeflection( deflection_l);

            //float deflection_r = _right_tail_wing.element(0)->controlSurfaceN(0)->getDeflection();
            //deflection_r -= dt * 30;
            //if( deflection_r < -25 )
                //deflection_r = -25;
            //_right_tail_wing.element(0)->controlSurfaceN(0)->setDeflection( deflection_r);
        }
        else
        {
            float MAX_DEFL = 10;
            //float deflection_l = _left_tail_wing.controlSurface0()->getDeflection();
            //deflection_l -= dt * 30;
            //if( deflection_l < -MAX_DEFL )
                //deflection_l = -MAX_DEFL;
            //_left_tail_wing.controlSurface0()->setDeflection( deflection_l);

            //float deflection_r = _right_tail_wing.controlSurface0()->getDeflection();
            //deflection_r -= dt * 30;
            //if( deflection_r < -MAX_DEFL )
                //deflection_r = -MAX_DEFL;
            //_right_tail_wing.controlSurface0()->setDeflection( deflection_r);
        }
    }

    if( !normal && simulatorKeyDown(Qt::Key_4) )
    {
        if( !simulatorKeyDown(Qt::Key_Control) )
        {
            float deflection_l = _left_tail_wing.element(0)->controlSurfaceN(0)->getDeflection();
            deflection_l += dt * 30;
            if( deflection_l > 25 )
                deflection_l = 25;
            _left_tail_wing.element(0)->controlSurfaceN(0)->setDeflection( deflection_l);

            float deflection_r = _right_tail_wing.element(0)->controlSurfaceN(0)->getDeflection();
            deflection_r += dt * 30;
            if( deflection_r > 25 )
                deflection_r = 25;
            _right_tail_wing.element(0)->controlSurfaceN(0)->setDeflection( deflection_r);
        }
        else
        {
            /*float MAX_DEFL = 10;
            float deflection_l = _left_tail_wing.controlSurface0()->getDeflection();
            deflection_l += dt * 30;
            if( deflection_l > MAX_DEFL )
                deflection_l = MAX_DEFL;
            _left_tail_wing.controlSurface0()->setDeflection( deflection_l);

            float deflection_r = _right_tail_wing.controlSurface0()->getDeflection();
            deflection_r += dt * 30;
            if( deflection_r > MAX_DEFL )
                deflection_r = MAX_DEFL;
            _right_tail_wing.controlSurface0()->setDeflection( deflection_r);*/
        }
    }

    const int keyboardRoll=int(simulatorKeyDown(Qt::Key_6))-int(simulatorKeyDown(Qt::Key_5));
    if (!normal && keyboardRoll)
    {
        const float step=keyboardRoll*dt*30;
        for (std::size_t i=0;i<_ailerons.size();++i)
            if (auto* surface=_ailerons[i])
                surface->setDeflection(std::clamp(surface->getDeflection()+(i<3 ? step : -step),-25.f,25.f));
    }

    if( simulatorKeyDown(Qt::Key_7) )
    {
        _front_wheel.spring().incrSteeringAngle(- dt*30);
        float deflection = _front_wheel.spring().aircraftSteeringRequest() ;
        if( deflection < -25 )	deflection = -25;
        if( deflection > 25 )	deflection = 25;
        if (!normal)
            _vertical_tail.element(0)->controlSurfaceN(0)->setDeflection(deflection);

    }

    if( simulatorKeyDown(Qt::Key_8) )
    {
        _front_wheel.spring().incrSteeringAngle(dt*30);
        float deflection = _front_wheel.spring().aircraftSteeringRequest() ;
        if( deflection < -25 )	deflection = -25;
        if( deflection > 25 )	deflection = 25;
        if (!normal)
            _vertical_tail.element(0)->controlSurfaceN(0)->setDeflection(deflection);
    }

    if( simulatorKeyDown(Qt::Key_0) )
    {
        _front_wheel.spring().setSteeringAngle(0.0f);

        if (!normal)
            commandLinkedAilerons(0,0,Hydraulics::defaultTolerance);
        directTarget( _left_tail_wing.element(0)->controlSurfaceN(0), 0.0f );
        directTarget( _right_tail_wing.element(0)->controlSurfaceN(0), 0.0f );
        directTarget( _vertical_tail.element(0)->controlSurfaceN(0), 0.0f );
        //directTarget( _left_tail_wing.controlSurface0(), 0.0f );
        //directTarget( _right_tail_wing.controlSurface0(), 0.0f );
    }



    if( simulatorKeyDown(Qt::Key_PageDown) )
    {
        for (int i = 0; i < 4; ++i)
            _engine[i]._thrust_percent -= dt * 20;
    }

    if( simulatorKeyDown(Qt::Key_PageUp) )
    {
        for (int i = 0; i < 4; ++i)
            _engine[i]._thrust_percent += dt * 20;
    }

    if( _front_wheel.spring().aircraftSteeringRequest() < -75 )
        _front_wheel.spring().setSteeringAngle(-75);

    if( _front_wheel.spring().aircraftSteeringRequest() > 75 )
        _front_wheel.spring().setSteeringAngle(75);

    if (simulatorKeyDown(Qt::Key_B))
        brake = std::max(brake, simulatorKeyDown(Qt::Key_Shift) ? 1.0 : 0.45);
    for (auto* main : {&_left_front_wheel, &_left_back_wheel, &_right_front_wheel, &_right_back_wheel})
        main->spring().setAircraftBrake(brake);

    for (int i = 0; i < 4; ++i)
    {
        if (_engine[i]._thrust_percent < 0.0)
            _engine[i]._thrust_percent = 0.0;

        if (_engine[i]._thrust_percent > 100.0)
            _engine[i]._thrust_percent = 100.0;
    }

    if( isUsingMouse() )
    {
        const auto& input = scrn->mouseFlightInput();
        pilot.raw={input.normalised.pitch,input.normalised.roll,0};
        pilot.processed=input.suppressed ? AirbusFBW::Axes{} :
            AirbusFBW::Axes{input.processed.pitch,input.processed.roll,0};
        const float aileron = static_cast<float>(input.processed.roll * mouseAileronLimit);
        setSpoilerRollInputRange(mouseAileronLimit);
        const float pitch = static_cast<float>(input.processed.pitch * 35.0f);
        if (!normal)
            commandLinkedAilerons(aileron,-aileron);
        directTarget(_left_tail_wing.element(0)->controlSurfaceN(0), pitch, 0.0f);
        directTarget(_right_tail_wing.element(0)->controlSurfaceN(0), pitch, 0.0f);

        // Retain the aircraft's existing mouse steering and rudder mapping.
        int x, y, width, height;
        scrn->GetMousePos(x, y);
        scrn->GetScreenDims(width, height);
        const float steering = input.suppressed ? 0.0f : (x - width / 2) / 10.0f;
        _front_wheel.spring().setSteeringAngle(steering);
        directTarget(_vertical_tail.element(0)->controlSurfaceN(0),
            std::clamp(steering / 2.0f, -25.0f, 25.0f));
    }

    if (normal)
    {
#ifdef WIN32
        const auto axis=[](Qt::Key positive,Qt::Key negative) {
            return int(simulatorKeyDown(positive))-int(simulatorKeyDown(negative));
        };
        if (const int roll=axis(Qt::Key_6,Qt::Key_5))
            pilot.raw.roll=pilot.processed.roll=roll;
        if (const int yaw=axis(Qt::Key_8,Qt::Key_7))
            pilot.raw.yaw=pilot.processed.yaw=yaw;
        const int pitch=axis(Qt::Key_3,Qt::Key_4);
        if (simulatorKeyDown(Qt::Key_Control))
        {
            if (pitch)
            {
                manualPitchTrimRequested();
                const auto surfaces=controlledSurfaces();
                const auto trim=std::clamp(surfaces.stabiliser->getDeflection()+pitch*dt,-10.f,10.f);
                hydraulics().setDeflection(surfaces.stabiliser,trim,0);
                hydraulics().setDeflection(_right_tail_wing.controlSurface0(),trim,0);
            }
        }
        else if (pitch)
            pilot.raw.pitch=pilot.processed.pitch=pitch;
        if (simulatorKeyDown(Qt::Key_0))
            pilot={};
#endif
        setFlightControlPilot(pilot);
    }
    return true;
}

void BAAirbus380JSONRigidBody::clearMouseFlightCommands()
{
    setFlightControlPilot({});
    if (normalFlightControl())
    {
        _front_wheel.spring().setSteeringAngle(0.0f);
        return;
    }
    _front_wheel.spring().setSteeringAngle(0.0f);
    commandLinkedAilerons(0,0);
    hydraulics().setDeflection(_left_tail_wing.element(0)->controlSurfaceN(0), 0.0f, 0.0f);
    hydraulics().setDeflection(_right_tail_wing.element(0)->controlSurfaceN(0), 0.0f, 0.0f);
    hydraulics().setDeflection(_vertical_tail.element(0)->controlSurfaceN(0), 0.0f, 0.0f);
}

void BAAirbus380JSONRigidBody::readRollPitchCommands(float& roll, float& pitch)
{
    roll = hydraulics().getDeflection(_left_wing.element(0)->controlSurfaceN(0));
    pitch = hydraulics().getDeflection(_left_tail_wing.element(0)->controlSurfaceN(0));
}

std::optional<FlightControlDeflections> BAAirbus380JSONRigidBody::flightControlDeflections()
{
    float roll, pitch;
    readRollPitchCommands(roll, pitch);
    auto* rightAileron = _right_wing.element(0)->controlSurfaceN(0);
    return FlightControlDeflections{{roll, pitch},
        {_left_wing.element(0)->controlSurfaceN(0)->getDeflection(), _left_tail_wing.element(0)->controlSurfaceN(0)->getDeflection()},
        hydraulics().getDeflection(rightAileron), rightAileron->getDeflection(),
        mouseAileronLimit, mouseAileronLimit};
}

void BAAirbus380JSONRigidBody::updateCameraView()
{
    JSONRigidBody::updateCameraView();

    switch((ViewPosition)getCameraProvider()->curViewIdx())
    {
    case CockpitForwards :
        getCameraProvider()->getCameraView()->setPosition(toNonLocalTranslateFrame(Vector3D(-0.8, 7.6, -34.0)));
        break;
    case PassengerLeftMiddle :
        break;
    case RightGearWheel :
        break;
    }
}

bool BAAirbus380JSONRigidBody::onMouseWheel(int wheelDelta)
{
	for (int i = 0; i < 4; ++i)
        _engine[i]._thrust_percent += wheelDelta;
	return true;
}

float BAAirbus380JSONRigidBody::getPower(int engine)
{
	if (engine < 0 || engine > 3)
		return 0.0f;

	return _engine[engine]._thrust_percent;
}

bool BAAirbus380JSONRigidBody::toggleLandingGear()
{
    return getState() != STATE::PLAYBACK && _landingGear.toggle(*this);
}

LandingGearState BAAirbus380JSONRigidBody::landingGearState()
{
    return _landingGear.state(getState() == STATE::PLAYBACK);
}

void A380HighLiftWing::setRecorderHook(FlightRecorder& recorder)
{
    if (!_legacyRightWingRecorder)
    {
        AeroForceGenerator::setRecorderHook(recorder);
        return;
    }

    // Existing BINs have five right outer-wing debug strips, with 1/2/1/2/1 leaves.
    // Bind those slots to comparable spans of the new integration grid. The
    // extra force/wake debug panels are solver-only. All later channels retain
    // their original offsets, including flight controls and v6 engine state.
    auto* outer = element(0);
    constexpr std::array<std::size_t,5> legacySlots{0,3,4,7,9};
    constexpr std::array<std::size_t,5> legacyLeaves{1,2,1,2,1};
    if (outer->size() != 10)
        throw std::logic_error("A380 outer-wing recording layout requires ten right strips.");
    for (std::size_t i=0;i<legacySlots.size();++i)
        if (outer->element(legacySlots[i])->size()!=legacyLeaves[i])
            throw std::logic_error("A380 outer-wing recording layout changed.");

    if (auto* control=controlSurface0())
        control->setRecorderHook(recorder);
    GSForceGenerator::setRecorderHook(recorder);
    for (std::size_t i=0;i<outer->controlSurfaceCount();++i)
        outer->controlSurfaceN(static_cast<int>(i))->setRecorderHook(recorder);
    outer->GSForceGenerator::setRecorderHook(recorder);
    for (const auto slot : legacySlots)
        outer->element(slot)->setRecorderHook(recorder);
    for (std::size_t i=1;i<size();++i)
        element(i)->setRecorderHook(recorder);
}

void BAAirbus380JSONRigidBody::setRecorderHook(FlightRecorder& recorder)
{
    JSONRigidBody::setRecorderHook(recorder);
    _landingGear.setRecorderHook(recorder);
}

namespace
{
// Airbus Flight Deck and Systems Briefing for Pilots, table 1.6.
constexpr double a380FlapAngles[] = {0, 0, 8, 17, 26, 33};
constexpr double a380SlatAngles[] = {0, 20, 20, 20, 23, 23};
}

double BAAirbus380JSONRigidBody::targetFlap(int configuration) { return a380FlapAngles[configuration]; }
double BAAirbus380JSONRigidBody::targetSlat(int configuration) { return a380SlatAngles[configuration]; }

void BAAirbus380JSONRigidBody::hookAdditionalReplayChannels(FlightRecorder& recorder)
{
    constexpr unsigned int version = 6;
    for (auto& engine : _engine)
        engine.hookTurbofanRecorder(recorder, version);
    recorder.addOptionalDataRef(_highLift.lever, true, version, 4);
    recorder.addOptionalDataRef(_highLift.configuration, true, version, 5);
    recorder.addOptionalDataRef(_highLift.flap, false, version);
    recorder.addOptionalDataRef(_highLift.slat, false, version);
    if (hasSixAilerons())
    {
        constexpr unsigned independentVersion=7;
        for (const std::size_t i:{1,2,4,5})
            _ailerons[i]->hookOptionalAngle(recorder,independentVersion);
        recorder.addOptionalDataRef(_independentAileronRecording,true,independentVersion,1);
        _independentAileronRecording=1;
    }
}

void BAAirbus380JSONRigidBody::playbackStateChanged()
{
    TrackerAirbusRigidBody::playbackStateChanged();
    if (getState()==STATE::PLAYBACK || !hasSixAilerons())
        return;
    for (std::size_t i=0;i<_ailerons.size();++i)
    {
        const auto angle=_ailerons[_independentAileronRecording ? i : i/3*3]->getDeflection();
        _ailerons[i]->setDeflection(angle);
        hydraulics().setDeflection(_ailerons[i],angle,0);
    }
    _independentAileronRecording=1;
}

TurbofanDynamics::State BAAirbus380JSONRigidBody::engineState(int index, bool playback) const
{
    return _engine[index].turbofanState(playback);
}

AirbusSpoilers::MainContact BAAirbus380JSONRigidBody::spoilerMainContact()
{
    if (!_landingGear.state(false).downLocked())
        return {};
    return {_left_front_wheel.spring().isGroundContact() || _left_back_wheel.spring().isGroundContact(),
            _right_front_wheel.spring().isGroundContact() || _right_back_wheel.spring().isGroundContact()};
}

TrackerAirbusRigidBody::FlightControlSurfaces BAAirbus380JSONRigidBody::controlledSurfaces()
{
    return {_left_tail_wing.element(0)->controlSurfaceN(0),_right_tail_wing.element(0)->controlSurfaceN(0),
            _left_wing.element(0)->controlSurfaceN(0),_right_wing.element(0)->controlSurfaceN(0),
            _vertical_tail.element(0)->controlSurfaceN(0),_left_tail_wing.controlSurface0(),_right_tail_wing.controlSurface0()};
}

bool BAAirbus380JSONRigidBody::aileronScheduleActive() const
{
    return normalFlightControl() && flightControlSettings().independentAilerons &&
        getState()!=STATE::PLAYBACK && _aileronAllocationActive;
}

A380Ailerons::Limits BAAirbus380JSONRigidBody::aileronScheduleLimits() const
{
    return aileronScheduleActive() ? _aileronAuthority : A380Ailerons::Limits{};
}

void BAAirbus380JSONRigidBody::prepareRollAllocation(const FlightControlSurfaces& surfaces,AirbusFBW::State& state)
{
    _aileronAllocationActive=flightControlSettings().independentAilerons && !state.wow &&
        state.valid && state.cas>0 && state.mach>0 && state.tas>=38 && state.qbar>=600;
    if (!_aileronAllocationActive)
        return;
    _aileronLimits=A380Ailerons::schedule(state.cas,state.mach,state.qbar,state.flap,state.slat);
    _aileronAuthority=_aileronLimits;
    state.scheduledRollTravel=_aileronAuthority.virtualTravel();
    if (!hasSixAilerons())
    {
        state.actual.roll=.5*(surfaces.aileronL->getDeflection()-surfaces.aileronR->getDeflection());
        return;
    }
    const auto feedback=[&](std::size_t side,double travel,double& authority) {
        const auto available=A380Ailerons::distribute(0,travel,_aileronEffectiveness[side]);
        double angle=0,weight=0,capacity=0;
        for (std::size_t i=0;i<3;++i)
        {
            angle+=_ailerons[side*3+i]->getDeflection()*_aileronEffectiveness[side][i];
            capacity+=available.limit[i]*_aileronEffectiveness[side][i];
            weight+=_aileronEffectiveness[side][i];
        }
        authority=std::min(travel,capacity/weight);
        return angle/weight;
    };
    const auto left=feedback(0,_aileronLimits.left,_aileronAuthority.left);
    const auto right=feedback(1,_aileronLimits.right,_aileronAuthority.right);
    state.actual.roll=.5*(left-right);
    state.scheduledRollTravel=_aileronAuthority.virtualTravel();
}

void BAAirbus380JSONRigidBody::setControlledAilerons(const FlightControlSurfaces&,float target)
{
    if (!aileronScheduleActive())
    {
        commandLinkedAilerons(target,-target);
        return;
    }
    const auto result=A380Ailerons::allocate(target,_aileronAuthority);
    if (!hasSixAilerons())
    {
        commandLinkedAilerons(static_cast<float>(result.left),static_cast<float>(result.right));
        return;
    }
    _aileronAllocation[0]=A380Ailerons::distribute(result.left,_aileronLimits.left,_aileronEffectiveness[0]);
    _aileronAllocation[1]=A380Ailerons::distribute(result.right,_aileronLimits.right,_aileronEffectiveness[1]);
    for (std::size_t i=0;i<_ailerons.size();++i)
        hydraulics().setDeflection(_ailerons[i],static_cast<float>(_aileronAllocation[i/3].target[i%3]),0);
}

void BAAirbus380JSONRigidBody::commandWingAilerons(std::size_t side,float angle,float tolerance,bool immediate)
{
    for (std::size_t segment=0;segment<3;++segment)
        if (auto* surface=_ailerons[side*3+segment])
        {
            hydraulics().setDeflection(surface,angle,tolerance);
            if (immediate)
                surface->setDeflection(angle);
        }
}

void BAAirbus380JSONRigidBody::commandLinkedAilerons(float left,float right,float tolerance,bool immediate)
{
    commandWingAilerons(0,left,tolerance,immediate);
    commandWingAilerons(1,right,tolerance,immediate);
}

std::array<float,6> BAAirbus380JSONRigidBody::actualAileronAngles() const
{
    std::array<float,6> angles{};
    const bool legacy=!hasSixAilerons() || (getState()==STATE::PLAYBACK && !_independentAileronRecording);
    for (std::size_t i=0;i<angles.size();++i)
        angles[i]=_ailerons[legacy ? i/3*3 : i]->getDeflection();
    return angles;
}

std::array<BAAirbus380JSONRigidBody::AileronState,6> BAAirbus380JSONRigidBody::aileronStates()
{
    std::array<AileronState,6> answer{};
    const auto angles=actualAileronAngles();
    const bool active=aileronScheduleActive();
    for (std::size_t i=0;i<answer.size();++i)
        if (auto* surface=_ailerons[i])
        {
            const auto& allocation=_aileronAllocation[i/3];
            const auto total=_aileronEffectiveness[i/3][0]+_aileronEffectiveness[i/3][1]+_aileronEffectiveness[i/3][2];
            answer[i]={hydraulics().getDeflection(surface),angles[i],_aileronRates[i],
                active && hasSixAilerons() ? allocation.limit[i%3] : 25.,
                total>0 ? _aileronEffectiveness[i/3][i%3]/total : 1.,true,_independentAileronRecording!=0};
        }
    return answer;
}

TrackerAirbusRigidBody::FlightControlConfiguration BAAirbus380JSONRigidBody::controlConfiguration()
{
    return {_highLift.lever,_highLift.configuration,_highLift.flap,_highLift.slat,
            _landingGear.state(false).downLocked() && _front_wheel.spring().isGroundContact()};
}

bool BAAirbus380JSONRigidBody::mainGearOnGround()
{
    return _landingGear.state(false).downLocked() &&
        (_left_front_wheel.spring().isGroundContact() || _right_front_wheel.spring().isGroundContact() ||
         _left_back_wheel.spring().isGroundContact() || _right_back_wheel.spring().isGroundContact());
}

double BAAirbus380JSONRigidBody::highLiftAirspeed()
{
    const auto air = relativeAirflow(_custom_fg.getWeather(), cg());
    return AirProperties::Airspeed(air.Magnitude() / 0.514444, Height(), 0);
}

AircraftExteriorPose BAAirbus380JSONRigidBody::exteriorPose()
{
    auto pose = _landingGear.pose(getState() == STATE::PLAYBACK);
    if (const auto* world = _custom_fg.getWorld(); world && pose.gear > 0.45)
    {
        // The separator distance and body pose are already sampled in replay.
        // Recompute surface clearance instead of using the last live contact flag.
        const std::array wheels{&_left_front_wheel, &_right_front_wheel,
                                &_left_back_wheel, &_right_back_wheel};
        for (std::size_t i = 0; i < wheels.size(); ++i)
        {
            auto& wheel = *wheels[i];
            const GPSLocation contact(toNonLocalTranslateFrame(
                wheel.spring().separatorPosition(wheel.getContactPoint())));
            HeightData surface;
            if (!world->getHeightFromPosition(contact, surface) || !std::isfinite(surface.Height()))
                continue;

            auto& bogie = pose.mainBogieSurfaces[i];
            bogie.clearanceMetres = surface.Height() +
                (getState() == STATE::PLAYBACK ? 0.0 : AircraftWheel::legacyHeightBias);
            // Solve for the pitch that puts the bogie's fore-aft axis in the
            // local ground plane. The truck has no visual roll joint.
            const auto up = toLocalFrame(QVRotate(contact.makeQOrientation() * surface.qNormal().toDouble(),
                                                   Vector3D(0, 1, 0)));
            if (up.y > 0.5)
                bogie.levelAngleDegrees = static_cast<float>(
                    std::clamp(RadiansToDegrees(std::atan2(-up.z, up.y)), -15.0, 15.0));
        }
    }
    pose.aileronLeft = _left_wing.element(0)->controlSurfaceN(0)->getDeflection();
    pose.aileronRight = _right_wing.element(0)->controlSurfaceN(0)->getDeflection();
    pose.a380Ailerons=actualAileronAngles();
    pose.elevatorLeft = _left_tail_wing.element(0)->controlSurfaceN(0)->getDeflection();
    pose.elevatorRight = _right_tail_wing.element(0)->controlSurfaceN(0)->getDeflection();
    pose.stabiliserLeft = _left_tail_wing.controlSurface0()->getDeflection();
    pose.stabiliserRight = _right_tail_wing.controlSurface0()->getDeflection();
    pose.rudder = _vertical_tail.element(0)->controlSurfaceN(0)->getDeflection();
    pose.flapLeft = pose.flapRight = static_cast<float>(_highLift.flap);
    pose.slatLeft = pose.slatRight = static_cast<float>(_highLift.slat);
    if (getState()!=STATE::PLAYBACK)
        for (std::size_t i=0;i<spoilerCount();++i)
            pose.spoiler[i]=static_cast<float>(spoilerAngle(i));
    return pose;
}

void BAAirbus380JSONRigidBody::onBeforeUpdate(double dt)
{
    const auto actual=actualAileronAngles();
    if (_previousAileronStep>0 && getState()!=STATE::PLAYBACK)
        for (std::size_t i=0;i<actual.size();++i)
            _aileronRates[i]=(actual[i]-_previousAileronAngles[i])/_previousAileronStep;
    _previousAileronAngles=actual;
    _previousAileronStep=dt;
    TrackerAirbusRigidBody::onBeforeUpdate(dt);
}

void BAAirbus380JSONRigidBody::update(double dt)
{
    JSONRigidBody::update(dt);
    _landingGear.update(dt);
    const bool flightIdle = !mainGearOnGround();
    for (auto& engine : _engine)
        engine.setFlightIdle(flightIdle);
    advanceHighLiftActuators(dt);
    updateSpoilerScheduling(dt,_custom_fg.getWeather(),_highLift.configuration==4 || _highLift.flap>17,
                            _highLift.configuration==5 || _highLift.flap>26);
}

void BAAirbus380JSONRigidBody::advanceHighLiftActuators(double dt)
{
    if (_highLift.lever == 1 && _highLift.configuration == 2 && highLiftAirspeed() >= 212.0)
        _highLift.configuration = 1;
    _highLift.flap = advanceHighLiftSurface(_highLift.flap, targetFlap(_highLift.configuration), 3.0 * dt);
    _highLift.slat = advanceHighLiftSurface(_highLift.slat, targetSlat(_highLift.configuration), 2.5 * dt);
}

void BAAirbus380JSONRigidBody::reset()
{
    _parkingBrake = false;
    TrackerAirbusRigidBody::reset();
    resetSpoilers();
    _landingGear.reset();
    _highLift = {};
    _aileronRates={};
    _previousAileronStep=0;
    _aileronAllocationActive=false;
}

void BAAirbus380JSONRigidBody::initialiseAilerons(bool partition)
{
    _ailerons[0]=_left_wing.element(0)->controlSurfaceN(0);
    _ailerons[3]=_right_wing.element(0)->controlSurfaceN(0);
    if (!partition)
        return;

    for (std::size_t side=0;side<2;++side)
    {
        auto& reference=*_ailerons[3*side];
        const auto panels=reference.panels();
        const auto first=reference.getBoundary(0), last=reference.getBoundary(1);
        const auto firstOpposite=reference.getBoundary(3), lastOpposite=reference.getBoundary(2);
        const auto boundary=[&](std::size_t segment,AeroControlSurface& surface) {
            const double inner=A380Ailerons::hingeFraction[segment],outer=A380Ailerons::hingeFraction[segment+1];
            const float start=static_cast<float>(side ? inner : 1-outer);
            const float end=static_cast<float>(side ? outer : 1-inner);
            const Vector3F points[]{first+(last-first)*start,first+(last-first)*end,
                firstOpposite+(lastOpposite-firstOpposite)*end,firstOpposite+(lastOpposite-firstOpposite)*start};
            surface.setBoundaryT(points);
        };
        for (std::size_t segment=1;segment<3;++segment)
        {
            auto& surface=_additionalAilerons[side*2+segment-1];
            surface=std::make_unique<AeroControlSurface>(reference.getRotAxis());
            surface->copyHingeAxis(reference);
            boundary(segment,*surface);
            _ailerons[side*3+segment]=surface.get();
        }
        // Preserve the original quadrature, control-area ratio and moment arm.
        // Each whole clipped integration panel belongs to one new surface.
        for (auto* panel:panels)
        {
            const auto span=std::abs(panel->getContactPoint().x);
            const auto segment=std::size_t(span>=A380Ailerons::aerodynamicCuts[0])+
                std::size_t(span>=A380Ailerons::aerodynamicCuts[1]);
            if (segment)
                reference.transferPanel(*panel,*_ailerons[3*side+segment]);
            _aileronEffectiveness[side][segment]+=panel->getArea()*span;
        }
        boundary(0,reference);
        for (std::size_t segment=0;segment<3;++segment)
        {
            auto* surface=_ailerons[3*side+segment];
            if (surface->panels().empty())
                throw std::logic_error("An A380 aileron has no aerodynamic integration panels.");
            surface->preservePanelNeutralNormals();
            hydraulics().setResponseRate(surface,static_cast<float>(A380Ailerons::actuatorRate));
        }
    }
}

void BAAirbus380JSONRigidBody::airFlapIncr(int increment)
{
    if (getState() == STATE::PLAYBACK)
        return;
    const int previous = _highLift.lever;
    const int selected = std::clamp(previous + increment, 0, 4);
    if (selected == previous)
        return;
    _highLift.lever = selected;
    _highLift.configuration = selected == 0 ? 0 : selected + 1;
    if (selected == 1 && (highLiftAirspeed() >= 212.0 || (previous == 0 && !mainGearOnGround())))
        _highLift.configuration = 1;
}

float BAAirbus380JSONRigidBody::getPowerOutput(int engine)
{
	if (engine < 0 || engine > 3)
		return 0.0f;

	return _engine[engine].getThrustOutputPercent(getState() == STATE::PLAYBACK);

}

void BAAirbus380JSONRigidBody::setPower(float value)
{
    for( size_t i=0; i < 4; ++i)
        _engine[i]._thrust_percent = value;
}

namespace
{
A380HighLiftAerodynamics::Strip highLiftStrip(const AeroSectionSubElementForceGenerator& panel)
{
    const double a=std::abs(0.5*(panel[0].x+panel[3].x));
    const double b=std::abs(0.5*(panel[1].x+panel[2].x));
    const double chordA=std::abs(panel[0].z-panel[3].z);
    const double chordB=std::abs(panel[1].z-panel[2].z);
    return a<=b ? A380HighLiftAerodynamics::Strip{a,b,chordA,chordB}
                : A380HighLiftAerodynamics::Strip{b,a,chordB,chordA};
}
}

A380HighLiftAerodynamics::Increments BAAirbus380JSONRigidBody::calibratedDeviceIncrements(double aoa, double mach,
    const AeroSectionSubElementForceGenerator& panel, double cleanCl)
{
    const auto liftAt=[&](double shifted) {
        double cl=0, cd=0, cm=0;
        _tabulatedWingPolar.ClCdCm(shifted,cl,cd,cm);
        return SweptWingAerodynamics::liftCoefficient(A380CleanAerodynamics::liftModel,cl,mach);
    };
    static const double slope=SweptWingAerodynamics::attachedSlope(A380CleanAerodynamics::liftModel,0);
    return A380HighLiftAerodynamics::revised(aoa,_highLift.flap,_highLift.slat,highLiftStrip(panel),cleanCl,slope,liftAt);
}

void BAAirbus380JSONRigidBody::orderForceGroup(std::vector<GSForceGenerator*>& group)
{
    // Wings and tails share the existing 15 Hz group. Update the wake before
    // its corresponding tail without changing the solver's substep schedule.
    const auto orderPair = [&](GSForceGenerator* wing, GSForceGenerator* tail) {
        const auto wingPosition = std::find(group.begin(), group.end(), wing);
        const auto tailPosition = std::find(group.begin(), group.end(), tail);
        if (wingPosition != group.end() && tailPosition < wingPosition)
            std::rotate(tailPosition, wingPosition, wingPosition + 1);
    };
    orderPair(&_left_wing, &_left_tail_wing);
    orderPair(&_right_wing, &_right_tail_wing);
}

void BAAirbus380JSONRigidBody::configureHighLiftAerodynamics()
{
    const auto correct = [this](double aoa, const AeroSectionSubElementForceGenerator& panel,
                                double& cl, double& cd, double& cm) {
        if ((_highLift.flap <= 0 && _highLift.slat <= 0) ||
            _airframeEffects.devices>=A380HighLiftAerodynamics::Calibration::Moment)
            return;

        // Integrate the covered fraction of the existing trapezoidal strip.
        // Use both chord endpoints so crossing a device edge does not depend
        // on the force point, especially with the different left/right slice counts.
        const auto strip=highLiftStrip(panel);
        const auto cleanLift = [this](double shiftedAoA) {
            double lift, drag, moment;
            _wingAoaData.ClCdCm(shiftedAoA, lift, drag, moment);
            return lift;
        };
        A380HighLiftAerodynamics::apply(aoa, _highLift.flap, _highLift.slat, strip, cleanLift, cl, cd, cm);
    };
    _left_wing.setPanelPolarCorrection(correct);
    _right_wing.setPanelPolarCorrection(correct);
    const auto quarterChord = [](const AeroForceGenerator& surface) {
        Vector3D sum;
        double area = 0;
        for (std::size_t index=0; index<surface.size(); ++index)
        {
            const auto& section = *surface.element(index);
            const auto trailing = (section[0]+section[1]).toDouble()*0.5;
            const auto leading = (section[2]+section[3]).toDouble()*0.5;
            const double weight = section.getArea();
            sum += (0.75*leading+0.25*trailing)*weight;
            area += weight;
        }
        return area>0 ? sum/area : Vector3D{};
    };
    const auto setTailWake = [&](std::size_t index, A380HighLiftWing& wing, AeroForceGenerator& tail) {
        const auto offset = quarterChord(tail)-quarterChord(wing);
        const double halfSpan = A380CleanAerodynamics::span/2;
        const double aft = std::max(0.0, offset.z);
        // Finite downstream development of a trailing vortex pair and a
        // bounded height attenuation. This is an engineering approximation
        // to the existing panel wake, which uses a far-wake induced angle.
        const double development = 0.5*(1.0+aft/std::hypot(aft,halfSpan));
        const double relativeHeight = offset.y/halfSpan;
        _tailWakeEffectiveness[index] = development/(1.0+relativeHeight*relativeHeight);
        tail.setInducedAirflow([this,index,&wing] {
            if (!wing.isActive(this)) return Vector3D{};
            const auto clean = _airframeEffects.cleanTailWake ? _tailWakeEffectiveness[index]*wing.cleanWake() : Vector3D{};
            const double incrementalEffectiveness=_airframeEffects.devices>=A380HighLiftAerodynamics::Calibration::Wake
                ? _tailWakeEffectiveness[index] : 1.0;
            return clean+incrementalEffectiveness*wing.additionalWake();
        });
    };
    setTailWake(0,_left_wing,_left_tail_wing);
    setTailWake(1,_right_wing,_right_tail_wing);
}

void BAAirbus380JSONRigidBody::configureAirframeEffects(A380CleanAerodynamics::AirframeEffects effects)
{
    _airframeEffects = effects;
    _custom_fg.parasiteCd = effects.parasiteCd;
    _left_wing.enableCleanWake(effects.cleanTailWake);
    _right_wing.enableCleanWake(effects.cleanTailWake);
    configureGearDrag(effects.gearCd);
}

std::array<AeroWheelSpringForceGenerator*,5> BAAirbus380JSONRigidBody::gearAssemblies()
{
    return {&_front_wheel,&_left_front_wheel,&_right_front_wheel,&_left_back_wheel,&_right_back_wheel};
}

void BAAirbus380JSONRigidBody::configureGearDrag(double coefficient)
{
    const auto wheels=gearAssemblies();
    for (std::size_t i=0;i<wheels.size();++i)
    {
        const double fraction=A380GearAerodynamics::assemblies[i].effectiveArea()/A380GearAerodynamics::estimatedArea;
        const double area=coefficient<0 ? -1.0 : A380CleanAerodynamics::referenceArea*coefficient*fraction;
        wheels[i]->setExtendedDragArea(area,static_cast<int>(i),A380GearAerodynamics::legStarts,A380GearAerodynamics::legEnds);
    }
}

void BAAirbus380JSONRigidBody::configureCleanAerodynamics(A380CleanAerodynamics::Stage stage)
{
    using namespace A380CleanAerodynamics;
    const bool useTable = stage != Stage::Original && _tabulatedWingLoaded;
    AeroForceGenerator::CoefficientModel wingLookup;
    if (useTable)
        wingLookup = [this](double aoa, double& cl, double& cd, double& cm) { _tabulatedWingPolar.ClCdCm(aoa, cl, cd, cm); };
    _left_wing.setSectionLookup(wingLookup);
    _right_wing.setSectionLookup(wingLookup);

    AeroForceGenerator::CoefficientModel finLookup;
    if (stage != Stage::Original && _tabulatedFinLoaded)
        finLookup = [this](double aoa, double& cl, double& cd, double& cm) { _tabulatedFinPolar.ClCdCm(aoa, cl, cd, cm); };
    _vertical_tail.setSectionLookup(finLookup);

    for (auto* wing : {&_left_wing, &_right_wing})
    {
        if (!useTable || stage < Stage::FiniteWing)
        {
            wing->setSectionFlowCorrection({});
            continue;
        }
        const double liftingFactor = SweptWingAerodynamics::pi * wing->getAspectRatio() * efficiency;
        wing->setSectionFlowCorrection([this,stage,liftingFactor](const AeroSectionSubElementForceGenerator& panel, double aoa, double mach,
            AeroForceGenerator::SectionCoefficients deployed, AeroForceGenerator::SectionCoefficients clean,
            double& cl, double& cd, double& cm, double& wakeReferenceCl) {
            const double attachedMach = stage == Stage::FiniteWing ? 0.0 : mach;
            cl = SweptWingAerodynamics::liftCoefficient(liftModel, clean.cl, attachedMach);
            using A380HighLiftAerodynamics::Calibration;
            const auto devices=_airframeEffects.devices;
            const bool revised=stage==Stage::Final && devices!=Calibration::Stage2 && (_highLift.flap>0 || _highLift.slat>0);
            // Retain the existing device lift increment at the same local flow.
            if (!revised)
                cl += legacyLift(deployed.cl,liftingFactor,mach)-legacyLift(clean.cl,liftingFactor,mach);
            if (stage == Stage::Final)
            {
                // Section profile drag and intrinsic moment use their own polar.
                // Retain the legacy device increments and induced drag solver.
                const double bounded = std::min(mach, maximumMach);
                const double beta = std::sqrt(1.0 - bounded * bounded);
                cd = clean.cd + (deployed.cd - clean.cd) / beta;
                cm = clean.cm + (deployed.cm - clean.cm) / beta;
                if (revised)
                {
                    const auto increment=calibratedDeviceIncrements(aoa,mach,panel,cl);
                    wakeReferenceCl=cl;
                    cl+=increment.flapLift;
                    if (devices>=Calibration::Slat)
                        cl+=increment.slatLift;
                    else
                    {
                        double slatCl=clean.cl, slatCd=clean.cd, slatCm=clean.cm;
                        A380HighLiftAerodynamics::apply(aoa,0,_highLift.slat,highLiftStrip(panel),
                            [this](double alpha) { double l,d,m; _wingAoaData.ClCdCm(alpha,l,d,m); return l; },slatCl,slatCd,slatCm);
                        cl+=legacyLift(slatCl,liftingFactor,mach)-legacyLift(clean.cl,liftingFactor,mach);
                    }
                    if (devices>=Calibration::Drag) cd=clean.cd+increment.flapDrag+increment.slatDrag;
                    if (devices>=Calibration::Moment) cm=clean.cm+increment.flapMoment+increment.slatMoment;
                }
            }
        });
    }
}

void BAAirbus380JSONRigidBody::addForceGenerators(const std::string& calibrationGeometry)
{
    std::string path = getPath();

    const bool wingPolarLoaded = _wingAoaData.load(path + "A380.afl");
    _tabulatedWingLoaded = _tabulatedWingPolar.loadTabulated(path + "A380.afl");
    _tabulatedFinLoaded = _tabulatedFinPolar.loadTabulated(path + "NACA 0009 (symmetrical).afl");
    if (!wingPolarLoaded)
        std::cout << "Failed to load WingData: A380.afl";

	if( !_rudderAoaData.load( path + "NACA 0009 (symmetrical).afl" ) )
        std::cout << "Failed to load NACA 0009 (symmetrical).afl  : NACA 0009 (symmetrical)";

	if( !_elevatorAoaData.load( path + "NACA 0009 (symmetrical).afl" ) )
        std::cout << "Failed to load NACA 0009 (symmetrical).afl : NACA 0009 (symmetrical)";

	addForceGenerator( "gravityFG", &_gravityFG, 15 );

	for (int i = 0; i < 4; ++i)
	{
		char name[16];
		sprintf(name, "engine_%d", i + 1);
		addForceGenerator(name, &_engine[i], 15);
	}

	addForceGenerator( "vertical_tail", &_vertical_tail, 15 );

	addForceGenerator( "left_wing", &_left_wing, 15 );
	addForceGenerator( "right_wing", &_right_wing, 15 );

	addForceGenerator( "left_tail_wing", &_left_tail_wing, 15 );
	addForceGenerator( "right_tail_wing", &_right_tail_wing, 15 );

	addForceGenerator("custom_fg", &_custom_fg);

	int fps = 150;

	for (int i = 0; i < 4; ++i)
	{
		char name[64];
		sprintf(name, "engine_under_pod_%d", i + 1);
		addForceGenerator(name, &_under_engine_pod[i], fps);
	}

	addForceGenerator( "left_wing_horiz", &_left_wing_horiz,fps );
	addForceGenerator( "right_wing_horiz", &_right_wing_horiz,fps );

	addForceGenerator( "left_tail_horiz", &_left_tail_horiz,fps );
	addForceGenerator( "right_tail_horiz", &_right_tail_horiz,fps );

	addForceGenerator( "above_nose", &_above_nose,fps);
	addForceGenerator( "front_nose", &_front_nose,fps);
	addForceGenerator( "rear_body", &_rear_body,fps);
	addForceGenerator( "above_vtail", &_above_vtail,fps);
	addForceGenerator( "lower_rear_body", &_lower_rear_body, fps );

	addForceGenerator( "front_wheel", &_front_wheel, fps );

	addForceGenerator( "left_front_wheel", &_left_front_wheel, fps );
	addForceGenerator("left_back_wheel", &_left_back_wheel, fps);

	addForceGenerator( "right_front_wheel", &_right_front_wheel, fps );
	addForceGenerator("right_back_wheel", &_right_back_wheel, fps);

	//MOJ_JEB
	//WheelConstrainedSpring<0,BAAirbus380JSONRigidBody>::Attach( this, fps);

	JSONRigidBodyBuilder body(this);

	body.build(calibrationGeometry.empty() ? path + "BAAirbusA380.body" : calibrationGeometry);
    initialiseAilerons(calibrationGeometry.empty());
    if (calibrationGeometry.empty())
    {
        _right_wing.useLegacyRightWingRecorder();
    }
    if (wingPolarLoaded)
        configureHighLiftAerodynamics();
    configureCleanAerodynamics(A380CleanAerodynamics::Stage::Final);
    initialiseSpoilers(_left_wing,_right_wing);

	float fResponseRate = 80.0f;
	hydraulics().setResponseRate( _vertical_tail.element(0)->controlSurfaceN(0), fResponseRate );

	hydraulics().setResponseRate( _left_wing.element(0)->controlSurfaceN(0), fResponseRate);
	//hydraulics().setResponseRate( _left_wing.element(0)->controlSurfaceN(2), 40 );
	//hydraulics().setResponseRate( _left_wing.element(1)->controlSurfaceN(1), 80 );

	hydraulics().setResponseRate( _right_wing.element(0)->controlSurfaceN(0), fResponseRate );
	//hydraulics().setResponseRate( _right_wing.element(0)->controlSurfaceN(2), 40 );
	//hydraulics().setResponseRate( _right_wing.element(1)->controlSurfaceN(1), 80 );

	hydraulics().setResponseRate( _left_tail_wing.controlSurface0(), 1.0f );
	hydraulics().setResponseRate( _left_tail_wing.element(0)->controlSurfaceN(0), fResponseRate );

	hydraulics().setResponseRate( _right_tail_wing.controlSurface0(), 1.0f );
	hydraulics().setResponseRate( _right_tail_wing.element(0)->controlSurfaceN(0), fResponseRate );

}



/////////////////////////////////////////////////////////////////////////////////////////////////


std::array<const AeroControlSurface*,6> BAAirbus380JSONRigidBody::flowControlIdentifiers() const
{
    std::array<const AeroControlSurface*,6> result{};
    std::copy(_ailerons.begin(),_ailerons.end(),result.begin());
    return result;
}

ForceGroup BAAirbus380JSONRigidBody::aerodynamicGroup(const GSForceGenerator& generator) const
{
    if (&generator==&_left_wing) return ForceGroup::LeftWing;
    if (&generator==&_right_wing) return ForceGroup::RightWing;
    if (&generator==&_left_tail_wing) return ForceGroup::LeftTail;
    if (&generator==&_right_tail_wing) return ForceGroup::RightTail;
    if (&generator==&_vertical_tail) return ForceGroup::Fin;
    for (std::size_t i=0;i<4;++i)
        if (&generator==&_engine[i]) return i<2 ? ForceGroup::LeftEngine : ForceGroup::RightEngine;
    return JSONRigidBody::aerodynamicGroup(generator);
}
