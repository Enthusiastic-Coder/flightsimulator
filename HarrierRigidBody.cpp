#include "stdafx.h"
#include "AerodynamicDiagnostics.h"
#include "QtKeyState.h"
#include "HarrierRigidBody.h"
#include "HarrierConventionalAerodynamics.h"
#include "AirProperties.h"
#include "OpenGLPipeline.h"
#include <QDir>
#include <QFileInfo>
#include "JSONRigidBodyBuilder.h"
#include <iostream>
#include "WorldSystem.h"

namespace
{
constexpr float mouseAileronLimit = 6.25f;

struct SurfaceGeometry
{
    Vector3D centre;
    double semispan=0,sweep=0;
};

SurfaceGeometry sectionGeometry(AeroForceGenerator& surface,bool vertical=false)
{
    Vector3D centre;
    double area=0,sweep=0,semispan=0;
    for (std::size_t i=0;i<surface.size();++i)
    {
        const auto& strip=*surface.element(i);
        const auto first=(strip.getBoundary(0)+strip.getBoundary(3)).toDouble()*.5;
        const auto second=(strip.getBoundary(1)+strip.getBoundary(2)).toDouble()*.5;
        const auto ds=second-first;
        const auto width=std::abs(vertical?ds.y:ds.x);
        const auto stripArea=static_cast<double>(strip.getArea());
        semispan+=width;
        centre+=(first+second)*(.5*stripArea);
        area+=stripArea;
        sweep+=stripArea*RadiansToDegrees(std::atan2(std::abs(ds.z),width));
    }
    return area>0?SurfaceGeometry{centre/area,semispan,sweep/area}:SurfaceGeometry{};
}

void configureHarrierSurface(AeroForceGenerator& surface,bool wing,bool vertical)
{
    namespace HA=HarrierConventionalAerodynamics;
    const auto geometry=sectionGeometry(surface,vertical);
    const double ar=surface.getAspectRatio();
    const double efficiency=surface.element(0)->getEfficiency();
    auto* polar=surface.getClCdCm();
    double positive=0,negative=0,cd=0,cm=0,cd0=0,cd90=0,peak=0;
    polar->ClCdCm(3,positive,cd,cm);
    polar->ClCdCm(-3,negative,cd,cm);
    const double slope=(positive-negative)/6.;
    polar->ClCdCm(0,positive,cd0,cm);
    polar->ClCdCm(90,positive,cd90,cm);
    for (int a=-16;a<=16;++a)
    {
        polar->ClCdCm(a,positive,cd,cm);
        peak=std::max(peak,std::abs(positive));
    }
    if (!(ar>0 && efficiency>0 && slope>0 && peak>0 && cd90>0))
        return;

    if (wing || vertical)
    {
        // The boundary supplies the chord-weighted deflection. Restore the
        // built panel normal and skip the legacy second hinge rotation.
        auto* control=surface.element(0)->controlSurfaceN(0);
        control->preservePanelNeutralNormals();
        control->useBoundaryHingeRotation();
        control->setDeflection(control->getDeflection());
    }

    AeroControlSurface* flap=nullptr;
    if (wing)
    {
        flap=surface.element(1)->controlSurfaceN(0);
        const auto a=flap->getBoundary(0).toDouble(), b=flap->getBoundary(1).toDouble();
        const auto c=flap->getBoundary(2).toDouble(), d=flap->getBoundary(3).toDouble();
        for (auto* panel : flap->panels())
        {
            const double u=std::clamp((panel->getContactPoint().x-a.x)/(b.x-a.x),0.,1.);
            const auto flapChord=(d-a)*(1-u)+(c-b)*u;
            const double fraction=std::clamp(std::abs(flapChord*panel->getNormalFlow())/panel->getChord(),0.,1.);
            panel->setHarrierFlapChord(fraction);
        }
        // Translation is still available to the authored visual hierarchy.
        flap->useExternalAerodynamics();
    }
    if (auto* stabilator=surface.controlSurface0())
    {
        for (std::size_t i=0;i<surface.size();++i)
            for (std::size_t j=0;j<surface.element(i)->size();++j)
                for (std::size_t k=0;k<surface.element(i)->element(j)->size();++k)
                    stabilator->includePanel(surface.element(i)->element(j)->element(k));
        stabilator->preservePanelNeutralNormals();
    }
    const HA::Surface model{{ar,geometry.sweep,slope/SweptWingAerodynamics::radians,slope,peak,peak,.78},
                                efficiency,cd0,cd90};
    surface.useHarrierConventionalAerodynamics();
    surface.setSectionFlowCorrection([model,flap](const auto& panel,double alpha,double mach,
                                                    auto source,auto,double& cl,double& cd,double& cm,double&) {
        const auto result=HA::coefficients(model,{source.cl,source.cd,source.cm},alpha,mach,
                                           flap?flap->getDeflection():0.,panel.harrierFlapChord());
        cl=result.cl;
        cd=result.cd;
        cm=result.cm;
    });
}

void connectHarrierTailWake(AeroForceGenerator& wing,AeroForceGenerator& tail)
{
    const auto w=sectionGeometry(wing), t=sectionGeometry(tail);
    const double x=t.centre.z-w.centre.z;
    if (!(x>0 && w.semispan>0)) return;
    const double height=(t.centre.y-w.centre.y)/w.semispan;
    // Semi-infinite trailing vortices develop downstream. Attenuate the
    // mean at an offset tail and use the local wing's already-computed wash.
    const double factor=.5*(1+x/std::hypot(x,w.semispan))/(1+height*height);
    tail.setInducedAirflow([&wing,factor] { return factor*wing.harrierWingWake(); });
}
}

HarrierCustomForceGenerator::HarrierCustomForceGenerator()  {}

void HarrierCustomForceGenerator::onApplyForce(Particle *p, double dt)
{	
	float goodForce = 50000.0f;
	JSONRigidBody& body = *reinterpret_cast<JSONRigidBody*>(p);

    if (getWorld()->focusedRigidBody() != p)
		return;

	body.setBodyFrame();

	auto *pFW = body.forceGenerator( std::string("front_wheel") );
	auto *pLW = body.forceGenerator( std::string("left_wheel") );
	auto *pRW = body.forceGenerator( std::string("right_wheel") );

	// Timing
	// debug 0.05 ms  60 queries a millisecond
	// release 0.01 ms 300 queries a millisecond.

	if( simulatorKeyDown(Qt::Key_L) )
        body.applyForce( Vector3D(0,0,0), body.toLocalGroundFrame(Vector3D(0, goodForce*3 ,0)));

	if( simulatorKeyDown(Qt::Key_NumberSign) )
        body.applyForce( Vector3D(0,0,-5), Vector3D(0,goodForce/2,0));

	if( simulatorKeyDown(Qt::Key_1) )
        body.applyForce(Vector3D(-5,0,0), Vector3D(0, goodForce/2, 0));

		//body.applyForce( pLW->getContactPointCG(body.cg()), VectorD(0,goodForce,0));

	if( simulatorKeyDown(Qt::Key_2) )
        body.applyForce(Vector3D(5, 0, 0), Vector3D(0,goodForce/2,0));

	if( simulatorKeyDown(Qt::Key_J) )
        body.applyForce( Vector3D(0,8.74f,18.25f), Vector3D(goodForce, 0 ,0)/4.0);

	if( simulatorKeyDown(Qt::Key_K) )
        body.applyForce( Vector3D(0,8.74f,18.25f), Vector3D(-goodForce, 0 ,0)/4.0);

	if( simulatorKeyDown(Qt::Key_I) )
	{
        body.applyForce(pFW->getContactPointCG(body.cg()), Vector3D(0, 0,-goodForce));
	}

	if( simulatorKeyDown(Qt::Key_M) )
	{
        body.applyForce( Vector3D(-3.74f,0,0.32f), Vector3D(0, 0, goodForce));
        body.applyForce( Vector3D(3.74f,0,0.32f), Vector3D(0, 0, goodForce));
	}
}


HarrierJSONRigidBody::HarrierJSONRigidBody(std::string name) :
	JSONRigidBody(name),
    //_windTunnel(_left_wing,_right_wing),
	_vertical_tail(&_rudderAoaData),
	_left_wing(&_wingAoaData,true),
	_right_wing(&_wingAoaData, true),
	_left_tail_wing(&_elevatorAoaData),
	_right_tail_wing(&_elevatorAoaData)
{
	setMass(8000);
}

void HarrierJSONRigidBody::initialiseMassGeometry()
{
    // The 8,000 kg body properties match both the original text mesh and its
    // deployed binary cache, including the legacy 3x inertia factor.
    setCG(Vector3F(-0.0216314923f, 1.9121238f, 0.0547661632f).toDouble());
    setInertiaMatrix(physicalInertia().toDouble());
}

void HarrierJSONRigidBody::initialiseGeometry()
{
    initialiseMassGeometry();
    const QDir root(QString::fromStdString(getPath()));
    const auto resolve = [&root](const QString& name) {
        const auto path = root.absoluteFilePath(name);
        return QFileInfo(path).isFile() ? path : QString();
    };
    const auto geometry = AircraftObj::import(root.filePath(QStringLiteral("harrier.obj")), {}, resolve);
    if (geometry)
    {
        auto model = std::make_unique<AircraftObj::Model>();
        if (model->upload(*geometry, _exteriorTextures))
        {
            _exteriorPivots.assign(model->parts.size(), nullptr);
            _exterior = std::move(model);
        }
    }
}

Matrix3x3F HarrierJSONRigidBody::physicalInertia() const
{
    return {136857.359f, 623.122131f, -1211.83386f,
            623.122131f, 160755.828f, 5154.53076f,
            -1211.83386f, 5154.53076f, 64614.457f};
}

std::optional<BoundingBox> HarrierJSONRigidBody::renderBounds() const
{
    // Body-space visual bounds with clearance for the suspension and control pivots.
    return BoundingBox({-5.4f, -1.0f, -7.5f}, {5.4f, 5.4f, 8.2f});
}

AircraftExteriorPose HarrierJSONRigidBody::exteriorPose()
{
    AircraftExteriorPose pose;
    pose.nozzleAngle = nozzleDegrees(getState() == STATE::PLAYBACK);
    pose.aileronLeft = _left_wing.element(0)->controlSurfaceN(0)->getDeflection();
    pose.aileronRight = _right_wing.element(0)->controlSurfaceN(0)->getDeflection();
    pose.flapLeft = _left_wing.element(1)->controlSurfaceN(0)->getDeflection();
    pose.flapRight = _right_wing.element(1)->controlSurfaceN(0)->getDeflection();
    pose.elevatorLeft = _left_tail_wing.controlSurface0()->getDeflection();
    pose.elevatorRight = _right_tail_wing.controlSurface0()->getDeflection();
    pose.rudder = _vertical_tail.element(0)->controlSurfaceN(0)->getDeflection();
    pose.steering = static_cast<float>(_front_wheel.spring().getSteeringAngle());
    const SpringModel* wheels[] = {&_front_wheel.spring(), &_left_wheel.spring(),
                                   &_right_wheel.spring(), &_middle_wheel.spring()};
    for (std::size_t i = 0; i < std::size(wheels); ++i)
    {
        pose.suspension[i] = static_cast<float>(wheels[i]->displacementDistance());
        pose.wheelAngle[i] = static_cast<float>(wheels[i]->wheelAnglePosition());
    }
    return pose;
}

void HarrierJSONRigidBody::renderMesh(Renderer* renderer, unsigned int shadowMaps)
{
    if (_trackerExterior.hasModel() && _trackerExterior.render(*renderer, exteriorPose(), shadowMaps))
    {
        if (_exterior)
            releaseLegacyExterior();
        return;
    }
    if (!_exterior)
        return;

    _exterior->bind(*renderer);
    const auto nozzleFor = [this](const std::string& name) -> const AircraftEngineNozzleBleeder*
    {
        if (name == "a_8Bnozzle_0_0_0") return &_leftEngineBackBleed;
        if (name == "a_8Bnozzle_1_0_0") return &_rightEngineBackBleed;
        if (name == "a_8Bnozzle_2_0_2_0") return &_rightEngineFrontBleed;
        if (name == "a_8Bnozzle_c_2_0") return &_leftEngineFrontBleed;
        return nullptr;
    };
    for (std::size_t first = 0; first < _exterior->parts.size();)
    {
        const auto* nozzle = nozzleFor(_exterior->parts[first].name);
        auto* pivot = _exteriorPivots[first];
        std::size_t end = first + 1;
        while (end < _exterior->parts.size() && _exteriorPivots[end] == pivot &&
               nozzleFor(_exterior->parts[end].name) == nozzle)
            ++end;
        if (nozzle)
        {
            const auto point = nozzle->getContactPoint();
            const float pitch = -nozzleDegrees(getState() == STATE::PLAYBACK);
            _exterior->draw(*renderer, first, end, shadowMaps, [point, pitch](unsigned int cam) {
                auto& matrix = OpenGLPipeline::Get(cam).GetModel();
                matrix.Translate(point);
                matrix.Rotate(pitch, 0, 0);
                matrix.Translate(-point);
            });
        }
        else if (pivot)
            _exterior->draw(*renderer, first, end, shadowMaps, [pivot](unsigned int cam) { pivot->applyTransform(cam); });
        else
            _exterior->draw(*renderer, first, end, shadowMaps);
        first = end;
    }
    _exterior->release(*renderer);
}

void HarrierJSONRigidBody::releaseExterior()
{
    _trackerExterior.release();
    releaseLegacyExterior();
}

void HarrierJSONRigidBody::releaseLegacyExterior()
{
    _exteriorPivots.clear();
    _exterior.reset();
    _exteriorTextures.clear();
}

void HarrierJSONRigidBody::onInitialise(WorldSystem* pWorldSystem)
{
	addForceGenerators();

    // setup.json registers the pivots during addForceGenerators().
    if (_exterior)
    {
        for (std::size_t i = 0; i < _exterior->parts.size(); ++i)
            _exteriorPivots[i] = pivots()[_exterior->parts[i].name];
    }

    JSONRigidBody::onInitialise(pWorldSystem);


#pragma region CONTACTS CONFIGURATION

	//float mTest = getMassChannel().GetMass(VectorF(0, 0.3f, -1.9));

	_front_wheel.spring().setChannelMass(4348.17f);
    _front_wheel.setContactPoint(Vector3D(0, 0.35f, -1.9));

	_front_wheel.spring().setMinEqLen(0.1f, 0.2f, 0.2);

	_front_wheel.spring().setRestitution(0.1f);

	_front_wheel.spring().setSpringFriction(3500.0f * 4);
	_front_wheel.spring().setSpringMass(300.0f);
	_front_wheel.spring().setContactFrictionCoefficient(20.0);
	_front_wheel.spring().calculateSpringConstant();
	_front_wheel.spring().setWheelRadius(0.32f);

	_left_wheel.spring().setChannelMass(883.546f);
    _left_wheel.setContactPoint(Vector3D(-2.5f, 0.6f, 1.45f));

	_left_wheel.spring().setMinEqLen(0.1f, 0.2f, 0.2f);

	_left_wheel.spring().setRestitution(0.1f);
	_left_wheel.spring().setSpringFriction(3500.0f);
	_left_wheel.spring().setSpringMass(30.0f);
	_left_wheel.spring().setContactFrictionCoefficient(10.0);
	_left_wheel.spring().setRestitution(0.1f);
	_left_wheel.spring().calculateSpringConstant();
	_left_wheel.spring().setWheelRadius(0.167f);

	//mTest = getMassChannel().GetMass(VectorF(0.0, 0.6f, 1.43f));

	_middle_wheel.spring().setChannelMass(1884.74f);
    _middle_wheel.setContactPoint(Vector3D(0.0, 0.6f, 1.41f));

	_middle_wheel.spring().setMinEqLen(0.1f, 0.2f, 0.2f);

	_middle_wheel.spring().setRestitution(0.1f);
	_middle_wheel.spring().setSpringFriction(1500.0f * 4);
	_middle_wheel.spring().setSpringMass(300.0f);
	_middle_wheel.spring().setContactFrictionCoefficient(30.0);
	_middle_wheel.spring().setRestitution(0.8f);
	_middle_wheel.spring().calculateSpringConstant();
	_middle_wheel.spring().setWheelRadius(0.3377f);

	_right_wheel.spring().setChannelMass(883.546f);
    _right_wheel.setContactPoint(Vector3D(2.5f, 0.6f, 1.45f));

	_right_wheel.spring().setMinEqLen(0.1, 0.2, 0.2);

	_right_wheel.spring().setRestitution(0.1f);
	_right_wheel.spring().setSpringFriction(1500.0f);
	_right_wheel.spring().setSpringMass(30.0f);
	_right_wheel.spring().setContactFrictionCoefficient(10.0);
	_right_wheel.spring().setRestitution(0.1f);

	_right_wheel.spring().calculateSpringConstant();
	_right_wheel.spring().setWheelRadius(0.167f);

	//////////////////////////////////////////////
	// Rear Body -(done)
	_lower_rear_body.spring().setChannelMass(getMass() / 4);
    _lower_rear_body.setContactPoint(Vector3D(0.0f, 1.27f + 0.3f, 6.0f));
	_lower_rear_body.spring().setMinEqLen(0.1f, 0.2f, 0.2);
	_lower_rear_body.spring().setSpringMass(30.0f);
	_lower_rear_body.spring().setContactFrictionCoefficient(20.0f);
	_lower_rear_body.spring().calculateSpringConstant();

	//////////////////////////////////////////
	float m = getMass() / 20 * 20 / 4;
	_left_wing_horiz.spring().setChannelMass(m);
    _left_wing_horiz.setContactPoint(Vector3D(-4.36, 1.42f, 2.13f));
	_left_wing_horiz.spring().setMinEqLen(0.1f, 0.2f, 0.2);
	_left_wing_horiz.spring().setSpringMass(300.0f);
	_left_wing_horiz.spring().setContactFrictionCoefficient(20.0f);
	_left_wing_horiz.spring().calculateSpringConstant();

	_right_wing_horiz.spring().setChannelMass(m);
    _right_wing_horiz.setContactPoint(Vector3D(4.36, 1.42f, 2.13f));
	_right_wing_horiz.spring().setMinEqLen(0.1f, 0.2f, 0.2);
	_right_wing_horiz.spring().setSpringMass(300.0f);
	_right_wing_horiz.spring().setContactFrictionCoefficient(20.0f);
	_right_wing_horiz.spring().calculateSpringConstant();

	//////////////////////////////////////////
	_left_tail_horiz.spring().setChannelMass(getMass() / 8);
    _left_tail_horiz.setContactPoint(Vector3D(-2.12f, 1.8f, 6.48f));
	_left_tail_horiz.spring().setMinEqLen(0.1f, 0.2f, 0.2);
	_left_tail_horiz.spring().setSpringMass(300.0f);
	_left_tail_horiz.spring().setContactFrictionCoefficient(20.0f);
	_left_tail_horiz.spring().calculateSpringConstant();

	_right_tail_horiz.spring().setChannelMass(getMass() / 8);
    _right_tail_horiz.setContactPoint(Vector3D(2.12f, 1.8f, 6.48f));
	_right_tail_horiz.spring().setMinEqLen(0.1f, 0.2f, 0.2);
	_right_tail_horiz.spring().setSpringMass(300.0f);
	_right_tail_horiz.spring().setContactFrictionCoefficient(20.0f);
	_right_tail_horiz.spring().calculateSpringConstant();

	//////////////////////////////////////////

	_above_nose.spring().setChannelMass(getMass() / 4.0f);
    _above_nose.setContactPoint(Vector3D(0.0f, 3.10f, -3.37f));
	_above_nose.spring().setMinEqLen(0.1f, 0.2f, 0.2);
	_above_nose.spring().setSpringMass(300.0f);
	_above_nose.spring().setContactFrictionCoefficient(20.0f);
	_above_nose.spring().calculateSpringConstant();

	_front_nose.spring().setChannelMass(getMass() / 8);
    _front_nose.setContactPoint(Vector3D(0.0f, 1.75f, -6.4f));
	_front_nose.spring().setMinEqLen(0.1f, 0.2f, 0.2);
	_front_nose.spring().setSpringMass(300.0f);
	_front_nose.spring().setContactFrictionCoefficient(20.0f);
	_front_nose.spring().calculateSpringConstant();

	_rear_body.spring().setChannelMass(getMass() / 8);
    _rear_body.setContactPoint(Vector3D(0.0f, 2.36f, 7.04f));
	_rear_body.spring().setMinEqLen(0.1f, 0.2f, 0.2);
	_rear_body.spring().setSpringMass(300.0f);
	_rear_body.spring().setContactFrictionCoefficient(20.0f);
	_rear_body.spring().calculateSpringConstant();

	_above_vtail.spring().setChannelMass(getMass() / 6.0f);
    _above_vtail.setContactPoint(Vector3D(0.0f, 4.3f, 6.62f));
	_above_vtail.spring().setMinEqLen(0.1f, 0.2f, 0.2);
	_above_vtail.spring().setSpringMass(300);
	_above_vtail.spring().setContactFrictionCoefficient(20.0f);
	_above_vtail.spring().calculateSpringConstant();

    _engineFG.setReactionJets({&_leftWingBleed,&_rightWingBleed,&_frontPitchBleed,&_rearPitchBleed,&_rearYawBleed});

	_engineFG.attachBleeder(&_leftEngineFrontBleed);
	_engineFG.attachBleeder(&_rightEngineFrontBleed);
	_engineFG.attachBleeder(&_leftEngineBackBleed);
	_engineFG.attachBleeder(&_rightEngineBackBleed);


    _leftWingBleed.setContactPoint(Vector3D(-4.34, 1.58, 2.13));
	_leftWingBleed.setFixedDirection(-90, 0, 0);

    _rightWingBleed.setContactPoint(Vector3D(4.34, 1.58, 2.13));
	_rightWingBleed.setFixedDirection(-90, 0, 0);
	
    _frontPitchBleed.setContactPoint(Vector3D(0, 1.51, -5.90));
	_frontPitchBleed.setFixedDirection(-90, 0, 0);
	
    _rearPitchBleed.setContactPoint(Vector3D(0, 2.37, 6.82));
	_rearPitchBleed.setFixedDirection(-90, 0, 0);
	
    _rearYawBleed.setContactPoint(Vector3D(0, 2.37, 6.82));
	_rearYawBleed.setFixedDirection(0, 90, 0);

    _leftEngineFrontBleed.setContactPoint(Vector3D(-1.13, 1.92, -0.91));
	_leftEngineFrontBleed.setDirection(-180, 0, 0);

    _rightEngineFrontBleed.setContactPoint(Vector3D(1.13, 1.92, -0.91));
	_rightEngineFrontBleed.setDirection(-180, 0, 0);

    _leftEngineBackBleed.setContactPoint(Vector3D(-0.91, 1.75, 0.94));
	_leftEngineBackBleed.setDirection(-180, 0, 0);

    _rightEngineBackBleed.setContactPoint(Vector3D(0.91, 1.75, 0.94));
	_rightEngineBackBleed.setDirection(-180, 0, 0);

///////////////////////////////////////// Bleed system sin(THETA)

	setNozzleAngle(90.0f);
    for (auto* nozzle : {&_leftEngineFrontBleed, &_rightEngineFrontBleed, &_leftEngineBackBleed, &_rightEngineBackBleed})
        nozzle->setPitch(-90);

	_leftEngineFrontBleed.setThrustPercentage(0.25f);
	_rightEngineFrontBleed.setThrustPercentage(0.33333f);
	_leftEngineBackBleed.setThrustPercentage(0.5f);
	_rightEngineBackBleed.setThrustPercentage(1.0f);

///////////////////////////////////////// 


	_front_wheel.spring().setDrivingState(SpringModel::DrivingState::NEUTRAL);
#pragma endregion

}

void HarrierJSONRigidBody::setNozzleAngle(float fNozzleAngle)
{
    if (!std::isfinite(fNozzleAngle))
        return;
    fNozzleAngle=std::clamp(fNozzleAngle,minimumNozzleDegrees,maximumNozzleDegrees);
	_leftEngineFrontBleed.setDirection(-fNozzleAngle, 0, 0);
	_rightEngineFrontBleed.setDirection(-fNozzleAngle, 0, 0);
	_leftEngineBackBleed.setDirection(-fNozzleAngle, 0, 0);
	_rightEngineBackBleed.setDirection(-fNozzleAngle, 0, 0);
}

bool HarrierJSONRigidBody::commandLiveNozzleDegrees(float degrees)
{
    if (getState()==STATE::PLAYBACK || !std::isfinite(degrees))
        return false;
    setNozzleAngle(degrees);
    return true;
}

bool HarrierJSONRigidBody::onMouseWheel(int wheelDelta)
{
	//for (size_t i = 0; i < _engines.size(); ++i)
        //_engines[i]->_thrust_percent += wheelDelta;
    _engineFG._thrust_percent += wheelDelta;
	return true;
}

float HarrierJSONRigidBody::getPower(int engine)
{
	//if (engine < 0 || engine >= _engines.size())
	//	return 0.0f;

	//return _engines[engine]->_thrust_percent;
    return _engineFG._thrust_percent;
}

void HarrierJSONRigidBody::setPower(float value)
{
    _engineFG._thrust_percent = value;
}

float HarrierJSONRigidBody::getPowerOutput(int)
{
    return _engineFG.getThrustOutputPercent(getState() == STATE::PLAYBACK);
}

float HarrierJSONRigidBody::flapDegrees() const
{
    return (_left_wing.element(1)->controlSurfaceN(0)->getDeflection()
          + _right_wing.element(1)->controlSurfaceN(0)->getDeflection()) * 0.5f;
}

float HarrierJSONRigidBody::nozzleDegrees(bool playback) const
{
    return -(playback ? _recordedNozzlePitch : _leftEngineFrontBleed.pitch());
}

void HarrierJSONRigidBody::hookAdditionalReplayChannels(FlightRecorder& recorder)
{
    constexpr unsigned int version = 6;
    _engineFG.hookTurbofanRecorder(recorder, version);
    recorder.addOptionalDataRef(_flapDetent, true, version, 2);
    recorder.addOptionalDataRef(_recordedNozzlePitch, false, version);
}

void HarrierJSONRigidBody::airFlapIncr(int increment)
{
    if (getState() != STATE::PLAYBACK)
        _flapDetent = std::clamp(_flapDetent + increment, 0, 2);
}

void HarrierJSONRigidBody::update(double dt)
{
    JSONRigidBody::update(dt);
    _engineFG.setFlightIdle(!_front_wheel.spring().isGroundContact() && !_middle_wheel.spring().isGroundContact());
    _recordedNozzlePitch = _leftEngineFrontBleed.pitch();
    // The simulated gear is fixed down. Retain the existing hydraulic rate and
    // drive both existing flap elements from the selected schedule.
    float target = _flapDetent == 0 ? 5.0f : 25.0f;
    if (_flapDetent == 2)
    {
        const auto relative = relativeAirflow(_engineFG.getWeather(), cg());
        const double ias = AirProperties::Airspeed(relative.Magnitude() / 0.514444, Height(), 0);
        if (ias < 165)
            target += 37 * std::clamp((nozzleDegrees() - 25) / 25, 0.0f, 1.0f);
    }
    hydraulics().setDeflection(_left_wing.element(1)->controlSurfaceN(0), target);
    hydraulics().setDeflection(_right_wing.element(1)->controlSurfaceN(0), target);
}

void HarrierJSONRigidBody::reset()
{
    setReactionPilotInput({},false);
    _engineFG.resetHover();
    JSONRigidBody::reset();
    _flapDetent = 0;
    for (auto* wing : {&_left_wing, &_right_wing})
    {
        auto* flap = wing->element(1)->controlSurfaceN(0);
        flap->setDeflection(5);
        hydraulics().setDeflection(flap, 5);
    }
}

HarrierHover::Ground HarrierJSONRigidBody::hoverGroundState()
{
    HarrierHover::Ground ground;
    auto* world=_engineFG.getWorld();
    ground.valid=world!=nullptr;
    ground.clearance=1.e9;
    AeroWheelSpringForceGenerator* wheels[]{&_front_wheel,&_middle_wheel,&_left_wheel,&_right_wheel};
    for (std::size_t i=0;i<std::size(wheels);++i)
    {
        auto& wheel=*wheels[i];
        auto& spring=wheel.spring();
        const bool calibrated=spring.usesAircraftWheelContact();
        const auto patch=calibrated?spring.aircraftUnloadedPoint(wheel.getContactPoint()):
                                    spring.separatorPosition(wheel.getContactPoint());
        const double load=calibrated?spring.aircraftContact().normal:spring.springForce();
        if (spring.isGroundContact() && std::isfinite(load) && load>50.)
        {
            ground.loads[i]=load;
            ++ground.contacts;
        }
        HeightData surface;
        if (!world || !world->getHeightFromPosition(toNonLocalTranslateFrame(patch),surface) ||
            !std::isfinite(surface.Height()) || surface.Velocity().Magnitude()>.2 ||
            (QVRotate(surface.qNormal().toDouble(),Vector3D(0,1,0))).y<.99)
        {
            ground.valid=false;
            continue;
        }
        ground.clearance=std::min(ground.clearance,double(surface.Height())+
                                  (calibrated?AircraftWheel::legacyHeightBias:0.));
    }
    if (!ground.valid)
        ground.clearance=0;
    return ground;
}

bool HarrierJSONRigidBody::initialiseForwardApproach(const GPSLocation& position, double heading, double flightPathDeg)
{
    // Engineering seed for the existing conventional flight model. The
    // Harrier has no isolated approach trim adapter.
    constexpr double iasKnots = 145.0;
    constexpr double approachAoA = 7.0;
    constexpr float approachFlap = 25.0f;
    constexpr float throttlePercent = 25.0f;
    const double tas = AirProperties::TAS(iasKnots, position._height, 0) * 0.514444;
    HeightData ground;
    auto* world = _custom_fg.getWorld();
    if (getState() != STATE::NORMAL || !std::isfinite(heading) ||
        !std::isfinite(flightPathDeg) || flightPathDeg >= 0 || flightPathDeg < -8 || !std::isfinite(tas) || tas <= 0 ||
        !world || !world->getHeightFromPosition(position, ground) || !(ground.Height() > 30.0))
        return false;

    reset();
    setWorldFrame();
    setForce({});
    setTorque({});
    setPosition(position);
    const auto wind = world->getWeather()->windVelocityWorld(position.position());
    heading = Atmosphere::crabHeading(position, heading, tas*std::cos(DegreesToRadians(flightPathDeg)), wind);
    const auto yaw = MathSupport<double>::MakeQHeading(heading);
    setOrientation(position.makeQOrientation() * yaw * MathSupport<double>::MakeQ(approachAoA + flightPathDeg, 0, 0));
    const double gamma = DegreesToRadians(flightPathDeg);
    const auto airVelocity = QVRotate(yaw, Vector3D(0, tas * std::sin(gamma), -tas * std::cos(gamma)));
    setVelocity(QVRotate(getQGps(), airVelocity) + wind);
    setAngularVelocity(0, 0, 0);
    GSRigidBody::update(0.0);

    const auto setSurface = [this](AeroControlSurface* surface, float angle) {
        hydraulics().setDeflection(surface, angle);
        if (surface->getDeflection() != angle)
            surface->setDeflection(angle);
    };
    _flapDetent = 1;
    for (auto* wing : {&_left_wing, &_right_wing})
    {
        setSurface(wing->element(0)->controlSurfaceN(0), 0);
        setSurface(wing->element(1)->controlSurfaceN(0), approachFlap);
    }
    for (auto* tail : {&_left_tail_wing, &_right_tail_wing})
    {
        setSurface(tail->controlSurface0(), 0);
        setSurface(tail->element(0)->controlSurfaceN(0), 0);
    }
    setSurface(_vertical_tail.element(0)->controlSurfaceN(0), 0);
    setNozzleAngle(0);
    for (auto* nozzle : {&_leftEngineFrontBleed, &_rightEngineFrontBleed, &_leftEngineBackBleed, &_rightEngineBackBleed})
        nozzle->setPitch(0);
    _recordedNozzlePitch = 0;
    setPower(throttlePercent);
    _engineFG.initialiseFlightSpools(*this);
    onForceGeneratorCheckActive();
    return true;
}

bool HarrierJSONRigidBody::onSyncKeyPress()
{
    for( int i=0 ; i <10; ++i)
        if(simulatorKeyDown(static_cast<Qt::Key>(Qt::Key_0 + i)))
        {
            setNozzleAngle(i*10.0f);
            return true;
        }

    return false;
}

Vector3D HarrierJSONRigidBody::transitionSurfaces(bool actual)
{
    const auto angle=[&](AeroControlSurface* surface) -> double {
        return actual?surface->getDeflection():hydraulics().getDeflection(surface);
    };
    return {angle(_left_tail_wing.controlSurface0()),angle(_vertical_tail.element(0)->controlSurfaceN(0)),
            (angle(_left_wing.element(0)->controlSurfaceN(0))-angle(_right_wing.element(0)->controlSurfaceN(0)))*.5};
}

void HarrierJSONRigidBody::commandTransitionSurfaces(const Vector3D& command)
{
    hydraulics().setDeflection(_left_tail_wing.controlSurface0(),float(command.x),0);
    hydraulics().setDeflection(_right_tail_wing.controlSurface0(),float(command.x),0);
    hydraulics().setDeflection(_vertical_tail.element(0)->controlSurfaceN(0),float(command.y),0);
    hydraulics().setDeflection(_left_wing.element(0)->controlSurfaceN(0),float(command.z),0);
    hydraulics().setDeflection(_right_wing.element(0)->controlSurfaceN(0),float(-command.z),0);
}

bool HarrierJSONRigidBody::transitionLoadedWheels()
{
    for (auto* wheel:{&_front_wheel,&_left_wheel,&_middle_wheel,&_right_wheel})
    {
        auto& spring=wheel->spring();
        const double load=spring.usesAircraftWheelContact()?spring.aircraftContact().normal:spring.springForce();
        if (spring.isGroundContact() && std::isfinite(load) && load>50.)
            return true;
    }
    return false;
}

void HarrierJSONRigidBody::setReactionPilotInput(const Vector3F& pilot,bool enabled)
{
    const bool playback=getState()==STATE::PLAYBACK;
    if (playback)
        _engineFG.clearAssistanceForReplay();
    else
    {
        if (enabled && _engineFG.transitionNeedsInput())
            _engineFG.setTransitionManualSurfaces(transitionSurfaces(false));
        _engineFG.setReactionInput(pilot,enabled);
    }
    if (!enabled || playback)
        for (auto* jet:{&_leftWingBleed,&_rightWingBleed,&_frontPitchBleed,&_rearPitchBleed,&_rearYawBleed})
            jet->setDw({});
}

bool HarrierJSONRigidBody::onAsyncKeyPress(IScreenMouseInfo* scrn, float dt)
{
    IJoystick *joy = _custom_fg.getJoystick();
    const bool joystickAvailable=joy && joy->isAvailable();
    if (_reactionJoystick!=joystickAvailable)
        _engineFG.resetAssistance();
    _reactionJoystick=joystickAvailable;
    Vector3F reactionPilot;
    bool reactionInput=false;

    double max_decel = 6.0f;
    double max_accel = 6.0f;
    max_decel = 12.0f;

    if( joystickAvailable )
    {
            float fAileron(0.0f);
            float fPitch(0.0f);
            float fYaw(0.0f);
            float fThrust(0.0f);
            fAileron = joy->joyGetZ();
            fPitch = joy->joyGetR();
            fYaw = joy->joyGetX();
            fThrust = std::fabs(joy->joyGetY()) > 0.2f ? joy->joyGetY() : 0.0f;
            _engineFG._thrust_percent -= fThrust;

            fThrust = _engineFG._thrust_percent;

            float fSpeedFactor = 1.0f - std::min(1.0,fabs(relativeAirflow(_engineFG.getWeather(),cg()).z/50.0f));

            _front_wheel.spring().setSteeringAngle(fYaw * 20.0f);
            hydraulics().setDeflection(_vertical_tail.element(0)->controlSurfaceN(0), fYaw * 15.0f *fSpeedFactor );
            _engineFG._thrust_percent = fThrust;

            hydraulics().setDeflection( _left_wing.element(0)->controlSurfaceN(0), fAileron * 5.0f );
            hydraulics().setDeflection( _right_wing.element(0)->controlSurfaceN(0), -fAileron * 5.0f );


//            float lV = hydraulics().getDeflection(_left_tail_wing.controlSurface0());
//            float rV = hydraulics().getDeflection(_right_tail_wing.controlSurface0());

//            lV -= dt * 20 * fPitch;
//            rV -= dt * 20 * fPitch;

//            if( lV < -25) lV = -25;
//            if( lV > 25) lV = 25;

//            if( rV < -25) rV = -25;
//            if( rV > 25) rV = 25;


            //hydraulics().setDeflection( _left_tail_wing.controlSurface0(),lV );
            //hydraulics().setDeflection( _right_tail_wing.controlSurface0(),rV );

            hydraulics().setDeflection( _left_tail_wing.controlSurface0(), -fPitch * 20.0f );
            hydraulics().setDeflection( _right_tail_wing.controlSurface0(), -fPitch * 20.0f );

        reactionPilot={fPitch,fYaw,fAileron};
        reactionInput=true;

        //if( _right_engine._thrust_percent > 100 ) _right_engine._thrust_percent  = 100;
        //if( _right_engine._thrust_percent < 0 ) _right_engine._thrust_percent = 0;

        //_left_engine._thrust_percent = _right_engine._thrust_percent;

        const int buttons = joy->buttonFlagPressed();

        //128(down) - 32 (up)
        if( buttons & 8 || buttons & 4 )
        {
            float diff = (buttons&4? 1 : -1) * 0.5f;
            float MAX_DEFL = 15;
            float deflection_l = _left_tail_wing.controlSurface0()->getDeflection();
            if( deflection_l < -MAX_DEFL )	deflection_l = -MAX_DEFL;
            if( deflection_l > MAX_DEFL )	deflection_l = MAX_DEFL;
            hydraulics().setDeflection(_left_tail_wing.controlSurface0(), deflection_l+diff );

            float deflection_r = _right_tail_wing.controlSurface0()->getDeflection();
            if( deflection_r < -MAX_DEFL )	deflection_r = -MAX_DEFL;
            if( deflection_r > MAX_DEFL )	deflection_r  = MAX_DEFL;
            hydraulics().setDeflection( _right_tail_wing.controlSurface0(), deflection_r+diff );
        }

        if( buttons & 2 ) //Regular Braking.
        {
            if( _front_wheel.spring().getWheelSpeed()  > 0 )
                _front_wheel.spring().incrWheelSpeed( - std::min( max_decel * dt, _front_wheel.spring().getWheelSpeed() ));
            else
                _front_wheel.spring().incrWheelSpeed(std::min( max_decel * dt, (-_front_wheel.spring().getWheelSpeed()) ));

            if( _left_wheel.spring().getWheelSpeed()  > 0 )
                _left_wheel.spring().incrWheelSpeed( - std::min( max_decel * dt, _left_wheel.spring().getWheelSpeed() ));
            else
                _left_wheel.spring().incrWheelSpeed( std::min( max_decel * dt, (-_left_wheel.spring().getWheelSpeed()) ));

            if( _right_wheel.spring().getWheelSpeed()  > 0 )
                _right_wheel.spring().incrWheelSpeed(- std::min( max_decel * dt, _right_wheel.spring().getWheelSpeed() ));
            else
                _right_wheel.spring().incrWheelSpeed( std::min( max_decel * dt, (-_right_wheel.spring().getWheelSpeed()) ));
        }
    }

    if( simulatorKeyDown(Qt::Key_3) )
    {
        if( !simulatorKeyDown(Qt::Key_Control) )
        {
            float deflection_l = _left_tail_wing.element(0)->controlSurfaceN(0)->getDeflection();
            deflection_l -= dt * 30;
            if( deflection_l < -25 )
                deflection_l = -25;
            _left_tail_wing.element(0)->controlSurfaceN(0)->setDeflection( deflection_l);

            float deflection_r = _right_tail_wing.element(0)->controlSurfaceN(0)->getDeflection();
            deflection_r -= dt * 30;
            if( deflection_r < -25 )
                deflection_r = -25;
            _right_tail_wing.element(0)->controlSurfaceN(0)->setDeflection( deflection_r);
        }
        else
        {
            float MAX_DEFL = 10;
            float deflection_l = _left_tail_wing.controlSurface0()->getDeflection();
            deflection_l -= dt * 30;
            if( deflection_l < -MAX_DEFL )
                deflection_l = -MAX_DEFL;
            _left_tail_wing.controlSurface0()->setDeflection( deflection_l);

            float deflection_r = _right_tail_wing.controlSurface0()->getDeflection();
            deflection_r -= dt * 30;
            if( deflection_r < -MAX_DEFL )
                deflection_r = -MAX_DEFL;
            _right_tail_wing.controlSurface0()->setDeflection( deflection_r);
        }
    }

    if( simulatorKeyDown(Qt::Key_4) )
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
            float MAX_DEFL = 10;
            float deflection_l = _left_tail_wing.controlSurface0()->getDeflection();
            deflection_l += dt * 30;
            if( deflection_l > MAX_DEFL )
                deflection_l = MAX_DEFL;
            _left_tail_wing.controlSurface0()->setDeflection( deflection_l);

            float deflection_r = _right_tail_wing.controlSurface0()->getDeflection();
            deflection_r += dt * 30;
            if( deflection_r > MAX_DEFL )
                deflection_r = MAX_DEFL;
            _right_tail_wing.controlSurface0()->setDeflection( deflection_r);
        }
    }

    if( _front_wheel.spring().getSteeringAngle() < -75 )	_front_wheel.spring().setSteeringAngle( -75);
    if( _front_wheel.spring().getSteeringAngle() > 75 )	_front_wheel.spring().setSteeringAngle(75);

    if( simulatorKeyDown(Qt::Key_B) )
    {
        if( simulatorKeyDown(Qt::Key_Shift) )
        {
            _front_wheel.spring().setDrivingState( SpringModel::DrivingState::BRAKE );
            _left_wheel.spring().setDrivingState( SpringModel::DrivingState::BRAKE );
            _right_wheel.spring().setDrivingState( SpringModel::DrivingState::BRAKE );
            _middle_wheel.spring().setDrivingState( SpringModel::DrivingState::BRAKE );
        }
        else
        {
            _front_wheel.spring().setDrivingState( SpringModel::DrivingState::NEUTRAL );
            _left_wheel.spring().setDrivingState( SpringModel::DrivingState::NEUTRAL );
            _right_wheel.spring().setDrivingState( SpringModel::DrivingState::NEUTRAL );
            _middle_wheel.spring().setDrivingState( SpringModel::DrivingState::NEUTRAL );

            if (_front_wheel.spring().getWheelSpeed()  > 0)
                _front_wheel.spring().incrWheelSpeed( -std::min(max_decel * dt, _front_wheel.spring().getWheelSpeed()));
            else
                _front_wheel.spring().incrWheelSpeed( std::min(max_decel * dt, (-_front_wheel.spring().getWheelSpeed())));

            if (_middle_wheel.spring().getWheelSpeed()  > 0)
                _middle_wheel.spring().incrWheelSpeed( - std::min(max_decel * dt, _middle_wheel.spring().getWheelSpeed()));
            else
                _middle_wheel.spring().incrWheelSpeed( std::min(max_decel * dt, (-_middle_wheel.spring().getWheelSpeed())));

            if( _left_wheel.spring().getWheelSpeed()  > 0 )
                _left_wheel.spring().incrWheelSpeed( - std::min( max_decel * dt, _left_wheel.spring().getWheelSpeed() ));
            else
                _left_wheel.spring().incrWheelSpeed(std::min( max_decel * dt, (-_left_wheel.spring().getWheelSpeed()) ));

            if( _right_wheel.spring().getWheelSpeed()  > 0 )
                _right_wheel.spring().incrWheelSpeed(- std::min( max_decel * dt, _right_wheel.spring().getWheelSpeed() ));
            else
                _right_wheel.spring().incrWheelSpeed(std::min( max_decel * dt, (-_right_wheel.spring().getWheelSpeed()) ));
        }
    }

    _engineFG._thrust_percent = std::min(std::max(0.0f,_engineFG._thrust_percent),100.0f);

    if( isUsingMouse() )
    {
        const auto& input = scrn->mouseFlightInput();
        const float roll = static_cast<float>(input.processed.roll * mouseAileronLimit);
        const float pitch = static_cast<float>(input.processed.pitch * 15.0f);
        hydraulics().setDeflection(_left_wing.element(0)->controlSurfaceN(0), roll, 0.0f);
        hydraulics().setDeflection(_right_wing.element(0)->controlSurfaceN(0), -roll, 0.0f);
        hydraulics().setDeflection(_left_tail_wing.controlSurface0(), pitch, 0.0f);
        hydraulics().setDeflection(_right_tail_wing.controlSurface0(), pitch, 0.0f);

        // Retain the aircraft's existing mouse steering and rudder mapping.
        int x, y, width, height;
        scrn->GetMousePos(x, y);
        scrn->GetScreenDims(width, height);
        const float steering = input.suppressed ? 0.0f : (x - width / 2) / 10.0f;

        const float aeroFrac = std::min(pow(velocity().Magnitude() - 55, 2) / (55.0f * 55), 1.0);
        _front_wheel.spring().setSteeringAngle(steering * aeroFrac);
        hydraulics().setDeflection(_vertical_tail.element(0)->controlSurfaceN(0),
            std::clamp(steering, -25.0f, 25.0f) * aeroFrac);
        reactionPilot={float(-input.processed.pitch),std::clamp(steering/25.0f,-1.0f,1.0f),float(input.processed.roll)};
        reactionInput=!input.suppressed;
    }
    setReactionPilotInput(reactionPilot,reactionInput);

    return true;
}

void HarrierJSONRigidBody::clearMouseFlightCommands()
{
    setReactionPilotInput({},false);
    _front_wheel.spring().setSteeringAngle(0.0f);
    hydraulics().setDeflection(_left_wing.element(0)->controlSurfaceN(0), 0.0f, 0.0f);
    hydraulics().setDeflection(_right_wing.element(0)->controlSurfaceN(0), 0.0f, 0.0f);
    hydraulics().setDeflection(_left_tail_wing.controlSurface0(), 0.0f, 0.0f);
    hydraulics().setDeflection(_right_tail_wing.controlSurface0(), 0.0f, 0.0f);
    hydraulics().setDeflection(_vertical_tail.element(0)->controlSurfaceN(0), 0.0f, 0.0f);
}

void HarrierJSONRigidBody::readRollPitchCommands(float& roll, float& pitch)
{
    roll = hydraulics().getDeflection(_left_wing.element(0)->controlSurfaceN(0));
    pitch = hydraulics().getDeflection(_left_tail_wing.controlSurface0());
}

std::optional<FlightControlDeflections> HarrierJSONRigidBody::flightControlDeflections()
{
    float roll, pitch;
    readRollPitchCommands(roll, pitch);
    auto* rightAileron = _right_wing.element(0)->controlSurfaceN(0);
    return FlightControlDeflections{{roll, pitch},
        {_left_wing.element(0)->controlSurfaceN(0)->getDeflection(), _left_tail_wing.controlSurface0()->getDeflection()},
        hydraulics().getDeflection(rightAileron), rightAileron->getDeflection(),
        mouseAileronLimit, mouseAileronLimit};
}

void HarrierJSONRigidBody::updateCameraView()
{
    JSONRigidBody::updateCameraView();

    switch((ViewPosition)getCameraProvider()->curViewIdx())
    {
    case CockpitForwards :
        getCameraProvider()->getCameraView()->setPosition(toNonLocalTranslateFrame(Vector3D(0, 2.67,-4.38)));
        break;
    case PassengerLeftMiddle :
        break;
    case RightGearWheel :
        break;
    }
}

void HarrierJSONRigidBody::addForceGenerators()
{
    std::string path = getPath();

	if( !_wingAoaData.loadTabulated( path + "main root.afl" ) )
        std::cout << "Failed to load WingData : Aerofoil Loading";

	if( !_rudderAoaData.loadTabulated( path + "vert.afl" ) )
        std::cout << "Failed to load vert.afl : Aerofoil Loading";

	if( !_elevatorAoaData.loadTabulated( path + "horiz root.afl" ) )
        std::cout << "Failed to load horiz root.afl : Aerofoil Loading";

    for (auto* surface : {&_left_wing, &_right_wing, &_left_tail_wing, &_right_tail_wing, &_vertical_tail})
        surface->useDissipativeProfileDrag();

	addForceGenerator( "gravityFG", &_gravityFG, 15 );

	for (size_t i = 0; i < _engines.size(); ++i)
	{
		std::stringstream ss;
		ss << "engine_" << i;
		addForceGenerator(ss.str(), &*_engines[i]);
	}

	addForceGenerator( "vertical_tail", &_vertical_tail, 15 );

	addForceGenerator( "left_wing", &_left_wing, 15 );
	addForceGenerator( "right_wing", &_right_wing, 15 );

	addForceGenerator( "left_tail_wing", &_left_tail_wing, 15 );
	addForceGenerator( "right_tail_wing", &_right_tail_wing, 15 );

    _engineFG.setContactPoint(Vector3D(0, 1.71f, 0.4236f));

	addForceGenerator("leftWingBleed", &_leftWingBleed, 15);
	addForceGenerator("rightWingBleed", &_rightWingBleed, 15);
	addForceGenerator("frontPitchBleed", &_frontPitchBleed, 15);
	addForceGenerator("rearPitchBleed", &_rearPitchBleed, 15);
	addForceGenerator("rearYawBleed", &_rearYawBleed, 15);

	addForceGenerator("leftEngineFrontBleed", &_leftEngineFrontBleed, 15);
	addForceGenerator("rightEngineFrontBleed", &_rightEngineFrontBleed, 15);
	addForceGenerator("leftEngineBackBleed", &_leftEngineBackBleed, 15);
	addForceGenerator("rightEngineBackBleed", &_rightEngineBackBleed, 15);

	addForceGenerator("engine", &_engineFG, 15);

	int fps = 150;

	addForceGenerator( "custom_fg", &_custom_fg );
    //addForceGenerator( "windtunnel_fg", &_windTunnel);

	/*addForceGenerator( "left_engine_under_pod", &_left_engine_under_pod, fps );
	addForceGenerator( "right_engine_under_pod", &_right_engine_under_pod, fps );*/

	addForceGenerator( "left_wing_horiz", &_left_wing_horiz,fps );
	addForceGenerator( "right_wing_horiz", &_right_wing_horiz,fps );

	addForceGenerator( "left_tail_horiz", &_left_tail_horiz,fps );
	addForceGenerator( "right_tail_horiz", &_right_tail_horiz,fps );

	addForceGenerator( "above_nose", &_above_nose,fps);
	addForceGenerator( "front_nose", &_front_nose,fps);
	addForceGenerator( "rear_body", &_rear_body,fps);
	addForceGenerator( "above_vtail", &_above_vtail,fps);
	addForceGenerator( "lower_rear_body", &_lower_rear_body, fps );

	addForceGenerator("front_wheel", &_front_wheel, fps);
	addForceGenerator("left_wheel", &_left_wheel, fps);
	addForceGenerator("middle_wheel", &_middle_wheel, fps);
	addForceGenerator("right_wheel", &_right_wheel, fps);

	//MOJ_JEB
	//WheelConstrainedSpring<0,HarrierJSONRigidBody>::Attach( this, fps);

	JSONRigidBodyBuilder body(this);

	try
	{
        body.build(path + "setup.json");
        for (auto* wing : {&_left_wing,&_right_wing})
            configureHarrierSurface(*wing,true,false);
        for (auto* tail : {&_left_tail_wing,&_right_tail_wing})
            configureHarrierSurface(*tail,false,false);
        configureHarrierSurface(_vertical_tail,false,true);
        connectHarrierTailWake(_left_wing,_left_tail_wing);
        connectHarrierTailWake(_right_wing,_right_tail_wing);

		float fResponseRate = 160.0f;
		hydraulics().setResponseRate( _vertical_tail.element(0)->controlSurfaceN(0), fResponseRate );

		hydraulics().setResponseRate( _left_wing.element(0)->controlSurfaceN(0), fResponseRate);
		hydraulics().setResponseRate( _left_wing.element(1)->controlSurfaceN(0), 5 );

		hydraulics().setResponseRate( _right_wing.element(0)->controlSurfaceN(0), fResponseRate );
		hydraulics().setResponseRate( _right_wing.element(1)->controlSurfaceN(0), 5 );

		hydraulics().setResponseRate( _left_tail_wing.controlSurface0(), fResponseRate);
		//hydraulics().setResponseRate( _left_tail_wing.element(0)->controlSurfaceN(0), fResponseRate );

		hydraulics().setResponseRate( _right_tail_wing.controlSurface0(), fResponseRate);
		//hydraulics().setResponseRate( _right_tail_wing.element(0)->controlSurfaceN(0), fResponseRate );

	}
	catch( const std::string& str )
	{
        std::cout << str << " : JSON config parse failed";
	}
}


ForceGroup HarrierJSONRigidBody::aerodynamicGroup(const GSForceGenerator& generator) const
{
    if (&generator==&_left_wing) return ForceGroup::LeftWing;
    if (&generator==&_right_wing) return ForceGroup::RightWing;
    if (&generator==&_left_tail_wing) return ForceGroup::LeftTail;
    if (&generator==&_right_tail_wing) return ForceGroup::RightTail;
    if (&generator==&_vertical_tail) return ForceGroup::Fin;
    if (&generator==&_engineFG) return ForceGroup::LeftEngine;
    return JSONRigidBody::aerodynamicGroup(generator);
}
