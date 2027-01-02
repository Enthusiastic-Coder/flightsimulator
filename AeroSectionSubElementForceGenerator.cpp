#include "stdafx.h"
#include "HarrierProfileDrag.h"
#include "HarrierConventionalAerodynamics.h"
#include <limits>
#include "GSRigidBody.h"
#include "AeroControlSurfaceBoundary.h"
#include "AeroSectionElementForceGenerator.h"
#include "AeroForceGenerator.h"
#include "AeroControlSurface.h"
#include "AeroSectionForceGenerator.h"
#include "AeroSectionSubElementForceGenerator.h"
#include "AirProperties.h"
#include "AerodynamicDiagnostics.h"
#include "OpenGLRenderer.h"

AeroSectionSubElementForceGenerator::AeroSectionSubElementForceGenerator(AeroSectionElementForceGenerator *parent) :
	_parent(parent),
	_clAdjustRatio(1.0)
{}

AeroSectionElementForceGenerator * AeroSectionSubElementForceGenerator::parent()
{
	return _parent;
}

void AeroSectionSubElementForceGenerator::addControlSurfaceReference(AeroControlSurface *pControlSurfaceRef)
{
	float u[4] = {}, v[4] = {};

	Vector3F dMlow = pControlSurfaceRef->getBoundary(1) - pControlSurfaceRef->getBoundary(0);
	Vector3F dMhigh = pControlSurfaceRef->getBoundary(2) - pControlSurfaceRef->getBoundary(3);

	for( size_t i=0; i < 4; i++ )
	{
		pControlSurfaceRef->calcFractionT( getBoundary(i), &u[i], &v[i] );
		
		if( u[i] < 0.0f ) 
			u[i] = 0.0f;

		if( u[i] > 1.0f ) 
			u[i] = 1.0f;

		Vector3F p;

		if( i < 2 )
			p = pControlSurfaceRef->getBoundary(0) + (u[i] * dMlow.Magnitude()) * dMlow.Unit();
		else
			p = pControlSurfaceRef->getBoundary(3) + (u[i] * dMhigh.Magnitude()) * dMhigh.Unit();

		calcFractionT( p, &u[i], &v[i] );
		v[i] *= 0.99;
	}

	u[0] = 0.01f;
	u[1] = 0.99f;
	u[2] = 0.99f;
	u[3] = 0.01f;

	float back1 = (calcRealT( 0, v[0] ) - calcRealT( 0, v[3] )).Magnitude();
	float back2 = (calcRealT( 1, v[1] ) - calcRealT( 1, v[2] )).Magnitude();
	float back = (back1 + back2 ) / 2.0f;

	float front1 = (calcRealT( 0, v[3] ) - calcRealT( 0, 1 )).Magnitude();
	float front2 = (calcRealT( 1, v[2] ) - calcRealT( 1, 1 )).Magnitude();
	float front = (front1 + front2) / 2.0;

	//calculate front back
	auto* pControlSurfaceBoundary = new AeroControlSurfaceBoundary(this, pControlSurfaceRef);
	pControlSurfaceBoundary->setBack( back );
	pControlSurfaceBoundary->setFront( front );
	pControlSurfaceBoundary->setBoundaryFromParentT( u, v );

    _controlSurfaceBoundaries.push_back( pControlSurfaceBoundary );
}

bool AeroSectionSubElementForceGenerator::transferControlSurface(AeroControlSurface& source,AeroControlSurface& destination)
{
    for (auto* boundary:_controlSurfaceBoundaries)
        if (boundary->transfer(source,destination))
            return true;
    return false;
}

AirbusSpoilers::Increment AeroSectionSubElementForceGenerator::spoilerIncrement(const SpoilerBinding& b,double baseCl) const
{
    return AirbusSpoilers::evaluate(*b.model,-b.surface->getDeflection(),baseCl,b.spanFraction,b.chordFraction,b.chordStation);
}

void AeroSectionSubElementForceGenerator::onApplyForce( Particle *p, double dt ) 
{
	GSRigidBody *pBody = static_cast<GSRigidBody *>(p);

	auto* surface = parent()->parent()->parent();
    Vector3D normal = getNormal().toDouble();
    if (surface->incidenceStudyDeg != 0)
    {
        const double a = surface->incidenceStudyDeg * (3.141592653589793 / 180.);
        normal = {normal.x,normal.y*std::cos(a)-normal.z*std::sin(a),
                  normal.y*std::sin(a)+normal.z*std::cos(a)};
    }
    const double dArea = getArea();
    if (!(dArea > 0 && normal * normal > 0))
    {
        _downWash = {};
        _additionalDownwash = {};
        return;
    }

	Vector3D velocityTotalLocal = pBody->relativeAirflow(getWeather(), getContactPoint());

    auto* wing = parent()->parent()->parent();
    // Wing wake is actual air motion in body axes, so subtract it from the
    // surface velocity. The local angular-velocity term remains in that velocity.
    auto* capture=pBody->aerodynamicCapture();
    const bool collectFlow=capture && capture->collectFlow;
    Vector3D downwash, slipstream;
    const auto wake = wing->inducedAirflow(getContactPoint(),collectFlow ? &downwash : nullptr,
                                          collectFlow ? &slipstream : nullptr);
    velocityTotalLocal -= wake;

	Vector3D velUnit = velocityTotalLocal.Unit();
	Vector3D dragUnit = -velUnit;

    const double trueSpeed = velocityTotalLocal.Magnitude();
    // Control deflection can move the normal away from the original chord
    // direction. Project the chord onto the deflected section plane first.
    const auto& referenceChord = getNormalFlow();
    const auto chordwise = (referenceChord - normal * (referenceChord * normal)).Unit();
    const double normalSpeed = velocityTotalLocal * normal;
    const double chordwiseSpeed = velocityTotalLocal * chordwise;
    const double fWingSpeedVelocity2 = normalSpeed * normalSpeed + chordwiseSpeed * chordwiseSpeed;

	double dAspectRatio = parent()->parent()->parent()->getAspectRatio();
	double dEfficiency = parent()->parent()->getEfficiency();

	double tmp = normal * dragUnit;
	
    tmp = std::max( std::min( tmp, 1.0 ), -1.0 );

    const bool harrier=wing->hasHarrierConventionalAerodynamics();
    const double fAoa=harrier ? HarrierConventionalAerodynamics::incidence(chordwiseSpeed,normalSpeed)
                              : RadiansToDegrees(asin(tmp));

	double cl(0.0), cd(0.0), cm(0.0);
    wing->lookupSection(fAoa, cl, cd, cm);

    const AeroForceGenerator::SectionCoefficients cleanSource{cl * _clAdjustRatio, cd * _clAdjustRatio, cm};
    const bool hasPanelPolar = wing->hasPanelPolarCorrection();
    if (hasPanelPolar)
        wing->correctPanelPolar(fAoa, *this, cl, cd, cm);

	cl *= _clAdjustRatio; //Flap Control surfaces will adjust Cl.
	cd *= _clAdjustRatio;

    const AeroForceGenerator::SectionCoefficients sectionSource{cl, cd, cm};
	double spdOfSound = AirProperties::SpeedOfSound(pBody->Height(), 0 );
    double fVelSpdSoundRatio = std::min(1.0,trueSpeed/spdOfSound);
	double spdOfSoundFactor = sqrt(1 - pow(fVelSpdSoundRatio, 2 ));
    const double sectionScale = M_PI * dAspectRatio * dEfficiency;
    const double factor = sectionScale * ((cl > 0) ? 1 : -1);
    const bool dissipativeDrag = wing->hasDissipativeProfileDrag();
    if (!harrier)
    {
        if (fabs(spdOfSoundFactor) > std::numeric_limits<double>::epsilon())
        {
            cl = cl / (1.0 + cl / factor) / spdOfSoundFactor;
            if (!dissipativeDrag)
                cd = cd / (1.0 + cd / factor) / spdOfSoundFactor;
            cm = cm / (1.0 + cm / factor) / spdOfSoundFactor;
        }
        else
        {
            cl = cm = 0.0;
            if (!dissipativeDrag)
                cd = 0.0;
        }
        if (dissipativeDrag)
            cd = HarrierProfileDrag::coefficient(cd, sectionScale, fVelSpdSoundRatio);
    }

    double wakeReferenceCl=std::numeric_limits<double>::quiet_NaN();
    wing->correctSectionFlow(*this, fAoa, fVelSpdSoundRatio, sectionSource, cleanSource, cl, cd, cm,wakeReferenceCl);

    const double dynamicPressure = 0.5 * AirProperties::Density(pBody->Height()) * fWingSpeedVelocity2;
    const double fDynamicPressureArea = dynamicPressure * dArea;
    const double unspoiledCl=cl;
    AirbusSpoilers::Increment spoiler;
    for (const auto& binding : _spoilers)
    {
        const auto increment=spoilerIncrement(binding,unspoiledCl);
        spoiler.liftLoss+=increment.liftLoss;
        spoiler.profileCd+=increment.profileCd;
    }
    if (spoiler.liftLoss>0)
        cl=std::max(0.0,cl-spoiler.liftLoss);
    if (spoiler.profileCd>0)
        cd+=spoiler.profileCd;

	double fForce = fDynamicPressureArea * cl ;

	const double profileDrag = fDynamicPressureArea * cd;
    const double circulation=harrier ? cl*HarrierConventionalAerodynamics::circulationWeight(fAoa) : cl;
    double inducedDrag = fDynamicPressureArea * circulation*circulation / (M_PI * dAspectRatio * dEfficiency);
    if (const double fraction=wing->groundEffect().surface.reduction; fraction>0.)
    {
        const double removed=inducedDrag*fraction;
        inducedDrag-=removed;
        wing->addGroundEffectLoad(removed,getContactPoint()-pBody->cg(),-removed*dragUnit);
    }
    double controlDrag = 0;
    for (const auto* boundary : _controlSurfaceBoundaries)
        controlDrag += boundary->incrementalDrag(dynamicPressure);

	Vector3D liftNormal = (dragUnit ^ normal) ^ dragUnit;

	pBody->setBodyFrame();
    auto aerodynamicForce = fForce * liftNormal + (profileDrag + inducedDrag + controlDrag) * dragUnit;
    applyForce(p, aerodynamicForce);

    // Positive Cm turns the leading edge toward the section normal. With
    // forward -Z and upward +Y this is +X (nose-up) on a horizontal section.
    // q*S*c*Cm is a body-frame couple, independent of the force arm or CG.
    const auto momentAxis = (chordwise ^ normal).Unit();
    const auto intrinsic = fDynamicPressureArea * getChord() * cm * momentAxis;
    pBody->setTorque(pBody->getTorque() + intrinsic);
    if (capture)
    {
        capture->addPanel(*pBody, getContactPoint(), intrinsic, wake, dArea, fAoa,
                          aerodynamicForce * liftNormal.Unit(), aerodynamicForce * dragUnit,
                          dArea * std::abs(normal.y), fDynamicPressureArea, dragUnit,
                          profileDrag, inducedDrag, controlDrag);
        if (capture->collectFlow)
        {
            AeroFlow::Panel panel;
            panel.id=static_cast<unsigned>(capture->flow.panels.size());
            panel.group=static_cast<int>(capture->group());
            panel.position=getContactPoint();
            for (int i=0;i<4;++i) panel.corners[i]=getBoundary(i).toDouble();
            panel.chord=chordwise;
            panel.normal=normal;
            panel.pointVelocity=pBody->getTotalBodyVelocity(panel.position);
            panel.ambient=panel.pointVelocity-(velocityTotalLocal+wake);
            panel.relative=velocityTotalLocal;
            panel.downwash=downwash;
            panel.slipstream=slipstream;
            panel.lift=fForce*liftNormal;
            panel.drag=(profileDrag+inducedDrag+controlDrag)*dragUnit;
            panel.profileDrag=profileDrag*dragUnit;
            panel.intrinsic=intrinsic;
            panel.armMoment=(panel.position-pBody->cg())^aerodynamicForce;
            panel.area=dArea;
            panel.span=span();
            panel.aoa=fAoa;
            panel.beta=trueSpeed>0 ? RadiansToDegrees(std::asin(std::clamp(velUnit.x,-1.,1.))) : 0;
            panel.q=dynamicPressure;
            panel.cl=cl; panel.cd=cd; panel.cm=cm;
            panel.spoilerLiftLoss=spoiler.liftLoss;
            panel.spoilerPressureDrag=fDynamicPressureArea*spoiler.profileCd;
            for (auto* boundary : _controlSurfaceBoundaries)
            {
                if (auto* control=boundary->controlSurface())
                {
                    panel.moving=true;
                    const double deflection=control->getDeflection();
                    const auto& controls=capture->flowControls;
                    const auto id=std::find(controls.begin(),controls.end(),control);
                    // Some strips overlap multiple boundaries. Prefer the identified
                    // A380 aileron, then report the greatest absolute deflection.
                    // The boundary container's pointer order can vary by process.
                    if (id!=controls.end())
                    {
                        const auto surface=int(id-controls.begin());
                        if (panel.surface<0 || surface<panel.surface)
                        {
                            panel.surface=surface;
                            panel.deflection=deflection;
                        }
                    }
                    else if (panel.surface<0 &&
                             (std::abs(deflection)>std::abs(panel.deflection) ||
                              (std::abs(deflection)==std::abs(panel.deflection) && deflection>panel.deflection)))
                        panel.deflection=deflection;
                }
            }
            if (capture->flow.panels.size()<12000)
                capture->flow.panels.push_back(panel);
        }
        if (capture->collectSections)
            capture->sections.push_back({this,capture->group(),velocityTotalLocal,wake,aerodynamicForce,intrinsic,
                (getContactPoint() - pBody->cg()) ^ aerodynamicForce, fAoa, fVelSpdSoundRatio, dynamicPressure,
                spdOfSoundFactor > 0 ? 1 / spdOfSoundFactor : 0,sectionSource.cl,sectionSource.cd,sectionSource.cm,
                cl,cd,cm,aerodynamicForce * liftNormal.Unit(),profileDrag,inducedDrag,controlDrag,
                unspoiledCl,fDynamicPressureArea*unspoiledCl*unspoiledCl/(M_PI*dAspectRatio*dEfficiency),
                fDynamicPressureArea*spoiler.profileCd});
    }

	if( parent()->parent()->parent()->isWashing() )
	{
        const double projectedSpeed = sqrt(fWingSpeedVelocity2);
        const auto wakeForLift = [&](double sectionCl) {
            const double angle = 2 * sectionCl / dAspectRatio / M_PI;
            return -projectedSpeed * (liftNormal * sin(angle) + velUnit * (1 - cos(angle)));
        };
        _downWash = wakeForLift(circulation);
        if (hasPanelPolar)
        {
            // Preserve the existing high-lift wake split. The spoiler loss
            // enters the base wake once, through final sectional lift.
            const auto wakeWithoutSpoiler=spoiler.liftLoss>0 ? wakeForLift(unspoiledCl) : _downWash;
            _additionalDownwash = {};
            if (std::isfinite(wakeReferenceCl))
                _additionalDownwash = wakeWithoutSpoiler - wakeForLift(wakeReferenceCl);
            else if (spdOfSoundFactor > std::numeric_limits<double>::epsilon())
            {
                const double cleanFactor = M_PI * dAspectRatio * dEfficiency * (cleanSource.cl > 0 ? 1 : -1);
                double cleanLift = cleanSource.cl / (1.0 + cleanSource.cl / cleanFactor) / spdOfSoundFactor;
                if (sectionSource.cl != cleanSource.cl)
                {
                    double cleanDrag = cleanSource.cd, cleanMoment = cleanSource.cm;
                    wing->correctSectionFlow(*this, fAoa, fVelSpdSoundRatio, cleanSource, cleanSource,
                                             cleanLift, cleanDrag, cleanMoment,wakeReferenceCl);
                }
                else
                    cleanLift = unspoiledCl;
                if (unspoiledCl != cleanLift)
                    _additionalDownwash = wakeWithoutSpoiler - wakeForLift(cleanLift);
            }
        }
	}
}

double AeroSectionSubElementForceGenerator::controlArea() const
{
    double area = 0;
    for (const auto* boundary : _controlSurfaceBoundaries)
        area += boundary->getArea();
    return area;
}

void AeroSectionSubElementForceGenerator::drawForceGenerator(GSRigidBody* b, Renderer* r)
{
    const Vector3D& n = getNormal().toDouble();


    float vertices[] = {
        getBoundaryPtr(0)->x, getBoundaryPtr(0)->y, getBoundaryPtr(0)->z,
        getBoundaryPtr(1)->x, getBoundaryPtr(1)->y, getBoundaryPtr(1)->z,
        getBoundaryPtr(2)->x, getBoundaryPtr(2)->y, getBoundaryPtr(2)->z,
        getBoundaryPtr(3)->x, getBoundaryPtr(3)->y, getBoundaryPtr(3)->z,
    };

    float colors[] = {
        1, 0, 1, 1,
        1, 0, 1, 1,
        1, 0, 1, 1,
        1, 0, 1, 1,
    };

    r->bindVertex(Renderer::Vertex, 3, vertices);
    r->bindVertex(Renderer::Color, 4, colors);
    r->setPrimitiveType(GL_LINE_LOOP);
    r->setUseIndex(false);
    r->setVertexCountOffset(indicesCount(vertices,3));

    r->Render();

	const Vector3D& cp = getContactPoint();
	Vector3D ncp = n + cp;

    float vertices2[] = {
                cp.x, cp.y, cp.z,
                ncp.x, ncp.y, ncp.z
    };

    float colors2[] = {
        0, 0, 1, 1,
        0, 0, 1, 1
    };

    r->setVertexCountOffset(indicesCount(vertices2, 3));
    r->bindVertex(Renderer::Vertex, 3, vertices2);
    r->bindVertex(Renderer::Color, 4, colors2);
    r->setPrimitiveType(GL_LINES);
    r->Render();
    r->unBindBuffers();

    for( AeroControlSurfaceBoundary* it : _controlSurfaceBoundaries )
        it->drawNormalBoundaryLines(b, r);

    GSForceGenerator::drawForceGenerator(b, r);
}

void AeroSectionSubElementForceGenerator::rotateNormal( Vector3F& normal )
{
    for( AeroControlSurfaceBoundary* it : _controlSurfaceBoundaries )
        it->rotateNormal( normal );
}

void AeroSectionSubElementForceGenerator::setClAdjustRatio(float ratio)
{
	_clAdjustRatio = ratio;
}

const Vector3D& AeroSectionSubElementForceGenerator::getDownWash() const
{
	return _downWash;
}

void AeroSectionSubElementForceGenerator::setRecorderHook(FlightRecorder& a) 
{
	GSForceGenerator::setRecorderHook(a);
	a.addDataRef(_downWash);
}



