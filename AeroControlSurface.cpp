#include "stdafx.h"
#include <algorithm>
#include <limits>
#include <stdexcept>
#include <jibbs/boundary/BoundaryHelperT.h>
#include "FlightRecorder.h"
#include "AeroSectionSubElementForceGenerator.h"
#include "AeroSectionForceGenerator.h"
#include "AeroControlSurface.h"
#include "AerodynamicPanelMath.h"
#include "AeroSectionElementForceGenerator.h"

AeroControlSurface::AeroControlSurface( Vector3F vRotAxis, float dist_per_defl) :
    _parent( nullptr ),
    _deflection( 0.0 ),
    _vRotAxis( vRotAxis.Unit() ),
    _distance_per_deflection(dist_per_defl)
{
	_qDeflectionRotAxis = onDeflectionChange(0.0f, 1.0f );
}

void AeroControlSurface::setParent( AeroControlSurface *parent )
{
	_parent = parent;
}

inline AeroControlSurface* AeroControlSurface::parent()
{
	return _parent;
}

void AeroControlSurface::add( AeroSectionSubElementForceGenerator* s )
{
	_subElementForceGeneratorList.push_back( s );
}

void AeroControlSurface::includePanel(AeroSectionSubElementForceGenerator* panel)
{
    auto& panels = _subElementForceGeneratorList;
    if (std::find(panels.begin(), panels.end(), panel) == panels.end())
        panels.push_back(panel);
}

void AeroControlSurface::preservePanelNeutralNormals(bool enabled)
{
    _panelNeutralNormals.clear();
    if (!enabled)
        return;
    _panelNeutralNormals.reserve(_subElementForceGeneratorList.size());
    for (const auto* panel : _subElementForceGeneratorList)
        _panelNeutralNormals.push_back(panel->getNormal());
}

void AeroControlSurface::setDeflection(float deflection)
{
	_deflection = deflection;
	onDeflectionChange();
}

float AeroControlSurface::getDeflection() const
{
	return _deflection;
}

const Vector3F& AeroControlSurface::getShiftTranslation()
{
	return _vDistDeflection;
}

const Vector3F& AeroControlSurface::getRotAxis() const
{
	return _vRotAxis;
}

void AeroControlSurface::setRecorderHook(FlightRecorder& a)
{
	a.addDataRef(_deflection);
}

void AeroControlSurface::hookOptionalAngle(FlightRecorder& recorder,unsigned version)
{
    recorder.addOptionalDataRef(_deflection,false,version);
}

void AeroControlSurface::transferPanel(AeroSectionSubElementForceGenerator& panel,AeroControlSurface& destination)
{
    const auto owner=std::find(_subElementForceGeneratorList.begin(),_subElementForceGeneratorList.end(),&panel);
    if (owner==_subElementForceGeneratorList.end() || !_panelNeutralNormals.empty() ||
        !destination._panelNeutralNormals.empty() || !panel.transferControlSurface(*this,destination))
        throw std::logic_error("Aileron panels must be partitioned before neutral normals are captured.");
    _subElementForceGeneratorList.erase(owner);
}

bool AeroControlSurface::usesTranslatingFlapPolar() const
{
    return std::abs(_distance_per_deflection) > std::numeric_limits<float>::epsilon();
}

double AeroControlSurface::incrementalDrag(double dynamicPressure, double area) const
{
    // External high-lift models supply their own drag. Legacy translating
    // flaps already adjust sectional Cd through the flap ratio.
    if (_externalAerodynamics || usesTranslatingFlapPolar())
        return 0;
    // The actuator angle is relative to its hinge parent, so stabiliser
    // trim and other rigid rotations do not enter the drag calculation.
    return AerodynamicPanelMath::incrementalControlDrag(dynamicPressure, area, _deflection);
}

void AeroControlSurface::onDeflectionChange()
{
	bool bIsFlap = usesTranslatingFlapPolar();

	if( parent() == nullptr && !bIsFlap)
		_qDeflectionRotAxis = onDeflectionChange(0.0f, 1.0f );

	if(bIsFlap)
		_vDistDeflection = _distance_per_deflection * _deflection * Vector3F(0,0,-1);

    if (_externalAerodynamics)
        return;

	for( size_t i=0; i < _subElementForceGeneratorList.size(); ++i )
	{
		AeroSectionSubElementForceGenerator * sefg = _subElementForceGeneratorList[i];

		if (bIsFlap)
		{
			// FLAP adjust Cl ratio else rotate normal
			sefg->setClAdjustRatio(1.0f + _deflection / 10.0f);
		}
		else
		{
            sefg->setNormal(i < _panelNeutralNormals.size() ? _panelNeutralNormals[i] : sefg->parent()->getNormal());
			Vector3F& normal = const_cast<Vector3F&>(sefg->getNormal());
			sefg->rotateNormal(normal);
            // Independent hinges already contribute through their panel boundaries.
            // A parent stabiliser still needs its separate incidence rotation.
            if (!_boundaryHingeRotation)
                rotateNormal(normal);
		}		
	}
}

QuarternionF AeroControlSurface::onDeflectionChange(float front, float back)
{
    //return MathSupport<float>::MakeQ(-_deflection * getRotAxis());
    const float angle = _externalAerodynamics ? 0.0f : _deflection;
    float deflection = DegreesToRadians(-angle);
    float dBack = back + _distance_per_deflection * angle;
    float phi = atan2f( dBack * sin(deflection), front + dBack * cos(deflection) );
    return MathSupport<float>::MakeQOrientation( RadiansToDegrees( phi ) * getRotAxis());
}

void AeroControlSurface::rotateNormal( Vector3F & v )
{
	if( parent() )
		parent()->rotateNormal( v );
	else
		rotateNormal( _qDeflectionRotAxis, v );
}

void AeroControlSurface::rotateNormal( QuarternionF& qRotAxis, Vector3F & v )
{
	v = QVRotate( qRotAxis, v );
}

