#include "stdafx.h"
#include "Hydraulics.h"
#include "AeroControlSurface.h"

float Hydraulics::getDeflection( AeroControlSurface* pAfg ) const
{
	const auto it = _controlSurfaces.find(pAfg);
	if( it == _controlSurfaces.end())
		return 0.0f;

	return it->second.angle;
}

void Hydraulics::setResponseRate( AeroControlSurface* pAfg, float fRate)
{
	_rate[pAfg] = fRate;
}

void Hydraulics::setDeflection(AeroControlSurface* pAfg, float fDeflection, float tolerance)
{		
	_controlSurfaces[pAfg] = {fDeflection, tolerance};
}

void Hydraulics::update( float dt )
{
	for( const auto& it : _controlSurfaces )
	{
		if (it.first == 0)
			continue;

		float fCurrentDeflection = it.first->getDeflection();
		float fRequestedDeflection = it.second.angle;

		float delta = fRequestedDeflection - fCurrentDeflection;
			
		if( fabs( delta ) > it.second.tolerance )
		{
			float fRate = _rate[it.first];
			float dValue = fRate == 0 ? 40*dt : fRate * dt;

			if( fabs(delta) <  fabs(dValue) )
				it.first->setDeflection( fRequestedDeflection );
			else
				it.first->setDeflection( fCurrentDeflection + (delta > 0 ? dValue : -dValue) );
		}
	}
}
