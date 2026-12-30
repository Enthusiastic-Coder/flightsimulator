#include "stdafx.h"
#include "CompositeListForceGenerator.h"
#include "AeroControlSurface.h"
#include "AeroSectionForceGenerator.h"
#include "AeroSectionSubElementForceGenerator.h"
#include "AeroSectionElementForceGenerator.h"
#include "AeroForceGenerator.h"
#include "GSRigidBody.h"


AeroForceGenerator::AeroForceGenerator(AoaClData *pAoadata, bool isWashing) : 
	CompositeListForceGenerator(nullptr),
	_pAoaClData(pAoadata),
	_controlSurface0(nullptr),
	_fAspectRatio(0.0),
	_bIsWashing(isWashing)
{}

AeroForceGenerator::~AeroForceGenerator()
{
	clearControlSurface0();
}

void AeroForceGenerator::onApplyForce(Particle* p, double dt)
{
    if (_groundEffectEnabled && _groundEffectSampler)
        _groundEffect={_groundEffectSampler(*static_cast<GSRigidBody*>(p))};
    _applySchedule.apply(*this, p, dt);
    refreshAggregateOnly();
    if (_harrierConventionalAerodynamics && _bIsWashing)
    {
        Vector3D sum;
        double area=0;
        for (std::size_t i=0;i<size();++i)
            for (std::size_t j=0;j<element(i)->size();++j)
                for (std::size_t k=0;k<element(i)->element(j)->size();++k)
                {
                    const auto& panel=*element(i)->element(j)->element(k);
                    const double weight=panel.getArea();
                    sum+=panel.getDownWash()*weight;
                    area+=weight;
                }
        _harrierWingWake=area>0 ? sum/area : Vector3D{};
    }
}

void AeroForceGenerator::clearControlSurface0()
{
	if( _controlSurface0 )
	{
		delete _controlSurface0;
		_controlSurface0 = nullptr;
	}
}

void AeroForceGenerator::drawForceGenerator(GSRigidBody* p, Renderer* r)
{
    CompositeListForceGenerator<AeroForceGenerator, AeroSectionForceGenerator, AeroForceGenerator>::drawForceGenerator(p, r);
}

void AeroForceGenerator::setControlSurface0(AeroControlSurface *controlSurface0)
{
	clearControlSurface0();
	_controlSurface0 = controlSurface0;
}

AeroControlSurface* AeroForceGenerator::controlSurface0()
{
	return _controlSurface0;
}

AoaClData* AeroForceGenerator::getClCdCm()
{
	return _pAoaClData;
}

void AeroForceGenerator::setRecorderHook(FlightRecorder& a)
{
	if( _controlSurface0 )
		_controlSurface0->setRecorderHook(a);

	CompositeListForceGenerator<AeroForceGenerator, AeroSectionForceGenerator, AeroForceGenerator>::setRecorderHook(a);
}

void AeroForceGenerator::calcAspectRatio()
{
	double fTotalArea = 0.0;
	double fSpan = 0.0;

	for( size_t i=0; i < size(); i++ )
	{
		fSpan += element(i)->span();
		fTotalArea += element(i)->getArea();
	}

	_fAspectRatio = 2.0 * fSpan * fSpan / fTotalArea;
}

double AeroForceGenerator::getAspectRatio()
{
	return _fAspectRatio;
}

bool AeroForceGenerator::isWashing()
{
	return _bIsWashing;
}


