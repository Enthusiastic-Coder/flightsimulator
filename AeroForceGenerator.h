#pragma once

#include "AoaClData.h"
#include <functional>
#include <utility>
#include "CompositeListForceGenerator.h"
#include "AeroSectionForceGenerator.h"

class AeroForceGenerator : public CompositeListForceGenerator<AeroForceGenerator,AeroSectionForceGenerator,AeroForceGenerator>
{
public:
	FORCEGENERATOR_TYPE( Type_Aero )
	AeroForceGenerator(AoaClData *, bool isWashing=false);
	virtual ~AeroForceGenerator();
	
    void drawForceGenerator(GSRigidBody *p, Renderer *r) override;
	void setRecorderHook(FlightRecorder& a) override;
	
	void clearControlSurface0();
	void setControlSurface0(AeroControlSurface *controlSurface0);
	AeroControlSurface* controlSurface0();
	AoaClData *getClCdCm();
	void calcAspectRatio();
	double getAspectRatio();
	bool isWashing();

    using CoefficientModel = std::function<void(double, double&, double&, double&)>;
    void setSectionLookup(CoefficientModel lookup) { _lookup = std::move(lookup); }
    using SectionCorrection = std::function<void(double, double, double&, double&, double&)>;
    void setSectionCorrection(SectionCorrection correction) { _correction = std::move(correction); }
    void lookupSection(double aoa, double& cl, double& cd, double& cm)
    {
        if (_lookup)
            _lookup(aoa, cl, cd, cm);
        else if (_pAoaClData)
            _pAoaClData->ClCdCm(aoa, cl, cd, cm);
    }
    void correctSection(double aoa, double span, double& cl, double& cd, double& cm)
    {
        if (_correction)
            _correction(aoa, span, cl, cd, cm);
    }
    void useTrueAirspeed() { _trueAirspeed = true; }
    bool usesTrueAirspeed() const { return _trueAirspeed; }

private:
    CoefficientModel _lookup;
    SectionCorrection _correction;
    bool _trueAirspeed = false;
	AoaClData *_pAoaClData;
	AeroControlSurface* _controlSurface0;
	double _fAspectRatio;
	bool _bIsWashing;
};

