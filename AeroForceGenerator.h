#pragma once

#include "AoaClData.h"
#include <functional>
#include <utility>
#include "CompositeListForceGenerator.h"
#include "AeroSectionForceGenerator.h"
#include "AeroForceSchedule.h"

class AeroSectionSubElementForceGenerator;

class AeroForceGenerator : public CompositeListForceGenerator<AeroForceGenerator,AeroSectionForceGenerator,AeroForceGenerator>
{
public:
	FORCEGENERATOR_TYPE( Type_Aero )
	AeroForceGenerator(AoaClData *, bool isWashing=false);
	virtual ~AeroForceGenerator();
	
    void drawForceGenerator(GSRigidBody *p, Renderer *r) override;
	void setRecorderHook(FlightRecorder& a) override;
    void onApplyForce(Particle* p, double dt) override;
    void invalidateApplySchedule() { _applySchedule.invalidate(); }
	
	void clearControlSurface0();
	void setControlSurface0(AeroControlSurface *controlSurface0);
	AeroControlSurface* controlSurface0();
	AoaClData *getClCdCm();
	void calcAspectRatio();
	double getAspectRatio();
	bool isWashing();

    using InducedAirflow = std::function<Vector3D()>;
    void setInducedAirflow(InducedAirflow airflow) { _inducedAirflow = std::move(airflow); }
    Vector3D inducedAirflow() const { return _inducedAirflow ? _inducedAirflow() : Vector3D(); }

    using CoefficientModel = std::function<void(double, double&, double&, double&)>;
    void setSectionLookup(CoefficientModel lookup) { _lookup = std::move(lookup); }
    struct SectionCoefficients { double cl, cd, cm; };
    using SectionFlowCorrection = std::function<void(double aoa, double mach, SectionCoefficients source,
                                                       double& cl, double& cd, double& cm)>;
    void setSectionFlowCorrection(SectionFlowCorrection correction) { _flowCorrection = std::move(correction); }
    void correctSectionFlow(double aoa, double mach, SectionCoefficients source,
                            double& cl, double& cd, double& cm)
    {
        if (_flowCorrection)
            _flowCorrection(aoa, mach, source, cl, cd, cm);
    }
    using SectionCorrection = std::function<void(double, double, double&, double&, double&)>;
    using PanelPolarCorrection = std::function<void(double, const AeroSectionSubElementForceGenerator&,
                                                   double&, double&, double&)>;
    void setSectionCorrection(SectionCorrection correction) { _correction = std::move(correction); }
    void setPanelPolarCorrection(PanelPolarCorrection correction) { _panelPolarCorrection = std::move(correction); }
    bool hasPanelPolarCorrection() const { return static_cast<bool>(_panelPolarCorrection); }
    void correctPanelPolar(double aoa, const AeroSectionSubElementForceGenerator& panel,
                           double& cl, double& cd, double& cm)
    {
        _panelPolarCorrection(aoa, panel, cl, cd, cm);
    }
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

protected:
    void onElementsChanged() override { invalidateApplySchedule(); }

private:
    AeroForceSchedule<AeroSectionForceGenerator,
                      AeroSectionElementForceGenerator,
                      AeroSectionSubElementForceGenerator> _applySchedule;
    InducedAirflow _inducedAirflow;
    CoefficientModel _lookup;
    SectionCorrection _correction;
    SectionFlowCorrection _flowCorrection;
    PanelPolarCorrection _panelPolarCorrection;
	AoaClData *_pAoaClData;
	AeroControlSurface* _controlSurface0;
	double _fAspectRatio;
	bool _bIsWashing;
};

