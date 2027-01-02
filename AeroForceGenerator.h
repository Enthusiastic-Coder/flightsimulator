#pragma once

#include "AoaClData.h"
#include <functional>
#include <utility>
#include "CompositeListForceGenerator.h"
#include "AeroSectionForceGenerator.h"
#include "AeroForceSchedule.h"
#include "HarrierGroundEffect.h"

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
    // Prescribed diagnostic rotation about the section application point.
    double incidenceStudyDeg = 0;
	bool isWashing();

    using InducedAirflow = std::function<Vector3D()>;
    void setInducedAirflow(InducedAirflow airflow) { _inducedAirflow = std::move(airflow); }
    Vector3D inducedAirflow() const { return _inducedAirflow ? _inducedAirflow() : Vector3D(); }
    using LocalAirflow = std::function<Vector3D(const Vector3D&)>;
    void setLocalAirflow(LocalAirflow airflow) { _localAirflow=std::move(airflow); }
    Vector3D inducedAirflow(const Vector3D& point, Vector3D* downwash=nullptr, Vector3D* slipstream=nullptr) const
    {
        const auto wake=inducedAirflow();
        if (downwash) *downwash=wake;
        if (!_localAirflow) return wake;
        const auto local=_localAirflow(point);
        if (slipstream) *slipstream=local;
        return wake+local;
    }

    void useDissipativeProfileDrag() { _dissipativeProfileDrag = true; }
    bool hasDissipativeProfileDrag() const { return _dissipativeProfileDrag; }

    void useHarrierConventionalAerodynamics() { _harrierConventionalAerodynamics = true; }
    bool hasHarrierConventionalAerodynamics() const { return _harrierConventionalAerodynamics; }
    const Vector3D& harrierWingWake() const { return _harrierWingWake; }
    using GroundEffectSampler=std::function<HarrierGroundEffect::Surface(GSRigidBody&)>;
    void setGroundEffectSampler(GroundEffectSampler sampler) { _groundEffectSampler=std::move(sampler); }
    void enableGroundEffect(bool enabled) { _groundEffectEnabled=enabled; _groundEffect={}; }
    const HarrierGroundEffect::WingLoad& groundEffect() const { return _groundEffect; }
    void addGroundEffectLoad(double drag,const Vector3D& arm,const Vector3D& delta)
    {
        _groundEffect.removedDrag+=drag;
        _groundEffect.force+=delta;
        _groundEffect.moment+=arm^delta;
    }

    using CoefficientModel = std::function<void(double, double&, double&, double&)>;
    void setSectionLookup(CoefficientModel lookup) { _lookup = std::move(lookup); }
    struct SectionCoefficients { double cl, cd, cm; };
    using SectionFlowCorrection = std::function<void(const AeroSectionSubElementForceGenerator&,
                                                       double aoa, double mach, SectionCoefficients source, SectionCoefficients clean,
                                                       double& cl, double& cd, double& cm, double& wakeReferenceCl)>;
    void setSectionFlowCorrection(SectionFlowCorrection correction) { _flowCorrection = std::move(correction); }
    void correctSectionFlow(const AeroSectionSubElementForceGenerator& panel, double aoa, double mach, SectionCoefficients source,
                            SectionCoefficients clean, double& cl, double& cd, double& cm, double& wakeReferenceCl)
    {
        if (_flowCorrection)
            _flowCorrection(panel, aoa, mach, source, clean, cl, cd, cm, wakeReferenceCl);
    }
    using PanelPolarCorrection = std::function<void(double, const AeroSectionSubElementForceGenerator&,
                                                   double&, double&, double&)>;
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

protected:
    void onElementsChanged() override { invalidateApplySchedule(); }

private:
    AeroForceSchedule<AeroSectionForceGenerator,
                      AeroSectionElementForceGenerator,
                      AeroSectionSubElementForceGenerator> _applySchedule;
    InducedAirflow _inducedAirflow;
    LocalAirflow _localAirflow;
    CoefficientModel _lookup;
    SectionFlowCorrection _flowCorrection;
    PanelPolarCorrection _panelPolarCorrection;
	AoaClData *_pAoaClData;
	AeroControlSurface* _controlSurface0;
	double _fAspectRatio;
	bool _bIsWashing;
    bool _dissipativeProfileDrag = false;
    bool _harrierConventionalAerodynamics = false;
    Vector3D _harrierWingWake;
    bool _groundEffectEnabled=false;
    GroundEffectSampler _groundEffectSampler;
    HarrierGroundEffect::WingLoad _groundEffect;
};

