#pragma once

#include <jibbs/boundary/BoundaryHelperT.h>
#include "GSForceGenerator.h"
#include "AirbusSpoilerAerodynamics.h"

class AeroSectionElementForceGenerator;
class AeroControlSurfaceBoundary;
class AeroControlSurface;

#include <vector>

class AeroSectionSubElementForceGenerator : 
	public GSForceGenerator, 
	public AeroSectionBoundary<AeroSectionSubElementForceGenerator>
{
public:
	FORCEGENERATOR_TYPE( Type_AeroSectionSubElement )

	AeroSectionSubElementForceGenerator(AeroSectionElementForceGenerator *parent);
	AeroSectionElementForceGenerator * parent();
	void addControlSurfaceReference(AeroControlSurface *pControlSurfaceRef);
    bool transferControlSurface(AeroControlSurface& source, AeroControlSurface& destination);

	void onApplyForce( Particle *p, double dt ) override;
    void drawForceGenerator(GSRigidBody *b, Renderer *r) override;
	void setRecorderHook(FlightRecorder& a) override;

	void rotateNormal( Vector3F& normal );
	void setClAdjustRatio(float ratio);
	const Vector3D& getDownWash() const;
    const Vector3D& additionalDownwash() const { return _additionalDownwash; }
    double controlArea() const;
    void setHarrierFlapChord(double fraction) { _harrierFlapChord = fraction; }
    double harrierFlapChord() const { return _harrierFlapChord; }
    struct SpoilerBinding
    {
        const AeroControlSurface* surface;
        const AirbusSpoilers::Parameters* model;
        std::size_t group;
        double spanFraction,chordFraction,chordStation;
    };
    void addSpoilerBinding(SpoilerBinding binding) { _spoilers.push_back(binding); }
    const std::vector<SpoilerBinding>& spoilerBindings() const { return _spoilers; }
    AirbusSpoilers::Increment spoilerIncrement(const SpoilerBinding& binding,double baseCl) const;

private:
	AeroSectionElementForceGenerator* _parent;
    std::vector<AeroControlSurfaceBoundary*> _controlSurfaceBoundaries;
    std::vector<SpoilerBinding> _spoilers;
	Vector3D _downWash;
    Vector3D _additionalDownwash;
	float _clAdjustRatio;
    double _harrierFlapChord=0;
};
