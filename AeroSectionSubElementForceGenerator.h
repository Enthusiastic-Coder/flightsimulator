#pragma once

#include <jibbs/boundary/BoundaryHelperT.h>
#include "GSForceGenerator.h"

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

	void onApplyForce( Particle *p, double dt ) override;
    void drawForceGenerator(GSRigidBody *b, Renderer *r) override;
	void setRecorderHook(FlightRecorder& a) override;

	void rotateNormal( Vector3F& normal );
	void setClAdjustRatio(float ratio);
	const Vector3D& getDownWash() const;
    const Vector3D& additionalDownwash() const { return _additionalDownwash; }
    double controlArea() const;

private:
	AeroSectionElementForceGenerator* _parent;
    std::vector<AeroControlSurfaceBoundary*> _controlSurfaceBoundaries;
	Vector3D _downWash;
    Vector3D _additionalDownwash;
	float _clAdjustRatio;
};
