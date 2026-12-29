#pragma once

#include <jibbs/boundary/BoundaryHelperT.h>

class AeroSectionSubElementForceGenerator;
class AeroControlSurface;
class GSRigidBody;
class Renderer;

class AeroControlSurfaceBoundary : public AeroSectionBoundary<AeroControlSurfaceBoundary>
{
public:
	AeroControlSurfaceBoundary(AeroSectionSubElementForceGenerator *pSefg, AeroControlSurface *pControlSurface );
	
	AeroSectionSubElementForceGenerator* parent();
	
	void setFront(float v);
	void setBack(float v);
    bool transfer(AeroControlSurface& source, AeroControlSurface& destination);
    void rotateNormal( Vector3F & v );
    double incrementalDrag(double dynamicPressure) const;
    const AeroControlSurface* controlSurface() const { return _pControlSurface; }
    void drawNormalBoundaryLines(GSRigidBody* b, Renderer* r);

private:
	AeroSectionSubElementForceGenerator *_pSubElementForceGenerator;
	AeroControlSurface *_pControlSurface;
	float _front, _back;
};
