#pragma once

#include "AeroSectionSubElementForceGenerator.h"
#include "CompositeListForceGenerator.h"
#include <jibbs/boundary/BoundaryHelperT.h>

class AeroSectionForceGenerator;

class AeroSectionElementForceGenerator : 
	public CompositeListForceGenerator<AeroSectionElementForceGenerator,AeroSectionSubElementForceGenerator,AeroSectionForceGenerator>,
	public AeroSectionBoundary<AeroSectionElementForceGenerator>
{
public:
	FORCEGENERATOR_TYPE( Type_AeroSectionElement )
	AeroSectionElementForceGenerator(AeroSectionForceGenerator *p);
    void drawForceGenerator(GSRigidBody *b, Renderer *r) override;

protected:
    void onElementsChanged() override;
};

