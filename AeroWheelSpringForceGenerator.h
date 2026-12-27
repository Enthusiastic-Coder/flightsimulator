#pragma once

#include "WheelSpringForceGenerator.h"

class AeroWheelSpringForceGenerator : public WheelSpringForceGenerator
{
public:
	FORCEGENERATOR_TYPE(Type_AeroWheelSpringNormal)
	void onApplyForce(Particle *p, double dt) override;
    void setGearContactEnabled(bool enabled);
    void setExtendedDragArea(double areaM2, int station, double start=0.0, double end=1.0);
    void setGearDeployment(double extension) { _gearExtension = extension; }

private:
    bool _gearContactEnabled = true;
    double _gearExtension = 1.0;
    double _extendedDragArea = -1.0;
    double _exposureStart = 0.0;
    double _inverseExposureTravel = 1.0;
    int _gearDragStation = -1;
};
