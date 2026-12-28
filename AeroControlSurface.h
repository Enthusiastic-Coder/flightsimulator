#pragma once

#include "FlightRecorder.h"
#include <jibbs/boundary/BoundaryHelperT.h>

class AeroSectionSubElementForceGenerator;
class AeroSectionForceGenerator;

class AeroControlSurface :	
	public AeroSectionBoundary<AeroControlSurface>,
	public IDataRecordable<FlightRecorder>
{
	friend class AeroControlSurfaceBoundary;

public:
    AeroControlSurface( Vector3F vRotAxis, float dist_per_defl = 0.0 );
    virtual ~AeroControlSurface() = default;

	void add( AeroSectionSubElementForceGenerator* s );
    void includePanel(AeroSectionSubElementForceGenerator* panel);
    void preservePanelNeutralNormals(bool enabled = true);
    void useBoundaryHingeRotation(bool enabled = true) { _boundaryHingeRotation = enabled; }
	void setDeflection(float deflection);
    void useExternalAerodynamics(bool enabled = true) { _externalAerodynamics = enabled; }
	float getDeflection() const;
    const Vector3F& getShiftTranslation();
    const Vector3F& getRotAxis() const;
    const auto& panels() const { return _subElementForceGeneratorList; }
    void transferPanel(AeroSectionSubElementForceGenerator& panel, AeroControlSurface& destination);
    void copyHingeAxis(const AeroControlSurface& source) { _vRotAxis=source._vRotAxis; }
    void hookOptionalAngle(FlightRecorder& recorder, unsigned version);
	void setRecorderHook(FlightRecorder& a) override;

private:
	void setParent( AeroControlSurface *parent );
	AeroControlSurface* parent();
	QuarternionF onDeflectionChange(float front, float back);
	void onDeflectionChange();
    bool usesTranslatingFlapPolar() const;
    double incrementalDrag(double dynamicPressure, double area) const;
    void rotateNormal( Vector3F & v );
    void rotateNormal( QuarternionF& qRotAxis, Vector3F & v );
	
private:
	AeroControlSurface *_parent;
	std::vector<AeroSectionSubElementForceGenerator*> _subElementForceGeneratorList;
    std::vector<Vector3F> _panelNeutralNormals;
	float _deflection;
    Vector3F _vRotAxis;
    Vector3F _vDistDeflection;
	QuarternionF _qDeflectionRotAxis;
	float _distance_per_deflection;
    bool _externalAerodynamics = false;
    bool _boundaryHingeRotation = false;
};

/////////////////////////////////////////////////////////////////////////

