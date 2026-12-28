#pragma once

#include <map>

class AeroControlSurface;


class Hydraulics
{
public:
    static constexpr float defaultTolerance = 0.1f;
	float getDeflection(AeroControlSurface* pAfg) const;
	void setResponseRate(AeroControlSurface* pAfg, float fRate);
	void setDeflection(AeroControlSurface* pAfg, float fDeflection, float tolerance = defaultTolerance);
    void clearDeflection(AeroControlSurface* surface) { _controlSurfaces.erase(surface); }
	void update(float dt);

private:
    struct Command { float angle; float tolerance; };
	std::map<AeroControlSurface*,Command> _controlSurfaces;
	std::map<AeroControlSurface*,float> _rate;
};

