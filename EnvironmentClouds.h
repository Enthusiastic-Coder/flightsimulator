#pragma once

#include "EnvironmentalClock.h"
#include "EnvironmentWeather.h"
#include <QOpenGLShaderProgram>
#include <memory>
#include <QOpenGLBuffer>
#include <jibbs/vector/vector4.h>

class OpenGLPipeline;
class Renderer;

struct WeatherVisibility
{
    float rangeMetres = 100000;
    float fog = 0;
    float haze = 0;
    Vector3F tint;
    float cloudMist = 0;
    float overcast = 0;
};

class EnvironmentClouds
{
public:
    struct Drift { Vector3F wind; double latitude = 0, longitude = 0; };
    Drift drift() const { return {_wind, _latitudeOffset, _longitudeOffset}; }
    void setDrift(const Drift& drift) { _wind = drift.wind; _latitudeOffset = drift.latitude; _longitudeOffset = drift.longitude; }

    bool initialise();
    void release();
    WeatherVisibility prepare(OpenGLPipeline& pipeline, const GPSLocation& camera, const GPSLocation& aircraft,
                              const WeatherConditions& weather, const SkyConditions& sky, float opacity, double dt);
    void render(Renderer& renderer);

private:
    struct Vertex
    {
        Vector4F clip, colour;
        float u, v;
    };
    std::unique_ptr<QOpenGLShaderProgram> _shader;
    QOpenGLBuffer _buffer;
    std::vector<Vertex> _vertices;
    Vector3F _wind;
    double _latitudeOffset = 0;
    double _longitudeOffset = 0;
};
