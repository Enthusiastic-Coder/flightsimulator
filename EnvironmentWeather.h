#pragma once

#include "Weather.h"

#include <QDateTime>
#include <QElapsedTimer>
#include <QJsonArray>
#include <QJsonObject>
#include <QNetworkAccessManager>
#include <jibbs/gps/GPSLocation.h>
#include <vector>

struct CloudLayer
{
    float baseMetres;
    float coverage;
    float thickness = 700;
};

struct WeatherConditions
{
    std::vector<CloudLayer> layers;
    float visibilityMetres = 100000;
    float windKnots = 0;
    float windFrom = 270;
    bool variableWind = false;
};

class EnvironmentWeather : public QObject
{
public:
    enum class Profile { Clear, Scattered, Broken, Overcast };
    static float coverageFor(Profile profile);
    WeatherConditions conditions() const;
    Atmosphere::SurfaceReport surfaceWind() const;
    static Atmosphere::SurfaceReport decodeSurfaceWind(const QJsonObject& report);
    void update(const GPSLocation& aircraft, bool physicalMetar = false);
    void refreshForAirport();
    void configure(bool live, Profile profile, float heightFeet, float coverage,
                   float opacity, float windKnots, float windFrom, float visibilityKm);
    QJsonObject save() const;
    void restore(const QJsonObject& state);
    QString reportSummary() const;

    static QJsonObject nearestReport(const QJsonArray& reports, const GPSLocation& position,
                                     float radiusNm, const QDateTime& now);
    static WeatherConditions decode(const QJsonObject& report);

    bool live = false;
    Profile profile = Profile::Scattered;
    float heightFeet = 3000;
    float coverage = 0.45f;
    float opacity = 1;
    float windKnots = 8;
    float windFrom = 270;
    float visibilityKm = 60;

private:
    void query(const GPSLocation& position, float radiusNm);
    QNetworkAccessManager _network;
    QElapsedTimer _clock;
    QJsonObject _report;
    GPSLocation _requestedPosition;
    qint64 _lastRequest = -120000;
    unsigned int _queryGeneration = 0;
    bool _physicalMetar = false;
    bool _pending = false;
    bool _lastQuerySucceeded = false;
};
