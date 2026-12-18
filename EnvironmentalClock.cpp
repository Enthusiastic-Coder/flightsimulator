#include "stdafx.h"
#include "EnvironmentalClock.h"

#include <QTimeZone>
#include <algorithm>
#include <cmath>

namespace {
constexpr double radians = 0.017453292519943295;

// Orbital and atmospheric calculations from ADSB Flight Tracker's FlightTrackerSky.
double angle(double degrees)
{
    return std::remainder(degrees, 360.0) * radians;
}

double trueAnomaly(double mean, double eccentricity)
{
    double eccentric = mean;
    for (int i = 0; i < 3; ++i)
        eccentric = mean + eccentricity * std::sin(eccentric);
    return std::atan2(std::sqrt(1.0 - eccentricity * eccentricity) * std::sin(eccentric),
                      std::cos(eccentric) - eccentricity);
}

float smooth(float value, float low, float high)
{
    const float t = std::clamp((value - low) / (high - low), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}
}

SkyConditions calculateSky(const QDateTime& utc, double latitude, double longitude)
{
    SkyConditions sky;
    const qint64 now = utc.toSecsSinceEpoch();
    // Use the date at the viewed longitude, even when the device is on another continent.
    const int solarOffset = qRound(std::remainder(longitude, 360.0) * 240.0);
    const int month = QDateTime::fromSecsSinceEpoch(now + solarOffset, QTimeZone::utc()).date().month();
    const int northernSeason = (month / 3 + 3) % 4; // March starts spring.
    sky.season = std::abs(latitude) <= 23.44 ? 4 : (northernSeason + (latitude < 0 ? 2 : 0)) % 4;

    // Low-precision orbital elements from Paul Schlyter's planetary-position calculations.
    const double days = (now - 946598400.0) / 86400.0; // 1999-12-31 00:00 UTC
    const double obliquity = angle(23.4393 - 3.563e-7 * days);
    const double sidereal = angle(280.46061837 + 360.98564736629 * (days - 1.5) + longitude);
    const double lat = angle(latitude);
    const auto toHorizon = [&](double x, double y, double z, double observerRadius) {
        const double equatorialY = y * std::cos(obliquity) - z * std::sin(obliquity);
        const double equatorialZ = y * std::sin(obliquity) + z * std::cos(obliquity);
        const double meridian = x * std::cos(sidereal) + equatorialY * std::sin(sidereal);
        const double east = equatorialY * std::cos(sidereal) - x * std::sin(sidereal);
        const double north = equatorialZ * std::cos(lat) - meridian * std::sin(lat);
        const double up = equatorialZ * std::sin(lat) + meridian * std::cos(lat) - observerRadius;
        return Vector3F(east, up, -north).Unit();
    };

    const double sunLongitude = angle(282.9404 + 4.70935e-5 * days)
        + trueAnomaly(angle(356.0470 + 0.9856002585 * days), 0.016709);
    sky.sunDirection = toHorizon(std::cos(sunLongitude), std::sin(sunLongitude), 0.0, 0.0);

    constexpr double moonEccentricity = 0.0549;
    const double moonAnomaly = trueAnomaly(angle(115.3654 + 13.0649929509 * days), moonEccentricity);
    const double moonRadius = 60.2666 * (1.0 - moonEccentricity * moonEccentricity)
        / (1.0 + moonEccentricity * std::cos(moonAnomaly));
    const double node = angle(125.1228 - 0.0529538083 * days);
    const double argument = angle(318.0634 + 0.1643573223 * days) + moonAnomaly;
    const double inclination = angle(5.1454);
    const double alongNode = moonRadius * std::cos(argument);
    const double acrossNode = moonRadius * std::sin(argument);
    sky.moonDirection = toHorizon(alongNode * std::cos(node) - acrossNode * std::cos(inclination) * std::sin(node),
                             alongNode * std::sin(node) + acrossNode * std::cos(inclination) * std::cos(node),
                             acrossNode * std::sin(inclination), 1.0);

    const float elevation = std::asin(std::clamp(sky.sunDirection.y, -1.0f, 1.0f)) / radians;
    sky.daylight = smooth(elevation, -10.0f, 10.0f);
    sky.twilight = smooth(elevation, -12.0f, -2.0f) * (1.0f - smooth(elevation, 0.0f, 12.0f));
    sky.brightness = Vector3F(qRound(103 + 102 * sky.daylight + 24 * sky.twilight),
                              qRound(109 + 96 * sky.daylight),
                              qRound(123 + 82 * sky.daylight - 12 * sky.twilight));
    sky.sunStrength = smooth(elevation, 0.0f, 6.0f);
    return sky;
}

QDateTime EnvironmentalClock::utc() const
{
    return _live ? QDateTime::currentDateTimeUtc() : _manualUtc;
}

void EnvironmentalClock::selectUtc(QDate date, QTime time)
{
    const QDateTime selection(date, time, QTimeZone::utc());
    if (selection.isValid())
    {
        _manualUtc = selection;
        _live = false;
    }
}

void EnvironmentalClock::selectTime(QTime time)
{
    selectUtc(utc().date(), time);
}

QJsonObject EnvironmentalClock::save() const
{
    return {{QStringLiteral("LiveUtc"), _live},
            {QStringLiteral("ManualUtc"), _manualUtc.toString(Qt::ISODateWithMs)}};
}

void EnvironmentalClock::restore(const QJsonObject& state)
{
    _manualUtc = QDateTime::fromString(state.value(QStringLiteral("ManualUtc")).toString(), Qt::ISODateWithMs).toUTC();
    _live = state.value(QStringLiteral("LiveUtc")).toBool(true) || !_manualUtc.isValid();
}
