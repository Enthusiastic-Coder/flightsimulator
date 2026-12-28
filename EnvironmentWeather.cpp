#include "stdafx.h"
#include "EnvironmentWeather.h"

#include <QJsonDocument>
#include <QNetworkReply>
#include <QTimeZone>
#include <QUrlQuery>
#include <algorithm>
#include <cmath>
#include <memory>

namespace
{
QDateTime observedAt(const QJsonObject& report)
{
    const auto timestamp = report.value("obsTime").toInteger();
    return timestamp > 0 ? QDateTime::fromSecsSinceEpoch(timestamp, QTimeZone::utc())
                         : QDateTime::fromString(report.value("reportTime").toString(), Qt::ISODate).toUTC();
}

float metarCoverage(const QString& cover)
{
    if (cover == "FEW") return 0.20f;
    if (cover == "SCT") return 0.45f;
    if (cover == "BKN") return 0.80f;
    if (cover == "OVC" || cover == "VV") return 1.0f;
    return 0;
}
}

float EnvironmentWeather::coverageFor(Profile value)
{
    constexpr float profiles[] = {0, 0.45f, 0.80f, 1};
    return profiles[static_cast<int>(value)];
}

QJsonObject EnvironmentWeather::nearestReport(const QJsonArray& reports, const GPSLocation& position,
                                               float radiusNm, const QDateTime& now)
{
    QJsonObject best;
    QDateTime bestTime;
    float bestDistance = radiusNm * 1852;
    for (const auto& item : reports)
    {
        const auto report = item.toObject();
        const auto lat = report.value("lat").toDouble(100);
        const auto lon = report.value("lon").toDouble(200);
        const auto time = observedAt(report);
        if (report.value("icaoId").toString().size() != 4 || report.value("rawOb").toString().isEmpty()
            || std::abs(lat) > 90 || std::abs(lon) > 180 || !time.isValid())
            continue;
        const auto age = time.secsTo(now);
        const auto distance = position.distanceTo({lat, lon});
        if (age < -300 || age > 12 * 3600 || distance > radiusNm * 1852)
            continue;
        const bool fresh = age <= 90 * 60;
        const bool bestFresh = bestTime.isValid() && bestTime.secsTo(now) <= 90 * 60;
        if (best.isEmpty() || (fresh != bestFresh ? fresh :
            distance < bestDistance || (distance == bestDistance && time > bestTime)))
        {
            best = report;
            bestTime = time;
            bestDistance = distance;
        }
    }
    return best;
}

Atmosphere::SurfaceReport EnvironmentWeather::surfaceWind() const
{
    const auto observed=observedAt(_report);
    return observed.isValid() && observed.secsTo(QDateTime::currentDateTimeUtc())<=3*3600
        ? decodeSurfaceWind(_report) : Atmosphere::SurfaceReport{};
}

Atmosphere::SurfaceReport EnvironmentWeather::decodeSurfaceWind(const QJsonObject& report)
{
    const auto speed = report.value("wspd");
    const auto direction = report.value("wdir");
    const auto peak = report.value("wgst");
    const bool variable = direction.toString().compare("VRB", Qt::CaseInsensitive)==0;
    const double knots = speed.toDouble(-1);
    const double from = direction.toDouble(-1);
    const bool calm = knots == 0;
    return {std::max(0.,knots), std::max(0.,from), peak.toDouble(),
            knots >= 0 && knots <= 250 && (calm || variable || (from >= 0 && from <= 360)), variable};
}

WeatherConditions EnvironmentWeather::decode(const QJsonObject& report)
{
    WeatherConditions result;
    const auto wind = decodeSurfaceWind(report);
    result.windKnots = wind.valid ? float(wind.speedKnots) : 0.f;
    result.windFrom = float(wind.fromDegrees);
    result.variableWind = wind.variable;
    const auto vis = report.value("visib");
    bool valid = false;
    const auto miles = vis.isDouble() ? vis.toDouble() : vis.toString().remove('+').toDouble(&valid);
    if ((vis.isDouble() || valid) && miles >= 0)
    {
        // An open-ended report (for example 10+ SM) is a lower bound.
        result.visibilityMetres = vis.toString().endsWith('+') && miles >= 6
            ? 60000.0f : std::clamp(float(miles * 1609.344), 50.0f, 100000.0f);
    }
    const auto stationElevation = report.value("elev").toDouble();
    for (const auto& entry : report.value("clouds").toArray())
    {
        const auto layer = entry.toObject();
        const float coverage = metarCoverage(layer.value("cover").toString());
        if (coverage > 0)
        {
            const auto baseFeet = layer.value("base").toInt(5500);
            const float base = stationElevation + std::max(0, baseFeet) * 0.3048f;
            result.layers.push_back({base, coverage, baseFeet >= 20000 ? 400.0f : 700.0f});
        }
    }
    return result;
}

WeatherConditions EnvironmentWeather::conditions() const
{
    if (live && !_report.isEmpty())
        return decode(_report);
    WeatherConditions result;
    if (coverage > 0)
        result.layers.push_back({heightFeet * 0.3048f, coverage});
    result.visibilityMetres = visibilityKm * 1000;
    result.windKnots = windKnots;
    result.windFrom = windFrom;
    return result;
}

void EnvironmentWeather::configure(bool useLive, Profile selected, float altitude, float amount,
                                   float alpha, float speed, float direction, float visibility)
{
    if (useLive && !live)
    {
        _lastRequest = -120000;
        _lastQuerySucceeded = false;
    }
    live = useLive;
    profile = selected;
    heightFeet = std::clamp(altitude, 0.0f, 45000.0f);
    coverage = std::clamp(amount, 0.0f, 1.0f);
    opacity = std::clamp(alpha, 0.0f, 1.0f);
    windKnots = std::clamp(speed, 0.0f, 250.0f);
    windFrom = std::clamp(direction, 0.0f, 360.0f);
    visibilityKm = std::clamp(visibility, 0.05f, 100.0f);
}

void EnvironmentWeather::update(const GPSLocation& aircraft, bool physicalMetar)
{
    _physicalMetar = physicalMetar;
    if ((!live && !physicalMetar) || _pending || !std::isfinite(aircraft._lat) || !std::isfinite(aircraft._lng)
        || std::abs(aircraft._lat) > 90)
        return;
    if (!_clock.isValid())
        _clock.start();
    const auto elapsed = _clock.elapsed() - _lastRequest;
    const auto moved = aircraft.distanceTo(_requestedPosition) > 5500;
    if (elapsed < 30000 || (!moved && elapsed < (_lastQuerySucceeded ? 720000 : 120000)))
        return;
    _lastRequest = _clock.elapsed();
    _requestedPosition = aircraft;
    query(aircraft, 30);
}

void EnvironmentWeather::refreshForAirport()
{
    _report = {};
    ++_queryGeneration;
    _pending = false;
    _lastRequest = -120000;
    _lastQuerySucceeded = false;
}

void EnvironmentWeather::query(const GPSLocation& position, float radiusNm)
{
    const double latRadius = radiusNm / 60.0;
    const double south = std::max(-90.0, position._lat - latRadius);
    const double north = std::min(90.0, position._lat + latRadius);
    const double lonRadius = south <= -90 || north >= 90 ? 180 : RadiansToDegrees(std::asin(
        std::clamp(std::sin(DegreesToRadians(latRadius)) / std::cos(DegreesToRadians(position._lat)), 0.0, 1.0)));
    const auto longitude = std::remainder(position._lng, 360.0);
    const auto west = longitude - lonRadius;
    const auto east = longitude + lonRadius;
    std::vector<std::pair<double, double>> boxes;
    if (lonRadius == 180) boxes = {{-180, 180}};
    else if (west < -180) boxes = {{west + 360, 180}, {-180, east}};
    else if (east > 180) boxes = {{west, 180}, {-180, east - 360}};
    else boxes = {{west, east}};

    struct Area { QJsonArray reports; size_t pending; bool response = false; };
    const auto area = std::make_shared<Area>(Area{{}, boxes.size()});
    _pending = true;
    for (const auto& box : boxes)
    {
        QUrl url("https://aviationweather.gov/api/site/metar");
        QUrlQuery params;
        params.addQueryItem("format", "json");
        params.addQueryItem("hours", "3");
        params.addQueryItem("bbox", QStringLiteral("%1,%2,%3,%4").arg(south, 0, 'f', 4)
                            .arg(box.first, 0, 'f', 4).arg(north, 0, 'f', 4).arg(box.second, 0, 'f', 4));
        url.setQuery(params);
        QNetworkRequest request(url);
        request.setRawHeader("User-Agent", "FlightSimulator/Weather");
        request.setTransferTimeout(8000);
        request.setAttribute(QNetworkRequest::RedirectPolicyAttribute, QNetworkRequest::SameOriginRedirectPolicy);
        auto* reply = _network.get(request);
        connect(reply, &QNetworkReply::finished, this, [this, reply, area, position, radiusNm, generation = _queryGeneration] {
            if (generation != _queryGeneration)
            {
                reply->deleteLater();
                return;
            }
            if (reply->error() == QNetworkReply::NoError)
            {
                const auto document = QJsonDocument::fromJson(reply->readAll());
                area->response |= document.isArray() || reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt() == 204;
                for (const auto& item : document.array())
                    area->reports.append(item);
            }
            reply->deleteLater();
            if (--area->pending != 0)
                return;
            _pending = false;
            if (!live && !_physicalMetar)
                return;
            const auto now = QDateTime::currentDateTimeUtc();
            auto best = nearestReport(area->reports, position, radiusNm, now);
            _lastQuerySucceeded = !best.isEmpty();
            const bool recent = _lastQuerySucceeded && observedAt(best).secsTo(now) <= 90 * 60;
            if (_lastQuerySucceeded
                && (best.value("icaoId") != _report.value("icaoId") || observedAt(best) >= observedAt(_report)))
                _report = std::move(best);
            if (!recent && area->response && radiusNm < 100)
                query(position, 100);
        });
    }
}

QString EnvironmentWeather::reportSummary() const
{
    if (_report.isEmpty())
        return _pending ? QStringLiteral("Searching for a nearby report...") :
                          QStringLiteral("No live report available. Manual weather is active.");
    const auto timestamp = observedAt(_report);
    const bool stale = !_lastQuerySucceeded || timestamp.secsTo(QDateTime::currentDateTimeUtc()) > 90 * 60;
    return QStringLiteral("%1  %2%3\n%4")
        .arg(_report.value("icaoId").toString(), timestamp.toString("yyyy-MM-dd HH:mm 'UTC'"),
             stale ? QStringLiteral("  [last known]") : QString(), _report.value("rawOb").toString());
}

QJsonObject EnvironmentWeather::save() const
{
    return {{"Live",live},{"Profile",static_cast<int>(profile)},{"CloudBaseFeet",heightFeet},
            {"Coverage",coverage},{"Opacity",opacity},{"WindKnots",windKnots},{"WindFrom",windFrom},
            {"VisibilityKm",visibilityKm},{"LastReport",_report}};
}

void EnvironmentWeather::restore(const QJsonObject& state)
{
    const auto selected = static_cast<Profile>(std::clamp(state.value("Profile").toInt(1), 0, 3));
    configure(state.value("Live").toBool(), selected, state.value("CloudBaseFeet").toDouble(3000),
              state.value("Coverage").toDouble(coverageFor(selected)), state.value("Opacity").toDouble(1),
              state.value("WindKnots").toDouble(8), state.value("WindFrom").toDouble(270),
              state.value("VisibilityKm").toDouble(60));
    const auto saved = state.value("LastReport").toObject();
    if (observedAt(saved).isValid() && !saved.value("rawOb").toString().isEmpty())
        _report = saved;
}
