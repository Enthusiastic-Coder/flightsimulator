#pragma once

#include "Weather.h"

#include <QJsonArray>
#include <QJsonObject>

namespace Atmosphere
{
inline QJsonArray windVectorJson(const Vector3D& value)
{
    return {value.x,value.y,value.z};
}

inline Vector3D windVectorFromJson(const QJsonValue& value)
{
    const auto a = value.toArray();
    return {a.at(0).toDouble(), a.at(1).toDouble(), a.at(2).toDouble()};
}

inline QJsonObject settingsJson(const Settings& settings)
{
    QJsonArray layers;
    for (unsigned i=0; i<settings.layerCount; ++i)
        layers.append(QJsonObject{{"mslMetres",settings.layers[i].altitudeMsl},
                                  {"eastUpSouthMps",windVectorJson(settings.layers[i].velocity)}});
    const auto& gust = settings.gust;
    return {{"source",int(settings.source)},{"layers",layers},{"gustPeakMps",windVectorJson(gust.peak)},
        {"gustStartSeconds",gust.startSeconds},{"gustDurationSeconds",gust.durationSeconds},
        {"gustPropagationMps",gust.propagationMps},{"turbulenceRmsMps",settings.turbulenceRms},
        {"turbulenceScaleM",settings.turbulenceScaleM},{"seed",double(settings.seed)},{"metarGusts",settings.metarGusts}};
}

inline Settings settingsFromJson(const QJsonObject& json)
{
    Settings settings;
    settings.source = static_cast<Source>(std::clamp(json.value("source").toInt(),0,2));
    for (const auto& value : json.value("layers").toArray())
    {
        if (settings.layerCount == settings.layers.size())
            break;
        const auto layer = value.toObject();
        settings.layers[settings.layerCount++] = {layer.value("mslMetres").toDouble(),
            windVectorFromJson(layer.value("eastUpSouthMps"))};
    }
    settings.gust.peak = windVectorFromJson(json.value("gustPeakMps"));
    settings.gust.startSeconds = json.value("gustStartSeconds").toDouble();
    settings.gust.durationSeconds = json.value("gustDurationSeconds").toDouble(8);
    settings.gust.propagationMps = json.value("gustPropagationMps").toDouble();
    settings.turbulenceRms = json.value("turbulenceRmsMps").toDouble();
    settings.turbulenceScaleM = json.value("turbulenceScaleM").toDouble(160);
    settings.seed = static_cast<std::uint32_t>(std::clamp(json.value("seed").toDouble(12345),0.,4294967295.));
    settings.metarGusts = json.value("metarGusts").toBool(true);
    return settings;
}
}
