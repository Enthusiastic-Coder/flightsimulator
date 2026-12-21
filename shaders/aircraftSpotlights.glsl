uniform int aircraftSpotlightCount;
uniform highp vec4 aircraftSpotlightOriginRange[2];
uniform highp vec4 aircraftSpotlightDirectionOuter[2];
uniform highp vec4 aircraftSpotlightConeFalloff[2];
uniform highp float aircraftSpotlightEyeDepthScale;
uniform mediump float aircraftSpotlightMaterialScale;

float aircraftSpotlightIrradiance(highp vec3 surface, mediump vec3 normal, highp float visibility)
{
    float irradiance = 0.0;
    for (int i = 0; i < 2; ++i)
    {
        if (i >= aircraftSpotlightCount)
            break;
        highp vec4 lamp = aircraftSpotlightOriginRange[i];
        highp vec3 offset = surface - lamp.xyz;
        // Camera zoom scales eye-space Z. Use metres for the light calculation.
        offset.z *= aircraftSpotlightEyeDepthScale;
        highp float distanceSquared = dot(offset, offset);
        if (distanceSquared < 0.0001 || distanceSquared >= lamp.w * lamp.w)
            continue;

        highp float distanceMetres = sqrt(distanceSquared);
        highp vec3 ray = offset / distanceMetres;
        highp vec4 axis = aircraftSpotlightDirectionOuter[i];
        highp float coneCosine = dot(ray, axis.xyz);
        if (coneCosine <= axis.w)
            continue;
        highp vec4 beam = aircraftSpotlightConeFalloff[i];
        float cone = smoothstep(axis.w, beam.x, coneCosine);
        float rangeFade = 1.0 - smoothstep(0.65 * lamp.w, lamp.w, distanceMetres);
        float incidence = max(dot(normal, -ray), 0.0);
        float transmission = visibility > 0.0 ? exp(-3.0 * distanceMetres / visibility) : 1.0;
        irradiance += beam.y * cone * rangeFade * incidence * transmission /
            (1.0 + distanceSquared * beam.z);
    }
    return irradiance;
}
