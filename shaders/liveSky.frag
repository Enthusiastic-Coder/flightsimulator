varying highp vec3 skyPosition;
uniform highp vec3 sunDirection;
uniform highp vec3 moonDirection;
uniform mediump float daylight;
uniform mediump float twilight;
uniform mediump float weatherFog;
uniform mediump vec3 weatherMist;
uniform mediump float weatherCloudMist;
uniform mediump float weatherOvercast;

highp float cloudHash(highp vec2 cell)
{
    highp vec3 p = fract(vec3(cell.xyx) * 0.1031);
    p += dot(p, p.yzx + 33.33);
    return fract((p.x + p.y) * p.z);
}

void main()
{
    highp vec3 ray = normalize(skyPosition);
    mediump float height = sqrt(max(ray.y, 0.0));
    mediump vec3 horizon = mix(vec3(0.135, 0.164, 0.23), vec3(0.72, 0.84, 0.94), daylight);
    mediump vec3 zenith = mix(vec3(0.046, 0.067, 0.117), vec3(0.14, 0.39, 0.73), daylight);
    mediump vec3 sky = mix(horizon, zenith, height);
    highp float sunDistance = length(ray - sunDirection);
    mediump float duskGlow = (1.0 - smoothstep(0.0, 1.35, sunDistance)) * (1.0 - height);
    sky = mix(sky, vec3(0.98, 0.40, 0.15), twilight * duskGlow * 0.83);
    mediump float sun = (1.0 - smoothstep(0.008, 0.012, sunDistance))
        + 0.30 * (1.0 - smoothstep(0.0, 0.14, sunDistance));
    sky += vec3(1.0, 0.84, 0.60) * sun * smoothstep(-0.025, 0.0, sunDirection.y);

    highp vec3 moonOffset = ray - moonDirection;
    highp float moonDisc = length(moonOffset) / 0.012;
    highp vec3 lunarNormal = moonOffset / 0.012 - moonDirection * sqrt(max(0.0, 1.0 - moonDisc * moonDisc));
    mediump float moon = (1.0 - smoothstep(0.87, 1.0, moonDisc))
        * smoothstep(-0.02, 0.06, dot(lunarNormal, sunDirection));
    sky += vec3(0.78, 0.83, 0.91) * moon * mix(0.82, 0.38, daylight)
        * smoothstep(-0.016, 0.01, moonDirection.y);

    if (daylight < 0.35 && ray.y > 0.0)
    {
        // Project the upper hemisphere onto a disk so stars stay fixed as the camera turns.
        highp vec2 starPosition = 105.0 * ray.xz / (1.0 + ray.y);
        highp vec2 cell = floor(starPosition);
        highp float seed = cloudHash(cell);
        if (seed > 0.94)
        {
            highp vec2 center = 0.25 + 0.5 * vec2(cloudHash(cell + 19.0), cloudHash(cell - 37.0));
            highp float distanceToStar = length(fract(starPosition) - center);
            mediump float bright = smoothstep(0.94, 1.0, seed);
            mediump float star = (1.0 - smoothstep(0.035, 0.16, distanceToStar))
                * mix(0.24, 0.66, bright) * smoothstep(0.0, 0.18, ray.y);
            sky += vec3(0.78, 0.87, 1.0) * star * (1.0 - smoothstep(0.03, 0.35, daylight));
        }
    }

    if (weatherFog > 0.0)
    {
        sky = mix(sky, weatherMist, 0.80 * weatherFog * (1.0 - smoothstep(0.0, 0.37, abs(ray.y))));
    }
    // Match the far horizon to the underside of the separately rendered deck.
    float deckHorizon = 1.0 - smoothstep(0.0, 0.20, abs(ray.y));
    sky = mix(sky, weatherMist * 0.78, weatherOvercast * deckHorizon);
    sky = mix(sky, weatherMist, 0.9 * weatherCloudMist);
    gl_FragColor = vec4(sky, 1.0);
}
