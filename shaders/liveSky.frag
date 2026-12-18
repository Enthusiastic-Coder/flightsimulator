varying highp vec3 skyPosition;
uniform highp vec3 sunDirection;
uniform highp vec3 moonDirection;
uniform mediump float daylight;
uniform mediump float twilight;
uniform mediump float cloudCoverage;
uniform mediump float cloudStretch;
uniform mediump vec3 weatherClouds;
uniform mediump float weatherFog;
uniform mediump float weatherTotalCover;
uniform mediump float cloudOpacity;

highp float cloudHash(highp vec2 cell)
{
    highp vec3 p = fract(vec3(cell.xyx) * 0.1031);
    p += dot(p, p.yzx + 33.33);
    return fract((p.x + p.y) * p.z);
}

highp float cloudNoise(highp vec2 position)
{
    highp vec2 cell = floor(position);
    highp vec2 blend = fract(position);
    blend = blend * blend * (3.0 - 2.0 * blend);
    return mix(mix(cloudHash(cell), cloudHash(cell + vec2(1, 0)), blend.x),
               mix(cloudHash(cell + vec2(0, 1)), cloudHash(cell + vec2(1, 1)), blend.x), blend.y);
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

    mediump float coverage = max(weatherClouds.x, weatherClouds.y);
    if (coverage < 0.0)
        coverage = max(cloudCoverage, 0.0) * (weatherClouds.z < 0.0 ? 1.0 : 0.0);
    mediump float overcast = smoothstep(0.73, 0.98, weatherTotalCover);
    coverage = max(coverage, overcast * 0.92);
    if (cloudOpacity > 0.0 && coverage > 0.0 && ray.y > 0.0)
    {
        highp vec2 cloudPosition = ray.xz * (3.5 / (ray.y + 0.28));
        mediump float stretch = mix(cloudStretch, 1.55, max(weatherClouds.x, 0.0));
        cloudPosition *= vec2(stretch, 1.0 / stretch);
        mediump float broad = cloudNoise(cloudPosition);
        mediump float detail = cloudNoise(cloudPosition * 2.6 + vec2(8.0, 3.0));
        mediump float noise = 0.66 * broad + 0.34 * detail;
        mediump float threshold = 0.78 - 0.48 * sqrt(coverage);
        mediump float cloud = smoothstep(threshold, threshold + mix(0.12, 0.23, coverage), noise)
                             * smoothstep(0.0, 0.075, ray.y) * smoothstep(0.0, 0.24, coverage);
        mediump vec3 cloudColor = mix(vec3(0.15, 0.17, 0.22), vec3(0.86, 0.89, 0.93), daylight);
        mediump float depth = smoothstep(threshold, 0.90, broad);
        cloudColor *= 0.97 - 0.30 * depth + 0.12 * detail;
        cloudColor = mix(cloudColor, vec3(0.37, 0.26, 0.29), twilight * duskGlow * 0.56);
        cloudColor += vec3(0.34, 0.18, 0.10) * twilight * duskGlow * (1.0 - depth) * cloud;
        mediump vec3 deck = mix(vec3(0.17, 0.19, 0.24), vec3(0.71, 0.75, 0.80), daylight);
        deck *= 0.78 + 0.30 * broad + 0.13 * detail;
        deck = mix(deck, vec3(0.39, 0.33, 0.34), twilight * duskGlow * 0.45);
        sky = mix(sky, deck, 0.94 * overcast * smoothstep(0.0, 0.035, ray.y) * cloudOpacity);
        sky = mix(sky, cloudColor, mix(0.88, 0.32, overcast) * cloud * cloudOpacity);
    }
    if (cloudOpacity > 0.0 && weatherClouds.z > 0.0 && ray.y > 0.0)
    {
        highp vec2 streakPosition = ray.xz * vec2(4.0, 12.0) / (ray.y + 0.4);
        mediump float streaks = smoothstep(0.77 - 0.42 * weatherClouds.z, 0.87, cloudNoise(streakPosition));
        mediump vec3 highCloud = mix(vec3(0.15, 0.18, 0.23), vec3(0.90, 0.93, 0.96), daylight);
        sky = mix(sky, highCloud, 0.62 * streaks * weatherClouds.z * smoothstep(0.0, 0.12, ray.y) * cloudOpacity);
    }
    if (weatherFog > 0.0)
    {
        mediump vec3 mist = mix(vec3(0.15, 0.18, 0.23), vec3(0.76, 0.81, 0.84), daylight);
        sky = mix(sky, mist, 0.80 * weatherFog * (1.0 - smoothstep(0.0, 0.37, abs(ray.y))));
    }
    gl_FragColor = vec4(sky, 1.0);
}
