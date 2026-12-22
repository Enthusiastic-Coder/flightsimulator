// 0: scene/default legacy PCF, 1: receiver-plane PCF, 2: bypass receiving shadows.
uniform int aircraftShadowMode;

vec2 receiverDepthGradient(vec4 clip)
{
    vec3 p = clip.xyz / clip.w;
    vec3 dx = dFdx(p);
    vec3 dy = dFdy(p);
    float det = dx.x * dy.y - dx.y * dy.x;
    // A receiver seen edge-on from the light has no stable depth plane in UV.
    if (abs(det) <= max(1e-20, 0.001 * length(dx.xy) * length(dy.xy)))
        return vec2(0.0);
    return vec2(dx.z * dy.y - dy.z * dx.y, dx.x * dy.z - dy.x * dx.z) / det;
}

float aircraftShadowTapWeight(float distance)
{
    // Quadratic B-spline. The outgoing and incoming taps have zero weight
    // when the nearest texel changes, so the footprint moves continuously.
    if (distance < 0.5)
        return 0.75 - distance * distance;
    float edge = max(1.5 - distance, 0.0);
    return 0.5 * edge * edge;
}

float filteredShadow(sampler2D map, vec4 clip, vec2 texel, float bias, float facing, vec2 depthGradient)
{
    vec3 p = clip.xyz / clip.w;
    float receiverBias = bias * (0.8 + 2.0 * (1.0 - clamp(facing, 0.0, 1.0)));
    bool aircraftFilter = aircraftShadowMode == 1;
    vec2 centre = p.xy;
    vec2 centreOffset = vec2(0.0);
    if (aircraftFilter)
    {
        vec2 grid = p.xy / texel;
        centreOffset = vec2(0.5) - fract(grid);
        centre = (floor(grid) + 0.5) * texel;
    }
    float visibility = 0.0;
    for (int x = -1; x <= 1; ++x)
        for (int y = -1; y <= 1; ++y)
        {
            vec2 indexOffset = vec2(float(x), float(y));
            vec2 tap = centre + indexOffset * texel;
            // Compare at the sampled texel centre on the same receiver plane.
            float receiverDepth = p.z + dot(depthGradient, tap - p.xy);
            float lit = step(receiverDepth - receiverBias, texture2D(map, tap).r);
            if (aircraftFilter)
            {
                vec2 distance = abs(centreOffset + indexOffset);
                lit *= aircraftShadowTapWeight(distance.x) * aircraftShadowTapWeight(distance.y);
            }
            visibility += lit;
        }
    // The three B-spline weights sum to one on each axis.
    return aircraftFilter ? visibility : visibility / 9.0;
}
