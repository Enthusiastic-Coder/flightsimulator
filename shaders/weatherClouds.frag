// Procedural cloud branches from ADSB Flight Tracker lightGlow.frag.
varying lowp vec4 glowColor;
varying mediump vec2 glowOffset;

mediump float cloudPuffNoise(mediump vec2 p)
{
    mediump vec2 cell = floor(p);
    mediump vec2 weight = fract(p);
    weight = weight * weight * (3.0 - 2.0 * weight);
    mediump float phase = dot(cell, vec2(0.7549, 0.5698));
    mediump vec4 corners = fract(vec4(phase) + vec4(0.0, 0.7549, 0.5698, 1.3247));
    corners = fract(corners * (corners * 19.73 + 7.31));
    return mix(mix(corners.x, corners.y, weight.x), mix(corners.z, corners.w, weight.x), weight.y);
}

void main()
{
    if (glowOffset.y > 14.5)
    {
        mediump vec2 position = vec2(glowOffset.x, glowOffset.y - 16.0);
        mediump float density = cloudPuffNoise(4.5 * position + vec2(3.1, 6.2));
        density = 0.72 * density + 0.28 * cloudPuffNoise(position * 25.0 + vec2(7.0, 2.1));
        mediump float edge = 1.0 - smoothstep(0.46, 1.0, length(position));
        gl_FragColor = vec4(glowColor.rgb * mix(0.85, 0.98, density),
                            glowColor.a * edge * mix(0.76, 1.0, density));
        return;
    }

    if (glowOffset.y > 10.5)
    {
        mediump float shape = floor((glowOffset.x + 1.5) * 0.25);
        mediump vec2 offset = vec2(glowOffset.x - 4.0 * shape, glowOffset.y - 12.0);
        mediump vec2 seed = vec2(shape * 1.47, shape * 0.83);
        mediump float lobes = cloudPuffNoise(offset * 3.8 + seed);
        mediump float detail = cloudPuffNoise(offset * 11.0 - seed);
        mediump float thickness = 0.86 - length(offset * vec2(1.0, 1.10))
            + 0.25 * (lobes - 0.5) + 0.11 * (detail - 0.5);
        mediump float edge = smoothstep(0.0, 0.27, thickness);
        mediump float density = edge * mix(0.54, 1.0, smoothstep(0.05, 0.63, thickness));
        mediump float shade = 0.67 + 0.19 * lobes + 0.12 * detail + 0.18 * offset.y;
        gl_FragColor = vec4(glowColor.rgb * shade, glowColor.a * density);
        return;
    }

    gl_FragColor = vec4(0.0);
}
