varying lowp vec4 glowColor;
varying mediump vec2 glowOffset;

void main()
{
    vec2 p = glowOffset;
    float opacity;
    if (p.y > 2.0)
    {
        // Soft boundaries give each rubber segment a feathered footprint.
        opacity = (1.0 - smoothstep(0.42, 1.0, abs(p.x))) *
                  (1.0 - smoothstep(0.62, 1.0, abs(p.y - 4.0)));
    }
    else if (p.y < -2.0)
    {
        opacity = 1.0 - smoothstep(0.10, 1.0, abs(p.x));
    }
    else
    {
        float lobes = 0.09 * sin(p.x * 14.0 + p.y * 5.0) * cos(p.y * 9.0 - p.x * 3.0);
        opacity = 1.0 - smoothstep(0.10, 0.94, length(p) + lobes);
    }
    gl_FragColor = vec4(glowColor.rgb, glowColor.a * opacity);
}
