varying lowp vec4 glowColor;
varying mediump vec2 glowOffset;

void main()
{
    // Lamp cores and runway light pools use the Tracker glow shader's UV offsets.
    if (glowOffset.y < -1.5)
    {
        mediump float edge = 1.0 - smoothstep(0.75, 1.0, length(vec2(glowOffset.x, glowOffset.y + 3.0)));
        gl_FragColor = vec4(glowColor.rgb, glowColor.a * edge);
        return;
    }

    if (glowOffset.y > 3.5)
    {
        mediump float radius = length(vec2(glowOffset.x, glowOffset.y - 5.0));
        mediump float fade = 1.0 - smoothstep(0.05, 1.0, radius);
        gl_FragColor = vec4(glowColor.rgb, glowColor.a * fade * fade);
        return;
    }

    mediump float distanceFromCenter = length(glowOffset);
    mediump float halo = 1.0 - smoothstep(0.08, 1.0, distanceFromCenter);
    mediump float core = 1.0 - smoothstep(0.02, 0.28, distanceFromCenter);
    gl_FragColor = vec4(glowColor.rgb, glowColor.a * (0.36 * halo * halo + 0.64 * core));
}
