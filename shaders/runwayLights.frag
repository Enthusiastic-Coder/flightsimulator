varying vec2 lampCorner;
varying vec4 lampColour;
varying float flash;

void main()
{
    // Core and halo profile from Tracker's lightGlow shader.
    float radius = length(lampCorner);
    float halo = 1.0 - smoothstep(0.08, 1.0, radius);
    float core = 1.0 - smoothstep(0.02, 0.28, radius);
    float ray = (1.0 - smoothstep(0.015, 0.09, min(abs(lampCorner.x), abs(lampCorner.y))))
              * (1.0 - smoothstep(0.30, 1.0, radius));
    float intensity = 0.36 * halo * halo + 0.64 * core + 0.26 * flash * ray;
    gl_FragColor = vec4(lampColour.rgb, min(1.0, lampColour.a * intensity));
}
