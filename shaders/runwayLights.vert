attribute vec3 vertexIn;
attribute vec4 colorIn;
attribute vec2 textureIn;
attribute vec4 lampSpec;

uniform mat4 modelViewProjectionMatrix;
uniform vec2 viewportSize;
uniform vec3 cameraLocal;
uniform float daylight;
uniform float weatherVisibility;
uniform vec2 approachVisible;
uniform vec2 papiWhites;
uniform vec2 activeStrobe;
uniform float strobeIntensity;

varying vec2 lampCorner;
varying vec4 lampColour;
varying float flash;

void main()
{
    // lampSpec holds size, the view gate, lamp type and its position in the sequence.
    float gate = lampSpec.y;
    float kind = lampSpec.z;
    float index = lampSpec.w;
    bool east = gate == 1.0 || gate == 3.0;
    float arrivalVisible = east ? approachVisible.x : approachVisible.y;
    float selectedStrobe = east ? activeStrobe.x : activeStrobe.y;
    vec3 rgb = colorIn.rgb;

    bool visible = gate == 0.0 || (gate < 3.0 ? arrivalVisible > 0.5 : arrivalVisible < 0.5);
    if (kind == 4.0)
    {
        float whites = east ? papiWhites.x : papiWhites.y;
        visible = whites >= 0.0;
        if (index >= whites)
            rgb = vec3(1.0, 0.035, 0.015);
    }
    if (kind == 2.0 && index == selectedStrobe)
        visible = false;
    if (kind == 3.0 && index != selectedStrobe)
        visible = false;

    // Tracker's inverse-square falloff beyond two NM and taper from five to ten NM.
    vec3 toLamp = vertexIn - cameraLocal;
    float distanceSquared = dot(toLamp, toLamp);
    float distanceMetres = sqrt(distanceSquared);
    const float nearSquared = 3704.0 * 3704.0;
    const float fadeStartSquared = 9260.0 * 9260.0;
    const float fadeEndSquared = 18520.0 * 18520.0;
    float distanceFade = clamp((fadeEndSquared - distanceSquared) /
                               (fadeEndSquared - fadeStartSquared), 0.0, 1.0);
    float strength = distanceFade * nearSquared / max(nearSquared, distanceSquared);

    flash = kind == 3.0 ? 1.0 : 0.0;
    float photoStrength = strength * mix(1.0, 0.70, daylight);
    if (kind == 1.0)
        photoStrength *= mix(1.0, 0.40, daylight)
                         * clamp((9260.0 - distanceMetres) / 5556.0, 0.0, 1.0);
    if (kind == 3.0)
        photoStrength = strength * strobeIntensity * mix(1.0, 0.82, daylight);

    float transmission = weatherVisibility > 0.0
        ? exp(-3.0 * distanceMetres / weatherVisibility) : 1.0;
    lampColour = vec4(rgb, colorIn.a * photoStrength * transmission);
    lampCorner = textureIn;

    vec4 centre = modelViewProjectionMatrix * vec4(vertexIn, 1.0);
    if (!visible || lampColour.a < 0.001 || centre.w <= 0.0 || abs(centre.z) > centre.w)
    {
        gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
        return;
    }
    // Keep a small distant core. Apply the night halo only where the lamp remains bright.
    float footprint = mix(1.0, 0.38, smoothstep(80.0, 2400.0, distanceMetres));
    // Keep the directional PAPI cores and the sequenced flash distinguishable
    // after the much denser edge and centreline rows reach a few pixels of spacing.
    if (kind == 3.0 || kind == 4.0)
        footprint = max(footprint, 0.62);
    float radius = lampSpec.x * (1.0 + 4.0 * strength * sqrt(transmission))
                 * mix(1.5, 0.8, daylight) * footprint;
    radius = clamp(radius, 1.2, 12.0);
    vec2 offset = textureIn * (2.0 * radius) / viewportSize * centre.w;
    gl_Position = centre + vec4(offset, 0.0, 0.0);
}
