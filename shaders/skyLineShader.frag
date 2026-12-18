uniform sampler2D texID;
uniform lowp vec4 textColor;
varying mediump vec2 outUV;
varying mediump vec3 skyPosition;
uniform mediump float weatherFog;
uniform mediump vec3 weatherMist;
uniform mediump float weatherCloudMist;

void main()
{
    gl_FragColor = textColor * texture2D(texID, outUV);
    float horizon = 1.0 - smoothstep(0.0, 0.37, abs(normalize(skyPosition).y));
    gl_FragColor.rgb = mix(gl_FragColor.rgb, weatherMist, max(0.8 * weatherFog * horizon, 0.9 * weatherCloudMist));
}
