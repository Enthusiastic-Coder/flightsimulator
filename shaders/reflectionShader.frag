varying mediump vec2 outUV;
varying mediump vec3 outPosition;
varying mediump vec3 outNormal;

#include "aircraftSpotlights.glsl"

uniform sampler2D texID;
uniform int useTexID;
uniform int debug;
uniform int oceanReflectionMask;
uniform highp float weatherVisibility;

struct MATERIAL
{	
    mediump vec4 ambient;
    mediump vec4 diffuse;
    mediump vec4 specular;
    mediump float shininess;
};

uniform MATERIAL material;
uniform int useObjMaterial;
uniform mediump float objLightingFraction;
varying mediump vec3 objDiffuse;

uniform mediump vec2 dims;

void main()
{
    mediump vec4 textureColor = vec4(1,1,1,1);

    if(useTexID != 0)
    {
        textureColor = texture2D(texID,outUV);
        if( textureColor.a < 0.01)
            discard;
    }

    if( debug == 0 )
    {
        mediump vec4 diffuse = material.diffuse;
        mediump vec4 ambient = material.ambient;
        if (useObjMaterial != 0)
        {
            diffuse = vec4(objLightingFraction * objDiffuse, 1.0);
            ambient = diffuse;
        }
        gl_FragColor = ambient * textureColor;
        gl_FragColor += diffuse * textureColor;
        if (aircraftSpotlightCount > 0 && dot(outNormal, outNormal) > 0.0)
            gl_FragColor.rgb += diffuse.rgb * textureColor.rgb * aircraftSpotlightMaterialScale *
                aircraftSpotlightIrradiance(outPosition, normalize(outNormal), weatherVisibility);
    }
    else
    {
        gl_FragColor = vec4(1, 1, 1, 0.9);
    }

    // The enhanced ocean needs foreground coverage independently of RGB lighting.
    // Retain the original material alpha for the legacy water shader.
    if (oceanReflectionMask != 0)
        gl_FragColor.a = textureColor.a;
}
