varying mediump vec3 outPosition;
varying mediump vec3 outNormal;
varying highp vec2 outUV;

#include "aircraftSpotlights.glsl"

uniform int useTex;
uniform sampler2D texID;
uniform int groundDetailEnabled;
uniform sampler2D groundDetailTexture;
uniform highp vec2 groundDetailOrigin;
uniform highp vec2 groundDetailU;
uniform highp vec2 groundDetailV;
uniform mediump vec3 eyeLightDirection;
uniform mediump float sunStrength;
uniform mediump vec3 environmentTint;
uniform highp float weatherVisibility;
uniform mediump float weatherFog;
uniform mediump float weatherHaze;
uniform mediump vec3 weatherMist;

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
varying mediump vec4 objSpecularShininess;
uniform int debug;

/////////////////////////////////////////////////////
varying highp vec4 lightVertexPosition1;
uniform sampler2D shadowMap1;

uniform highp vec2 shadowTexel1;
uniform highp float shadowBias1;

float areaWeight(vec4 clip, vec2 texel)
{
    if (clip.w <= 0.0) return 0.0;
    vec3 p = clip.xyz / clip.w;
    float edge = min(min(p.x, p.y), min(1.0-p.x,1.0-p.y));
    float depthEdge = min(p.z, 1.0-p.z);
    if (edge <= 1.5*max(texel.x,texel.y) || depthEdge <= 0.0) return 0.0;
    return smoothstep(1.5*max(texel.x,texel.y), 0.055, edge)
         * smoothstep(0.0,0.025,depthEdge);
}
#include "aircraftShadowSampling.glsl"

float calcShadowValue(float facing)
{
    if (sunStrength <= 0.0001 || aircraftShadowMode == 2) return 1.0;
    // Evaluate before the per-fragment cascade branches.
    vec2 gradient1 = aircraftShadowMode == 1 ? receiverDepthGradient(lightVertexPosition1) : vec2(0.0);
    float v=1.0;
    float w1=areaWeight(lightVertexPosition1,shadowTexel1);
    if(w1 >= 0.999) return mix(0.15,1.0,filteredShadow(shadowMap1,lightVertexPosition1,shadowTexel1,shadowBias1,facing,gradient1));
    if(w1>0.0) v=mix(v,filteredShadow(shadowMap1,lightVertexPosition1,shadowTexel1,shadowBias1,facing,gradient1),w1);
    return mix(0.15,1.0,clamp(v,0.0,1.0));
}
void main()
{
    mediump vec3 N = normalize(outNormal);
    mediump vec3 L = normalize(eyeLightDirection);
    mediump vec3 E = normalize(-outPosition.xyz);
    mediump float NdotL = max(dot(N,L), 0.0);
    mediump float shadowValue = calcShadowValue(NdotL);
    mediump vec3 HV = normalize( L + E);
    mediump float NdotHV = max( dot( N,HV),0.0 );

    mediump vec4 textureColor = texture2D(texID,outUV);
    if( useTex == 0)
        textureColor = vec4(1,1,1,1);

    mediump float detailWeight = 0.0;
    if (groundDetailEnabled != 0)
    {
        highp vec2 offset = outUV - groundDetailOrigin;
        highp vec2 detailUV = vec2(dot(offset, groundDetailU), dot(offset, groundDetailV));
        mediump vec4 detail = texture2D(groundDetailTexture, detailUV);
        detailWeight = detail.a;
        textureColor.rgb = mix(textureColor.rgb, detail.rgb, detailWeight);
    }

    if (textureColor.a < 0.00001) discard;

    if( debug == 0 )
    {
        mediump vec4 diffuse = material.diffuse;
        mediump vec4 ambient = material.ambient;
        mediump vec4 specular = material.specular;
        mediump float shininess = material.shininess;
        if (useObjMaterial != 0)
        {
            diffuse = vec4(objLightingFraction * objDiffuse, 1.0);
            ambient = diffuse;
            specular = vec4(objLightingFraction * objSpecularShininess.rgb, 1.0);
            shininess = objSpecularShininess.a;
        }
        gl_FragColor = ambient * textureColor * vec4(environmentTint, 1.0);
        gl_FragColor += sunStrength * shadowValue * diffuse * NdotL * textureColor;
        gl_FragColor += (1.0 - detailWeight) * sunStrength * shadowValue * specular * pow( NdotHV, shininess )/ (length(L)*1.5);
        if (aircraftSpotlightCount > 0)
            gl_FragColor.rgb += diffuse.rgb * textureColor.rgb * aircraftSpotlightMaterialScale *
                aircraftSpotlightIrradiance(outPosition, N, weatherVisibility);
        highp float distanceMetres = length(outPosition);
        mediump float nearFog = smoothstep(0.18, 0.8, weatherFog);
        mediump float haze = weatherHaze * smoothstep(mix(10000.0, 400.0, nearFog),
                                                     mix(32000.0, 6000.0, nearFog), distanceMetres);
        mediump float extinction = weatherVisibility > 0.0
            ? 1.0 - exp(-3.0 * distanceMetres / weatherVisibility) : 0.0;
        gl_FragColor.rgb = mix(gl_FragColor.rgb, weatherMist, max(haze, extinction));
        gl_FragColor.a = textureColor.a;
    }
    else
    {
        gl_FragColor = vec4(1,1,1,0.9) * NdotL;
    }
}
