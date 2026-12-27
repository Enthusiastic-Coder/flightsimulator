varying mediump vec3 outPosition;
varying mediump vec3 outNormal;
varying highp vec2 outUV;

#include "aircraftSpotlights.glsl"

uniform int useTex;
uniform sampler2D texID;
uniform int groundDetailEnabled;
// Enabled only for the two Gibraltar terrain tiles, not attached meshes.
uniform int gibraltarLandEnabled;
uniform highp vec2 gibraltarLandTexel;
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

uniform mediump vec2 dims;
uniform int debug;

/////////////////////////////////////////////////////
varying highp vec4 lightVertexPosition1;
varying highp vec4 lightVertexPosition2;
varying highp vec4 lightVertexPosition3;

uniform sampler2D shadowMap1;
uniform sampler2D shadowMap2;
uniform sampler2D shadowMap3;

uniform highp vec2 shadowTexel1;
uniform highp float shadowBias1;
uniform highp vec2 shadowTexel2;
uniform highp float shadowBias2;
uniform highp vec2 shadowTexel3;
uniform highp float shadowBias3;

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
    vec2 gradient2 = aircraftShadowMode == 1 ? receiverDepthGradient(lightVertexPosition2) : vec2(0.0);
    vec2 gradient3 = aircraftShadowMode == 1 ? receiverDepthGradient(lightVertexPosition3) : vec2(0.0);
    float v=1.0;
    float w1=areaWeight(lightVertexPosition1,shadowTexel1);
    if(w1 >= 0.999) return mix(0.15,1.0,filteredShadow(shadowMap1,lightVertexPosition1,shadowTexel1,shadowBias1,facing,gradient1));
    float w2=areaWeight(lightVertexPosition2,shadowTexel2);
    if(w2 >= 0.999 && w1 <= 0.0) return mix(0.15,1.0,filteredShadow(shadowMap2,lightVertexPosition2,shadowTexel2,shadowBias2,facing,gradient2));
    float w3=areaWeight(lightVertexPosition3,shadowTexel3);
    if(w3 >= 0.999 && w1 <= 0.0 && w2 <= 0.0) return mix(0.15,1.0,filteredShadow(shadowMap3,lightVertexPosition3,shadowTexel3,shadowBias3,facing,gradient3));
    if(w3>0.0) v=mix(v,filteredShadow(shadowMap3,lightVertexPosition3,shadowTexel3,shadowBias3,facing,gradient3),w3);
    if(w2>0.0) v=mix(v,filteredShadow(shadowMap2,lightVertexPosition2,shadowTexel2,shadowBias2,facing,gradient2),w2);
    if(w1>0.0) v=mix(v,filteredShadow(shadowMap1,lightVertexPosition1,shadowTexel1,shadowBias1,facing,gradient1),w1);
    return mix(0.15,1.0,clamp(v,0.0,1.0));
}

/////////////////////////////////////////////////////

// Low-amplitude material detail, not geographic imagery. Fade each octave
// as its cell size falls below the pixel footprint to suppress shimmer.
float landHash(vec2 p)
{
    return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453);
}
float landNoise(vec2 p)
{
    vec2 i = floor(p);
    vec2 f = fract(p);
    f = f*f*(3.0-2.0*f);
    return mix(mix(landHash(i), landHash(i+vec2(1.0,0.0)),f.x),
               mix(landHash(i+vec2(0.0,1.0)),landHash(i+vec2(1.0,1.0)),f.x),f.y);
}
float filteredLandNoise(vec2 p, vec2 footprint)
{
    float weight = 1.0-smoothstep(0.35,1.25,max(footprint.x,footprint.y));
    return (landNoise(p)-0.5)*weight;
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

    float terrainSpecular = 1.0;
    if (gibraltarLandEnabled != 0)
    {
        // Sample derivatives before any per-fragment discard.
        highp vec2 metres = outUV * vec2(90000.0,111000.0);
        highp vec2 footprint = fwidth(metres);
        float detail = 0.12*filteredLandNoise(metres/32.0,footprint/32.0)
                     + 0.08*filteredLandNoise(metres/7.0,footprint/7.0);
        float detailFade = 1.0-smoothstep(1800.0,9000.0,length(outPosition));
        // Transparent sea texels must not mark the land stencil. At filtered
        // coastline pixels prefer opaque land colours over white/transparent
        // neighbours. Preserve fully opaque source pixels.
        // Fetch before divergent discard/branches so implicit mip derivatives
        // remain valid at the shoreline.
        vec4 east = texture2D(texID,outUV+vec2(gibraltarLandTexel.x,0.0));
        vec4 west = texture2D(texID,outUV-vec2(gibraltarLandTexel.x,0.0));
        vec4 north = texture2D(texID,outUV+vec2(0.0,gibraltarLandTexel.y));
        vec4 south = texture2D(texID,outUV-vec2(0.0,gibraltarLandTexel.y));
        if (textureColor.a < 0.55)
            discard;
        if (textureColor.a < 0.995)
        {
            vec4 w = smoothstep(vec4(0.88),vec4(0.995),
                                vec4(east.a,west.a,north.a,south.a));
            float total = dot(w,vec4(1.0));
            if (total > 0.001)
            {
                vec3 solid = (east.rgb*w.x+west.rgb*w.y+north.rgb*w.z+south.rgb*w.w)/total;
                textureColor.rgb = mix(textureColor.rgb,solid,
                                       (1.0-textureColor.a)*1.8);
            }
        }
        textureColor.a = 1.0;
        textureColor.rgb = clamp(textureColor.rgb*(1.0+detail*detailFade),0.0,1.0);
        terrainSpecular = 0.035;
    }

    mediump float detailWeight = 0.0;
    if (groundDetailEnabled != 0)
    {
        highp vec2 offset = outUV - groundDetailOrigin;
        highp vec2 detailUV = vec2(dot(offset, groundDetailU), dot(offset, groundDetailV));
        mediump vec4 detail = texture2D(groundDetailTexture, detailUV);
        detailWeight = detail.a;
        textureColor.rgb = mix(textureColor.rgb, detail.rgb, detailWeight);
    }

    if( textureColor.a < 0.00001)
        discard;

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
        gl_FragColor += terrainSpecular * (1.0 - detailWeight) * sunStrength * shadowValue * specular * pow( NdotHV, shininess )/ (length(L)*1.5);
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
