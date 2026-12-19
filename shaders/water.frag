varying mediump vec3 outPosition;
varying mediump vec3 outNormal;
varying mediump vec2 outUV;

varying mediump vec4 viewTangetSpace;
varying mediump vec4 lightTangetSpace;


uniform sampler2D texID;
uniform sampler2D reflectionMap;
uniform sampler2D normalMap;
uniform sampler2D dudvMap;

uniform mediump vec3 eyeLightDirection;
uniform mediump float sunStrength;
uniform mediump vec3 environmentTint;
uniform highp float weatherVisibility;
uniform mediump float weatherFog;
uniform mediump float weatherHaze;
uniform mediump vec3 weatherMist;

uniform mediump vec4 waterColor;
uniform mediump vec2 dims;

uniform int useTexID;
uniform int debug;

struct MATERIAL
{	
    mediump vec4 ambient;
    mediump vec4 diffuse;
    mediump vec4 specular;
    mediump float shininess;
};

uniform MATERIAL material;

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
float filteredShadow(sampler2D map, vec4 clip, vec2 texel, float bias, float facing)
{
    vec3 p=clip.xyz/clip.w;
    float receiverBias=bias*(0.8+2.0*(1.0-clamp(facing,0.0,1.0)));
    float visibility=0.0;
    for(int x=-1; x<=1; ++x)
        for(int y=-1; y<=1; ++y)
            visibility += step(p.z-receiverBias, texture2D(map,p.xy+vec2(float(x),float(y))*texel).r);
    return visibility/9.0;
}

float calcShadowValue(float facing)
{
    if (sunStrength <= 0.0001) return 1.0;
    float v=1.0;
    float w1=areaWeight(lightVertexPosition1,shadowTexel1);
    if(w1 >= 0.999) return mix(0.15,1.0,filteredShadow(shadowMap1,lightVertexPosition1,shadowTexel1,shadowBias1,facing));
    float w2=areaWeight(lightVertexPosition2,shadowTexel2);
    if(w2 >= 0.999 && w1 <= 0.0) return mix(0.15,1.0,filteredShadow(shadowMap2,lightVertexPosition2,shadowTexel2,shadowBias2,facing));
    float w3=areaWeight(lightVertexPosition3,shadowTexel3);
    if(w3 >= 0.999 && w1 <= 0.0 && w2 <= 0.0) return mix(0.15,1.0,filteredShadow(shadowMap3,lightVertexPosition3,shadowTexel3,shadowBias3,facing));
    if(w3>0.0) v=mix(v,filteredShadow(shadowMap3,lightVertexPosition3,shadowTexel3,shadowBias3,facing),w3);
    if(w2>0.0) v=mix(v,filteredShadow(shadowMap2,lightVertexPosition2,shadowTexel2,shadowBias2,facing),w2);
    if(w1>0.0) v=mix(v,filteredShadow(shadowMap1,lightVertexPosition1,shadowTexel1,shadowBias1,facing),w1);
    return mix(0.15,1.0,clamp(v,0.0,1.0));
}

/////////////////////////////////////////////////////



void main()
{
    mediump float shadowValue = max(0.75, calcShadowValue(max(dot(normalize(outNormal),normalize(eyeLightDirection)),0.0)));
    mediump vec4 dudvValue = texture2D(dudvMap, outUV);
    dudvValue = normalize(dudvValue * 2.0 - 1.0) / 5.0;

    mediump vec4 N = texture2D(normalMap, outUV);
    N = N * 2.0 - 1.0;
    N.a = 0.0;

    mediump vec4 L = normalize(lightTangetSpace);
    mediump float NdotL = max(dot(N,L), 0.0);
    mediump vec4 E = normalize(-viewTangetSpace);
    mediump vec4 HV = normalize( lightTangetSpace + E);
    mediump float NdotHV = max( dot( N,HV),0.0 );

    //vec4 localView = -normalize(viewTangetSpace);
    //float NdotHV = max(0.0, dot(lightReflection, localView) );
    mediump vec4 lightReflection = normalize( reflect(-lightTangetSpace, N) );
    mediump vec4 invFresnelTerm = vec4( dot(N, lightReflection ) );

    mediump vec4 fresnelTerm = 1.0 - invFresnelTerm;

    mediump vec4 scrnCoord = gl_FragCoord * vec4(dims, 0.0, 1.0) + dudvValue;
    scrnCoord = clamp(scrnCoord, 0.0, 1.0);

    mediump vec4 reflectionColor =	texture2D(reflectionMap, scrnCoord.xy) * fresnelTerm * shadowValue;
    mediump vec4 seaColor = (material.ambient + material.diffuse) * invFresnelTerm;

    mediump vec4 specular = material.specular * pow(NdotHV, material.shininess ) / (length(L)*1.5);

    gl_FragColor = mix(reflectionColor, seaColor, 0.75);
    gl_FragColor.rgb *= environmentTint;
    gl_FragColor.rgb += specular.rgb * sunStrength;
    highp float distanceMetres = length(outPosition);
    mediump float nearFog = smoothstep(0.18, 0.8, weatherFog);
    mediump float haze = weatherHaze * smoothstep(mix(10000.0, 400.0, nearFog),
                                                 mix(32000.0, 6000.0, nearFog), distanceMetres);
    mediump float extinction = weatherVisibility > 0.0
        ? 1.0 - exp(-3.0 * distanceMetres / weatherVisibility) : 0.0;
    gl_FragColor.rgb = mix(gl_FragColor.rgb, weatherMist, max(haze, extinction));
}
