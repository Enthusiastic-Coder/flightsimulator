#version 120
uniform sampler2D reflectionMap, shadowMap1, shadowMap2, shadowMap3;
uniform float oceanSeconds, oceanWindStrength, oceanDaylight, oceanTwilight, oceanOvercast;
uniform vec2 oceanWindTo;
uniform vec3 eyeLightDirection, oceanMoonEye, environmentTint, weatherMist;
uniform float sunStrength, oceanMoonStrength, weatherVisibility, weatherFog, weatherHaze;
uniform vec2 oceanCarrier, oceanCarrierDirection;
uniform vec4 oceanViewport;
uniform float oceanWakeStrength;
varying vec3 eyePosition;
varying vec3 eyeEast, eyeNorth, eyeUp;
varying vec2 oceanPoint;
varying vec4 shadowOne, shadowTwo, shadowThree;
const float TAU=6.28318530718;
vec2 wave(vec2 d,float wavelength,float turns,float slope) {
    float warp=0.6*sin(dot(oceanPoint,vec2(0.031,0.019)))+0.45*sin(dot(oceanPoint,vec2(-0.017,0.039))); float p=TAU*(dot(oceanPoint,d)/wavelength-turns*oceanSeconds/120.0)+warp;
    // Suppress subpixel ripples before they alias at airliner altitude.
    float resolved=1.0-smoothstep(0.8,3.1,fwidth(p));
    float directional=0.35+0.65*pow(abs(dot(d,oceanWindTo)),2.0);
    return d*(slope*cos(p)*resolved*directional);
}
uniform vec2 shadowTexel1;
uniform float shadowBias1;
uniform vec2 shadowTexel2;
uniform float shadowBias2;
uniform vec2 shadowTexel3;
uniform float shadowBias3;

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

float lightMask()
{
    float facing=max(dot(normalize(eyeUp),normalize(eyeLightDirection)),0.0);
    if (sunStrength <= 0.0001) return 1.0;
    float v=1.0;
    float w1=areaWeight(shadowOne,shadowTexel1);
    if(w1 >= 0.999) return mix(0.15,1.0,filteredShadow(shadowMap1,shadowOne,shadowTexel1,shadowBias1,facing));
    float w2=areaWeight(shadowTwo,shadowTexel2);
    if(w2 >= 0.999 && w1 <= 0.0) return mix(0.15,1.0,filteredShadow(shadowMap2,shadowTwo,shadowTexel2,shadowBias2,facing));
    float w3=areaWeight(shadowThree,shadowTexel3);
    if(w3 >= 0.999 && w1 <= 0.0 && w2 <= 0.0) return mix(0.15,1.0,filteredShadow(shadowMap3,shadowThree,shadowTexel3,shadowBias3,facing));
    if(w3>0.0) v=mix(v,filteredShadow(shadowMap3,shadowThree,shadowTexel3,shadowBias3,facing),w3);
    if(w2>0.0) v=mix(v,filteredShadow(shadowMap2,shadowTwo,shadowTexel2,shadowBias2,facing),w2);
    if(w1>0.0) v=mix(v,filteredShadow(shadowMap1,shadowOne,shadowTexel1,shadowBias1,facing),w1);
    return mix(0.15,1.0,clamp(v,0.0,1.0));
}
float wake() {
    vec2 delta=oceanPoint-oceanCarrier;
    float aft=-dot(delta,oceanCarrierDirection)-150.0;
    float side=abs(dot(delta,vec2(-oceanCarrierDirection.y,oceanCarrierDirection.x)));
    float width=10.0+max(aft,0.0)*0.13;
    float band=exp(-pow((side-width)/max(3.0,width*0.14),2.0));
    float core=0.45*exp(-pow(side/max(5.0,width*0.4),2.0));
    float flecks=0.55+0.45*sin(aft*0.14+sin(side*0.7)+TAU*oceanSeconds/120.0*31.0);
    float fade=smoothstep(0.0,20.0,aft)*(1.0-smoothstep(180.0,650.0,aft));
    return clamp((band+core)*fade*flecks*oceanWakeStrength,0.0,0.8);
}
void main() {
    float dist=length(eyePosition);
    vec3 up=normalize(eyeUp);
    vec3 view=normalize(-eyePosition);
    vec2 slope=wave(vec2(0.80,0.60),41.0,23.0,0.035)
          +wave(vec2(-0.60,0.80),27.0,29.0,0.028)
          +wave(vec2(0.97,0.24),15.0,38.0,0.030)
          +wave(vec2(0.28,-0.96),9.7,48.0,0.026)
          +wave(vec2(-0.94,-0.34),5.3,66.0,0.023)
          +wave(vec2(0.48,0.88),3.1,83.0,0.020)
          +wave(vec2(-0.13,0.99),1.7,109.0,0.017)
          +wave(vec2(0.67,-0.74),0.9,145.0,0.012);

float flatFacing=clamp(dot(up,view),0.0,1.0);

slope*=mix(0.25,1.2,oceanWindStrength)
      *mix(0.45,1.0,smoothstep(0.015,0.20,flatFacing));
    vec3 n=normalize(up-slope.x*normalize(eyeEast)-slope.y*normalize(eyeNorth));
    float facing=mix(flatFacing,clamp(dot(n,view),0.0,1.0),0.4);
    float fresnel=0.0204+0.9796*pow(1.0-facing,5.0);
    vec3 reflected=reflect(-view,n);
    float elevation=max(0.0,dot(reflected,up));
    vec3 horizon=mix(vec3(0.018,0.026,0.043),vec3(0.47,0.62,0.73),oceanDaylight);
    horizon=mix(horizon,vec3(0.58,0.31,0.19),0.4*oceanTwilight*(1.0-oceanOvercast));
    vec3 zenith=mix(vec3(0.006,0.011,0.025),vec3(0.11,0.31,0.53),oceanDaylight);
    vec3 sky=mix(horizon,zenith,smoothstep(0.0,0.75,elevation));
    sky=mix(sky,vec3(0.32,0.36,0.39)*mix(0.12,1.0,oceanDaylight),oceanOvercast*0.8);
    vec2 uv=(gl_FragCoord.xy-oceanViewport.xy)/oceanViewport.zw;
    vec2 bend=slope*0.012;
    vec2 sampleUV=clamp(uv+bend,vec2(0.002),vec2(0.998));
    vec4 reflection=texture2D(reflectionMap,sampleUV);
    float edge=smoothstep(0.0,0.04,min(min(uv.x,uv.y),min(1.0-uv.x,1.0-uv.y)));
    // Clear reflection alpha is zero. Existing reflected models supply the mask.
    sky=mix(sky,reflection.rgb,clamp(reflection.a*edge,0.0,1.0));
    vec3 water=vec3(0.026,0.115,0.16)*mix(vec3(0.09,0.11,0.16),max(environmentTint,vec3(0.18)),oceanDaylight);
    water*=0.93+0.12*clamp(length(slope)*3.0,0.0,1.0);
    vec3 l=normalize(eyeLightDirection);
    vec3 m=normalize(oceanMoonEye);
    float exponent=mix(150.0,40.0,oceanWindStrength);
    float sunGlint=pow(max(0.0,dot(reflected,l)),exponent)*sunStrength*max(0.0,dot(n,l));
    float moonGlint=pow(max(0.0,dot(reflected,m)),96.0)*oceanMoonStrength*max(0.0,dot(n,m));
    float shade=lightMask();
    vec3 colour=mix(water*(0.55+0.45*shade),sky,fresnel);
    colour+=vec3(1.0,0.8,0.55)*sunGlint*shade*1.5+vec3(0.44,0.56,0.83)*moonGlint*0.55;
    colour=mix(colour,vec3(0.65,0.76,0.78)*mix(0.12,1.0,oceanDaylight),wake());
    float fog=1.0-exp(-dist*2.3/max(500.0,weatherVisibility));
    fog=max(fog,clamp(weatherFog+weatherHaze*0.3,0.0,1.0)*(1.0-exp(-dist/3500.0)));
    colour=mix(colour,mix(horizon,weatherMist,clamp(weatherFog+weatherHaze,0.0,1.0)),clamp(fog,0.0,1.0));
    gl_FragColor=vec4(clamp(colour,0.0,1.0),1.0);
}

