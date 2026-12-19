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
    float p=TAU*(dot(oceanPoint,d)/wavelength-turns*oceanSeconds/120.0);
    // Suppress subpixel ripples before they alias at airliner altitude.
    float resolved=1.0-smoothstep(0.8,3.1,fwidth(p));
    float directional=0.35+0.65*pow(abs(dot(d,oceanWindTo)),2.0);
    return d*(slope*cos(p)*resolved*directional);
}
float shadowTap(sampler2D s,vec3 p) {
    return mix(0.32,1.0,step(p.z-0.0015,texture2D(s,p.xy).r));
}
bool inMap(vec3 p) {
    return p.x>0.008 && p.x<0.992 && p.y>0.008 && p.y<0.992 && p.z>0.0 && p.z<1.0;
}
float lightMask() {
    vec3 a=shadowOne.xyz/shadowOne.w;
    vec3 b=shadowTwo.xyz/shadowTwo.w;
    vec3 c=shadowThree.xyz/shadowThree.w;
    if(inMap(a)) return shadowTap(shadowMap1,a);
    if(inMap(b)) return shadowTap(shadowMap2,b);
    if(inMap(c)) return shadowTap(shadowMap3,c);
    return 1.0;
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
    vec2 slope=wave(vec2(0.8,0.6),54.0,20.0,0.10)
              +wave(vec2(-0.6,0.8),23.0,31.0,0.13)
              +wave(vec2(1.0,0.0),8.0,53.0,0.10)
              +wave(vec2(0.28,-0.96),2.7,91.0,0.075)
              +wave(vec2(-0.96,-0.28),0.83,149.0,0.055);
    slope*=mix(0.25,1.65,oceanWindStrength);
    vec3 n=normalize(up-slope.x*normalize(eyeEast)-slope.y*normalize(eyeNorth));
    float facing=clamp(dot(n,view),0.0,1.0);
    float fresnel=0.0204+0.9796*pow(1.0-facing,5.0);
    vec3 reflected=reflect(-view,n);
    float elevation=max(0.0,dot(reflected,up));
    vec3 horizon=mix(vec3(0.018,0.026,0.043),vec3(0.47,0.62,0.73),oceanDaylight);
    horizon=mix(horizon,vec3(0.58,0.31,0.19),0.4*oceanTwilight*(1.0-oceanOvercast));
    vec3 zenith=mix(vec3(0.006,0.011,0.025),vec3(0.11,0.31,0.53),oceanDaylight);
    vec3 sky=mix(horizon,zenith,sqrt(elevation));
    sky=mix(sky,vec3(0.32,0.36,0.39)*mix(0.12,1.0,oceanDaylight),oceanOvercast*0.8);
    vec2 uv=(gl_FragCoord.xy-oceanViewport.xy)/oceanViewport.zw;
    vec2 bend=slope*0.025;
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
