uniform sampler2D texID;
uniform int useTex;
varying vec2 casterUV;
void main() {
    if(useTex!=0 && texture2D(texID,casterUV).a<0.01) discard;
    float z=gl_FragCoord.z*0.1;
    gl_FragColor=vec4(z,z,z,1.0);
}
