#version 120
attribute vec3 vertexIn;
attribute vec2 textureIn;
uniform mat4 modelViewProjectionMatrix;
uniform mat4 modelViewMatrix;
uniform mat3 normalMatrix;
uniform vec2 oceanTileOrigin;
uniform vec2 oceanUVToMetres;
uniform mat4 lightModelViewProjectionMatrix1;
uniform mat4 lightModelViewProjectionMatrix2;
uniform mat4 lightModelViewProjectionMatrix3;
varying vec3 eyePosition;
varying vec3 eyeEast, eyeNorth, eyeUp;
varying vec2 oceanPoint;
varying vec4 shadowOne, shadowTwo, shadowThree;
void main() {
    vec4 p = vec4(vertexIn,1.0);
    gl_Position = modelViewProjectionMatrix*p;
    eyePosition = (modelViewMatrix*p).xyz;
    eyeEast = normalize(normalMatrix*vec3(1.0,0.0,0.0));
    eyeNorth = normalize(normalMatrix*vec3(0.0,0.0,-1.0));
    eyeUp = normalize(normalMatrix*vec3(0.0,1.0,0.0));
    oceanPoint = oceanTileOrigin + textureIn*oceanUVToMetres;
    shadowOne = lightModelViewProjectionMatrix1*p;
    shadowTwo = lightModelViewProjectionMatrix2*p;
    shadowThree = lightModelViewProjectionMatrix3*p;
}
