attribute vec3 vertexIn;
attribute vec2 textureIn;
uniform mat4 modelViewProjectionMatrix;
varying vec2 casterUV;
void main() {
    casterUV=textureIn;
    gl_Position=modelViewProjectionMatrix*vec4(vertexIn,1.0);
}
