attribute vec3 vertexIn;
uniform mat4 modelViewProjectionMatrix;
varying highp vec3 skyPosition;

void main()
{
    skyPosition = vertexIn;
    gl_Position = modelViewProjectionMatrix * vec4(vertexIn, 1.0);
}
