#ifndef GL_ES
#define lowp
#define mediump
#endif

attribute vec4 vertexIn;
attribute vec4 colorIn;
attribute vec2 textureIn;

varying lowp vec4 glowColor;
varying mediump vec2 glowOffset;

void main()
{
    gl_Position = vertexIn;
    glowColor = colorIn;
    glowOffset = textureIn;
}
