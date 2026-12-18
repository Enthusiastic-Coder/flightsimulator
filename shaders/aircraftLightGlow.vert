#ifndef GL_ES
#define lowp
#define mediump
#endif

attribute vec4 vertexIn;
attribute vec4 colorIn;
attribute vec2 textureIn;

varying lowp vec4 glowColor;
varying mediump vec2 glowOffset;
varying highp float glowRange;

void main()
{
    gl_Position = vertexIn;
    glowColor = colorIn;
    glowOffset = textureIn;
    glowRange = vertexIn.w;
}
