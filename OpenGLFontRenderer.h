#pragma once

class OpenGLFontTexture;
class Renderer;
class QOpenGLShaderProgram;

#include <jibbs/math/MathSupport.h>
#include <string>
#include "OpenGLFontMeshBuilder.h"

class OpenGLFontRenderer
{
public:
	OpenGLFontRenderer(Renderer* r);
    void selectShader(QOpenGLShaderProgram* p);
    void selectFont(OpenGLFontTexture* texture);
    void setColor( const Vector4F& color);
    void beginRender();
    void renderText(int x, int y, std::string str);
    void renderText(int x, int y, char ch);
    void endRender();
private:
	Renderer* _r = nullptr;
    OpenGLFontMeshBuilder _fontMesh;
    Vector4F _color = {1,1,1,1};
    QOpenGLShaderProgram* _shader = 0;
};
