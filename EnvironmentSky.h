#pragma once

#include "OpenGLShaderProgram.h"
#include "OpenGLVertexBuffer.h"
#include "SkyDome.h"

#include <QOpenGLTexture>
#include <QStringList>
#include <array>
#include <memory>

class Renderer;
class OpenGLPipeline;
struct SkyConditions;
struct WeatherVisibility;

class EnvironmentSky
{
public:
    static QStringList presets();
    bool initialise();
    void release();
    void render(Renderer& renderer, OpenGLPipeline& pipeline, const QString& preset, const SkyConditions& sky, const WeatherVisibility& visibility);

private:
    bool loadPreset(const QString& preset);

    OpenGLShaderProgram _liveProgram;
    OpenGLShaderProgram _staticProgram;
    OpenGLVertexBuffer _vertices;
    OpenGLVertexBuffer _uvs;
    SkyDome _dome{50, 20, 25, true};
    std::array<std::unique_ptr<QOpenGLTexture>, 6> _textures;
    QString _loadedPreset;
};
