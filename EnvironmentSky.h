#pragma once

#include <QOpenGLShaderProgram>
#include <QOpenGLBuffer>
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

    std::unique_ptr<QOpenGLShaderProgram> _liveProgram;
    std::unique_ptr<QOpenGLShaderProgram> _staticProgram;
    QOpenGLBuffer _vertices;
    QOpenGLBuffer _uvs;
    SkyDome _dome{50, 20, 25, true};
    std::array<std::unique_ptr<QOpenGLTexture>, 6> _textures;
    QString _loadedPreset;
};
