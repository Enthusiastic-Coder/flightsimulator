#include "stdafx.h"
#include "EnvironmentSky.h"
#include "EnvironmentalClock.h"
#include "OpenGLPipeline.h"
#include "OpenGLRenderer.h"

#include <QImage>
#include <QtLogging>
#include <algorithm>

QStringList EnvironmentSky::presets()
{
    return {QStringLiteral("SkyLive"), QStringLiteral("TropicalSunnyDay"), QStringLiteral("CloudyLightRays"),
            QStringLiteral("SunSet"), QStringLiteral("DarkStormy"), QStringLiteral("ThickCloudsWater"),
            QStringLiteral("FullMoon"), QStringLiteral("CloudyDomeDay"), QStringLiteral("CloudyDomeNight")};
}

bool EnvironmentSky::initialise()
{
    if (!_liveProgram.loadFiles("shaders/liveSky.vert", "shaders/liveSky.frag"))
    {
        qWarning("SkyLive shader: %s", _liveProgram.getError().c_str());
        return false;
    }
    if (!_staticProgram.loadFiles("shaders/skyLineShader.vert", "shaders/skyLineShader.frag"))
    {
        qWarning("Static sky shader: %s", _staticProgram.getError().c_str());
        return false;
    }

    // Cube faces and texture orientation from Tracker's SkyBox::initCube.
    constexpr float cube[][3] = {
        {-50, -50, -50}, {50, -50, -50}, {50, 50, -50}, {-50, 50, -50},
        {-50, -50, 50}, {50, -50, 50}, {50, 50, 50}, {-50, 50, 50}
    };
    constexpr int faces[] = {
        0, 4, 3, 4, 7, 3, 5, 1, 6, 1, 2, 6,
        7, 6, 3, 6, 2, 3, 0, 1, 4, 1, 5, 4,
        4, 5, 7, 5, 6, 7, 1, 0, 2, 0, 3, 2
    };
    constexpr float faceUv[] = {1, 1, 0, 1, 1, 0, 0, 1, 0, 0, 1, 0};
    float vertices[36 * 3];
    float* vertex = vertices;
    for (int index : faces)
        vertex = std::copy_n(cube[index], 3, vertex);
    float uv[36 * 2];
    for (int face = 0; face < 6; ++face)
        std::copy(std::begin(faceUv), std::end(faceUv), uv + face * std::size(faceUv));

    const bool ready = _vertices.generateArrayBuffer() && _vertices.bufferData(sizeof(vertices), vertices, GL_STATIC_DRAW)
        && _uvs.generateArrayBuffer() && _uvs.bufferData(sizeof(uv), uv, GL_STATIC_DRAW);
    OpenGLVertexBuffer::unBindArray();
    return ready;
}

bool EnvironmentSky::loadPreset(const QString& preset)
{
    if (preset == _loadedPreset)
        return true;

    static constexpr const char* faces[] = {"left", "right", "top", "bottom", "front", "back"};
    const bool dome = preset.startsWith(QStringLiteral("CloudyDome"));
    decltype(_textures) textures;
    for (int i = 0; i < (dome ? 1 : 6); ++i)
    {
        const auto path = dome ? QStringLiteral("images/skydome.png")
            : QStringLiteral("skyboxes/%1/%2.jpg").arg(preset, QString::fromLatin1(faces[i]));
        const QImage image(path);
        if (image.isNull())
        {
            qWarning("Could not load sky texture: %s", qPrintable(path));
            return false;
        }
        textures[i] = std::make_unique<QOpenGLTexture>(image);
        if (!textures[i]->isCreated())
            return false;
        textures[i]->setMinMagFilters(QOpenGLTexture::LinearMipMapNearest, QOpenGLTexture::Linear);
        textures[i]->setWrapMode(QOpenGLTexture::ClampToEdge);
    }

    _textures = std::move(textures);
    _loadedPreset = preset;
    return true;
}

void EnvironmentSky::render(Renderer& renderer, OpenGLPipeline& pipeline,
                            const QString& preset, const SkyConditions& sky)
{
    const bool live = preset == QStringLiteral("SkyLive") || !loadPreset(preset);
    renderer.useProgram(live ? _liveProgram : _staticProgram);
    auto& shader = renderer.progId();
    pipeline.bindMatrices(shader);

    if (live)
    {
        shader.sendUniform("sunDirection", sky.sunDirection);
        shader.sendUniform("moonDirection", sky.moonDirection);
        shader.sendUniform("daylight", sky.daylight);
        shader.sendUniform("twilight", sky.twilight);
        // Keep Tracker's seasonal sky layers. Live weather inputs are disabled.
        constexpr float coverage[] = {0.52f, 0.31f, 0.66f, 0.77f, 0.50f};
        constexpr float stretch[] = {1.0f, 0.78f, 1.85f, 1.28f, 1.0f};
        shader.sendUniform("cloudCoverage", coverage[sky.season]);
        shader.sendUniform("cloudStretch", stretch[sky.season]);
        shader.sendUniform("weatherClouds", -1.0f, -1.0f, -1.0f);
        shader.sendUniform("weatherFog", 0.0f);
        shader.sendUniform("weatherTotalCover", 0.0f);
        shader.sendUniform("cloudOpacity", 1.0f);
    }
    else
    {
        shader.sendUniform("texID", 0);
        const float scale = preset == QStringLiteral("CloudyDomeNight") ? 0.25f : 1.0f;
        shader.sendUniform("textColor", scale, scale, scale, 1.0f);
        if (preset.startsWith(QStringLiteral("CloudyDome")))
        {
            _textures[0]->bind();
            _dome.Render(&renderer);
            _textures[0]->release();
            return;
        }
    }

    renderer.bindVertex(Renderer::Vertex, 3, &_vertices);
    renderer.setUseIndex(false);
    renderer.setPrimitiveType(GL_TRIANGLES);
    if (live)
    {
        renderer.setVertexCountOffset(36);
        renderer.Render();
    }
    else
    {
        renderer.bindVertex(Renderer::TexCoord, 2, &_uvs);
        for (int i = 0; i < 6; ++i)
        {
            _textures[i]->bind();
            renderer.setVertexCountOffset(6, i * 6);
            renderer.Render();
        }
        _textures.back()->release();
    }
    renderer.unBindBuffers();
}

void EnvironmentSky::release()
{
    _textures = {};
    _loadedPreset.clear();
    _vertices.deleteBuffer();
    _uvs.deleteBuffer();
    _liveProgram.clear();
    _staticProgram.clear();
}
