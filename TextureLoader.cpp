#include "stdafx.h"
#include "TextureLoader.h"

#include <QImage>
#include <QtLogging>
#include <Serializable.h>

namespace TextureLoader
{
bool loadTexture(QOpenGLTexture& texture, const std::string& filename,
                 QOpenGLTexture::Filter minification, QOpenGLTexture::Filter magnification,
                 QOpenGLTexture::WrapMode wrap)
{
    texture.destroy();
    QImage image(QString::fromStdString(filename));
    if (image.isNull())
    {
        qWarning("Could not load texture: %s", filename.c_str());
        return false;
    }

    GLint maximumSize = 0;
    glGetIntegerv(GL_MAX_TEXTURE_SIZE, &maximumSize);
    if (maximumSize > 0 && qMax(image.width(), image.height()) > maximumSize)
        image = image.scaled(maximumSize, maximumSize, Qt::KeepAspectRatio, Qt::SmoothTransformation);

    image = image.convertToFormat(QImage::Format_RGBA8888);
#if QT_VERSION >= QT_VERSION_CHECK(6, 9, 0)
    image.flip(Qt::Vertical);
#else
    image = image.mirrored();
#endif
    if (image.isNull() || !texture.create())
        return false;

    const bool mipmaps = minification != QOpenGLTexture::Linear && minification != QOpenGLTexture::Nearest;
    texture.setFormat(QOpenGLTexture::RGBA8_UNorm);
    texture.setSize(image.width(), image.height());
    texture.setMipLevels(mipmaps ? texture.maximumMipLevels() : 1);
    texture.setAutoMipMapGenerationEnabled(false);
    texture.setMinMagFilters(minification, magnification);
    texture.setWrapMode(wrap);
    texture.allocateStorage(QOpenGLTexture::RGBA, QOpenGLTexture::UInt8);
    if (texture.isStorageAllocated())
    {
        texture.setData(0, QOpenGLTexture::RGBA, QOpenGLTexture::UInt8, image.constBits());
        if (mipmaps)
            texture.generateMipMaps();
        if (glGetError() == GL_NO_ERROR)
            return true;
    }

    qWarning("Could not upload texture: %s", filename.c_str());
    texture.destroy();
    return false;
}

bool allocateRenderTexture(QOpenGLTexture& texture, int width, int height, QOpenGLTexture::TextureFormat format)
{
    texture.destroy();
    if (width <= 0 || height <= 0 || !texture.create())
        return false;

    const bool depth = format == QOpenGLTexture::D24;
    texture.setFormat(format);
    texture.setSize(width, height);
    texture.setMipLevels(1);
    texture.setAutoMipMapGenerationEnabled(false);
#ifdef ANDROID
    texture.setWrapMode(QOpenGLTexture::ClampToEdge);
    const auto filter = depth ? QOpenGLTexture::Nearest : QOpenGLTexture::Linear;
#else
    texture.setWrapMode(QOpenGLTexture::ClampToBorder);
    const auto filter = QOpenGLTexture::Linear;
#endif
    texture.setMinMagFilters(filter, filter);
    if (depth)
        texture.setComparisonMode(QOpenGLTexture::CompareNone);
    texture.allocateStorage(depth ? QOpenGLTexture::Depth : QOpenGLTexture::RGBA,
                            depth ? QOpenGLTexture::UInt32 : QOpenGLTexture::UInt8);
    const bool allocated = glGetError() == GL_NO_ERROR && texture.isStorageAllocated();
    if (!allocated)
        texture.destroy();
    return allocated;
}

// Terrain and mesh caches store the original versioned texture descriptor.
TextureFile readTexture(IReadStream& stream, QOpenGLTexture& texture)
{
    TextureFile file;
    int major = 0, minor = 0;
    int minification = GL_LINEAR;
    int wrap = GL_REPEAT;
    stream.Read(major);
    stream.Read(minor);
    stream.Read(file.filename);
    stream.Read(minification);
    stream.Read(wrap);

    file.minification = static_cast<QOpenGLTexture::Filter>(minification);
    file.wrap = static_cast<QOpenGLTexture::WrapMode>(wrap);
    if (file.filename.empty())
        texture.destroy();
    else
        loadTexture(texture, file.filename, file.minification, QOpenGLTexture::Linear, file.wrap);
    return file;
}

void writeTexture(IWriteStream& stream, const TextureFile& file)
{
    stream.Write(int(1));
    stream.Write(int(0));
    stream.Write(file.filename);
    stream.Write(static_cast<int>(file.minification));
    stream.Write(static_cast<int>(file.wrap));
}
}
