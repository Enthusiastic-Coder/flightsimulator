#pragma once

#include <QOpenGLTexture>
#include <string>

struct IReadStream;
struct IWriteStream;

namespace TextureLoader
{
bool loadTexture(QOpenGLTexture& texture, const std::string& filename,
                 QOpenGLTexture::Filter minification = QOpenGLTexture::Linear,
                 QOpenGLTexture::Filter magnification = QOpenGLTexture::Linear,
                 QOpenGLTexture::WrapMode wrap = QOpenGLTexture::Repeat);
bool allocateRenderTexture(QOpenGLTexture& texture, int width, int height,
                           QOpenGLTexture::TextureFormat format);
struct TextureFile
{
    std::string filename;
    QOpenGLTexture::Filter minification = QOpenGLTexture::Linear;
    QOpenGLTexture::WrapMode wrap = QOpenGLTexture::Repeat;
};

TextureFile readTexture(IReadStream& stream, QOpenGLTexture& texture);
void writeTexture(IWriteStream& stream, const TextureFile& file);
}
