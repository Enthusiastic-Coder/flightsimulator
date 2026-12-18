#include "ShaderFiles.h"

#include <QOpenGLShaderProgram>
#include <QString>
#include <QtLogging>

std::unique_ptr<QOpenGLShaderProgram> loadShaderProgram(const char* vertexPath, const char* fragmentPath)
{
    auto program = std::make_unique<QOpenGLShaderProgram>();
    // QOpenGLShader supplies the desktop highp, mediump and lowp compatibility preamble.
    if (!program->addShaderFromSourceFile(QOpenGLShader::Vertex, QString::fromUtf8(vertexPath)))
    {
        qWarning("Vertex shader %s: %s", vertexPath, qPrintable(program->log()));
        return {};
    }
    if (!program->addShaderFromSourceFile(QOpenGLShader::Fragment, QString::fromUtf8(fragmentPath)))
    {
        qWarning("Fragment shader %s: %s", fragmentPath, qPrintable(program->log()));
        return {};
    }
    if (!program->link())
    {
        qWarning("Shader link failed for %s and %s: %s", vertexPath, fragmentPath, qPrintable(program->log()));
        return {};
    }
    return program;
}
