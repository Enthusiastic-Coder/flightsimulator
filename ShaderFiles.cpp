#include "ShaderFiles.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QOpenGLShaderProgram>
#include <QRegularExpression>
#include <QString>
#include <QtLogging>

namespace
{
bool addFragmentShader(QOpenGLShaderProgram& program, const QString& path)
{
    QFile sourceFile(path);
    if (!sourceFile.open(QIODevice::ReadOnly))
    {
        qWarning("Cannot read fragment shader %s: %s", qPrintable(path), qPrintable(sourceFile.errorString()));
        return false;
    }

    // Expand local shader snippets before submitting GLSL to the desktop driver.
    static const QRegularExpression includeLine(QStringLiteral(R"glsl(^[ \t]*#include[ \t]+"([\w.-]+)"[ \t]*\r?$)glsl"),
                                                QRegularExpression::MultilineOption);
    const auto source = QString::fromUtf8(sourceFile.readAll());
    auto includes = includeLine.globalMatch(source);
    if (!includes.hasNext())
        return program.addShaderFromSourceFile(QOpenGLShader::Fragment, path);
    const auto shaderDir = QFileInfo(path).dir();
    QString expanded;
    qsizetype offset = 0;
    while (includes.hasNext())
    {
        const auto include = includes.next();
        QFile snippet(shaderDir.filePath(include.captured(1)));
        if (!snippet.open(QIODevice::ReadOnly))
        {
            qWarning("Cannot read shader include %s: %s", qPrintable(snippet.fileName()), qPrintable(snippet.errorString()));
            return false;
        }
        expanded += source.mid(offset, include.capturedStart() - offset);
        expanded += QString::fromUtf8(snippet.readAll());
        offset = include.capturedEnd();
    }
    expanded += source.mid(offset);
    return program.addShaderFromSourceCode(QOpenGLShader::Fragment, expanded);
}
}

std::unique_ptr<QOpenGLShaderProgram> loadShaderProgram(const char* vertexPath, const char* fragmentPath)
{
    auto program = std::make_unique<QOpenGLShaderProgram>();
    // QOpenGLShader supplies the desktop highp, mediump and lowp compatibility preamble.
    if (!program->addShaderFromSourceFile(QOpenGLShader::Vertex, QString::fromUtf8(vertexPath)))
    {
        qWarning("Vertex shader %s: %s", vertexPath, qPrintable(program->log()));
        return {};
    }
    if (!addFragmentShader(*program, QString::fromUtf8(fragmentPath)))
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
