#pragma once

#include <memory>

class QOpenGLShaderProgram;

std::unique_ptr<QOpenGLShaderProgram> loadShaderProgram(const char* vertexPath, const char* fragmentPath);
