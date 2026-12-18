#pragma once

#include <QOpenGLContext>
#include <QOpenGLExtraFunctions>

// Qt owns the entry points for the current rendering context.
inline QOpenGLExtraFunctions& glFunctions()
{
    return *QOpenGLContext::currentContext()->extraFunctions();
}
