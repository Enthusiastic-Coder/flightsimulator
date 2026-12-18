#include "stdafx.h"
#include "OpenGLRenderBuffer.h"
#include <QtGui/qopengl.h>

OpenGLRenderBuffer::OpenGLRenderBuffer() :
	_id(0),
	_target(0)
{
}

OpenGLRenderBuffer::~OpenGLRenderBuffer()
{
	if (_id)
	{
        if (QOpenGLContext::currentContext())
            glFunctions().glDeleteRenderbuffers(1, &_id);
		_id = 0;
		_target = 0;
    }
}

OpenGLRenderBuffer::operator GLuint()
{
    return _id;
}

bool OpenGLRenderBuffer::generateDepth(int width, int height, GLenum target)
{
    if( _id != 0)
        glFunctions().glDeleteRenderbuffers(1, &_id);

    glFunctions().glGenRenderbuffers(1, &_id);

	if (_id == 0)	return false;

    _target = target;

	bind();
    glFunctions().glRenderbufferStorage(_target, GL_DEPTH_COMPONENT, width, height);
    GLenum lastError = glGetError();
	unbind();

    return _id != 0 && lastError == GL_NO_ERROR;;
}

bool OpenGLRenderBuffer::generateStencil(int width, int height, GLenum target)
{
    if( _id != 0)
        glFunctions().glDeleteRenderbuffers(1, &_id);

    glFunctions().glGenRenderbuffers(1, &_id);

    if (_id == 0)	return false;

    _target = target;

    bind();

#ifdef ANDROID
    glFunctions().glRenderbufferStorage(_target, GL_STENCIL_INDEX8, width, height);
#else
    glFunctions().glRenderbufferStorage(_target, GL_STENCIL_INDEX8, width, height);
#endif

    GLenum lastError = glGetError();

    unbind();

    return _id != 0 && lastError == GL_NO_ERROR;
}

bool OpenGLRenderBuffer::generateDepthStencil(int width, int height, GLenum target)
{
    if( _id != 0)
        glFunctions().glDeleteRenderbuffers(1, &_id);

    glFunctions().glGenRenderbuffers(1, &_id);

    if (_id == 0)	return false;

    _target = target;

    bind();
#ifdef ANDROID
    glFunctions().glRenderbufferStorage(_target, GL_DEPTH_STENCIL_OES, width, height);
#else
    glFunctions().glRenderbufferStorage(_target, GL_DEPTH24_STENCIL8, width, height);
#endif
    GLenum lastError = glGetError();

    unbind();

    return _id != 0 && lastError == GL_NO_ERROR;
}

void OpenGLRenderBuffer::bind()
{
    glFunctions().glBindRenderbuffer(_target, _id);
}

void OpenGLRenderBuffer::unbind(GLenum target)
{
    glFunctions().glBindRenderbuffer(target, 0);
}
