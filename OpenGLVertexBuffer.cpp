#include "stdafx.h"
#include <QtGui/qopengl.h>
#include "OpenGLVertexBuffer.h"

OpenGLVertexBuffer::OpenGLVertexBuffer()
{
	_id = 0;
	_target = 0;
}

OpenGLVertexBuffer::~OpenGLVertexBuffer(void)
{
	deleteBuffer();
}

void OpenGLVertexBuffer::deleteBuffer()
{
	if( _id )
	{
        glFunctions().glDeleteBuffers( 1, &_id );
		_id = 0;
		_target = 0;
    }
}

bool OpenGLVertexBuffer::generateArrayBuffer()
{
    return generateBuffer(GL_ARRAY_BUFFER);
}

bool OpenGLVertexBuffer::generateElementArrayBuffer()
{
    return generateBuffer(GL_ELEMENT_ARRAY_BUFFER);
}

bool OpenGLVertexBuffer::generateBuffer(GLuint target)
{
    if( _id != 0)
        glFunctions().glDeleteBuffers(1, &_id);

    glFunctions().glGenBuffers( 1, &_id );
	_target = target;

	return _id > 0;
}

bool OpenGLVertexBuffer::bufferData( int size, const GLvoid* data, unsigned int usage )
{
	bind();
    glFunctions().glBufferData(_target, size, data, usage );
	return glGetError() == 0;
}

OpenGLVertexBuffer::operator bool() const
{
	return _id != 0;
}


unsigned int OpenGLVertexBuffer::getId() const
{
    return _id;
}

void OpenGLVertexBuffer::bind()
{
    glFunctions().glBindBuffer( _target, _id );
}

void OpenGLVertexBuffer::unBindArray()
{
    glFunctions().glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void OpenGLVertexBuffer::unBindElementArray()
{
    glFunctions().glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
}
