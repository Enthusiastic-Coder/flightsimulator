#pragma once

#include <QtGui/qopengl.h>
#include <map>

class QOpenGLTexture;

class OpenGLTextureManager
{
public:
	~OpenGLTextureManager();

	static OpenGLTextureManager& get();

	struct MapEntry
	{
		MapEntry();
		size_t refCount;
		int minification;
		QOpenGLTexture* texture;
		bool operator==(GLuint id) const;
	};

	void release(std::string filename);
	QOpenGLTexture* getImage(std::string filename, int minification=GL_LINEAR, int wrapMode= GL_REPEAT);

private:
	OpenGLTextureManager();

	std::map<std::string, MapEntry*> _map;
};
