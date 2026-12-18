#include "stdafx.h"
#include "TextureManager.h"

#include "TextureLoader.h"
#include <memory>


OpenGLTextureManager::OpenGLTextureManager()
{
}

OpenGLTextureManager::~OpenGLTextureManager()
{
}

OpenGLTextureManager& OpenGLTextureManager::get()
{
	static OpenGLTextureManager m;
	return m;
}

void OpenGLTextureManager::release(std::string filename)
{
    const auto entry = _map.find(filename);
    if (entry == _map.end())
        return;

    auto* shared = entry->second;
    if (--shared->refCount == 0)
    {
        delete shared->texture;
        delete shared;
        _map.erase(entry);
    }
}

QOpenGLTexture* OpenGLTextureManager::getImage(std::string filename, int minification, int wrapMode)
{
    std::map<std::string, MapEntry*>::iterator it = _map.find(filename);

    MapEntry *me ={};

    if (it != _map.end())
        me = it->second;

    if (me == nullptr)
	{
        std::unique_ptr<QOpenGLTexture> tex = std::make_unique<QOpenGLTexture>(QOpenGLTexture::Target2D);
        if (TextureLoader::loadTexture(*tex, filename, static_cast<QOpenGLTexture::Filter>(minification),
                                       QOpenGLTexture::Linear, static_cast<QOpenGLTexture::WrapMode>(wrapMode)))
		{
			me = new MapEntry;
			me->texture = tex.release();
			me->minification = minification;
			_map[filename] = me;
		}
	}

    if (me == nullptr)
    {
        return nullptr;
    }

	++me->refCount;
	return me->texture;
}

OpenGLTextureManager::MapEntry::MapEntry() :
	refCount(0),
    minification(GL_NEAREST),
    texture(0)
{
}

bool OpenGLTextureManager::MapEntry::operator==(GLuint id) const
{
	return texture->textureId() == id;
}
