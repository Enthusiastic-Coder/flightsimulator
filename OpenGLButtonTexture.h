#ifndef OPENGLBUTTONTEXTURE_H
#define OPENGLBUTTONTEXTURE_H

#include <QOpenGLTexture>

class OpenGLTextureRenderer2D;

class OpenGLButtonTexture
{
public:
    enum ButtonStatus
    {
        Button_Disabled = 0x1,
        Button_Hover = 0x2,
        Button_Invisible = 0x4
    };

    enum Alignment
    {
        Align_Low,
        Align_Middle,
        Align_High
    };

    bool load(std::string filename);
    bool isButtonUp() const;
    bool isButtonDown() const;
    bool isButtonDisabled() const;
    bool isButtonHover() const;
    bool isButtonVisible() const;

    void setHAlignment(Alignment value);
    void setVAlignment(Alignment value);
    void setColor(Vector4F color);
    void setButtonUp();
    void setButtonDown();
    void setButtonDisabled(bool bDisable);
    void setButtonHover(bool bHover);
    void setButtonVisible(bool bVisible);

    void setPosition( MathSupport<int>::point position);
    void setSize( MathSupport<int>::size size);

    void render(OpenGLTextureRenderer2D* r);
    bool isInside(MathSupport<int>::point pt);

    QOpenGLTexture* texture();

    MathSupport<int>::point position() const;
    MathSupport<int>::size size() const;

private:
    MathSupport<int>::point actualPosition() const;

private:
    QOpenGLTexture _texture{QOpenGLTexture::Target2D};
    MathSupport<int>::point _position;
    MathSupport<int>::size _size;
    ButtonStatus _buttonStatus = {};
    bool _bButtonDown = false;
    Vector4F _color = Vector4F(1,1,1,1);
    Alignment _hAlignment = {};
    Alignment _vAlignment = {};
};

#endif // OPENGLBUTTONTEXTURE_H
