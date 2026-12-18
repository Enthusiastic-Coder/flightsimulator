#include "stdafx.h"
#include "OpenGLSliderControl.h"
#include <QPainter>
#include <algorithm>


void OpenGLSliderControl::onSize(int cx, int cy)
{
    _cx = cx;
    _cy = cy;
    updateLayout();
}

void OpenGLSliderControl::setDimensions(OpenGLSliderControl::Orientation o, float U, float V, float dU, float dV)
{
    _orientation = o;
    _u = U;
    _V = V;
    _dU = dU;
    _dV = dV;
    updateLayout();
}

void OpenGLSliderControl::setThumbThickness(float v)
{
    _thumbThickness = v;
}

void OpenGLSliderControl::setHAlignment(OpenGLSliderControl::Alignment alignment)
{
    _hAlignment = alignment;
    updateLayout();
}

void OpenGLSliderControl::setVAlignment(OpenGLSliderControl::Alignment alignment)
{
    _vAlignment = alignment;
    updateLayout();
}

void OpenGLSliderControl::setColor(Vector4F color)
{
    _color = color;
}

void OpenGLSliderControl::setRange(float low, float high)
{
    _min = low;
    _max = high;
}

void OpenGLSliderControl::setValue(float value)
{
    _value = value;
}

void OpenGLSliderControl::setTickValue(float value)
{
    _tickValue = value;
}

void OpenGLSliderControl::setRateValue(float rate)
{
    _rateOfValue = rate;
}

void OpenGLSliderControl::handleMouseUp(MathSupport<int>::point pt)
{
    _bMouseDown = false;
}

bool OpenGLSliderControl::handleMouseMove(MathSupport<int>::point pt)
{
    if(_bMouseDown)
        return handleMouseDown(pt);
    else
        return false;
}

bool OpenGLSliderControl::handleMouseDown(MathSupport<int>::point pt)
{
    if( !isInside(pt))
        return false;

    _bMouseDown = true;

    if( _orientation == Orient_Horizontal)
        _value = _max - float(pt.x - _position.x) / _size.width * (_max - _min) ;
    else
        _value = _max - float(pt.y - _position.y) / _size.height * (_max - _min) ;

    return true;
}

bool OpenGLSliderControl::isInside(MathSupport<int>::point pt)
{
    if( pt.x < _position.x )
        return false;
    if( pt.x > _position.x + _size.width)
        return false;
    if( pt.y < _position.y )
        return false;
    if( pt.y > _position.y + _size.height)
        return false;

    return true;
}

void OpenGLSliderControl::update(float dt)
{
    // update current value to match value based on dt

    float dRateValue = _rateOfValue * dt;
    float dValue = _value - _currentValue;
    float dFinalRateValue = std::min(std::fabs(dValue), dRateValue);
    if( dValue < 0.0f)  dFinalRateValue = -dFinalRateValue;
    _currentValue += dFinalRateValue;
}

void OpenGLSliderControl::updateLayout()
{
    // use all state to decide how to position control
    _position = toScrn(_u, _V);
    MathSupport<int>::point pos = toScrn(_u +_dU, _V + _dV);
    _size.width = pos.x - _position.x;
    _size.height = pos.y - _position.y;

    if(_hAlignment == Align_Middle)
        _position.x -= _size.width /2;
    else if( _hAlignment == Align_High)
        _position.x -= _size.width+1;

    if(_vAlignment == Align_Middle)
        _position.y -= _size.height /2;
    else if( _vAlignment == Align_High)
        _position.y -= _size.height+1;
}

MathSupport<int>::point OpenGLSliderControl::toScrn(float U, float V)
{
    MathSupport<float>::point fPt = {_cx * U, _cy * V};
    MathSupport<int>::point pt = { fPt.x, fPt.y};
    return pt;
}

void OpenGLSliderControl::paint(QPainter& painter, qreal deviceScale) const
{
    if (_size.width <= 0 || _size.height <= 0 || _max <= _min)
        return;

    const QRectF bounds(_position.x / deviceScale, _position.y / deviceScale,
                        _size.width / deviceScale, _size.height / deviceScale);
    const bool horizontal = _orientation == Orient_Horizontal;
    const auto at = [&](float value) {
        const qreal fraction = std::clamp((value - _min) / (_max - _min), 0.0f, 1.0f);
        return horizontal ? bounds.right() - fraction * bounds.width()
                          : bounds.bottom() - fraction * bounds.height();
    };

    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(22, 32, 44, 232));
    painter.drawRoundedRect(bounds, 6, 6);

    if (_tickValue > 0.0f)
    {
        painter.setPen(QColor(152, 183, 206));
        for (float value = _min + _tickValue; value < _max; value += _tickValue)
        {
            const qreal position = at(value);
            if (horizontal)
                painter.drawLine(QPointF(position, bounds.top() + 4), QPointF(position, bounds.top() + 8));
            else
                painter.drawLine(QPointF(bounds.left() + 4, position), QPointF(bounds.left() + 8, position));
        }
    }

    const qreal thickness = std::min(12.0, 2.0 * _thumbThickness *
                                     (horizontal ? bounds.width() : bounds.height()));
    const auto thumb = [&](float value) {
        const qreal position = at(value);
        return horizontal ? QRectF(position - thickness / 2, bounds.top(), thickness, bounds.height())
                          : QRectF(bounds.left(), position - thickness / 2, bounds.width(), thickness);
    };
    painter.setClipRect(bounds);
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(96, 194, 239));
    painter.drawRoundedRect(thumb(_currentValue), 4, 4);
    painter.setPen(QColor(235, 243, 251));
    painter.setBrush(Qt::NoBrush);
    painter.drawRoundedRect(thumb(_value), 4, 4);
    painter.restore();
}

float OpenGLSliderControl::getCurrentValue() const
{
    return _currentValue;
}

float OpenGLSliderControl::getValue() const
{
    return _value;
}

