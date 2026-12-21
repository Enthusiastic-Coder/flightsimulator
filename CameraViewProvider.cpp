#include "stdafx.h"
#include "CameraViewProvider.h"
#include "CameraView.h"

CameraViewProvider::CameraViewProvider(int count) : _views(count + 1), _maxViewCount(count)
{
}

void CameraViewProvider::selectView(int index)
{
    if (index >= 0 && index <= _maxViewCount)
        _viewIdx = index;
}

CameraView* CameraViewProvider::getCameraView(unsigned int idx)
{
    return &_views.at(idx);
}

bool CameraViewProvider::nextView()
{
    if( ++_viewIdx > _maxViewCount)
        _viewIdx = 0;
    return _viewIdx != 0;
}

bool CameraViewProvider::prevView()
{
    if( --_viewIdx < 0)
        _viewIdx = _maxViewCount;
    return _viewIdx != 0;
}

void CameraViewProvider::updateCameraView()
{
}

int CameraViewProvider::curViewIdx() const
{
    return _viewIdx;
}

CameraView *CameraViewProvider::getCameraView()
{
    return getCameraView(curViewIdx());
}

std::string CameraViewProvider::getCameraDescription() const
{
    return _views[curViewIdx()].getDescription();
}

void CameraViewProvider::persistReadState(FILE *fPersistFile)
{
    for( int i = 1; i <= _maxViewCount; ++i)
        _views[i].persistReadState(fPersistFile);

}

void CameraViewProvider::persistWriteState(FILE *fPersistFile)
{
    for( int i = 1; i <= _maxViewCount; ++i)
        _views[i].persistWriteState(fPersistFile);

}

void CameraViewProvider::persistReadState(const QJsonObject& doc)
{
    for( int i = 1; i <= _maxViewCount; ++i)
        _views[i].persistReadState(doc);
}

void CameraViewProvider::persistWriteState(QJsonObject& doc)
{   
    for( int i = 1; i <= _maxViewCount; ++i)
        _views[i].persistWriteState(doc);
}
