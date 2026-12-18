#include "stdafx.h"
#include "QtSimulatorWindow.h"
#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>
#include <QPainter>
#include <QOpenGLPaintDevice>
#include <QSaveFile>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QtLogging>
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
//
//#include "RunwayLites.h"
//#include "LondonGroundTile.h"
//#include "WaterTile.h"
//#include "PerlinNoise.h"
//#include "FlatLifterRigidBody.h"
//#include "RingRoad.h"
//#include "PiccadillyLineTrainARigidBody.h"
//#include "AudiA8RigidBody.h"
//#include "TowTruckRigidBody.h"
//#include "TowBarRigidBody.h"

#include "AirProperties.h"
#include "BA320RigidBody.h"
#include "HeathrowTower.h"
#include "BA320RigidBody.h"
#include "BA380RigidBody.h"
#include "HarrierRigidBody.h"
#include "AircraftCarrierRigidBody.h"
#include "HeathrowRadar.h"
#include "CircularRunwayRigidBody.h"
#include <iostream>

#include "OpenGLFontTexture.h"
#include "OpenGLFontRenderer.h"
#include "OpenGLTextureRenderer2D.h"
#include "OpenGLPainter.h"


#define MS_TO_KTS( value ) fabs(value*3.2808*3600/5280/1.15f)
#define MS_TO_MPH( value ) MS_TO_KTS( value*1.15 )

namespace
{
constexpr int displaySize = PfdRenderer::DesignSize;
constexpr int flightDisplaysWidth = 3 * displaySize;
constexpr int cockpitPanelWidth = flightDisplaysWidth + ThrottleQuadrantRenderer::Width;
const QRectF throttleDesignViewport(flightDisplaysWidth, 0, ThrottleQuadrantRenderer::Width, displaySize);
}

void QtSimulatorWindow::mouseReleaseEvent(QMouseEvent* e)
{
    if (e->button() == Qt::LeftButton && _environment.release(e->position(), environmentViewport()))
    {
        update();
        return;
    }
    if (e->button() == Qt::LeftButton && _throttleDragBody)
    {
        _throttleDragBody = nullptr;
        return;
    }
    const QPoint point = framebufferPoint(e->position());
    _buttonTextureManager.handleMouseUp({point.x(), point.y()});
    _powerSliderControl.handleMouseUp({point.x(), point.y()});
}

void QtSimulatorWindow::wheelEvent(QWheelEvent* e)
{
    constexpr int unitsPerStep = 120;
    _wheelDelta += e->angleDelta().y();
    const int steps = _wheelDelta / unitsPerStep;
    if (steps == 0)
        return;
    _wheelDelta %= unitsPerStep;
    _WorldSystem.onMouseWheel(steps);
    JSONRigidBody *focus = _WorldSystem.focusedRigidBody();
    if (focus)
    {
        focus->getPower(0);
        _powerSliderControl.setValue(focus->getPowerOutput(0));
    }
}

void QtSimulatorWindow::mouseMoveEvent(QMouseEvent* e)
{
    if (_environment.move(e->position(), environmentViewport()))
    {
        update();
        return;
    }
    const QPoint point = framebufferPoint(e->position());
    if (_throttleDragBody && e->buttons().testFlag(Qt::LeftButton))
    {
        dragCockpitThrottle(point.y());
        return;
    }
    _throttleDragBody = nullptr;
    _buttonTextureManager.handleMouseMove({point.x(), point.y()});
    if (!_cockpitView && _powerSliderControl.handleMouseMove({point.x(), point.y()}))
    {
        JSONRigidBody *focus = _WorldSystem.focusedRigidBody();
        if (focus)
            focus->setPower(_powerSliderControl.getValue());
    }
}

void QtSimulatorWindow::mousePressEvent(QMouseEvent* e)
{
    if (e->button() == Qt::LeftButton && _environment.press(e->position(), environmentViewport(), *this))
    {
        update();
        return;
    }
    const QPoint point = framebufferPoint(e->position());
    if (e->button() == Qt::LeftButton && _cockpitThrottleViewport.contains(point))
    {
        const QPointF designPoint(
            (point.x() - _cockpitThrottleViewport.x()) * ThrottleQuadrantRenderer::Width / _cockpitThrottleViewport.width(),
            (point.y() - _cockpitThrottleViewport.y()) * ThrottleQuadrantRenderer::Height / _cockpitThrottleViewport.height());
        if (ThrottleQuadrantRenderer::controlBounds().contains(designPoint))
        {
            auto* focus = _WorldSystem.focusedRigidBody();
            if (focus && focus->getState() != JSONRigidBody::STATE::PLAYBACK)
            {
                _throttleDragBody = focus;
                dragCockpitThrottle(point.y());
            }
            return;
        }
    }
    _buttonTextureManager.handleMouseDown({point.x(), point.y()});
    if (!_cockpitView && _powerSliderControl.handleMouseDown({point.x(), point.y()}))
    {
        JSONRigidBody *focus = _WorldSystem.focusedRigidBody();
        if (focus)
            focus->setPower(_powerSliderControl.getValue());
    }
}

void QtSimulatorWindow::dragCockpitThrottle(int y)
{
    auto* focus = _WorldSystem.focusedRigidBody();
    if (focus != _throttleDragBody || !focus || focus->getState() == JSONRigidBody::STATE::PLAYBACK ||
        _cockpitThrottleViewport.isEmpty())
    {
        _throttleDragBody = nullptr;
        return;
    }
    const double designY = (y - _cockpitThrottleViewport.y()) * ThrottleQuadrantRenderer::Height /
        _cockpitThrottleViewport.height();
    focus->setPower(ThrottleQuadrantRenderer::commandAt(designY));
    update();
}

void QtSimulatorWindow::onSize(int width, int height)
{
    _currentDims = { width, height };
    QtGameLoop::onSize(width, height);
    _textureRenderer.onSize(0,0, width, height);
    _powerSliderControl.onSize(width, height);
    _buttonTextureManager.onSizeLayout();

    for(int i=0; i < 3; ++i)
    {
        OpenGLMatrixStack & mat = OpenGLPipeline::Get(i).GetProjection();
        mat.LoadIdentity();
        mat.SetPerspective(55, float(width)/height, 1, 120000);
    }
}

QtSimulatorWindow::QtSimulatorWindow() :
    _showCursor(true),
    _bUserPolygonLineView(false),
    //_paused(false),
    _framecount(0),
#ifndef LOCATED_AT_LONDON
    _soundDevice(0),
    _soundContext(0),
#endif
    _font(_renderer),
    _textureRenderer(_renderer),
    _buttonTextureManager(&_textureRenderer)

{
    memset( _framerate, 0, sizeof(_framerate) );
    auto* environmentTimer = new QTimer(this);
    connect(environmentTimer, &QTimer::timeout, this, [this] {
        auto& weather = _environment.weather();
        if (!isRunning() && (_environment.clock().isLive() || weather.live || (weather.coverage > 0 && weather.windKnots > 0)))
            update();
    });
    environmentTimer->start(100);
}

QtSimulatorWindow::~QtSimulatorWindow()
{
    delete _renderer;
}

bool QtSimulatorWindow::createFrameBufferAndShaders()
{
    if (!_simpleShaderProgram.loadFiles("shaders/simpleShader.vert", "shaders/simpleShader.frag"))
    {
        qInfo("%s %s", _simpleShaderProgram.getError().c_str(), "simpleShader Failed" );
        return false;
    }

#ifdef LOCATED_AT_LONDON
    if (!_shadowShaderProgram.loadFiles("shaders/shadowShader-mobile.vert", "shaders/shadowShader-mobile.frag"))
    {
        qInfo("%s %s", _shadowShaderProgram.getError().c_str(), "shadowShader-mobile Failed");
        return false;
    }
#else
    if (!_shadowShaderProgram.loadFiles("shaders/shadowShader.vert", "shaders/shadowShader.frag"))
    {
        qInfo("%s %s", _shadowShaderProgram.getError().c_str(), "shadowShader Failed");
        return false;
    }

    if (!_reflectionShaderProgram.loadFiles("shaders/reflectionShader.vert", "shaders/reflectionShader.frag"))
    {
        qInfo("%s %s",  _reflectionShaderProgram.getError().c_str(), "reflectionShader Failed");
        return false;
    }

    if (!_waterShaderProgram.loadFiles("shaders/water.vert", "shaders/water.frag"))
    {
        qInfo("%s %s", _waterShaderProgram.getError().c_str(), "waterShader Failed");
        return false;
    }
#endif

    if( !_simplePrimitiveShaderProgram.loadFiles("shaders/simplePrimitiveShader.vert", "shaders/simplePrimitiveShader.frag"))
    {
        qInfo("%s %s", _simplePrimitiveShaderProgram.getError().c_str(), "simplePrimitiveShader Failed");
        return false;
    }

    if( !_simpleColorPrimitiveShaderProgram.loadFiles("shaders/simpleColorPrimitiveShader.vert", "shaders/simpleColorPrimitiveShader.frag"))
    {
        qInfo("%s %s", _simpleColorPrimitiveShaderProgram.getError().c_str(), "simpleColorPrimitiveShader Failed");
        return false;
    }

    if (!_runwayLightsShader.loadFiles("shaders/runwayLights.vert", "shaders/runwayLights.frag"))
    {
        qWarning("Runway light shader failed: %s", _runwayLightsShader.getError().c_str());
        return false;
    }
    if (!_aircraftLightsShader.loadFiles("shaders/aircraftLightGlow.vert", "shaders/aircraftLightGlow.frag"))
    {
        qWarning("Aircraft light shader failed: %s", _aircraftLightsShader.getError().c_str());
        return false;
    }

    if( !_fontShaderProgram.loadFiles("shaders/fontShader.vert", "shaders/fontShader.frag"))
    {
        qInfo("%s %s", _fontShaderProgram.getError().c_str(), "_fontShaderProgram Failed");
        return false;
    }

    if( !_textureShaderProgram.loadFiles("shaders/textureShader.vert", "shaders/textureShader.frag"))
    {
        qInfo("%s %s", _textureShaderProgram.getError().c_str(), "_textureShaderProgram Failed");
        return false;
    }

    if (!_openGLFrameBuffer.generate())
    {
        qInfo("Failed to be created. - FrameBuffer Failed");
        return false;
    }

    int f[3] = {
#ifdef ANDROID
     2, 2, 4
#else
     4, 4 ,4
#endif
    };


    if (!_shadowDepthMap1.generate(512 * f[0], 512 * f[0], true))
    {
        qInfo("Failed to be created. - Depth Texure Buffer Failed");
        return false;
    }

#ifndef LOCATED_AT_LONDON
    if (!_shadowMap2.generate(512 * f[1], 512 * f[1], true))
    {
        qInfo("Failed to be created. - Depth Texure 2 Buffer Failed");
        return false;
    }

    if (!_shadowMap3.generate(512 * f[2], 512 * f[2], true))
    {
        qInfo("Failed to be created. - Depth Texure 3 Buffer Failed");
        return false;
    }
#endif

    if (!_shadowTextureMap1.generate(512 * f[0], 512 * f[0], false))
    {
        qInfo( "Failed to be created. - Depth Color Texure Buffer Failed");
        return false;
    }

#ifndef LOCATED_AT_LONDON
    if (!_shadowMapTexture2.generate(512 * f[1], 512 * f[1], false))
    {
        qInfo("Failed to be created. - Depth Color Texure 2 Buffer Failed");
        return false;
    }

    if (!_shadowMapTexture3.generate(512 * f[2], 512 * f[2], false))
    {
        qInfo( "Failed to be created. - Depth Color Texure 3 Buffer Failed");
        return false;
    }
#endif

    _cockpitPanelImage = QImage(cockpitPanelWidth, displaySize, QImage::Format_RGBA8888);
    if (_cockpitPanelImage.isNull() || !_cockpitPanelTexture.generate(cockpitPanelWidth, displaySize, false))
    {
        qInfo("Failed to create cockpit display texture");
        return false;
    }

#ifndef LOCATED_AT_LONDON
    int width, height;
    GetScreenDims(width, height);

    if (!_depthRenderBuffer.generateDepth(width, height))
    {
        qInfo("Depth Render buffer not complete. - FrameBuffer Failed");
        return false;
    }

    if (!_reflectionTexture.generate(width, height, false))
    {
        qInfo( "Failed to be created. - Reflection Texure");
        return false;
    }

    _dUdVMap.setMinification(GL_LINEAR_MIPMAP_NEAREST);
    _dUdVMap.setWrapMode(GL_REPEAT);

    if (!_dUdVMap.Load(ROOT_APP_TEXTURES_DIRECTORY"dudvmap.bmp"))
    {
        qInfo("Failed to be load. - dU/dV Texure");
        return false;
    }

    _normalMap.setMinification(GL_LINEAR_MIPMAP_NEAREST);
    _normalMap.setWrapMode(GL_REPEAT);

    if (!_normalMap.Load(ROOT_APP_TEXTURES_DIRECTORY"normalmap.bmp"))
    {
        qInfo("Failed to be load.  - Normal Texure");
        return false;
    }
#endif

    qInfo("(%s, %d) - createFrameBufferAndShaders OK", __FUNCTION__, __LINE__);

    return true;
}

bool QtSimulatorWindow::onInitialise()
{
    try
    {
        if (!createFrameBufferAndShaders() || !_environmentSky.initialise() || !_environmentClouds.initialise())
            return false;

        //_myFontTexture.loadfile("fonts/MS Shell Dlg 2-16.png");
        //_myFontTexture.loadfile("fonts/Verdana-20.png");
        //_myFontTexture.loadfile("fonts/MS Shell Dlg 2-28.png");
        //_myFontTexture.loadfile("fonts/Verdana-11-Bold.png");
        _myFontTexture.loadfile("fonts/Verdana-10.png");

        _font.selectShader(&_fontShaderProgram);

        _WorldSystem.onInitialise();

        _trackerAircraft.push_back(new BAAirbus320JSONRigidBody("BAA320:A320_A_GIB"));
#if !defined(ANDROID) || !defined(LOCATED_AT_LONDON)
        _trackerAircraft.push_back(new BAAirbus380JSONRigidBody("BAA380:A380_A_GIB"));
#endif
        for (auto* aircraft : _trackerAircraft)
            _WorldSystem.addJSONBody(aircraft);
#ifndef LOCATED_AT_LONDON
        _harrier = new HarrierJSONRigidBody("Harrier:Harrier_A_GIB");
        _WorldSystem.addJSONBody(_harrier);
        _WorldSystem.addJSONBody(new AircraftCarrierJSONRigidBody("AircraftCarrier:Carrier_A_GIB"));
#endif
#ifndef LOCATED_AT_GIBRALTER

		std::unique_ptr<CircularRunwayMeshModel> cirMesh(new CircularRunwayMeshModel);
		cirMesh->setTextureName("circular_runway_asphalt.png");
		cirMesh->Build( 40, 1750, 180, 20, 50);

		std::unique_ptr<CircularRunwayRigidBody> cirBody(new CircularRunwayRigidBody("cirrun"));
		cirBody->setPosition(GPSLocation(51.441866, -0.465477));
		cirBody->setEuler(0, 0, 0);
		cirBody->setMass(100);
		cirBody->setMeshModel(cirMesh.release());
		_WorldSystem.addStaticJSONBody(cirBody.release());

        _WorldSystem.addStaticJSONBody(new HeathrowTowerRigidBody);
        _WorldSystem.addStaticJSONBody(new HeathrowRadarRigidBody);
#endif


        _WorldSystem.loadBodyRecorderedData();

        persistSettings(false);

        _camera.setRemoteViewPtr( _WorldSystem.getCameraView());
        _camera.fastForwardLocalView();

        OnInitPolyMode();

        glEnable(GL_DEPTH_TEST);

        glBlendFunc( GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA );
        //glPolygonMode(GL_FRONT_AND_BACK, GL_LINE );

        glClearColor(0.0f,0.0f,0.0f, 1.0f);

    #if defined _DEBUG
        setFramePerSecond(30);
    #else
        setFramePerSecond(40);
    #endif

        glClearStencil(0);

        setTitle(QStringLiteral("OpenGL Simulation by Mo"));

        /*_runwayscene.setPosition(GPSLocation(51.46158,-0.459402)+ VectorD(120,0,-325) );
        _runwaylites.setPosition(GPSLocation(51.46158,-0.459402) + GPSLocation(0.0032569999999978450, -0.014778000000000013) );
        _runwaylites.setOrientation(0,90,0);
        _runwaylites2.setPosition(_runwaylites.getGPSLocation() + VectorD(2600,0,0));
        _runwaylites2.setOrientation(0,270,0);
        _londonTile.setPosition(_runwayscene.getGPSLocation() + VectorD(1000,0,-1000)  );
        _waterTile.setPosition( GPSLocation(51.46158,-0.459402) + VectorD(0,0,500 ));
    */

    //	_audiA8.setPosition( GPSLocation(51.4648026, -0.47427592 ) );
    //	_audiA8.initSpeedAndPos();

    //	_crossRoads.setPosition( GPSLocation(51.4648,-0.4719087,0) + VectorD(-200,0,-200) );

        //_ringRoad.Initialise( 7, -1, 10, 10 );
        //_ringRoad.Initialise( 10, -0.2, 50, 1 );
        /*_ringRoad.Initialise( 10, -0.05, 15, 1 );
        _ringRoad.setPosition( _crossRoads.getGPSLocation() + VectorD(-50,0,-100) );
        _ringRoad.setOrientation(0,0,0);*/

    //	_trainA.setPosition( _ringRoad.getGPSLocation() + VectorD(100,0,0) );
    //	_trainA.setOrientation(0,0,0);

        /*_londonTile.initialise();
        _runwaylites.initialiseSides();
        _runwaylites.initialise();
        _runwaylites2.initialise();

        _runwayscene.CurveScenery();
        _londonTile.CurveScenery();*/

    //	_towTruck.setPosition(GPSLocation(51.4648,-0.4719087,0) + VectorD(-10,0,0));
    //	_towTruck.setOrientation(0,0,0);
    //	_towBar.setPosition(GPSLocation(51.4648,-0.4719087,0)+ VectorD(-15,0,0));
    //	_towBar.setOrientation(0,0,0);

        /*_flatLifter.setPosition( GPSLocation(51.4648,-0.4719087,0) + VectorD(0,0,-200) );
        _flatLifter.initSpeedAndPos();*/

        //_londonTile.Attach(&_WorldSystem );
        //_towTruck.Attach( &_WorldSystem );
        //_towBar.Attach( &_WorldSystem );
    #if defined SATELLITE_RUNWAY
        //_runwayscene.Attach( &_WorldSystem );
    #endif
        //_heathrowTower.Attach( &_WorldSystem );
        //_runwaylites.Attach( &_WorldSystem );
        //_runwaylites2.Attach( &_WorldSystem );
        //_aircraftCarrier.Attach( &_WorldSystem );
        //_flatLifter.Attach( &_WorldSystem );
        //_audiA8.Attach( &_WorldSystem );
        //_crossRoads.Attach( &_WorldSystem );
        //_ringRoad.Attach( &_WorldSystem );

        //_trainA.Attach(&_WorldSystem );
        //_harrierJumpJet.Attach(&_WorldSystem );

    //#define __WATER__
    #if !defined _DEBUG
    #if defined __WATER__
        _waterTile.initialise();
        _waterTile.CurveScenery();
        _waterTile.Attach( &_WorldSystem );
    #endif
    #endif

        _towTruckSpring.setMass( 2000 );
        _towTruckSpring.setEquilibrium( 0.1f );
        _towTruckSpring.setMax( 0.75f);
        _towTruckSpring.setMu( 20000.0f );

        /*static_cast< ConstrainedSpring<0,TowTruckRigidBody<TowTruck>>*>( &_towTruck)
            ->setPartner<0,TowBarRigidBody<TowBar>,ConstrainedSpringForceGenerator>( VectorD(0, 0.47f, 3.69f ), &_towBar, VectorD(0, 0.56f, -3.09f), &_towTruckSpring );

        static_cast< ConstrainedSpring<1,TowTruckRigidBody<TowTruck>>*>( &_towTruck)
            ->setPartner<1,TowBarRigidBody<TowBar>,ConstrainedSpringForceGenerator>( VectorD(0, 0.47f, -3.69f ), &_towBar, VectorD(0, 0.56f, -3.09f), &_towTruckSpring);

        static_cast< WheelConstrainedSpring<0,BAAirbus320JSONRigidBody<AirbusAircaft>>*>( &_airbusAircraft )
            ->setPartner<2,TowBarRigidBody<TowBar>,ConstrainedSpringForceGenerator>( VectorD(0, 0.47f-0.47f, -12.30f ), &_towBar, VectorD(0, 0.47f, 2.6f), &_towTruckSpring);*/

        _runway1.setMinification( GL_NEAREST );
        _runway1.Load( "images/myrunway1.png");

        _runway2.setMinification( GL_NEAREST );
        _runway2.Load( "images/myrunway2.png" );
        _slopeGrass.Load( "images/grass_slope.png" );
        //_slopeGrass.Load("textures/countryside.png");

        //OnInitSound();

        _buttonPrevCamera.load("images/buttons/prev_camera.png");
        _buttonPrevCamera.setHAlignment(OpenGLButtonTexture::Align_High);
        _buttonPrevCamera.setVAlignment(OpenGLButtonTexture::Align_Low);
        _buttonPrevCamera.setColor(Vector4F(1,1,1,0.15));
        _buttonTextureManager.setButtonPos(&_buttonPrevCamera, 0.5f, 0.0f, 0.1f, 0.1f);

        _buttonNextCamera.load("images/buttons/next_camera.png");
        _buttonNextCamera.setHAlignment(OpenGLButtonTexture::Align_Low);
        _buttonNextCamera.setVAlignment(OpenGLButtonTexture::Align_Low);
        _buttonNextCamera.setColor(Vector4F(1,1,1,0.15));
        _buttonTextureManager.setButtonPos(&_buttonNextCamera, 0.5f, 0.0f, 0.1f, 0.1f);

        _buttonBrakes.load("images/buttons/brakes.png");
        _buttonBrakes.setHAlignment(OpenGLButtonTexture::Align_Middle);
        _buttonBrakes.setVAlignment(OpenGLButtonTexture::Align_High);
        _buttonBrakes.setColor(Vector4F(1,1,1,0.15));
        _buttonTextureManager.setButtonToggle(&_buttonBrakes, true);
        _buttonTextureManager.setButtonPos(&_buttonBrakes, 0.5f, 1.0f, 0.1f, 0.1f);

        _buttonPlayback.load("images/buttons/playback.png");
        _buttonPlayback.setHAlignment(OpenGLButtonTexture::Align_High);
        _buttonPlayback.setVAlignment(OpenGLButtonTexture::Align_High);
        _buttonPlayback.setColor(Vector4F(1,1,1,0.15));
        _buttonTextureManager.setButtonPos(&_buttonPlayback, 1.0f, 1.0f, 0.1f, 0.1f);

        _buttonStartRecorder.load("images/buttons/start_recorder.png");
        _buttonStartRecorder.setHAlignment(OpenGLButtonTexture::Align_High);
        _buttonStartRecorder.setVAlignment(OpenGLButtonTexture::Align_High);
        _buttonStartRecorder.setColor(Vector4F(1,1,1,0.15));
        _buttonTextureManager.setButtonPos(&_buttonStartRecorder, 0.85f, 1.0f, 0.1f, 0.1f);

        _buttonResetPos.load("images/buttons/reset_pos.png");
        _buttonResetPos.setHAlignment(OpenGLButtonTexture::Align_Low);
        _buttonResetPos.setVAlignment(OpenGLButtonTexture::Align_High);
        _buttonResetPos.setColor(Vector4F(1,1,1,0.15));
        _buttonTextureManager.setButtonPos(&_buttonResetPos, 0.0f, 1.0f, 0.1f, 0.1f);

        _buttonResetApproach.load("images/buttons/reset_appr.png");
        _buttonResetApproach.setHAlignment(OpenGLButtonTexture::Align_Low);
        _buttonResetApproach.setVAlignment(OpenGLButtonTexture::Align_High);
        _buttonResetApproach.setColor(Vector4F(1,1,1,0.15));
        _buttonTextureManager.setButtonPos(&_buttonResetApproach, 0.15f, 1.0f, 0.1f, 0.1f);

        _buttonToggleInfo.load("images/buttons/toggle_info.png");
        _buttonToggleInfo.setHAlignment(OpenGLButtonTexture::Align_Low);
        _buttonToggleInfo.setVAlignment(OpenGLButtonTexture::Align_High);
        _buttonToggleInfo.setColor(Vector4F(1,1,1,0.15));
        _buttonTextureManager.setButtonPos(&_buttonToggleInfo, 0.3f, 1.0f, 0.1f, 0.1f);

        _buttonJoystick.load("images/buttons/joystick.png");
        _buttonTextureManager.setButtonToggle(&_buttonJoystick, true);
        _buttonTextureManager.setButtonPos(&_buttonJoystick, 0.5f, 0.5f, 0.1f, 0.1f);
        _buttonTextureManager.setVisibleOnHover(&_buttonJoystick, true);
        _buttonJoystick.setHAlignment(OpenGLButtonTexture::Align_Middle);
        _buttonJoystick.setVAlignment(OpenGLButtonTexture::Align_Middle);
        _buttonJoystick.setColor(Vector4F(1,1,1,0.15));

        _powerSliderControl.setRange(0, 100);
        _powerSliderControl.setTickValue(5);
        _powerSliderControl.setRateValue(50);
        _powerSliderControl.setDimensions(OpenGLSliderControl::Orient_Vertical, 0.95, 0.5, 0.05, 0.7);
        _powerSliderControl.setVAlignment(OpenGLSliderControl::Align_Middle);
        _powerSliderControl.setHAlignment(OpenGLSliderControl::Align_High);
    }
    catch (std::string str)
    {
        qInfo( "Error :%s:", str.c_str());
        return false;
    }

    return true;
}

void QtSimulatorWindow::OnInitSound()
{
#ifndef LOCATED_AT_LONDON
    ALenum errorNo = alGetError();
    const ALCchar *defaultDevice = alcGetString(0, ALC_DEFAULT_DEVICE_SPECIFIER);

    if (defaultDevice == 0)
        return;

    _soundDevice = alcOpenDevice(defaultDevice);
    if (_soundDevice == 0)
        return;

    _soundContext = alcCreateContext(_soundDevice, 0);
    if (_soundContext == 0)
        return;

    if (alcMakeContextCurrent(_soundContext) == AL_FALSE)
        return;

    alGenSources( 1, &_soundEnvironmentSource );
    alGenSources( 1, &_soundEngineSource );
    alGenSources( 1, &_soundHeightCallOutSource );

    _soundEnvironmentBuffer = load_wave("sounds/environment.wav" );
    alSourcei(_soundEnvironmentSource, AL_BUFFER,_soundEnvironmentBuffer);
    alSourcef(_soundEnvironmentSource, AL_PITCH, 1.0f);
    alSourcef(_soundEnvironmentSource, AL_GAIN, 0.15f);

    _soundExternalEngineBuffer = load_wave( "sounds/X_b_JT8D_0.wav" );
    _soundInternalEngineBuffer = load_wave( "sounds/X320_ENG.wav" );
    alSourcei(_soundEngineSource, AL_BUFFER,_soundInternalEngineBuffer);
    alSourcef(_soundEngineSource, AL_PITCH, 0.0f);
    alSourcef(_soundEngineSource, AL_GAIN, 0.15f);

    alSourcef(_soundHeightCallOutSource, AL_PITCH, 1.0f);
    alSourcef(_soundHeightCallOutSource, AL_GAIN, 0.55f);

    _soundHeightCallOutBuffers[2] = load_wave( "sounds/touchr.wav" );
    _soundHeightCallOutBuffers[10] = load_wave( "sounds/FPDA_A330_10FT.wav" );
    _soundHeightCallOutBuffers[20] = load_wave( "sounds/FPDA_A330_20FT.wav" );
    _soundHeightCallOutBuffers[30] = load_wave( "sounds/FPDA_A330_30FT.wav" );
    _soundHeightCallOutBuffers[40] = load_wave( "sounds/FPDA_A330_40FT.wav" );
    _soundHeightCallOutBuffers[50] = load_wave( "sounds/FPDA_A330_50FT.wav" );
    _soundHeightCallOutBuffers[100] = load_wave( "sounds/FPDA_A330_100FT.wav" );
    _soundHeightCallOutBuffers[200] = load_wave( "sounds/FPDA_A330_200FT.wav" );
    _soundHeightCallOutBuffers[300] = load_wave( "sounds/FPDA_A330_300FT.wav" );
    _soundHeightCallOutBuffers[400] = load_wave( "sounds/FPDA_A330_400FT.wav" );
    _soundHeightCallOutBuffers[500] = load_wave( "sounds/FPDA_A330_500FT.wav" );
    _soundHeightCallOutBuffers[1000] = load_wave( "sounds/FPDA_A330_1000FT.wav" );
    _soundHeightCallOutBuffers[2500] = load_wave( "sounds/FPDA_A330_2500FT.wav" );

    ALfloat source0Pos[] = { 0.0, 0.0, 1.0 };
    ALfloat source0Vel[] = { 0.0, 0.0, 0.0 };
    alSourcefv(_soundEnvironmentSource, AL_POSITION, source0Pos);
    alSourcefv(_soundEnvironmentSource, AL_VELOCITY, source0Vel);

    alSourcefv(_soundEngineSource, AL_POSITION, source0Pos);
    alSourcefv(_soundEngineSource, AL_VELOCITY, source0Vel);

    alSourcefv(_soundHeightCallOutSource, AL_POSITION, source0Pos);
    alSourcefv(_soundHeightCallOutSource, AL_VELOCITY, source0Vel);

    errorNo = alGetError();
    alSourcei(_soundEnvironmentSource, AL_LOOPING, AL_TRUE);
    alSourcei(_soundEngineSource, AL_LOOPING, AL_TRUE);
    alSourcei(_soundHeightCallOutSource, AL_LOOPING, AL_FALSE );
#endif
}

void QtSimulatorWindow::OnUnitSound()
{
#ifndef LOCATED_AT_LONDON
    alSourceStop(_soundEnvironmentSource);
    alDeleteSources( 1, &_soundEnvironmentSource );
    alDeleteBuffers( 1, &_soundEnvironmentBuffer );

    alSourceStop(_soundEngineSource );
    alDeleteSources(1, &_soundEngineSource );
    glFunctions().glDeleteBuffers( 1, &_soundInternalEngineBuffer );
    glFunctions().glDeleteBuffers( 1, &_soundExternalEngineBuffer );

    for( auto& it : _soundHeightCallOutBuffers )
        glFunctions().glDeleteBuffers(1, &it.second);

    alDeleteSources( 1, &_soundHeightCallOutSource );

    alcMakeContextCurrent(NULL);
    alcDestroyContext(_soundContext);
    alcCloseDevice(_soundDevice);
#endif
}

void QtSimulatorWindow::ensureCameraAboveGround()
{
    HeightData data;
    _WorldSystem.getHeightFromPosition( _camera.localView()->getPosition(), data );
    float fMinHeight = _camera.inTraverseMode() ? 5.0f : 0.5f;

    if( data.Height() < fMinHeight )
    {
        GPSLocation loc = _camera.localView()->getPosition();
        loc._height = loc._height - data.Height() + fMinHeight;
        _camera.localView()->setPosition(loc);
    }
}

void QtSimulatorWindow::onUnInitialise()
{
    for (auto* aircraft : _trackerAircraft)
        aircraft->exterior().release();
    _trackerAircraft.clear();
    if (_harrier)
        _harrier->releaseExterior();
    _environmentSky.release();
    _environmentClouds.release();
    persistSettings(true);
    _WorldSystem.onUnintialise();
    OnUnitSound();
}


void QtSimulatorWindow::onKeyDown(QKeyEvent* e)
{
    const int key = e->key();
    if (key == Qt::Key_G)
    {
        if (e->isAutoRepeat())
            return;
        auto* aircraft = dynamic_cast<TrackerAirbusRigidBody*>(_WorldSystem.focusedRigidBody());
        if (aircraft && !aircraft->toggleLandingGear())
            qInfo("Gear command unavailable on ground or during replay");
        update();
        return;
    }
    if (key == Qt::Key_F10)
    {
        auto* aircraft = dynamic_cast<TrackerAirbusRigidBody*>(_WorldSystem.focusedRigidBody());
        if (!e->isAutoRepeat() && aircraft)
        {
            auto& exterior = aircraft->exterior();
            if (e->modifiers().testFlag(Qt::ShiftModifier))
                exterior.cycleForcedLod();
            else
                exterior.cycleLivery();
            update();
        }
        return;
    }
    if (key == Qt::Key_F9)
    {
        if (!e->isAutoRepeat())
        {
            _ilsRunway = e->modifiers().testFlag(Qt::ShiftModifier) ? IlsRunway::Off :
                static_cast<IlsRunway>((static_cast<int>(_ilsRunway) + 1) % static_cast<int>(IlsRunway::Count));
            _flightDirector = {};
            update();
        }
        return;
    }
    JSONRigidBody *pBody = _WorldSystem.focusedRigidBody();
    const bool bShiftPressed = e->modifiers().testFlag(Qt::ShiftModifier);
    const bool bAltPressed = e->modifiers().testFlag(Qt::AltModifier);

    if( key == Qt::Key_F5 )
    {
        /*_towTruck.initSpefile:///C:/Project/Code/Qt/FlightSimulator/Release/lastGPSpos.binedAndPos();
            _towTruck.reset();
            _towTruck.setPosition(GPSLocation(51.4648,-0.4719087) + VectorD(-150,0,-20));
            _towTruck.setOrientation(0,90,0);

            _towBar.initSpeedAndPos();
            _towBar.reset();
            _towBar.setPosition(GPSLocation(51.4648,-0.4719087)+ VectorD(-150,0,0));
            _towBar.setOrientation(0,90,0);

            _audiA8.reset();
            _audiA8.setPosition(GPSLocation(51.46731605,-0.47542586,0.5 ) + VectorD(0,0,250) );
            _audiA8.setOrientation(0,0,0);*/


        if( pBody )
        {
            _camera.remoteView()->setPosition( pBody->getGPSLocation() + Vector3F(0,0,100));
            _camera.fastForwardLocalView();
        }
    }

    if(pBody)
    {
        if( key == Qt::Key_F5)
            pBody->airResetPos();

        if( key == Qt::Key_F7)
        {
            _flightDirector = {};
            auto* a320 = dynamic_cast<BAAirbus320JSONRigidBody*>(pBody);
            const auto approach = _WorldSystem.ilsApproachStart(_ilsRunway);
            if (a320 && approach)
                a320->airResetApproachPos(approach->first, approach->second);
            else
                pBody->airResetApproachPos();
        }

        if( key == Qt::Key_F3)
            pBody->airSpoilerToggle(true);

        if( key == Qt::Key_F4)
            pBody->airSpoilerToggle(false);

        if( key == Qt::Key_F1)
            pBody->airFlapIncr( -1 );

        if( key == Qt::Key_F2)
            pBody->airFlapIncr( 1 );

        if( key == Qt::Key_R)
        {
            if( bShiftPressed )
                pBody->startRecording();
            else if( bAltPressed )
            {
                pBody->togglePlayback();
                resetTimer();
            }
        }
    }

    if( key == Qt::Key_F)
    {
        if (bShiftPressed)
            _WorldSystem.prevFocusedRigidBody();
        else
            _WorldSystem.nextFocusedRigidBody();
    }

    if( _WorldSystem.onSyncKeyPress())
        return;

    if( key == Qt::Key_R )
    {
        if( !bShiftPressed && !bAltPressed)
        {
            setRunning(!isRunning());

            if( !isRunning() )
                update();
        }
    }

    if( key == Qt::Key_P )
    {
        _bUserPolygonLineView = !_bUserPolygonLineView;
        update();
    }

    if( key == Qt::Key_D )
    {
        if( bShiftPressed)
            global_info = !global_info;
        else
            global_fg_debug = !global_fg_debug;
    }

    if( !isRunning() )
    {
        processInputsForCamera();
        ensureCameraAboveGround();

        update();
    }

    if( key == Qt::Key_F6 )
    {
        if( bShiftPressed )
            _WorldSystem.prevView();
        else
            _WorldSystem.nextView();
    }

    if( key == Qt::Key_F8 )
    {
        if( bShiftPressed )
        {
            global_force_lines_debug = (__global_force_lines_debug)((int)global_force_lines_debug-1);
            if( (int)global_force_lines_debug <= (int)__global_force_lines_debug::force_lines_begin )
                global_force_lines_debug = (__global_force_lines_debug)(int)(__global_force_lines_debug::force_lines_end-1);
        }
        else
        {
            global_force_lines_debug =(__global_force_lines_debug) ((int)global_force_lines_debug+1);
            if( (int)global_force_lines_debug >= (int)__global_force_lines_debug::force_lines_end )
                global_force_lines_debug = (__global_force_lines_debug)(int)(__global_force_lines_debug::force_lines_begin+1);
        }
    }
}

void QtSimulatorWindow::onUpdate()
{
    float dt = frameTime();

    if( dt >= std::numeric_limits<float>::epsilon())
        _framerate[_framecount++] = 1/dt;

    if( _framecount >= FPS_RESOLUTION )
        _framecount = 0;

    _buttonJoystick.setButtonVisible(!_buttonJoystick.isButtonDown());
    _buttonTextureManager.update(dt);

    JSONRigidBody *focus = _WorldSystem.focusedRigidBody();
    if (focus)
    {
        if( focus->getState() == JSONRigidBody::STATE::PLAYBACK)
            _powerSliderControl.setValue(focus->getPowerOutput(0));
        else
            _powerSliderControl.setValue(focus->getPower(0));
    }

    _powerSliderControl.update(dt);

#ifndef LOCATED_AT_LONDON
    _nUVOffset += g_WaterFlow * dt;
#endif

    if(isActive())
        processInputsForCamera();

#ifdef WIN32

    if( isKeyDown(Qt::Key_C) )
        _WorldSystem.incrChaseAngle(-50*dt);

    if( isKeyDown(Qt::Key_V) )
        _WorldSystem.incrChaseAngle(50*dt);

    if( isKeyDown(Qt::Key_W) )
        _WorldSystem.incrChaseHeight(50*dt);

    if( isKeyDown(Qt::Key_S) )
        _WorldSystem.incrChaseHeight(-50*dt);

    if( isKeyDown(Qt::Key_Period) )
        _WorldSystem.incrChaseDistance(-50*dt);

    if( isKeyDown(Qt::Key_Comma) )
        _WorldSystem.incrChaseDistance(50*dt);
#endif

    if( _buttonTextureManager.buttonClicked(&_buttonPrevCamera))
        _WorldSystem.prevView();

    if( _buttonTextureManager.buttonClicked(&_buttonNextCamera))
        _WorldSystem.nextView();

    if( _buttonTextureManager.buttonClicked(&_buttonJoystick))
        _WorldSystem.rigidBodyToggleUsingMouse();

    if( _buttonTextureManager.buttonClicked(&_buttonBrakes))
    {
        JSONRigidBody* f = _WorldSystem.focusedRigidBody();
        if( f != 0)
            f->applyBrakes(_buttonBrakes.isButtonDown());
    }

    if( _buttonTextureManager.buttonClicked(&_buttonPlayback))
    {
        JSONRigidBody* pBody = _WorldSystem.focusedRigidBody();
        if( pBody != 0)
        {
            pBody->togglePlayback();
            resetTimer();
        }
    }

    if( _buttonTextureManager.buttonClicked(&_buttonStartRecorder))
    {
        JSONRigidBody* pBody = _WorldSystem.focusedRigidBody();
        if( pBody != 0)
            pBody->startRecording();
    }

    if( _buttonTextureManager.buttonClicked(&_buttonResetPos))
    {
        JSONRigidBody* pBody = _WorldSystem.focusedRigidBody();
        if( pBody != 0)
            pBody->airResetPos();
    }

    if( _buttonTextureManager.buttonClicked(&_buttonResetApproach))
    {
        JSONRigidBody* pBody = _WorldSystem.focusedRigidBody();
        if( pBody != 0)
            pBody->airResetApproachPos();
    }

    if( _buttonTextureManager.buttonClicked(&_buttonToggleInfo))
        global_info = !global_info;

    if( isRunning() )
    {
        _WorldSystem.onAsyncKeyPress(this, dt);
        _WorldSystem.update(dt);
        _camera.setRemoteViewPtr(_WorldSystem.getCameraView());
        _camera.onUpdate(dt);
        ensureCameraAboveGround();
    }

    bool bPlaneActive = _WorldSystem.focusedRigidBody()
                        && _WorldSystem.focusedRigidBody()->getID() == "A320_A_GIB";

    BAAirbus320JSONRigidBody* pAir = (BAAirbus320JSONRigidBody*)_WorldSystem.focusedRigidBody();

    if (bPlaneActive)
    {
        HeightData data;
        _WorldSystem.getHeightFromPosition(pAir->getLastPosition(), data);

        double dHeightBefore = data.Height() * 3.2808 - 2;

//        if( _view == Camera::CockpitForwards )
//        {
//            _WorldSystem.getHeightFromPosition(pAir->getGPSLocation(), data);
//            double dHeightAfter = data.Height() * 3.2808 - 2;

//            for( auto& it : _soundHeightCallOutBuffers )
//            {
//                if( dHeightBefore > it.first && dHeightAfter < it.first )
//                {
//                    alSourceStop(_soundHeightCallOutSource);
//                    alSourcei(_soundHeightCallOutSource, AL_BUFFER,it.second);
//                    alSourcePlay( _soundHeightCallOutSource );
//                    break;
//                }
//            }
//        }
//        else
//        {
//            goto mylabel;
//        }
    }
    else
    {
    mylabel:
        auto* focus = _WorldSystem.focusedRigidBody();
        if (focus)
        {
            Vector3F offset = _camera.localView()->getPosition().offSetTo(focus->getGPSLocation());
            Vector3D velocity = focus->toNonLocalGroundFrame(focus->velocityBody());

            QuarternionD qCamera = MathSupport<double>::MakeQOrientation(_camera.localView()->getOrientation());
            offset = QVRotate(~qCamera.toFloat(), offset);
            velocity = QVRotate(~qCamera, velocity);
/*
            if (_view == Camera::FreeLookingAtPlane)
                alSource3f(_soundEngineSource, AL_POSITION, 0, 0, offset.Magnitude());
            else if (_view == Camera::Chase || _view == Camera::ChaseRotate)
                alSource3f(_soundEngineSource, AL_POSITION, 0, 0, fabs(_chaseDistance));
            else
                alSource3f(_soundEngineSource, AL_POSITION, offset.x, offset.y, offset.z);

            alSource3f(_soundEngineSource, AL_VELOCITY, velocity.x, velocity.y, velocity.z);
*/

        }
    }

//    if (bPlaneActive && _view == Camera::CockpitForwards)
//    {
//        ALfloat pitchValue;

//        if (pAir->_left_engine._actual_thrust_percent < 30)
//            pitchValue = pAir->_left_engine._actual_thrust_percent / 30.0;
//        else
//            pitchValue = (pAir->_left_engine._actual_thrust_percent - 30) / 70.0 * 1.0 + 1.0;

//        alSourcef(_soundEngineSource, AL_PITCH, pitchValue);
//    }
//    else
//    {
//        if (pAir)
//        {
//            ALfloat pitchValue;

//            if (pAir->_left_engine._actual_thrust_percent < 30)
//                pitchValue = pAir->_left_engine._actual_thrust_percent / 30.0;
//            else
//                pitchValue = (pAir->_left_engine._actual_thrust_percent - 30) / 120.0 * 1.0 + 1.0;

//            alSourcef(_soundEngineSource, AL_PITCH, pitchValue);
//        }
//    }

    {
        JSONRigidBody *pRigidBody = _WorldSystem.focusedRigidBody();
        _ndParameters = {};
        if( pRigidBody )
        {
            const Vector3D& euler = pRigidBody->getEuler();
            const Vector3D& pos = pRigidBody->position();
            const Vector3D& vel = pRigidBody->velocity();

            PfdParameters parameters;
            parameters.pitchDegrees = -euler.x;
            parameters.bankDegrees = euler.z;
            parameters.headingDegrees = std::fmod(euler.y, 360.0);
            if (parameters.headingDegrees < 0)
                parameters.headingDegrees += 360.0;

            HeightData data;
            parameters.altitudeFeet = pRigidBody->Height() * 3.2808 - 2;

            if (parameters.altitudeFeet < 762.0 && _WorldSystem.getHeightFromPosition(pRigidBody->getGPSLocation(), data))
                parameters.altitudeFeet = data.Height() * 3.2808 - 2;

            Vector3D vWind = _WorldSystem.getWeather()->getWindFromPosition(Vector3D());
            const double trueAirspeedKnots = (vel - vWind).Magnitude() * 3600.0 / 1000.0 / 1.60934 / 1.15;
            parameters.airspeedKnots = AirProperties::Airspeed(trueAirspeedKnots, pRigidBody->Height(), 0);
            parameters.verticalSpeedFeetPerMinute = vel * pos.Unit() * 3.2808 * 60.0;
            if (pRigidBody->getMass() > 0.0 && pRigidBody->getState() != JSONRigidBody::STATE::PLAYBACK)
            {
                constexpr double standardGravity = 9.80665;
                const auto specificForce = pRigidBody->getForce() / pRigidBody->getMass() + pos.Unit() * standardGravity;
                const double slip = -pRigidBody->toLocalFrame(specificForce).x / standardGravity;
                if (std::isfinite(slip))
                {
                    const double target = std::clamp(slip, -0.3, 0.3);
                    const double previous = _pfdBody == pRigidBody ? _pfdParameters.slipSkidG : 0.0;
                    parameters.slipSkidG = previous + (target - previous) * -std::expm1(-std::max(dt, 0.0f) / 0.18);
                }
            }

            const Vector3D groundVelocity = QVRotate(~pRigidBody->getQGps(), vel);
            const double groundSpeed = groundVelocity.MagnitudeXZ() * 3600.0 / 1852.0;
            if (std::isfinite(groundSpeed) && std::isfinite(trueAirspeedKnots) && std::isfinite(parameters.headingDegrees))
            {
                _ndParameters.available = true;
                _ndParameters.headingDegrees = parameters.headingDegrees;
                _ndParameters.groundSpeedKnots = groundSpeed;
                _ndParameters.trueAirspeedKnots = trueAirspeedKnots;
                const double track = GPSLocation::calcBearingXZ(Vector3D(), groundVelocity);
                _ndParameters.trackDegrees = std::fmod(track + 360.0, 360.0);
                const GPSLocation aircraft = pRigidBody->getGPSLocation();
                for (const auto& [east, west] : _WorldSystem.runwayEndpoints())
                {
                    if (aircraft.distanceTo(east) > 40.0 * 1852.0)
                        continue;
                    const auto from = aircraft.offSetTo(east);
                    const auto to = aircraft.offSetTo(west);
                    _ndParameters.heathrowRunways.emplace_back(from.x, from.z, to.x, to.z);
                }
            }

            if (std::isfinite(parameters.pitchDegrees) && std::isfinite(parameters.bankDegrees) &&
                std::isfinite(parameters.headingDegrees) && std::isfinite(parameters.altitudeFeet) &&
                std::isfinite(parameters.airspeedKnots) && std::isfinite(parameters.verticalSpeedFeetPerMinute))
            {
                if (_pfdBody == pRigidBody && dt > std::numeric_limits<float>::epsilon())
                    parameters.accelerationKnotsPerSecond = (parameters.airspeedKnots - _pfdParameters.airspeedKnots) / dt;
                _pfdParameters = parameters;
                _pfdBody = pRigidBody;
            }
            else
            {
                _pfdBody = nullptr;
            }
        }
        else
        {
            _pfdBody = nullptr;
        }
    }

    //_WorldSystem.updateCameraView(_camera.getView());
}

#ifndef LOCATED_AT_LONDON
void QtSimulatorWindow::RenderReflection()
{
    GLint viewport[4];
    glGetIntegerv(GL_VIEWPORT, viewport);

    _openGLFrameBuffer.bind();
    _openGLFrameBuffer.attachDepthRenderBuffer(_depthRenderBuffer);
    _openGLFrameBuffer.attachColorTexture2D(0, _reflectionTexture);

    if (_openGLFrameBuffer.checkFrameBufferStatusComplete() != GL_FRAMEBUFFER_COMPLETE)
    {
        qInfo("[%s,%d] - checkFrameBufferStatusComplete failed", __FUNCTION__, __LINE__ );
        postQuit();
        return;
    }

    GLenum drawbuffers[] = { GL_COLOR_ATTACHMENT0 };
    glFunctions().glDrawBuffers(1, drawbuffers);

    glViewport(0, 0, _reflectionTexture.width(), _reflectionTexture.height());

    glDisable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);

    glClear(GL_DEPTH_BUFFER_BIT | GL_COLOR_BUFFER_BIT);

    OpenGLMatrixStack &view = OpenGLPipeline::Get(0).GetView();
    view.Push();
        view.LoadIdentity();
        OpenGLPipeline::Get(0).setViewZoom(_camera.localView()->getZoom());
        setupCameraOrientation();
        setupCameraPosition(true);

        _renderer->dt = frameTime();
        _renderer->camID = 0;
        _renderer->useProgram(_reflectionShaderProgram);

        _renderer->fLightingFraction = _WorldSystem.getLightFraction();

        //_WorldSystem.RenderTerrain(true, false , _reflectionShaderProgram, 0, 0, _camera._location, frameTime());
        _WorldSystem.RenderModels(_renderer, false, 0, frameTime());
        OpenGLShaderProgram::useDefault();

    view.Pop();

    _openGLFrameBuffer.attachColorTexture2D(0, 0);
    _openGLFrameBuffer.attachDepthRenderBuffer(0);
    _openGLFrameBuffer.unbind();
    glEnable(GL_BLEND);

    glViewport(viewport[0], viewport[1], viewport[2], viewport[3]);
}
#endif

void QtSimulatorWindow::RenderDepthTextures(int camID, OpenGLTexture2D& shadowMap, OpenGLTexture2D& colorMap, int offset, int size)
{
    OpenGLMatrixStack &view = OpenGLPipeline::Get(camID).GetView();

    const double halfSize = size * 0.5;
    const double lightDistance = std::max(500.0, halfSize);
    auto& projection = OpenGLPipeline::Get(camID).GetProjection();
    projection.LoadIdentity();
    projection.SetOrthographic(-halfSize, halfSize, -halfSize, halfSize, 1, 2 * lightDistance);

    Matrix4x4D cameraRotation;
    cameraRotation.LoadIdentity();
    cameraRotation.RotateView(_camera.localView()->getOrientation());
    const auto ahead = cameraRotation.Inverse() * Vector4D(0, 0, -(offset + halfSize), 0);
    const Vector3D center(ahead.x, ahead.y, ahead.z);
    const auto sun = _skyConditions.sunDirection.toDouble();
    const Vector3D up = std::abs(sun.y) > 0.98 ? Vector3D(0, 0, -1) : Vector3D(0, 1, 0);
    view.LoadIdentity();
    view.LookAt(center + sun * lightDistance, center, up);
    view.TranslateLocation(_camera.localView()->getPosition());

    GLint viewport[4];
    glGetIntegerv(GL_VIEWPORT, viewport);

    _openGLFrameBuffer.bind();
    _openGLFrameBuffer.attachDepthTexture2D(shadowMap);
    _openGLFrameBuffer.attachColorTexture2D(0, colorMap);

    if (_openGLFrameBuffer.checkFrameBufferStatusComplete() != GL_FRAMEBUFFER_COMPLETE)
    {
        qInfo("[%s,%d] - checkFrameBufferStatusComplete failed", __FUNCTION__, __LINE__ );
        postQuit();
        return;
    }

    //GLenum drawbuffers[] = { GL_COLOR_ATTACHMENT0 };
    //glFunctions().glDrawBuffers(1, drawbuffers);

    glViewport(0, 0, shadowMap.width(), shadowMap.height());
    glEnable(GL_DEPTH_TEST);

    glClear(GL_DEPTH_BUFFER_BIT | GL_COLOR_BUFFER_BIT);

    glEnable(GL_CULL_FACE);
    glCullFace(GL_FRONT);

    _renderer->dt = frameTime();
    _renderer->camID = camID;
    _renderer->useProgram( _simpleShaderProgram);
    _renderer->fLightingFraction = _WorldSystem.getLightFraction();

    _WorldSystem.RenderModels(_renderer, false, 0, frameTime());

    glDisable(GL_CULL_FACE);

    _openGLFrameBuffer.attachDepthTexture2D(0);
    _openGLFrameBuffer.attachColorTexture2D(0, 0);

    _openGLFrameBuffer.unbind();

    OpenGLShaderProgram::useDefault();
    glViewport(viewport[0], viewport[1], viewport[2], viewport[3]);
}

//Move to OpenGLPipeline
void QtSimulatorWindow::sendDataToShader(OpenGLShaderProgram& progID, int slot, int width, int height)
{
    progID.sendUniform("texID", 0);
    progID.sendUniform("useTex", 1);
    progID.sendUniform("debug", global_fg_debug == true);
    progID.sendUniform("shadowMap1", slot);
#ifndef LOCATED_AT_LONDON
    progID.sendUniform("dims", 1.0f / width, 1.0f / height);
    progID.sendUniform("shadowMap2", slot + 1);
    progID.sendUniform("shadowMap3", slot + 2);
    progID.sendUniform("reflectionMap", slot + 3);
#endif
    Vector4F eyeLightDirection = _WorldSystem.getEyeLightDirection();
    progID.sendUniform("eyeLightDirection", eyeLightDirection.x, eyeLightDirection.y, eyeLightDirection.z);
    progID.sendUniform("sunStrength", _skyConditions.sunStrength * (1.0f - 0.75f * _weatherVisibility.overcast));
    progID.sendUniform("environmentTint", _skyConditions.brightness / 205.0f);
    progID.sendUniform("weatherVisibility", _weatherVisibility.rangeMetres);
    progID.sendUniform("weatherFog", _weatherVisibility.fog);
    progID.sendUniform("weatherHaze", _weatherVisibility.haze);
    progID.sendUniform("weatherMist", _weatherVisibility.tint);
}

void QtSimulatorWindow::RenderScene()
{
#ifndef LOCATED_AT_LONDON
    RenderReflection();
#endif

    RenderDepthTextures(1, _shadowDepthMap1, _shadowTextureMap1, 0, 150*4);
#ifndef LOCATED_AT_LONDON
    RenderDepthTextures(2, _shadowMap2, _shadowMapTexture2, 145, 500);
    RenderDepthTextures(3, _shadowMap3, _shadowMapTexture3, 495, 2000);
#endif

    int width, height;
    GetScreenDims(width, height);

    int slot = 2;
    glFunctions().glActiveTexture(GL_TEXTURE0 + slot);
    glBindTexture(GL_TEXTURE_2D, _shadowDepthMap1);

#ifndef LOCATED_AT_LONDON
    glFunctions().glActiveTexture(GL_TEXTURE0 + slot + 1);
    glBindTexture(GL_TEXTURE_2D, _shadowMap2);

    glFunctions().glActiveTexture(GL_TEXTURE0 + slot + 2);
    glBindTexture(GL_TEXTURE_2D, _shadowMap3);

    glFunctions().glActiveTexture(GL_TEXTURE0 + slot + 3);
    glBindTexture(GL_TEXTURE_2D, _reflectionTexture);

    glFunctions().glActiveTexture(GL_TEXTURE0 + slot + 4);
    glBindTexture(GL_TEXTURE_2D, _normalMap);

    glFunctions().glActiveTexture(GL_TEXTURE0 + slot + 5);
    glBindTexture(GL_TEXTURE_2D, _dUdVMap);
#endif

    glFunctions().glActiveTexture(GL_TEXTURE0);

    _renderer->dt = frameTime();
    _renderer->camID = 0;
    _renderer->useProgram( _shadowShaderProgram);

    sendDataToShader(_shadowShaderProgram, slot, width, height);

    _renderer->fLightingFraction = _WorldSystem.getLightFraction();

    _WorldSystem.RenderTerrain( _renderer, true, false,
                            #ifndef LOCATED_AT_LONDON
                                3,
                            #else
                                1,
                            #endif
                                _camera.localView()->getPosition());

    glEnable(GL_BLEND);

    _WorldSystem.RenderModels( _renderer, false,
                           #ifndef LOCATED_AT_LONDON
                               3,
                           #else
                               1,
                           #endif
                               frameTime(), _cockpitView
                                   ? dynamic_cast<const TrackerAirbusRigidBody*>(_WorldSystem.focusedRigidBody())
                                   : nullptr);

    glDisable(GL_BLEND);

#ifndef LOCATED_AT_LONDON
    _renderer->useProgram(_waterShaderProgram);

    sendDataToShader(_waterShaderProgram, slot, width, height);

    //Move To Pipeline
    // To do water shader parameters.
    _waterShaderProgram.sendUniform("nUVOffset", _nUVOffset);
    _waterShaderProgram.sendUniform("normalMap", slot + 4);
    _waterShaderProgram.sendUniform( "dudvMap", slot + 5);

    glDisable(GL_BLEND);

    _WorldSystem.RenderTerrain( _renderer, false, false, 3, _camera.localView()->getPosition());
#endif

    glEnable(GL_BLEND);

#ifndef LOCATED_AT_LONDON
    for (int i = slot+5; i >=0; --i)
#else
    for (int i = slot+2; i >=0; --i)
#endif
    {
        glFunctions().glActiveTexture(GL_TEXTURE0 + i);
        glBindTexture(GL_TEXTURE_2D, 0);
    }

    _renderer->useProgram( _simplePrimitiveShaderProgram);

    if (global_force_lines_debug == __global_force_lines_debug::force_lines_aero_force ||
        global_force_lines_debug == __global_force_lines_debug::force_lines_aero_force_and_wind_tunnel)
        _WorldSystem.RenderModelForceGenerators(_renderer);
}

void QtSimulatorWindow::onRender()
{
    OpenGLPipeline& pipeline = OpenGLPipeline::Get(0);

    int cx, cy;
    GetScreenDims(cx, cy);
    if (cx <= 0 || cy <= 0)
        return;
    std::string desc = _WorldSystem.getCameraDescription();
    std::transform(desc.begin(), desc.end(), desc.begin(), ::tolower);
    _cockpitView = desc.find("cockpit") != std::string::npos;
    _cockpitThrottleViewport = {};
    if (!_cockpitView)
        _throttleDragBody = nullptr;
    const int panelHeight = _cockpitView ? cy / 2 : 0;
    const int outsideHeight = cy - panelHeight;

    pipeline.Push();

    pipeline.GetView().LoadIdentity();
    pipeline.setViewZoom(_camera.localView()->getZoom());

    // Keep the full-window vertical framing when the cockpit panel reduces the viewport height.
    // Using the smaller height for the field of view magnifies every pitch change.
    const double verticalFov = std::min(70.0 * cy / cx, 120.0);
    pipeline.GetProjection().LoadIdentity();
    pipeline.GetProjection().SetPerspective(verticalFov, static_cast<double>(cx) / outsideHeight, 0.1f, 1000000);
    glViewport(0, panelHeight, cx, outsideHeight);

    setupCameraOrientation();
    const auto utc = _environment.clock().utc();
    updateEnvironment(utc);
    glClearColor(80.0/255, 121.0/255, 168.0/255, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    OnRenderSkyBox();

    OnInitPolyMode();
    setupCameraPosition();

    bool loadingAircraft = false;
    for (auto* body : _trackerAircraft)
    {
        auto& exterior = body->exterior();
        auto& model = pipeline.GetModel();
        model.Push();
        model.TranslateLocation(body->getGPSLocation());
        const auto clip = pipeline.GetMVP() * Vector4D(0, 0, 0, 1);
        model.Pop();
        // Project the aircraft's conservative diameter at the main camera's eye depth.
        const double focalPixels = 0.5 * outsideHeight * pipeline.GetProjection().Top().m22;
        exterior.prepare(exterior.projectionDiameter() * focalPixels / std::max(1.0, std::abs(clip.w)));
        loadingAircraft |= exterior.isLoading();
    }
    if (!isRunning() && loadingAircraft)
        QTimer::singleShot(16, this, [this] { update(); });

    RenderScene();

    GLboolean writeDepth;
    glGetBooleanv(GL_DEPTH_WRITEMASK, &writeDepth);
    const bool blending = glIsEnabled(GL_BLEND);
    const bool testingDepth = glIsEnabled(GL_DEPTH_TEST);
    GLint sourceRgb, destinationRgb, sourceAlpha, destinationAlpha;
    glGetIntegerv(GL_BLEND_SRC_RGB, &sourceRgb);
    glGetIntegerv(GL_BLEND_DST_RGB, &destinationRgb);
    glGetIntegerv(GL_BLEND_SRC_ALPHA, &sourceAlpha);
    glGetIntegerv(GL_BLEND_DST_ALPHA, &destinationAlpha);
    glEnable(GL_BLEND);
    glFunctions().glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE, GL_ZERO, GL_ONE);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    if (_environment.runwayLightsVisible())
    {
        _renderer->useProgram(_runwayLightsShader);
        _runwayLightsShader.sendUniform("weatherVisibility", _weatherVisibility.rangeMetres);
        _runwayLightsShader.sendUniform("viewportSize", static_cast<float>(cx), static_cast<float>(outsideHeight));
        _WorldSystem.renderRunwayLights(*_renderer, _camera.localView()->getPosition(), elapsedMilliseconds(),
                                        _skyConditions.daylight);
    }
    _renderer->useProgram(_aircraftLightsShader);
    _aircraftLightsShader.sendUniform("weatherVisibility", _weatherVisibility.rangeMetres);
    for (auto* body : _trackerAircraft)
    {
        if (_cockpitView && body == _WorldSystem.focusedRigidBody())
            continue;
        auto& model = pipeline.GetModel();
        model.Push();
        model.TranslateLocation(body->getGPSLocation());
        model.Translate(body->cg());
        model.Rotate(body->getEuler());
        model.Translate(-body->cg());
        HeightData terrain;
        const double agl = _WorldSystem.getHeightFromPosition(body->getGPSLocation(), terrain)
            ? terrain.Height() : -1.0;
        body->exterior().renderLights(*_renderer, _aircraftLightsShader, body->exteriorPose(), cx, outsideHeight,
                              _skyConditions.daylight, agl,
                              body->toLocalFrame(body->position().Unit()));
        model.Pop();
    }
    _environmentClouds.render(*_renderer);
    glFunctions().glBlendFuncSeparate(sourceRgb, destinationRgb, sourceAlpha, destinationAlpha);
    OnInitPolyMode();
    glDepthMask(writeDepth);
    if (!testingDepth)
        glDisable(GL_DEPTH_TEST);
    if (!blending)
        glDisable(GL_BLEND);

    OpenGLShaderProgram::useDefault();

    glViewport(0,0, cx, cy);

    if (_cockpitView)
        renderCockpitPanel(cx, cy, panelHeight);

    if (_WorldSystem.isUsingMouse())
        RenderMouseFlying(cx, cy);

    RenderDrivingPower();

    if (global_info)
        RenderInfo();
    else
        RenderFPS();
    renderAircraftLodDiagnostic();
    if( global_fg_debug )
    {
        //RenderTexture(_reflectionTexture, 0);
        RenderTexture(_shadowTextureMap1, 0, 1);

#ifndef LOCATED_AT_LONDON
        RenderTexture(_shadowMapTexture2, 1, 0);
        RenderTexture(_shadowMapTexture3, 2, 0);
#endif
    }

    RenderPlaybackRecordingGrafix();

    pipeline.Pop();

    QOpenGLPaintDevice paintDevice(QSize(cx, cy));
    paintDevice.setDevicePixelRatio(devicePixelRatio());
    QPainter painter(&paintDevice);
    _environment.paint(painter, environmentViewport(), utc);
}

void QtSimulatorWindow::RenderDrivingPower()
{
    glEnable(GL_BLEND);

    _renderer->useProgram(_textureShaderProgram);
    _renderer->progId().sendUniform("texID", 0);
    _buttonTextureManager.render();

    if (!_cockpitView)
    {
        _renderer->useProgram(_simplePrimitiveShaderProgram);
        _powerSliderControl.render(_renderer);
    }

    OpenGLShaderProgram::useDefault();
    glDisable(GL_BLEND);
}

void QtSimulatorWindow::RenderPlaybackRecordingGrafix()
{
    JSONRigidBody* pBody = _WorldSystem.focusedRigidBody();

    if( pBody != 0 && pBody->getState() != JSONRigidBody::STATE::NORMAL )
    {
        const qint64 currentTicks = elapsedMilliseconds();
        const qint64 diff = currentTicks - _playRecordFlashLastTickTime;

        if(diff > _playRecordFlashTickTime )
        {
            _playRecordFlashLastTickTime = currentTicks;
            _bPlayBackFlashOn = !_bPlayBackFlashOn;
        }

        OpenGLPainter painter(_renderer);
        painter.setFontRenderer(&_font);
        painter.selectPrimitiveShader(&_simpleColorPrimitiveShaderProgram);
        painter.beginPrimitive();
        float fAspectRatio = _currentDims.first*1.0f/_currentDims.second;


        if( pBody->getState() == JSONRigidBody::STATE::PLAYBACK)
        {
            painter.setPrimitiveColor(Vector4F(1,1,1,0.25f));

            float pts[] = {  0.25f, 0.15f, 0.0f, 0.0f, 0.03f, 0.0f };
            pts[3] = 1.0f - 2 * pts[0];

            float fProgressFraction = pBody->getFlightRecorder().timeSoFar()
                    /pBody->getFlightRecorder().totalTime();

			float pts2[5] = {};
            pts2[0] = pts[0] + fProgressFraction * pts[3];
            pts2[1] = pts[1];
            pts2[3] = 0.01f;
            pts2[4] = pts[4];

            UVsToScreen(pts,sizeof(pts)/sizeof(pts[0]) );
            painter.drawRect(pts[0], pts[1], pts[3], pts[4]);

            UVsToScreen(pts2,sizeof(pts2)/sizeof(pts2[0]) );
            painter.fillRect(pts2[0], pts2[1], pts2[3], pts2[4]);
        }

        if( _bPlayBackFlashOn )
        {
            if( pBody->getState() == JSONRigidBody::STATE::PLAYBACK)
            {
                painter.setPrimitiveColor(Vector4F(0,1,0,1));

                float pts[] = { 0.8f, 0.25f, 0.0f,
                                0.85f, 0.2f, 0.0f,
                                0.8f, 0.15f, 0.0f, };

                UVsToScreen(pts,sizeof(pts)/sizeof(pts[0]) );
                painter.fillTriangles(pts, 3);
            }
            else
            {
                float width = 0.04f;
                float pts[] = {0.825f, 0.2f, 0.0f, width/fAspectRatio, width, 0.0f};

                UVsToScreen(pts,sizeof(pts)/sizeof(pts[0]) );

                painter.setPrimitiveColor(Vector4F(1,0,0,1));
                painter.fillElipse(pts[0], pts[1], pts[3], pts[4]);
            }

            painter.endPrimitive();
        }
    }
}

void QtSimulatorWindow::RenderTransparentRectangle(int x, int y, int cx, int cy, float R, float G, float B, float A)
{
    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);

    OpenGLPainter painter(_renderer);
    painter.setFontRenderer(&_font);
    painter.selectPrimitiveShader(&_simpleColorPrimitiveShaderProgram);

    OpenGLPipeline& p = OpenGLPipeline::Get(painter.renderer()->camID);
    int w, h;
    GetScreenDims(w, h);

    OpenGLPipeline::applyScreenProjection(p, 0, 0, w, h);

    painter.beginPrimitive();

    painter.setPrimitiveColor({R, G, B, A});
    painter.fillRect(x, y, cx, cy);

    painter.endPrimitive();

    glEnable(GL_DEPTH_TEST);
}

void QtSimulatorWindow::RenderMouseFlying(float cx, float cy)
{
    glDisable(GL_DEPTH_TEST);

    float divide = 10.0f;

    OpenGLPainter painter(_renderer);
    painter.setFontRenderer(&_font);
    painter.selectPrimitiveShader(&_simpleColorPrimitiveShaderProgram);

    OpenGLPipeline& p = OpenGLPipeline::Get(painter.renderer()->camID);
    p.GetModel().Push();
    OpenGLPipeline::applyScreenProjection(p, 0, 0, cx, cy);

    painter.beginPrimitive();

    painter.setPrimitiveColor({1,1,1,1});
    painter.drawRect(cx/2 - cx/divide, cy/2 - cy/divide, 2 * cx/divide, 2 * cy/divide);

    painter.drawRect(cx/2- 10, cy/2 - 10, 20, 20);


#ifdef ANDROID
    JSONRigidBody *pRigidBody = _WorldSystem.focusedRigidBody();
    if( pRigidBody)
    {
    	float x = pRigidBody->airGetAileron() * cx / 120 +cx/2;
    	float y = -pRigidBody->airGetPitch() * cy / 120 + cy/2;

#define ACCEL_SAMPLE_COUNT 10
    	static float samples[ACCEL_SAMPLE_COUNT*2] = {};
    	static int samplesIdx = 0;

    	samples[samplesIdx*2] = x;
    	samples[samplesIdx*2+1] = y;
    	samplesIdx ++;
    	if( samplesIdx == ACCEL_SAMPLE_COUNT)
    		samplesIdx = 0;

    	x = 0.0f;
    	y = 0.0f;
    	for( int i=0; i < ACCEL_SAMPLE_COUNT; ++i)
    	{
    		x += samples[i*2];
    		y += samples[i*2+1];
    	}
    	x /= ACCEL_SAMPLE_COUNT;
    	y /= ACCEL_SAMPLE_COUNT;

		painter.drawRect(x-5, y-5, 10, 10);
    }
#else
    int x, y;
    GetMousePos(x, y);

    painter.drawRect(x-5, y-5, 10, 10);
#endif

    painter.endPrimitive();
    p.GetModel().Pop();
    glEnable(GL_DEPTH_TEST);
}

void QtSimulatorWindow::renderCockpitPanel(int width, int height, int panelHeight)
{
    if (panelHeight < 4 || width < 8)
        return;

    const int margin = std::max(1, panelHeight / 36);
    const double scale = std::min((width - 2 * margin) / static_cast<double>(cockpitPanelWidth),
                                  (panelHeight - 2 * margin) / static_cast<double>(displaySize));
    if (scale <= 0)
        return;

    auto* focus = _WorldSystem.focusedRigidBody();
    auto pfdParameters = _pfdParameters;
    pfdParameters.ils.runway = _ilsRunway;
    if (_ilsRunway != IlsRunway::Off && focus)
    {
        const auto groundVelocity = QVRotate(~focus->getQGps(), focus->velocity());
        pfdParameters.ils = _WorldSystem.ilsGuidance(_ilsRunway, focus->getGPSLocation(), groundVelocity);
    }
    const qint64 frameMs = elapsedMilliseconds();
    const qint64 elapsedMs = frameMs - _flightDirectorFrameMs;
    if (focus != _flightDirectorBody || elapsedMs < 0 || elapsedMs > 300)
        _flightDirector = {};
    _flightDirectorFrameMs = frameMs;
    _flightDirectorBody = focus;
    _flightDirector.update(pfdParameters.ils, pfdParameters.bankDegrees, elapsedMs * 0.001);
    pfdParameters.flightDirector = _flightDirector;
    const auto roundPower = [](float value)
    {
        return std::isfinite(value) ? qRound(std::clamp(value, -100.0f, 100.0f)) : 0;
    };
    ThrottleQuadrantParameters throttle;
    EngineDisplayParameters engines;
    if (focus)
    {
        throttle.available = true;
        throttle.output = roundPower(focus->getPowerOutput(0));
        throttle.command = focus->getState() == JSONRigidBody::STATE::PLAYBACK ?
            throttle.output : roundPower(focus->getPower(0));
    }
    if (const auto* a320 = dynamic_cast<const BAAirbus320JSONRigidBody*>(focus))
    {
        engines.emplace();
        for (int index = 0; index < 2; ++index)
        {
            const auto speeds = a320->engineSpeeds(index == 0);
            auto& engine = (*engines)[index];
            engine.n1Tenths = qRound(speeds.n1 * 10);
            engine.n2Tenths = qRound(speeds.n2 * 10);
            if (focus->getState() != JSONRigidBody::STATE::PLAYBACK)
                engine.commandedN1Tenths = qRound(speeds.commandedN1 * 10);
        }
    }

    if (!_renderedPfdParameters || !(*_renderedPfdParameters == pfdParameters) ||
        !_renderedNdParameters || !(*_renderedNdParameters == _ndParameters) ||
        _renderedEngines != engines || !_renderedThrottle || !(*_renderedThrottle == throttle))
    {
        {
            QPainter painter(&_cockpitPanelImage);
            // The top of the quad samples OpenGL texture coordinate v = 1.
            painter.translate(0, _cockpitPanelImage.height());
            painter.scale(1, -1);
            painter.fillRect(_cockpitPanelImage.rect(), QColor(20, 24, 27));

            constexpr int bezel = 10;
            constexpr int aperture = displaySize - 2 * bezel;
            const QRectF pfd(bezel, bezel, aperture, aperture);
            const QRectF nd(displaySize + bezel, bezel, aperture, aperture);
            const QRectF ewd(2 * displaySize + bezel, bezel, aperture, aperture);
            PfdRenderer::render(painter, pfd, pfdParameters);
            NavigationDisplayRenderer::render(painter, nd, _ndParameters);
            EngineDisplayRenderer::render(painter, ewd, engines);
            ThrottleQuadrantRenderer::render(painter, throttleDesignViewport, throttle);
            painter.setPen(QPen(QColor(58, 67, 72), 2));
            painter.setBrush(Qt::NoBrush);
            painter.drawRect(pfd);
            painter.drawRect(nd);
            painter.drawRect(ewd);
        }

        _cockpitPanelTexture.bind();
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, _cockpitPanelImage.width(), _cockpitPanelImage.height(),
                       GL_RGBA, GL_UNSIGNED_BYTE, _cockpitPanelImage.constBits());
        _renderedPfdParameters = pfdParameters;
        _renderedNdParameters = _ndParameters;
        _renderedEngines = engines;
        _renderedThrottle = throttle;
    }

    const int top = height - panelHeight;
    auto& pipeline = OpenGLPipeline::Get(_renderer->camID);
    pipeline.Push();
    RenderTransparentRectangle(0, top, width, panelHeight, 20 / 255.0f, 24 / 255.0f, 27 / 255.0f, 1.0f);
    RenderTransparentRectangle(0, top, width, 2, 58 / 255.0f, 67 / 255.0f, 72 / 255.0f, 1.0f);
    pipeline.Pop();

    const int textureWidth = qRound(cockpitPanelWidth * scale);
    const int textureHeight = qRound(displaySize * scale);
    const QRect panel(width - margin - textureWidth, top + (panelHeight - textureHeight) / 2,
                      textureWidth, textureHeight);
    _cockpitThrottleViewport = QRectF(
        panel.x() + throttleDesignViewport.x() * panel.width() / cockpitPanelWidth, panel.y(),
        throttleDesignViewport.width() * panel.width() / cockpitPanelWidth, panel.height());
    renderTextureInRect(_cockpitPanelTexture, panel, 1.0f);
}

void QtSimulatorWindow::RenderTexture(OpenGLTexture2D& texID, float U, float V, float heightFraction)
{
    int sw, sh;
    GetScreenDims(sw, sh);
    if (sw <= 0 || sh <= 0)
        return;

    const int size = std::min(static_cast<int>(heightFraction * sh), sw);
    renderTextureInRect(texID, QRect(static_cast<int>(sw * U - size / 2.0f),
        static_cast<int>(sh * V - size / 2.0f), size, size), 0.5f);
}

void QtSimulatorWindow::renderTextureInRect(OpenGLTexture2D& texture, const QRect& bounds, float opacity)
{
    int sw, sh;
    GetScreenDims(sw, sh);
    const bool depthTest = glIsEnabled(GL_DEPTH_TEST);
    glEnable(GL_BLEND);

    _renderer->useProgram(_fontShaderProgram);
    _renderer->progId().sendUniform("texID", 0);
    _renderer->progId().sendUniform("textColor", 1, 1, 1, opacity);

    OpenGLTextureRenderer2D r(_renderer);
    r.onSize(0, 0, sw, sh);
    r.beginRender();
    texture.bind();
    r.render(bounds.x(), bounds.y(), bounds.width(), bounds.height());
    r.endRender();

    if (depthTest)
        glEnable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    OpenGLTexture2D::unBind();
    OpenGLShaderProgram::useDefault();
}

void QtSimulatorWindow::RenderFPS()
{
    glEnable(GL_BLEND);
    _renderer->dt = frameTime();
    _renderer->camID = 0;

    _font.selectFont(&_myFontTexture);
    _font.setColor(Vector4F(1,1,1,1));

    int w, h;
    GetScreenDims(w, h);

    OpenGLPipeline& p = OpenGLPipeline::Get(_renderer->camID);
    p.Push();
    OpenGLPipeline::applyScreenProjection(p, 0, 0, w, h);
    p.GetModel().Translate(0, 30,0);

    _font.beginRender();

    float fps = 0.0f;
    for( int i=0; i < FPS_RESOLUTION; i++ )
        fps += _framerate[i];

    char text[256]="";
    sprintf( text, "%.0f", fps / FPS_RESOLUTION);
    _font.renderText( 15, 5, text );

    _font.endRender();
    p.Pop();
    glDisable(GL_BLEND);
}

void QtSimulatorWindow::renderAircraftLodDiagnostic()
{
    auto* aircraft = dynamic_cast<TrackerAirbusRigidBody*>(_WorldSystem.focusedRigidBody());
    if (!aircraft)
        return;
    const auto label = aircraft->exterior().diagnosticLabel();
    if (label.empty())
        return;

    int width, height;
    GetScreenDims(width, height);
    auto& pipeline = OpenGLPipeline::Get(0);
    pipeline.Push();
    OpenGLPipeline::applyScreenProjection(pipeline, 0, 0, width, height);
    _renderer->camID = 0;
    _font.selectFont(&_myFontTexture);
    _font.setColor(Vector4F(1, 1, 1, 1));
    const bool wasBlending = glIsEnabled(GL_BLEND);
    glEnable(GL_BLEND);
    _font.beginRender();
    _font.renderText(15, 54, label.c_str());
    _font.endRender();
    if (!wasBlending)
        glDisable(GL_BLEND);
    pipeline.Pop();
}

void QtSimulatorWindow::RenderInfo()
{
    int w, h;
    GetScreenDims(w, h);

    RenderTransparentRectangle(0,0, w/2, h/2, 0, 0, 1, 0.5f);

    float fps = 0.0f;

    if( isRunning() )
        for( int i=0; i < FPS_RESOLUTION; i++ )
            fps += _framerate[i];

    glEnable(GL_BLEND);
    _renderer->dt = frameTime();
    _renderer->camID = 0;

    OpenGLPipeline& p = OpenGLPipeline::Get(_renderer->camID);
    p.Push();
    OpenGLPipeline::applyScreenProjection(p, 0, 0, w, h);
    p.GetModel().Translate(0, 30,0);

    _font.selectFont(&_myFontTexture);
	_font.setColor(Vector4F(1, 1, 1, 1));
	_font.beginRender();
    
    _font.renderText( 15, 15, "3D Virtual World by Mo" );
    _font.renderText( 15, 30, "------------------------------------------" );

    static char *Version = (char*)glGetString(GL_VERSION);
    static char *Renderer = (char*)glGetString(GL_RENDERER);
    static char *Vendor = (char*)glGetString(GL_VENDOR);

    char text[1024]= {};
    JSONRigidBody *pRigidBody = _WorldSystem.focusedRigidBody();

    sprintf( text, "OpenGL [%s], Vendor [%s], Renderer[%s]", Version, Vendor, Renderer );
    _font.renderText(15, 45, text );

    std::string strFocus;
    if (pRigidBody)
        strFocus = pRigidBody->getID();
    else
        strFocus = "##NONE##";

    sprintf( text, "Object [%s], Running [%d]", strFocus.c_str(), isRunning() );
    _font.renderText(15, 60, text );

    GPSLocation cameraGPS(_camera.localView()->getPosition());
    Vector3F orientation = _camera.localView()->getOrientation();

    sprintf( text, "FPS :%d: Q: [%.2f,%.2f,%.2f]",
                        int(fps / FPS_RESOLUTION),
                        orientation.x,
                        orientation.y,
                        orientation.z);
    _font.renderText(15, 75, text );

    sprintf( text, "CameraPosition: [%.8f N, %.8f E] (%.2f)", cameraGPS._lat, cameraGPS._lng, cameraGPS._height );
    _font.renderText( 15, 90, text );

    if( pRigidBody )
    {
        Vector3D pos = pRigidBody->position();
        Vector3D vel = pRigidBody->velocity();

        Vector3D e = pRigidBody->getEuler();
        Vector3D vb = pRigidBody->velocityBody();

        GPSLocation gpsLocation(pRigidBody->position());

        sprintf( text, "ModelPosition: [%.8f N, %.8f E] (%.2f)", gpsLocation._lat, gpsLocation._lng, gpsLocation._height );

        _font.renderText(15, 105, text );

        double velMag = vel.Magnitude();

        sprintf( text, "Vel: [%.2f,%.2f,%.2f] (Kts:%.2f)(Mph:%.2f)", vel.x, vel.y, vel.z, MS_TO_KTS(velMag), MS_TO_MPH(velMag) );
        _font.renderText( 15, 120, text );

        //MOJ_JEB
        /*if( _audiA8.hasFocus() )
            sprintf_s( text, _countof(text), "E [%.2f, %.2f, %.2f], Speed : (%4.2fmph)", e.x, e.y, e.z, MS_TO_MPH(vel.Magnitude()) );
        else
            sprintf_s( text, _countof(text), "E [%.2f, %.2f, %.2f], V [%.2f, %.2f, %.2f](%4.2fkts), VB [%.2f, %.2f, %.2f]",
                e.x, e.y, e.z, vel, MS_TO_KTS(vel.Magnitude()), vb.x, vb.y, vb.z  );*/

        //_oglFont.RenderFont( 15, 105, text );

        //sprintf_s( text, _countof(text), "" );

        //MOJ_JEB
        /*if( _WorldSystem.focusedRigidBody() == &_airbusAircraft )
        {
            sprintf_s( text, _countof(text), "Steering Ang [%.2f] Vel [%4.2fkts] -- L[%4.2fkts]R[%4.2fkts], Engine L :%.1f: R :%.1f:",
                _airbusAircraft._front_wheel.spring().getSteeringAngle(), MS_TO_KTS(_airbusAircraft._front_wheel.spring().getWheelSpeed()), MS_TO_KTS(_airbusAircraft._left_wheel.spring().getWheelSpeed()), MS_TO_KTS(_airbusAircraft._right_wheel.spring().getWheelSpeed()),
                _airbusAircraft._left_engine._actual_thrust_percent, _airbusAircraft._right_engine._actual_thrust_percent
                );
        }

        if( _WorldSystem.focusedRigidBody() == &_audiA8 )
        {
            const HeightData & hd = _audiA8._leftFrontWheel.spring().getHeightData();
            sprintf_s( text, _countof(text), "sepDist : [%.8f]",
                _audiA8._leftFrontWheel.spring().separatorDistance() );
        }*/

        //_oglFont.RenderFont( 15, 135, text );

        const Vector3D& angVel = pRigidBody->angularVelocity();
        const Vector3D& cg = pRigidBody->cg();

        sprintf( text, "Ang V[%.2f,%.2f,%.2f] CG[%.2f,%.2f,%.2f]", angVel.x, angVel.y, angVel.z, cg.x, cg.y, cg.z );
        _font.renderText(15, 135, text );


        double dHeightOfGround(0.0);
        QuarternionD qPlane;

        HeightData data;
        if( _WorldSystem.getHeightFromPosition(cameraGPS, data ) )
        {
            Vector3F euler = -MathSupport<float>::MakeEuler( data.qNormal() ) ;
            sprintf( text, "HeightAbovePlane :[%.8f], Euler : [%.2f,%.2f,%.2f]", data.Height(),euler.x, euler.y, euler.z );
        }
        else
            sprintf( text, "HeightAbovePlane :[NOT AVAILABLE]");

        _font.renderText(15, 150, text );

        sprintf(text, "View [%d]:%s: Zoom :%.2f:", _WorldSystem.curViewIdx(), _WorldSystem.getCameraDescription().c_str(), _camera.localView()->getZoom());
        _font.renderText(15, 165, text );

        Vector3D acceleration = pRigidBody->getForce() / pRigidBody->getMass();
        double gForce = 1+acceleration.y / pRigidBody->gravity().y;

        JSONRigidBody::STATE state = JSONRigidBody::STATE::NORMAL;
        state = pRigidBody->getState();

        sprintf(text, "G :[%.2f], FlightRec [%s]", gForce,
            state ==JSONRigidBody::STATE::NORMAL ? "Normal": (state ==JSONRigidBody::STATE::RECORDING ? "Recording": "Playback" ) );
        _font.renderText(15, 180, text );

        sprintf( text, "Camera-Object distance :%.2f: miles", _WorldSystem.focusedRigidBody()->getGPSLocation().distanceTo( _camera.localView()->getPosition() )*3.2808/5280 );
        _font.renderText(15, 195, text );

        if (state == JSONRigidBody::STATE::PLAYBACK)
        {
            sprintf(text, "Playback-> %3.2f/%3.0fsecs",
                                        pRigidBody->getFlightRecorder().timeSoFar(),
                                        pRigidBody->getFlightRecorder().totalTime()
                                            );
            _font.renderText(15, 210, text);
        }

        /*auto *rigidBody = _WorldSystem.focusedRigidBody();

        if (rigidBody && rigidBody->getName().substr(0, 3) == "Air")
        {
            sprintf_s( text, _countof(text), "Airbus heights [%.2f][F:%.2f, L:%.2f,R:%.2f] ",
                                    _airbusAircraft.Height(),
                                    _airbusAircraft._front_wheel.Height(),
                                    _airbusAircraft._left_wheel.Height(),
                                    _airbusAircraft._right_wheel.Height() );

            _oglFont.RenderFont( 15, 195, text );
        }*/
    }

    _font.endRender();
    OpenGLShaderProgram::useDefault();
    glDisable(GL_BLEND);
    p.Pop();
}

void QtSimulatorWindow::setupCameraOrientation()
{
    OpenGLMatrixStack & mat = OpenGLPipeline::Get(0).GetView();
    mat.Rotate(_camera.localView()->getOrientation());
}

void QtSimulatorWindow::setupCameraPosition(bool bReflection)
{
    OpenGLMatrixStack & mv = OpenGLPipeline::Get(0).GetView();

    GPSLocation pos = _camera.localView()->getPosition();

    if (bReflection)
    {
        mv.Translate(0, pos._height, 0);
        mv.Scale(1, -1, 1);
        mv.Translate(0, -pos._height, 0);
    }

    mv.TranslateLocation(pos);
}

void QtSimulatorWindow::processInputsForCamera()
{
#ifdef WIN32
    bool bShiftOn = isKeyDown(Qt::Key_Shift);
    bool bControlOn = isKeyDown(Qt::Key_Control);

    float jump = (bShiftOn ? 100 : 2);

    if (bControlOn)
        jump /= 10;

    if( isKeyDown(Qt::Key_Left))
        _camera.incrOrientation(0, 0,  -(bShiftOn ? 5 : 0.5));

    if( isKeyDown(Qt::Key_Right))
        _camera.incrOrientation(0, 0, (bShiftOn ? 5 : 0.5));

    if( isKeyDown(Qt::Key_Up))
        _camera.incrOrientation((bShiftOn ? 5 : 0.5), 0, 0);

    if( isKeyDown(Qt::Key_Down))
        _camera.incrOrientation(- (bShiftOn ? 5 : 0.5), 0, 0);

    if( isKeyDown(Qt::Key_Z) || isKeyDown(Qt::Key_X))
    {
        int iFactor = isKeyDown(Qt::Key_Z) ? -1 : 1;
        _camera.incrOrientation(0, iFactor * (bShiftOn ? jump / 10 : (bControlOn ? jump * 20 : jump)),0);
    }

    if( isKeyDown(Qt::Key_Q))
        _camera.moveForwards(jump);

    if( isKeyDown(Qt::Key_A))
        _camera.moveForwards(-jump);

    if( isKeyDown(Qt::Key_C))
        _camera.moveForwards(jump * 2, -90);

    if( isKeyDown(Qt::Key_V))
        _camera.moveForwards(jump * 2, 90);

    if( isKeyDown(Qt::Key_W))
        _camera.moveUp(jump/4);

    if( isKeyDown(Qt::Key_S))
        _camera.moveUp(-jump/4);

    if( isKeyDown(Qt::Key_Space))
        _camera.setZOrientation(0.0f);

    if (isKeyDown(Qt::Key_Minus) )
        _camera.incrZoom( -0.1f);

    if (isKeyDown(Qt::Key_Plus) || isKeyDown(Qt::Key_Equal))
        _camera.incrZoom( 0.1f);
#endif
}

void QtSimulatorWindow::persistSettings(bool bSerialise)
{
    const auto filename = QStringLiteral("lastpos.json");
    if (bSerialise)
    {
        QJsonObject state{
            {QStringLiteral("UserPolyLineView"), _bUserPolygonLineView},
            {QStringLiteral("IsRunning"), isRunning()},
            {QStringLiteral("IlsRunway"), static_cast<int>(_ilsRunway)},
            {QStringLiteral("Environment"), _environment.save()},
            {QStringLiteral("global_fg_debug"), global_fg_debug},
            {QStringLiteral("global_info"), global_info},
            {QStringLiteral("global_force_lines_debug"), static_cast<int>(global_force_lines_debug)}
        };
        _WorldSystem.persistWriteState(state);

        QSaveFile file(filename);
        const auto data = QJsonDocument(state).toJson(QJsonDocument::Indented);
        if (!file.open(QIODevice::WriteOnly) || file.write(data) != data.size() || !file.commit())
            qWarning("Could not save simulator settings: %s", qPrintable(file.errorString()));
        return;
    }

    QFile file(filename);
    if (!file.open(QIODevice::ReadOnly))
        return;

    const auto data = file.readAll();
    if (data.trimmed().isEmpty())
        return;

    QJsonParseError error;
    const auto document = QJsonDocument::fromJson(data, &error);
    if (!document.isObject())
    {
        if (error.error == QJsonParseError::NoError)
            qWarning("Could not read simulator settings: expected a JSON object");
        else
            qWarning("Could not read simulator settings: %s", qPrintable(error.errorString()));
        return;
    }

    const auto state = document.object();
    _bUserPolygonLineView = state.value(QStringLiteral("UserPolyLineView")).toBool(_bUserPolygonLineView);
    setRunning(state.value(QStringLiteral("IsRunning")).toBool(isRunning()));
    const int ilsRunway = state.value(QStringLiteral("IlsRunway")).toInt(static_cast<int>(IlsRunway::Off));
    if (ilsRunway >= static_cast<int>(IlsRunway::Off) && ilsRunway < static_cast<int>(IlsRunway::Count))
        _ilsRunway = static_cast<IlsRunway>(ilsRunway);
    global_fg_debug = state.value(QStringLiteral("global_fg_debug")).toBool(global_fg_debug);
    global_info = state.value(QStringLiteral("global_info")).toBool(global_info);
    const int forceLines = state.value(QStringLiteral("global_force_lines_debug")).toInt(-1);
    if (forceLines >= force_lines_begin && forceLines < force_lines_end)
        global_force_lines_debug = static_cast<__global_force_lines_debug>(forceLines);

    _environment.restore(state.value(QStringLiteral("Environment")).toObject());
    _WorldSystem.persistReadState(state);
}

std::pair<float, float> QtSimulatorWindow::UVtoScreen(float U, float V)
{
    return { _currentDims.first *U , _currentDims.second * V};
}

void QtSimulatorWindow::UVsToScreen(float *pts, int count)
{
    for(int i = 0; i < count; i+=3)
    {
        auto screenPt = UVtoScreen(pts[i], pts[i+1]);
        pts[i] = screenPt.first;
        pts[i+1] = screenPt.second;
    }
}

void QtSimulatorWindow::OnInitPolyMode()
{
#ifdef WIN32
    if( _bUserPolygonLineView )
        glPolygonMode(GL_FRONT_AND_BACK, GL_LINE );
    else
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL );
#endif
}

QSizeF QtSimulatorWindow::environmentViewport() const
{
    return QSizeF(width(), _cockpitView ? height() * 0.5 : height());
}

void QtSimulatorWindow::updateEnvironment(const QDateTime& utc)
{
    const auto* focus = _WorldSystem.focusedRigidBody();
    const JSONRigidBody* aircraft = dynamic_cast<const TrackerAirbusRigidBody*>(focus);
    if (!aircraft)
        aircraft = dynamic_cast<const HarrierJSONRigidBody*>(focus);
    if (!aircraft && !_trackerAircraft.empty())
        aircraft = _trackerAircraft.front();
    const auto position = aircraft ? aircraft->getGPSLocation() : GPSLocation(51.47, -0.4543);
    _skyConditions = calculateSky(utc, position._lat, position._lng);
    auto& weather = _environment.weather();
    weather.update(position);
    const auto elapsed = _cloudClock.isValid() ? _cloudClock.nsecsElapsed() / 1.0e9 : 0.0;
    _cloudClock.start();
    _weatherVisibility = _environmentClouds.prepare(OpenGLPipeline::Get(0), _camera.localView()->getPosition(),
                                                    position, weather.conditions(), _skyConditions, weather.opacity, elapsed);

    // Astronomy is evaluated at the aircraft. Express its directions in the
    // camera's tangent basis for both the sky shader and the shadow camera.
    Matrix4x4D tangent;
    tangent.LoadIdentity();
    tangent.ApplyViewMatrix(_camera.localView()->getPosition(), true);
    tangent.ApplyModelMatrix(position, true);
    const auto reorient = [&tangent](const Vector3F& direction) {
        const auto rotated = tangent * Vector4D(direction.x, direction.y, direction.z, 0);
        return Vector3F(rotated.x, rotated.y, rotated.z).Unit();
    };
    _skyConditions.sunDirection = reorient(_skyConditions.sunDirection);
    _skyConditions.moonDirection = reorient(_skyConditions.moonDirection);
    _WorldSystem.setLightDirection(_skyConditions.sunDirection);
    _WorldSystem.setLightFraction(0.28f + 0.62f * _skyConditions.daylight);
}

void QtSimulatorWindow::OnRenderSkyBox()
{
    _renderer->camID = 0;
    const bool culling = glIsEnabled(GL_CULL_FACE);
    glDisable(GL_CULL_FACE);
    glDepthMask(GL_FALSE);
    _environmentSky.render(*_renderer, OpenGLPipeline::Get(0), _environment.preset(), _skyConditions, _weatherVisibility);
    glDepthMask(GL_TRUE);
    if (culling)
        glEnable(GL_CULL_FACE);
}
