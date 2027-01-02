#include "stdafx.h"
#include "AeroFlowPanel.h"
#include "QtSimulatorWindow.h"
#include "AerodynamicDiagnostics.h"
#include "FlightCalibration.h"
#include "AirProperties.h"
#include <cmath>

#include <QCheckBox>
#include <QSlider>
#include "TunnelSections.h"
#include <QComboBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QSaveFile>
#include <QScrollArea>
#include <QSettings>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QDoubleSpinBox>
#include <QTextStream>
#include <QTimer>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
using namespace AeroFlow;
constexpr const char* aircraftNames[]{"A320","A380","SR22","Harrier"};
constexpr const char* spanNames[]{"Angle of attack (°)","Section CL","Section CD","Lift (N)","Drag (N)",
    "Panel lift / span (N/m)","Dynamic pressure (Pa)","Downwash Y (m/s)","Actual deflection (°)"};
constexpr const char* plotNames[]{"CL","CD","Cm","Cl","Cn","L/D","CL versus CD"};
constexpr const char* sweepNames[]{"Angle of attack (°)","Sideslip (°)","True airspeed (m/s)","Mach","Flap detent",
    "Flap (°)","Slat (°)","Elevator (°)","Aileron (°)","Spoilers (%)","Trim (°)","Gear (0–1)","Throttle (%)","Nozzle (°)"};

QString vec(const Vector3D& v,int decimals=2)
{
    return QStringLiteral("%1 / %2 / %3").arg(v.x,0,'f',decimals).arg(v.y,0,'f',decimals).arg(v.z,0,'f',decimals);
}

QVBoxLayout* section(QVBoxLayout* parent,const QString& name)
{
    auto* box=new QGroupBox(name);
    auto* layout=new QVBoxLayout(box);
    parent->addWidget(box);
    return layout;
}

QPushButton* button(QBoxLayout* parent,const QString& text)
{
    auto* b=new QPushButton(text);
    parent->addWidget(b);
    return b;
}
}

class FlowChart final : public QWidget
{
public:
    using Points=QVector<QPointF>;
    explicit FlowChart(QWidget* parent=nullptr) : QWidget(parent) { setMinimumHeight(168); }
    void assign(QString x,QString y,Points left,Points right={},bool scatter=false,bool sort=true)
    {
        if (sort)
        {
            const auto order=[](const QPointF& a,const QPointF& b){ return a.x()<b.x(); };
            std::sort(left.begin(),left.end(),order);
            std::sort(right.begin(),right.end(),order);
        }
        _x=std::move(x); _y=std::move(y); _left=std::move(left); _right=std::move(right); _scatter=scatter;
        update();
    }
protected:
    void paintEvent(QPaintEvent*) override
    {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        p.fillRect(rect(),QColor("#101923"));
        const QRectF area(57,27,width()-76,height()-60);
        if (area.width()<=0||area.height()<=0) return;
        p.setPen(QColor("#90afbe"));
        p.drawText(QRectF(10,4,width()-20,20),Qt::AlignLeft,_y);
        p.drawText(QRectF(0,height()-25,width()-12,22),Qt::AlignRight,_x);
        if (_left.empty() && _right.empty())
        {
            p.drawText(area,Qt::AlignCenter,tr("No data for this selection"));
            return;
        }
        double xmin=1e50,xmax=-1e50,ymin=1e50,ymax=-1e50;
        for (const auto& set:{&_left,&_right}) for (const auto& v:*set)
        {
            xmin=std::min(xmin,v.x()); xmax=std::max(xmax,v.x());
            ymin=std::min(ymin,v.y()); ymax=std::max(ymax,v.y());
        }
        if (xmax-xmin<1e-8) { xmin-=.5; xmax+=.5; }
        if (ymax-ymin<1e-8) { ymin-=.5; ymax+=.5; }
        for (int i=0;i<=4;++i)
        {
            const auto y=area.bottom()-area.height()*i/4;
            p.setPen(QColor("#2b4050")); p.drawLine(QPointF(area.left(),y),QPointF(area.right(),y));
            p.setPen(QColor("#90afbe"));
            p.drawText(QRectF(0,y-8,area.left()-4,16),Qt::AlignRight,QString::number(ymin+(ymax-ymin)*i/4,'g',3));
        }
        p.drawText(QPointF(area.left(),area.bottom()+14),QString::number(xmin,'g',3));
        p.drawText(QPointF(area.right()-24,area.bottom()+14),QString::number(xmax,'g',3));
        for (int side=0;side<2;++side)
        {
            const auto& data=side ? _right : _left;
            p.setPen(QPen(QColor(side ? "#8fd977" : "#65d5ed"),1.5));
            QPainterPath path;
            bool start=true;
            for (const auto& v:data)
            {
                const QPointF point(area.left()+area.width()*(v.x()-xmin)/(xmax-xmin),
                                   area.bottom()-area.height()*(v.y()-ymin)/(ymax-ymin));
                if (_scatter) p.drawEllipse(point,1.7,1.7);
                else if (start) { path.moveTo(point); start=false; }
                else path.lineTo(point);
            }
            if (!_scatter) p.drawPath(path);
        }
    }
private:
    QString _x,_y;
    Points _left,_right;
    bool _scatter=false;
};

QDoubleSpinBox* AeroFlowPanel::value(QFormLayout* form,const QString& label,double lo,double hi,double v,int precision)
{
    auto* widget=new QDoubleSpinBox;
    widget->setRange(lo,hi); widget->setDecimals(precision); widget->setValue(v);
    widget->setKeyboardTracking(false);
    form->addRow(label,widget);
    return widget;
}

AeroFlowPanel::AeroFlowPanel(QtSimulatorWindow& sim,QWidget* parent) : QWidget(parent),_sim(sim)
{
    using namespace AeroFlow;
    auto* outer=new QHBoxLayout(this);
    auto* scroll=new QScrollArea;
    scroll->setWidgetResizable(true);
    outer->addWidget(scroll);
    auto* content=new QWidget;
    scroll->setWidget(content);
    auto* root=new QHBoxLayout(content);
    auto* controls=new QVBoxLayout;
    auto* data=new QVBoxLayout;
    root->addLayout(controls,1); root->addLayout(data,2);
    auto* mode=section(controls,tr("Mode"));
    _mode=new QComboBox;
    _mode->addItems({tr("Off"),tr("Live aircraft"),tr("Isolated wind tunnel")});
    _mode->setObjectName("aeroFlowMode");
    mode->addWidget(_mode);
    auto* actions=new QHBoxLayout;
    mode->addLayout(actions);
    auto* copy=button(actions,tr("Copy aircraft state")); auto* reset=button(actions,tr("Reset"));
    auto* evaluateButton=button(mode,tr("Evaluate condition"));
    evaluateButton->setObjectName("aeroFlowEvaluate");
    auto* camera=new QComboBox;
    camera->addItems({tr("Isometric"),tr("Front"),tr("Rear"),tr("Side"),tr("Above")});
    mode->addWidget(camera);
    auto* instructions=new QLabel(tr("Chords with normals: cyan authored, yellow effective. Isolated view: drag to orbit, right-drag to pan, scroll to zoom. Ctrl+Shift+W toggles the tunnel."));
    instructions->setWordWrap(true);
    mode->addWidget(instructions);
    auto* state=section(controls,tr("Isolated test condition"));
    _stateFields=new QFormLayout;
    state->addLayout(_stateFields);
    _aircraft=new QComboBox;
    _aircraft->setObjectName("aeroFlowAircraft");
    for (const auto* name:aircraftNames) _aircraft->addItem(QString::fromLatin1(name));
    _stateFields->addRow(tr("Aircraft"),_aircraft);
    _study=new QComboBox;
    _study->setObjectName("tunnelStudy");
    _stateFields->addRow(tr("Experimental profile"),_study);
    auto* applyFlight=button(state,tr("Apply profile to matching live Airbus"));
    connect(applyFlight,&QPushButton::clicked,this,[this]{
        const bool applied=_sim.selectStudyFlight(_aircraft->currentIndex(),_study->currentIndex());
        _notice->setText(applied?tr("Applied %1 to live aircraft. F5 restores Original.").arg(_study->currentText()):
                                  tr("Select the same live Airbus outside replay."));
    });
    auto* visual=section(data,tr("Section inspection · click a physical panel in the 3D view"));
    auto* layout=new QFormLayout;
    visual->addLayout(layout);
    auto* mesh=new QComboBox;
    mesh->setObjectName("tunnelMesh");
    mesh->addItems({tr("Solid"),tr("Transparent"),tr("Wireframe"),tr("Physical only"),tr("X-ray")});
    layout->addRow(tr("Aircraft mesh"),mesh);
    auto* opacity=value(layout,tr("Transparent coverage"),0,1,.35);
    auto* ortho=new QCheckBox(tr("Orthographic projection"));
    layout->addRow(ortho);
    auto redraw=[this,mesh,opacity,ortho]{
        _options.meshMode=mesh->currentIndex(); _options.meshOpacity=opacity->value();
        _options.orthographic=ortho->isChecked(); pushOptions();
    };
    connect(mesh,&QComboBox::currentIndexChanged,this,redraw);
    connect(opacity,&QDoubleSpinBox::valueChanged,this,redraw);
    connect(ortho,&QCheckBox::toggled,this,redraw);
    auto* station=new QSlider(Qt::Horizontal);
    station->setRange(0,8); station->setValue(4); station->setObjectName("tunnelStation");
    auto* tail=new QCheckBox(tr("Horizontal tail"));
    layout->addRow(tail,station);
    auto* diagram=new QLabel;
    visual->addWidget(diagram);
    auto sectionPlot=[this,station,tail,diagram]{
        int m=_aircraft->currentIndex();
        if (m<0 || m>2) { diagram->clear(); return; }
        const auto& s=TunnelSections::samples[m][int(tail->isChecked())][station->value()];
        QPixmap pix(440,142); pix.fill(QColor("#0b1926"));
        QPainter painter(&pix); painter.setRenderHint(QPainter::Antialiasing);
        double a=(s.lower[0]+s.upper[0])/2, b=(s.lower[10]+s.upper[10])/2;
        double scale=350/(s.z1-s.z0), inc=std::atan2(a-b,s.z1-s.z0)*180/3.141592653589793;
        auto y=[=](double v){return 70+scale*((a+b)/2-v);};
        painter.setPen(QPen(Qt::gray,1,Qt::DashLine));
        painter.drawLine(QLineF(40,y(a),390,y(a)));
        painter.setPen(QPen(Qt::white,1.5));
        for (auto values:{s.lower,s.upper})
            for (int j=0;j<10;++j)
                painter.drawLine(QLineF(40+35*j,y(values[j]),75+35*j,y(values[j+1])));
        painter.setPen(QPen(Qt::cyan,2));
        painter.drawLine(QLineF(40,y(a),390,y(b)));
        painter.drawArc(QRectF(-35,y(a)-75,150,150),0,int(-inc*16));
        painter.drawText(12,18,tr("Neutral LOD0   X %1 m   sampled chord %2°").arg(s.x,0,'f',2).arg(inc,0,'f',2));
        painter.drawText(12,133,tr("LE    →    aft     |     dashed horizontal body datum"));
        painter.end(); diagram->setPixmap(pix);
    };
    connect(station,&QSlider::valueChanged,this,sectionPlot);
    connect(tail,&QCheckBox::toggled,this,sectionPlot);
    connect(_aircraft,&QComboBox::currentIndexChanged,this,sectionPlot);
    sectionPlot();
    _speed=value(_stateFields,tr("True airspeed (m/s)"),0,310,95);
    _speed->setObjectName("aeroFlowSpeed");
    _height=value(_stateFields,tr("Altitude (m MSL)"),100,15000,1000,0);
    _height->setObjectName("aeroFlowAltitude");
    _mass=value(_stateFields,tr("Mass (kg, 0 = nominal)"),0,500000,0,0);
    _cg=new QComboBox; _cg->addItems({tr("Authored CG"),tr("Forward diagnostic preset"),tr("Aft diagnostic preset")});
    _cg->setObjectName("aeroFlowCg");
    _stateFields->addRow(tr("CG"),_cg);
    _wingOffset=value(_stateFields,tr("Wing offset (°)"),-4,4,0);
    _wingOffset->setObjectName("studyWing");
    _tailOffset=value(_stateFields,tr("Tail offset (°)"),-4,4,0);
    _path=value(_stateFields,tr("Air path (°)"),-10,10,0);
    _balance=new QCheckBox(tr("Solve six axes · free sideslip"));
    _balance->setObjectName("tunnelBalance");
    mode->addWidget(_balance);
    auto* solveButton=button(mode,tr("Solve trim · still air"));
    solveButton->setObjectName("aeroSolveTrim");
    connect(solveButton,&QPushButton::clicked,this,[this]{
        auto c=readCondition();
        c.balance=_balance->isChecked();
        if (!c.balance && (c.beta || c.rudder || c.aileron))
        {
            _notice->setText(tr("Set sideslip, rudder and aileron to zero, or select the six-axis solve."));
            return;
        }
        if (c.balance) c.aileron=c.rudder=c.beta=0;
        const auto issue=_tunnel.solveCondition(c);
        if (!issue.isEmpty()) { _notice->setText(issue); return; }
        applyCondition(c);
        evaluate();
        _notice->setText(tr("Trim root · pitch %1° · throttle %2% · preview rounded to field precision")
                         .arg(c.alpha+c.pathDeg,0,'f',3).arg(c.throttle,0,'f',2));
    });
    auto* back=button(mode,tr("Restore original live Airbus"));
    connect(back,&QPushButton::clicked,this,[this]{
        if (_sim.selectStudyFlight(_aircraft->currentIndex(),0))
        {
            _study->setCurrentIndex(0);
            _notice->setText(tr("Live Airbus restored to original aerodynamics."));
        }
    });
    _aoa=value(_stateFields,tr("Body AoA (°)"),-45,45,4);
    _aoa->setObjectName("aeroFlowAlpha");
    _beta=value(_stateFields,tr("Sideslip (°)"),-40,40,0);
    _beta->setObjectName("aeroFlowBeta");
    _heading=value(_stateFields,tr("Heading (° true)"),-180,360,0);
    _wx=value(_stateFields,tr("Pitch rate (rad/s)"),-2,2,0,3);
    _wy=value(_stateFields,tr("Yaw rate (rad/s)"),-2,2,0,3);
    _wz=value(_stateFields,tr("Roll rate (rad/s)"),-2,2,0,3);
    _wy->setObjectName("aeroFlowYawRate");
    _wz->setObjectName("aeroFlowRollRate");
    _configuration=new QComboBox; _configuration->setObjectName("aeroFlowConfiguration");
    _stateFields->addRow(tr("Flap / slat detent"),_configuration);
    _customAngles=new QCheckBox; _stateFields->addRow(tr("Set actual high-lift angles"),_customAngles);
    _flap=value(_stateFields,tr("Actual flap (°)"),0,62,0);
    _slat=value(_stateFields,tr("Actual slat (°)"),0,30,0);
    _down=new QCheckBox; _stateFields->addRow(tr("Gear down"),_down);
    _throttle=value(_stateFields,tr("Throttle / engine power (%)"),0,100,25);
    _throttle->setObjectName("aeroFlowThrottle");
    _elevator=value(_stateFields,tr("Elevator command (°)"),-25,25,0);
    _elevator->setObjectName("aeroFlowElevator");
    _trim=value(_stateFields,tr("Stabiliser / manual pitch trim (°)"),-17,17,0);
    _aileron=value(_stateFields,tr("Linked aileron (°)"),-25,25,0);
    _rudder=value(_stateFields,tr("Rudder (°)"),-30,30,0);
    _aileron->setObjectName("aeroFlowAileron");
    _rudder->setObjectName("aeroFlowRudder");
    _nozzle=value(_stateFields,tr("Shared actual nozzle angle (°)"),0,100,0);
    _nozzle->setObjectName("aeroFlowNozzle");
    _harrierReaction=new QCheckBox;
    _harrierReaction->setObjectName("aeroFlowHarrierReaction");
    _stateFields->addRow(tr("Apply Harrier reaction demand from controls"),_harrierReaction);
    _spoilerL=value(_stateFields,tr("Left spoilers (%)"),0,100,0);
    _spoilerR=value(_stateFields,tr("Right spoilers (%)"),0,100,0);
    _independent=new QCheckBox; _stateFields->addRow(tr("Individual A380 ailerons"),_independent);
    const QString labels[]={tr("Left inner"),tr("Left middle"),tr("Left outer"),tr("Right inner"),tr("Right middle"),tr("Right outer")};
    for (int i=0;i<6;++i) _aileronSix[std::size_t(i)]=value(_stateFields,labels[i],-25,25,0);
    auto* atmosphere=section(controls,tr("Isolated atmosphere"));
    auto* weather=new QFormLayout; atmosphere->addLayout(weather);
    _wind=value(weather,tr("Mean wind (kt)"),0,180,0);
    _from=value(weather,tr("Wind from (° true)"),-180,360,0);
    _vertical=value(weather,tr("Vertical wind (m/s)"),-30,30,0);
    _turbulence=value(weather,tr("Turbulence RMS (m/s)"),0,15,0);
    _gust=value(weather,tr("Gust peak increment (kt)"),0,60,0);
    _gustDuration=value(weather,tr("Gust duration (s)"),.1,120,8);
    _gustPropagation=value(weather,tr("Gust propagation (m/s)"),0,80,0);
    _fieldTime=value(weather,tr("Frozen atmospheric time (s)"),0,10000,0);

    auto* readout=section(data,tr("Aerodynamic readout"));
    _notice=new QLabel; _notice->setWordWrap(true); readout->addWidget(_notice);
    _totals=new QLabel; _totals->setWordWrap(true); readout->addWidget(_totals);
    _performance=new QLabel; _performance->setWordWrap(true); readout->addWidget(_performance);
    auto* panelRow=new QHBoxLayout; readout->addLayout(panelRow); panelRow->addWidget(new QLabel(tr("Panel ID")));
    _panelId=new QSpinBox; _panelId->setObjectName("aeroFlowPanelId");
    _panelId->setRange(0,0); panelRow->addWidget(_panelId);
    auto* panelExport=button(panelRow,tr("Export panel CSV"));
    _detail=new QLabel; _detail->setWordWrap(true); readout->addWidget(_detail);
    const auto sizeReadout=[](QLabel& label,int lines) {
        label.setMinimumHeight(label.fontMetrics().lineSpacing()*lines+4);
        label.setAlignment(Qt::AlignTop|Qt::AlignLeft);
        label.setTextInteractionFlags(Qt::TextSelectableByMouse);
    };
    sizeReadout(*_notice,2);
    sizeReadout(*_totals,4);
    sizeReadout(*_performance,3);
    sizeReadout(*_detail,11);
    auto* charts=section(data,tr("Spanwise loading"));
    auto* chartRow=new QHBoxLayout; charts->addLayout(chartRow);
    _spanMetric=new QComboBox; for (const auto* name:spanNames) _spanMetric->addItem(QString::fromUtf8(name));
    _spanGroup=new QComboBox; _spanGroup->addItems({tr("Wings"),tr("Horizontal tail"),tr("Vertical tail")});
    chartRow->addWidget(_spanGroup); chartRow->addWidget(_spanMetric);
    auto* chartLegend=new QLabel(tr("Cyan: left or vertical fin. Green: right. Span for the fin is height."));
    charts->addWidget(chartLegend);
    _span=new FlowChart; charts->addWidget(_span);
    auto* sweeps=section(data,tr("Fixed-state sweep"));
    auto* sweepFields=new QFormLayout; sweeps->addLayout(sweepFields);
    _sweepType=new QComboBox; sweepFields->addRow(tr("Variable"),_sweepType);
    _sweepMin=value(sweepFields,tr("Start"),-500,1000,-6);
    _sweepMax=value(sweepFields,tr("End"),-500,1000,16);
    auto* sweepButtons=new QHBoxLayout; sweeps->addLayout(sweepButtons);
    auto* run=button(sweepButtons,tr("Run 21 points")); auto* cancel=button(sweepButtons,tr("Cancel"));
    auto* csv=button(sweepButtons,tr("Export sweep CSV"));
    _plotMetric=new QComboBox; for (const auto* name:plotNames) _plotMetric->addItem(QString::fromLatin1(name));
    sweepFields->addRow(tr("Plot"),_plotMetric);
    _sweepPoints=new QComboBox; sweepFields->addRow(tr("Inspect point"),_sweepPoints);
    _sweepChart=new FlowChart; sweeps->addWidget(_sweepChart);

    auto* visuals=section(data,tr("Flow layers and appearance"));
    auto* appearance=new QFormLayout; visuals->addLayout(appearance);
    _quality=new QComboBox; _quality->addItems({tr("Low · 10 Hz"),tr("Medium · 20 Hz"),tr("High · 30 Hz")});
    _quality->setCurrentIndex(1); appearance->addRow(tr("Quality"),_quality);
    _colour=new QComboBox;
    _colour->addItems({tr("Air speed"),tr("Ambient speed"),tr("Vertical flow"),tr("Turbulence magnitude"),tr("Panel AoA"),
        tr("Panel dynamic pressure"),tr("Panel CL"),tr("Panel CD"),tr("Panel force"),tr("Panel lift per span")});
    appearance->addRow(tr("Colour"),_colour);
    _legend=new QLabel; _legend->setWordWrap(true); visuals->addWidget(_legend);
    const std::pair<unsigned,const char*> layerList[]={{Streams,"Streamlines"}, {Particles,"Particles"}, {LocalVectors,"Model-local airflow"},
        {Panels,"Panel boundaries"}, {Normals,"Panel normals and chords"}, {Lift,"Lift (green)"}, {Drag,"Drag (orange)"},
        {ProfileDrag,"Profile drag (amber)"}, {Side,"Body side force (pink)"}, {Resultant,"Resultant (cyan)"}, {Moments,"Moments (violet)"},
        {Wake,"Model-local wake (violet) and slipstream (yellow)"}, {Thrust,"Thrust (yellow)"}, {Gravity,"Gravity (gray)"},
        {Total,"Total force (pink)"}, {AeroTotal,"Whole-aircraft aerodynamic resultant (cyan)"}, {Axes,"Body axes and CG"},
        {NozzleResultant,"Harrier main-nozzle resultant and line of action"},
        {NozzleComponents,"Harrier forward and vertical thrust"},
        {NozzleMoments,"Harrier main-nozzle moments (violet)"}, {ReactionThrust,"Harrier reaction thrust (orange)"}};
    for (auto [flag,name]:layerList)
    {
        auto* box=new QCheckBox(tr(name));
        box->setChecked((_options.layers&flag)!=0);
        visuals->addWidget(box);
        connect(box,&QCheckBox::toggled,this,[this,flag](bool on){ if(on) _options.layers|=flag; else _options.layers&=~flag; pushOptions(); });
    }
    const std::pair<unsigned,const char*> seedList[]={{Frontal,"Full frontal grid"},{Vertical,"Vertical seed line"},{Horizontal,"Horizontal seed line"},
        {LeftWing,"Left wing"},{RightWing,"Right wing"},{Roots,"Wing roots"},{Tips,"Wing tips"},{Tail,"Tailplane"},{Fin,"Fin"},
        {Downstream,"Downstream"},{Custom,"Custom seed plane"}};
    auto* seedSection=section(data,tr("Seed regions"));
    for (auto [flag,name]:seedList)
    {
        auto* box=new QCheckBox(tr(name)); box->setChecked((_options.seeds&flag)!=0); seedSection->addWidget(box);
        connect(box,&QCheckBox::toggled,this,[this,flag](bool on){if(on) _options.seeds|=flag; else _options.seeds&=~flag; pushOptions();});
    }
    auto bind=[&](const char* name,double lo,double hi,double Options::*field) {
        auto* spin=value(appearance,tr(name),lo,hi,_options.*field);
        connect(spin,&QDoubleSpinBox::valueChanged,this,[this,field](double x){_options.*field=x; pushOptions();});
    };
    bind("Line opacity",.1,1,&Options::opacity); bind("Line width",1,3,&Options::lineWidth);
    bind("Line length (body lengths)",.25,4,&Options::length); bind("RK2 step (m)",.15,6,&Options::integrationStep);
    bind("Seed region size / spacing",.2,2,&Options::spacing); bind("Seed height offset (m)",-60,60,&Options::vertical);
    bind("Seed fore/aft offset (body lengths)",-2,2,&Options::longitudinal);
    bind("Particle lifetime (s)",.1,15,&Options::lifetime); bind("Particle speed display scale",.1,3,&Options::particleSpeed);
    bind("Arrow scale",.1,5,&Options::arrowScale);
    auto* density=new QSpinBox; density->setRange(2,14); density->setValue(_options.density);
    appearance->addRow(tr("Seeds per axis"),density);
    connect(density,&QSpinBox::valueChanged,this,[this](int x){_options.density=x; pushOptions();});
    auto* count=new QSpinBox; count->setRange(1,720); count->setValue(_options.particleLimit);
    appearance->addRow(tr("Particle limit"),count);
    connect(count,&QSpinBox::valueChanged,this,[this](int x){_options.particleLimit=x; pushOptions();});
    auto flag=[&](const char* name,bool Options::*field) {
        auto* check=new QCheckBox(tr(name)); check->setChecked(_options.*field); visuals->addWidget(check);
        connect(check,&QCheckBox::toggled,this,[this,field](bool on){_options.*field=on; pushOptions();});
    };
    flag("Estimated spatial induced flow", &Options::estimated);
    flag("Use separate wind tunnel animation clock", &Options::animateTunnel);
    flag("Automatic force scaling", &Options::automaticScale);
    flag("Aggregate per wing and tail", &Options::aggregate);
    flag("Tunnel reference grid", &Options::grid);
    for (unsigned i=0;i<3;++i)
    {
        auto* check=new QCheckBox(i==0?tr("Pitch moment"):i==1?tr("Yaw moment"):tr("Roll moment"));
        check->setChecked(true); visuals->addWidget(check);
        connect(check,&QCheckBox::toggled,this,[this,i](bool on){
            if(on) _options.momentAxes|=1u<<i; else _options.momentAxes&=~(1u<<i);
            pushOptions();
        });
    }
    controls->addStretch(); data->addStretch();

    _sweepTimer=new QTimer(this);
    connect(_sweepTimer,&QTimer::timeout,this,[this]{stepSweep();});
    _refresh=new QTimer(this);
    connect(_refresh,&QTimer::timeout,this,[this]{ if (isVisible()) refresh(); });
    _refresh->start(100);
    connect(_aircraft,&QComboBox::currentIndexChanged,this,[this]{ if(!_updating) chooseAircraft(true); });
    connect(_mode,&QComboBox::currentIndexChanged,this,[this](int index){
        if (_updating) return;
        _sim.setFlowMode(static_cast<Mode>(index));
        if (index==2) evaluate(); else _sweepTimer->stop();
        refresh();
    });
    connect(evaluateButton,&QPushButton::clicked,this,[this]{evaluate();});
    connect(copy,&QPushButton::clicked,this,[this]{copyCondition();});
    connect(reset,&QPushButton::clicked,this,[this]{chooseAircraft(true);});
    connect(camera,&QComboBox::currentIndexChanged,&_sim,&QtSimulatorWindow::flowView);
    connect(_customAngles,&QCheckBox::toggled,this,[this]{chooseAircraft(false);});
    connect(_independent,&QCheckBox::toggled,this,[this]{chooseAircraft(false);});
    connect(_quality,&QComboBox::currentIndexChanged,this,[this](int index){
        _options.quality=static_cast<Quality>(index); pushOptions();
    });
    connect(_colour,&QComboBox::currentIndexChanged,this,[this](int index){
        _options.colour=static_cast<Colour>(index); pushOptions();
    });
    connect(_spanMetric,&QComboBox::currentIndexChanged,this,[this]{_displayed.reset();refresh();});
    connect(_spanGroup,&QComboBox::currentIndexChanged,this,[this]{_displayed.reset();refresh();});
    connect(_panelId,&QSpinBox::valueChanged,this,[this](int id){_sim.selectFlowPanel(id);_displayed.reset();refresh();});
    connect(run,&QPushButton::clicked,this,[this]{startSweep();});
    connect(cancel,&QPushButton::clicked,this,[this]{_sweepTimer->stop();_notice->setText(tr("Sweep cancelled. Completed points are retained."));});
    connect(csv,&QPushButton::clicked,this,[this]{exportSweep();});
    connect(panelExport,&QPushButton::clicked,this,[this]{exportPanels();});
    connect(_sweepPoints,&QComboBox::activated,this,[this](int i){displaySweepPoint(i);});
    connect(_plotMetric,&QComboBox::currentIndexChanged,this,[this]{ _displayed.reset(); refresh(); });
    chooseAircraft(false);
    pushOptions();
}

void AeroFlowPanel::visibleRow(QWidget* widget,bool visible)
{
    widget->setVisible(visible);
    if (auto* label=_stateFields->labelForField(widget)) label->setVisible(visible);
}

void AeroFlowPanel::chooseAircraft(bool reset)
{
    const auto type=static_cast<Aircraft>(_aircraft->currentIndex());
    const bool harrier=type==Aircraft::Harrier, airbus=type==Aircraft::A320||type==Aircraft::A380;
    for (auto* field:{_wingOffset,_tailOffset,_path}) visibleRow(field,!harrier);
    _aoa->setDecimals(harrier ? 6 : 2);
    _aoa->setRange(harrier ? -180 : -45, harrier ? 180 : 45);
    _speed->setDecimals(harrier ? 6 : 2);
    _beta->setDecimals(6);
    if (reset || !_study->count())
    {
        _balance->setChecked(false);
        _study->clear();
        _study->addItem(tr("Original"));
        if (airbus) _study->addItem(tr("Wing −2°"));
        if (type==Aircraft::A320) _study->addItems({tr("Projected flap"),tr("Wing −2° + projected flap")});
    }
    const auto previous=_configuration->currentIndex();
    {
        const QSignalBlocker block(_configuration);
        _configuration->clear();
        if (harrier) _configuration->addItems({tr("5° cruise"),tr("25°"),tr("Automatic high lift")});
        else if (airbus) _configuration->addItems({tr("Clean"),tr("CONF 1"),tr("CONF 1+F"),tr("CONF 2"),tr("CONF 3"),tr("FULL")});
        else _configuration->addItems({tr("UP"),tr("HALF"),tr("FULL")});
        _configuration->setCurrentIndex(reset ? 0 : std::clamp(previous,0,_configuration->count()-1));
    }
    if ((harrier && _cg->count()!=2) || (!harrier && _cg->count()!=3))
    {
        const QSignalBlocker block(_cg);
        _cg->clear();
        _cg->addItem(tr("Authored CG"));
        if (harrier)
            _cg->addItem(tr("Centre lateral CG (diagnostic)"));
        else
            _cg->addItems({tr("Forward diagnostic preset"),tr("Aft diagnostic preset")});
    }
    visibleRow(_down,airbus);
    visibleRow(_nozzle,harrier);
    visibleRow(_harrierReaction,harrier);
    visibleRow(_spoilerL,airbus);
    visibleRow(_spoilerR,airbus);
    visibleRow(_trim,!harrier);
    visibleRow(_slat,airbus && _customAngles->isChecked());
    visibleRow(_flap,_customAngles->isChecked());
    visibleRow(_independent,type==Aircraft::A380);
    for (auto* entry:_aileronSix) visibleRow(entry,type==Aircraft::A380 && _independent->isChecked());
    const auto sweep=_sweepType->currentData().toInt();
    _sweepType->clear();
    for (int i=0;i<int(std::size(sweepNames));++i)
    {
        if ((i==6||i==9||i==11) && !airbus) continue;
        if (i==10 && harrier) continue;
        if (i==13 && !harrier) continue;
        _sweepType->addItem(QString::fromUtf8(sweepNames[i]),i);
    }
    _sweepType->setCurrentIndex(std::max(0,_sweepType->findData(sweep)));
    if (reset)
    {
        _sweepTimer->stop();
        _sweep.clear();
        _sweepPoints->clear();
        Condition c; c.aircraft=type;
        c.speed=type==Aircraft::SR22?57:harrier?80:95;
        QSettings settings;
        const auto prefix=QStringLiteral("FlowVisualisation/")+QString::fromLatin1(aircraftNames[_aircraft->currentIndex()]);
        {
            const QSignalBlocker qualitySignal(_quality),colourSignal(_colour);
            _quality->setCurrentIndex(std::clamp(settings.value(prefix+"/quality",1).toInt(),0,_quality->count()-1));
            _colour->setCurrentIndex(std::clamp(settings.value(prefix+"/colour",0).toInt(),0,_colour->count()-1));
            _options.quality=static_cast<Quality>(_quality->currentIndex());
            _options.colour=static_cast<Colour>(_colour->currentIndex());
        }
        pushOptions();
        applyCondition(c);
    }
}

AeroFlow::Condition AeroFlowPanel::readCondition() const
{
    Condition c;
    c.aircraft=static_cast<Aircraft>(_aircraft->currentIndex());
    c.speed=_speed->value(); c.height=_height->value(); c.mass=_mass->value();
    c.alpha=_aoa->value(); c.beta=_beta->value(); c.heading=_heading->value();
    c.rates={_wx->value(),_wy->value(),_wz->value()};
    c.aeroStudy=_study->currentIndex();
    c.balance=_balance->isChecked();
    c.wingOffset=_wingOffset->value(); c.tailOffset=_tailOffset->value(); c.pathDeg=_path->value();
    c.cgPreset=_cg->currentIndex()==1?-1:_cg->currentIndex()==2?1:0;
    c.configuration=_configuration->currentIndex(); c.gearDown=_down->isChecked();
    c.elevator=_elevator->value(); c.rudder=_rudder->value(); c.aileron=_aileron->value();
    c.trim=_trim->value(); c.throttle=_throttle->value(); c.nozzle=_nozzle->value();
    c.harrierReaction=c.aircraft==Aircraft::Harrier && _harrierReaction->isChecked();
    c.spoilerLeft=_spoilerL->value()/100; c.spoilerRight=_spoilerR->value()/100;
    c.independentAilerons=_independent->isChecked(); c.overrideSurfaces=_customAngles->isChecked();
    c.flap=_flap->value(); c.slat=_slat->value();
    for (unsigned i=0;i<c.ailerons.size();++i) c.ailerons[i]=_aileronSix[i]->value();
    c.wind=_wind->value(); c.from=_from->value(); c.vertical=_vertical->value(); c.turbulence=_turbulence->value();
    c.gust=_gust->value(); c.gustDuration=_gustDuration->value(); c.gustPropagation=_gustPropagation->value(); c.seconds=_fieldTime->value();
    return c;
}

void AeroFlowPanel::applyCondition(const AeroFlow::Condition& c)
{
    _updating=true;
    _aircraft->setCurrentIndex(int(c.aircraft));
    _customAngles->setChecked(c.overrideSurfaces); _independent->setChecked(c.independentAilerons);
    _harrierReaction->setChecked(c.harrierReaction);
    chooseAircraft(false);
    _study->setCurrentIndex(c.aeroStudy);
    _wingOffset->setValue(c.wingOffset); _tailOffset->setValue(c.tailOffset); _path->setValue(c.pathDeg);
    _speed->setValue(c.speed); _height->setValue(c.height); _mass->setValue(c.mass);
    _aoa->setValue(c.alpha); _beta->setValue(c.beta); _heading->setValue(c.heading);
    _wx->setValue(c.rates.x); _wy->setValue(c.rates.y); _wz->setValue(c.rates.z);
    _cg->setCurrentIndex(c.cgPreset<0?1:c.cgPreset>0?2:0);
    _configuration->setCurrentIndex(std::clamp(c.configuration,0,_configuration->count()-1));
    _down->setChecked(c.gearDown);
    _elevator->setValue(c.elevator); _rudder->setValue(c.rudder); _aileron->setValue(c.aileron);
    _trim->setValue(c.trim); _throttle->setValue(c.throttle); _nozzle->setValue(c.nozzle);
    _spoilerL->setValue(c.spoilerLeft*100); _spoilerR->setValue(c.spoilerRight*100);
    _flap->setValue(c.flap); _slat->setValue(c.slat);
    for (unsigned i=0;i<c.ailerons.size();++i) _aileronSix[i]->setValue(c.ailerons[i]);
    _wind->setValue(c.wind); _from->setValue(c.from); _vertical->setValue(c.vertical);
    _turbulence->setValue(c.turbulence); _gust->setValue(c.gust); _gustDuration->setValue(c.gustDuration);
    _gustPropagation->setValue(c.gustPropagation); _fieldTime->setValue(c.seconds);
    _updating=false;
    if (_sim.flowMode()==Mode::Tunnel) evaluate();
}

void AeroFlowPanel::activate()
{
    if (_sim.flowMode()==Mode::Tunnel && !_result.frame) evaluate();
    refresh();
}

void AeroFlowPanel::copyCondition()
{
    if (const auto c=_sim.copyFlowCondition()) applyCondition(*c);
    else _notice->setText(tr("Select a supported aircraft before copying a condition."));
}

void AeroFlowPanel::evaluate()
{
    const auto input=readCondition();
    _resultCondition=input;
    _result=_tunnel.evaluate(input);
    _sim.setTunnelPreview(input.aircraft,_result);
    _displayed.reset();
    if (!_result.issue.isEmpty()) _notice->setText(_result.issue);
    refresh();
}

void AeroFlowPanel::pushOptions()
{
    const QStringList legend{tr("Speed 0–170 m/s"),tr("Ambient 0–35 m/s"),tr("Vertical −12 to +12 m/s"),tr("Turbulence 0–8 m/s"),
        tr("Panel AoA −15 to +20°"),tr("Panel dynamic pressure 0–12 kPa"),tr("Panel CL −1 to +2.5"),
        tr("Panel CD 0–0.30"),tr("Panel force 0–20 kN"),tr("Panel lift per span 0–20 kN/m")};
    _legend->setText(tr("Blue to amber · %1. Panel-only colours apply to samples. Streamlines use speed for panel-only metrics.")
        .arg(legend.value(static_cast<int>(_options.colour))));
    _sim.setFlowOptions(_options);
    QSettings settings;
    const auto prefix=QStringLiteral("FlowVisualisation/")+QString::fromLatin1(aircraftNames[_aircraft->currentIndex()]);
    settings.setValue(prefix+"/quality",int(_options.quality)); settings.setValue(prefix+"/colour",int(_options.colour));
}

void AeroFlowPanel::refresh()
{
    const auto mode=_sim.flowMode();
    if (mode==Mode::Tunnel)
    {
        int hit=_sim.consumePanelHit();
        if (hit>=0) _panelId->setValue(hit);
    }
    const QSignalBlocker lock(_mode);
    _mode->setCurrentIndex(int(mode));
    const auto frame=mode==Mode::Live ? _sim.displayedFlowFrame() : _result.frame;
    const auto& perf=_sim.flowStatistics();
    const auto gpu=_sim.performanceSample().gpu[FramePerformance::AerodynamicFlow];
    _performance->setText(tr("%1 lines · %2 particles · %3 vertices · %4 field queries\nIntegration and geometry %5 ms · capture and force pass %6 ms · GPU %7 · target %8 Hz")
       .arg(perf.streamlines).arg(perf.particles).arg(perf.vertices).arg(perf.queries)
       .arg(perf.integrationMs,0,'f',2).arg(frame?frame->sampleMs:0,0,'f',2)
       .arg(gpu?QString::number(*gpu,'f',2)+tr(" ms"):tr("unavailable")).arg(perf.refreshHz,0,'f',0));
    if (perf.reduced) _performance->setText(_performance->text()+tr(" · seed budget reduced"));
    if (mode==Mode::Tunnel && _options.animateTunnel && isVisible()) _sim.update();
    if (!_sweepTimer->isActive())
    {
        if (mode==Mode::Live && frame && frame->recorded)
            _notice->setText(frame->ambientAvailable ? tr("Replay uses recorded CG wind as a uniform field. Historical panel loads and spatial wind are unavailable.")
                                                     : tr("This replay has no recorded ambient wind. Historical flow and force layers are unavailable."));
        else if (mode==Mode::Live)
            _notice->setText(tr("Live. Ambient streamlines are sampled in the aircraft frame. Panel vectors come from the production force pass."));
        else if (mode==Mode::Tunnel)
            _notice->setText(_result.issue.isEmpty() ?
                tr("Isolated fixed state. %1. Spatial induced flow is an optional estimate.").arg(_options.animateTunnel ?
                    tr("Particles use a separate animation clock") : tr("Atmospheric time is held")) : _result.issue);
        else
            _notice->setText(tr("Overlay is off. Evaluate a condition to inspect its numerical results."));
    }
    if (frame!=_displayed)
    {
        _displayed=frame;
        if (!frame || frame->panels.empty())
        {
            _totals->clear(); _detail->clear();
            _span->assign(tr("Span (m)"),{},{}); _panelId->setMaximum(0);
        }
        else
        {
            const QSignalBlocker panelLock(_panelId);
            _panelId->setMaximum(int(frame->panels.size())-1);
            const auto& p=frame->panels[static_cast<std::size_t>(_panelId->value())];
            const auto name=QString::fromLatin1(forceGroupNames[static_cast<std::size_t>(std::clamp(p.group,0,int(forceGroupNames.size())-1))]);
            _detail->setText(tr("Panel %1 · %2%3\nBody station (m) %4 · Area %5 m²\nAoA %6° · local sideslip %7° · q %8 Pa\n"
                "CL %9 · CD %10 · Cm %11\nRelative velocity %12 m/s · ambient %13 m/s\nLift %14 N · drag %15 N\n"
                "Intrinsic moment %16 N m · Force-arm moment %17 N m\nDownwash %18 m/s · slipstream %19 m/s · spoiler lift loss %20")
                .arg(p.id).arg(name,p.surface>=0?tr(" · Aileron %1").arg(p.surface+1):QString()).arg(vec(p.position))
                .arg(p.area,0,'f',3).arg(p.aoa,0,'f',2).arg(p.beta,0,'f',2).arg(p.q,0,'f',1)
                .arg(p.cl,0,'f',3).arg(p.cd,0,'f',3).arg(p.cm,0,'f',3)
                .arg(vec(p.relative),vec(p.ambient),vec(p.lift),vec(p.drag),vec(p.intrinsic),vec(p.armMoment),
                     vec(p.downwash),vec(p.slipstream)).arg(p.spoilerLiftLoss,0,'f',3)
                +tr("\nEffective chord incidence %1° · CG arm %2 m")
                     .arg(std::atan2(p.chord.y,-p.chord.z)*57.295779513,0,'f',3)
                     .arg((p.position-frame->cg).Magnitude(),0,'f',2)
                +tr("\nProfile drag %1 N · air-relative power %2 W")
                     .arg(vec(p.profileDrag)).arg(p.profileDrag*p.relative,0,'f',3));
            QString totals=tr("Pre-limiter force %1 N · moment %2 N m\nDiagnostic reconciliation residual %3 N / %4 N m")
                .arg(vec(frame->totalForce),vec(frame->totalMoment))
                .arg(frame->forceResidual.Magnitude(),0,'g',3).arg(frame->momentResidual.Magnitude(),0,'g',3);
            if (mode!=Mode::Live)
            {
                if (const auto cs=coefficients(*frame,_resultCondition))
                    totals+=tr("\nWing, tail, fin and available airframe drag · CL %1 · CD %2 · Cm %3 · Cl %4 · Cn %5 · L/D %6")
                        .arg((*cs)[0],0,'f',3).arg((*cs)[1],0,'f',3).arg((*cs)[2],0,'f',3)
                        .arg((*cs)[3],0,'f',3).arg((*cs)[4],0,'f',3).arg((*cs)[5],0,'f',2);
                else totals+=tr("\nIntegrated coefficients unavailable at this reference condition.");
            }
            Vector3D nozzleForce,nozzleMoment;
            int nozzleCount=0;
            for (const auto& load:frame->loads)
                if (load.resolvedNozzle)
                {
                    nozzleForce+=load.force;
                    nozzleMoment+=load.moment;
                    ++nozzleCount;
                }
            if (nozzleCount)
                totals+=tr("\n%1 main nozzles · force XYZ %2 kN · moment XYZ %3 kN·m")
                    .arg(nozzleCount).arg(vec(nozzleForce*.001),vec(nozzleMoment*.001));
            if (frame->hasReactionLoads)
            {
                Vector3D force,moment;
                for (const auto& jet:frame->reactionLoads) { force+=jet.force; moment+=jet.moment; }
                totals+=tr("\nReaction force XYZ %1 kN · moment XYZ %2 kN·m").arg(vec(force*.001),vec(moment*.001));
            }
            _totals->setText(totals);
            FlowChart::Points left,right;
            const int group=_spanGroup->currentIndex(), metric=_spanMetric->currentIndex();
            for (const auto& q:frame->panels)
            {
                if (group==0 && !(q.group==0||q.group==1)) continue;
                if (group==1 && !(q.group==2||q.group==3)) continue;
                if (group==2 && q.group!=4) continue;
                const double values[]={q.aoa,q.cl,q.cd,q.lift.y,q.drag.Magnitude(),
                    q.span>1e-6?q.lift.y/q.span:0,q.q,q.downwash.y,q.deflection};
                if (!std::isfinite(values[metric]) || (metric==8 && !q.moving)) continue;
                auto& series=q.group==1||q.group==3?right:left;
                series.push_back({group==2?q.position.y:q.position.x,values[metric]});
            }
            _span->assign(group==2?tr("Body height (m)"):tr("Signed span station (m)"),
                          QString::fromUtf8(spanNames[metric]),left,right,true);
        }
    }
    FlowChart::Points points;
    const int metric=_plotMetric->currentIndex();
    for (const auto& p:_sweep)
        if (p.coefficients)
        {
            const auto& c=*p.coefficients;
            const auto y=metric==6?c[0]:c[std::size_t(metric)];
            if (std::isfinite(y)) points.push_back({metric==6?c[1]:p.x,y});
        }
    _sweepChart->assign(metric==6?tr("CD"):_sweepType->currentText(),QString::fromLatin1(plotNames[metric]),points,{},false,false);
}

void AeroFlowPanel::startSweep()
{
    _sweep.clear();
    _sweepPoints->clear();
    _sweepSeed=readCondition();
    const int variable=_sweepType->currentData().toInt();
    _sweepSet=[variable](Condition& c,double x){
        switch (variable)
        {
        case 0: c.alpha=x; break;
        case 1: c.beta=x; break;
        case 2: c.speed=x; break;
        case 3: c.speed=x*AirProperties::SpeedOfSound(c.height,0); break;
        case 4: c.configuration=int(std::round(x)); c.overrideSurfaces=false; break;
        case 5: c.flap=x; c.overrideSurfaces=true; break;
        case 6: c.slat=x; c.overrideSurfaces=true; break;
        case 7: c.elevator=x; break;
        case 8: c.aileron=x; c.independentAilerons=false; break;
        case 9: c.spoilerLeft=c.spoilerRight=x/100; break;
        case 10: c.trim=x; break;
        case 11: c.gearDown=x>=.5; break;
        case 12: c.throttle=x; break;
        case 13: c.nozzle=x; break;
        default: break;
        }
    };
    _sweepStart=_sweepMin->value(); _sweepEnd=_sweepMax->value();
    _sweepTimer->start(1);
}

void AeroFlowPanel::stepSweep()
{
    const auto index=_sweep.size();
    const double x=_sweepStart+(_sweepEnd-_sweepStart)*double(index)/20.;
    auto input=_sweepSeed;
    _sweepSet(input,x);
    const auto reading=_tunnel.evaluate(input);
    const auto value=reading.frame?coefficients(*reading.frame,input):std::nullopt;
    _sweep.push_back({x,input,value,reading.issue});
    _sweepPoints->addItem(QString::number(x,'g',5)+(reading.issue.isEmpty()?QString():tr(" · rejected")));
    _notice->setText(tr("Sweep %1 / 21").arg(_sweep.size()));
    if (_sweep.size()==21)
    {
        _sweepTimer->stop();
        displaySweepPoint(0);
    }
}

void AeroFlowPanel::displaySweepPoint(int index)
{
    if (index<0 || std::size_t(index)>=_sweep.size()) return;
    const auto& p=_sweep[std::size_t(index)];
    applyCondition(p.condition);
    if (_sim.flowMode()!=Mode::Tunnel) evaluate();
    if (!p.issue.isEmpty()) _notice->setText(p.issue);
}

void AeroFlowPanel::exportSweep()
{
    if (_sweep.empty()) return;
    const auto filename=QFileDialog::getSaveFileName(this,tr("Export Wind Tunnel Sweep"),QStringLiteral("WindTunnelSweeps.csv"),
                                                      tr("CSV (*.csv)"));
    if (filename.isEmpty()) return;
    QSaveFile file(filename);
    if (!file.open(QIODevice::WriteOnly|QIODevice::Text)) { _notice->setText(file.errorString()); return; }
    QTextStream out(&file);
    out.setRealNumberPrecision(16);
    out << "input,alpha_deg,beta_deg,tas_mps,flap_detent,cl,cd,cm,roll_coefficient,yaw_coefficient,lift_to_drag,side_coefficient,status\n";
    for (const auto& p:_sweep)
    {
        out<<p.x<<','<<p.condition.alpha<<','<<p.condition.beta<<','<<p.condition.speed<<','<<p.condition.configuration;
        if (p.coefficients) for (const auto value:*p.coefficients) { out<<','; if (std::isfinite(value)) out<<value; }
        else out<<",,,,,,,";
        out << ',' << (p.issue.isEmpty()?p.coefficients?QStringLiteral("Valid"):QStringLiteral("Coefficients unavailable"):p.issue)
            << '\n';
    }
    out.flush();
    if (!file.commit()) _notice->setText(file.errorString());
}

void AeroFlowPanel::exportPanels()
{
    if (!_displayed||_displayed->panels.empty()) return;
    const auto filename=QFileDialog::getSaveFileName(this,tr("Export Aerodynamic Panels"),QStringLiteral("WingSpanLoading.csv"),tr("CSV (*.csv)"));
    if (filename.isEmpty()) return;
    QSaveFile file(filename);
    if (!file.open(QIODevice::WriteOnly|QIODevice::Text)) { _notice->setText(file.errorString()); return; }
    QTextStream out(&file); out.setRealNumberPrecision(16);
    out<<"panel,group,aileron,x_m,y_m,z_m,area_m2,span_m,aoa_deg,beta_deg,q_pa,cl,cd,cm,deflection_deg,"
          "lift_x_n,lift_y_n,lift_z_n,drag_x_n,drag_y_n,drag_z_n,downwash_x_mps,downwash_y_mps,downwash_z_mps,slipstream_x_mps,slipstream_y_mps,slipstream_z_mps,"
          "profile_drag_x_n,profile_drag_y_n,profile_drag_z_n,profile_drag_power_w\n";
    auto write=[&](const Vector3D& v){out<<','<<v.x<<','<<v.y<<','<<v.z;};
    for (const auto& p:_displayed->panels)
    {
        out<<p.id<<','<<p.group<<','<<p.surface;
        write(p.position);
        out<<','<<p.area<<','<<p.span<<','<<p.aoa<<','<<p.beta<<','<<p.q<<','<<p.cl<<','<<p.cd<<','<<p.cm<<','<<p.deflection;
        write(p.lift); write(p.drag); write(p.downwash); write(p.slipstream);
        write(p.profileDrag); out<<','<<(p.profileDrag*p.relative)<<'\n';
    }
    out.flush();
    if (!file.commit()) _notice->setText(file.errorString());
}
