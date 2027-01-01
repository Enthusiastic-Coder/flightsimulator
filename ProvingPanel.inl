// The panel never advances simulation time. Reset is a one-shot placement.
{
    auto* tab=page(_tabs,tr("Vehicle Proving Ground"));
    auto* panel=new QWidget;
    auto* grid=new QGridLayout(panel);
    tab->addWidget(panel);
    auto* enabled=new QCheckBox(tr("Show stunt facility at Heathrow"));
    enabled->setObjectName("stuntEnabled");
    auto* shape=new QComboBox;
    shape->addItems({"Original 15 m / 1 deg","Original 50 m / 1 deg","Original 10 m / 10 deg",
                     "Comparison 30 m","Variable curvature 30 m"});
    auto* ramp=new QComboBox;
    ramp->addItems({"5","10","15","20","25","30"});ramp->setCurrentIndex(2);
    auto* speed=new QDoubleSpinBox;speed->setRange(0,320);speed->setSuffix(" km/h");speed->setValue(120);
    auto* camera=new QComboBox;
    camera->addItems({"Chase","Driver","Loop side","Loop overview","Launch","Landing","Heathrow overview"});
    auto* info=new QLabel;info->setWordWrap(true);info->setMinimumHeight(110);
    auto* graph=new QLabel;graph->setAlignment(Qt::AlignCenter);
    graph->setMinimumHeight(245);
    grid->addWidget(enabled,0,0,1,2);grid->addWidget(camera,0,2);
    grid->addWidget(shape,1,0);grid->addWidget(ramp,1,1);grid->addWidget(speed,1,2);
    ramp->setToolTip(tr("Departure angle in degrees"));
    auto place=[=](int reset,bool go,double v){
        if(!_simulator.provingGround(shape->currentIndex(),ramp->currentText().toInt(),reset,v,camera->currentIndex())){
            info->setText(tr("Select Heathrow before using the proving ground."));
            QSignalBlocker guard(enabled);enabled->setChecked(false);return;
        }
        enabled->setChecked(true);
        if(reset>=0){
            _simulator.setRunning(go);
            if(go)_simulator.requestActivate();
        }
    };
    connect(enabled,&QCheckBox::toggled,this,[=](bool on){
        if(on)place(-1,false,0);
        else _simulator.provingGround(-1,0,-1,0,0);
    });
    connect(camera,qOverload<int>(&QComboBox::currentIndexChanged),this,[this](int i){_simulator.provingCamera(i);});
    auto action=[=](int i,QString label,int reset,bool go,bool rest){
        auto* button=new QPushButton(label);grid->addWidget(button,2+i/3,i%3);
        connect(button,&QPushButton::clicked,this,[=]{place(reset,go,rest?0.:speed->value()/3.6);});
    };
    action(0,tr("Reset on straight"),0,false,false);
    action(1,tr("Reset before loop"),1,false,false);
    action(2,tr("Reset before jump"),2,false,false);
    action(3,tr("Start stationary"),0,true,true);
    action(4,tr("Run loop test"),1,true,false);
    action(5,tr("Run jump test"),2,true,false);
    auto* toggles=new QHBoxLayout;
    std::array<QCheckBox*,5> show{};
    int j=0;
    for(auto text:{"Normals","Suspension rays","Patches","Path","Loads"}){
        auto* opt=new QCheckBox(text);opt->setChecked(true);toggles->addWidget(opt);show[j++]=opt;
    }
    grid->addLayout(toggles,4,0,1,3);
    grid->addWidget(graph,5,0,1,3);grid->addWidget(info,6,0,1,3);
    auto* note=new QLabel(tr("Changes to shape and ramp apply on reset. Reset pauses the simulator. Run starts a free coast at the chosen speed. Use the normal Audi controls to drive. Switch off only when clear of the elevated track. The plot is a side projection."));
    note->setWordWrap(true);grid->addWidget(note,7,0,1,3);
    auto* tick=new QTimer(panel);
    connect(tick,&QTimer::timeout,this,[=]{
        using namespace Proving;
        if(!panel->isVisible())return;
        QSignalBlocker guard(enabled);enabled->setChecked(lab.visible);
        if(!lab.visible){graph->clear();info->setText(tr("Facility off. Available at Heathrow."));return;}
        QPixmap plot(std::max(300,graph->width()-12),240);plot.fill(QColor("#102538"));
        QPainter painter(&plot);painter.setRenderHint(QPainter::Antialiasing);
        const auto& t=lab.track;
        const V focus=lab.path.empty()?t.entry:lab.path.back();
        double scale=lab.camera==3?1.4:lab.camera==2?90./t.radius:15.;
        auto pt=[&](V v){return QPointF(plot.width()/2+(focus.z-v.z)*scale,132+(focus.y-v.y)*scale);};
        painter.setPen(QPen(QColor("#bdcfe2"),3));
        for(auto& c:t.cells)painter.drawLine(pt(c.a),pt(c.b));
        if(show[3]->isChecked()){
            painter.setPen(QPen(Qt::yellow,2));
            for(size_t i=1;i<lab.path.size();++i)painter.drawLine(pt(lab.path[i-1]),pt(lab.path[i]));
        }
        QString loads;
        for(auto& w:lab.wheel){
            if(show[1]->isChecked()){painter.setPen(QPen(Qt::cyan,2));painter.drawLine(pt(w.from),pt(w.road));}
            if(w.load>0 && show[0]->isChecked()){
                painter.setPen(QPen(Qt::green,2));painter.drawLine(pt(w.road),pt(w.road+w.n*2.));
            }
            if(show[2]->isChecked()){painter.setPen(QPen(w.load>0?Qt::green:Qt::red,3));painter.drawEllipse(pt(w.road),3.,3.);}
            loads+=QString("  %1 kN / %2 mm").arg(w.load/1000,0,'f',1).arg(1000*(.26-w.travel),0,'f',0);
        }
        painter.end();graph->setPixmap(plot);
        if(!lab.car){info->setText(tr("Choose a placement to start."));return;}
        auto* body=static_cast<AudiA8RigidBody*>(lab.car);
        if(body->getState()==JSONRigidBody::STATE::PLAYBACK){info->setText(tr("Replay • live contact data unavailable"));return;}
        auto e=body->getEuler();
        info->setText(QString("Audi  %1 km/h    Entry %2 km/h    Arc %3°    Curvature %4 /m    Pitch %5°    Roll %6°\n%7    Air %8 s    Peak CG %9 m above datum    Impact %10 m/s    First 200 ms %11 kN s")
           .arg(lab.speed*3.6,0,'f',1).arg(lab.entrySpeed*3.6,0,'f',1).arg(lab.angle,0,'f',1).arg(lab.curvature,0,'f',4)
           .arg(e.x,0,'f',1).arg(e.z,0,'f',1).arg(lab.loaded?QString("%1 wheels loaded").arg(lab.loaded):QString("CONTACT LOST"))
           .arg(lab.air,0,'f',2).arg(lab.highest,0,'f',2).arg(lab.impact,0,'f',2).arg(lab.landingNs/1000,0,'f',2)
           +(show[4]->isChecked()?QString("\nRoad %1 kN / %2 g    Peak %3 g    Body net %4 g    Vertical %5 m/s²\nFL FR RL RR%6")
           .arg(lab.total/1000,0,'f',1).arg(lab.total/(1833.5*g),0,'f',2).arg(lab.peak,0,'f',2)
           .arg(lab.bodyG,0,'f',2).arg(lab.vertical,0,'f',2).arg(loads):QString()));
    });
    tick->start(100);
}
