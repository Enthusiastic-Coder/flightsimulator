// Ground Physics. A replayable numerical session in a separate process.
// No state, sampling callbacks or force overrides installed in the parent.
{
    auto* expand=new QPushButton(tr("Audi brake study  ·  experimental"));
    expand->setCheckable(true);expand->setObjectName("brakeStudy");
    root->addWidget(expand);
    auto* box=new QWidget;
    box->hide();root->addWidget(box);
    connect(expand,&QPushButton::toggled,box,&QWidget::setVisible);
    auto* grid=new QGridLayout(box);
    auto* model=new QComboBox;
    model->setObjectName("contactMode");
    model->addItems({"B0  Production","B1  G 58/42","B2  G 65/35","B3  Fixed split",
                     "B4  Axle load","B5  Wheel load","B6  Revised I","B7  Coupled hold","4F-F  Face filter","4F-F  Joint spring","4F-F  Swept faces","4F-F  Swept + joint"});
    auto* road=new QComboBox;
    road->setObjectName("contactCourse");
    road->addItems({"Level","Banked CW","Banked CCW","15 m loop","30 m loop","Jump"});
    auto number=[](double low,double high,double value,QString suffix){
        auto* field=new QDoubleSpinBox;field->setRange(low,high);field->setValue(value);
        field->setSuffix(suffix);return field;
    };
    auto* inertia=number(.1,30,2," kg m²");
    auto* front=number(0,100,58,"% front");
    auto* speed=number(-60,80,20," m/s");
    auto* demand=number(0,100,100,"% brake");
    grid->addWidget(model,0,0);grid->addWidget(road,0,1);grid->addWidget(speed,0,2);
    grid->addWidget(inertia,1,0);grid->addWidget(front,1,1);grid->addWidget(demand,1,2);
    auto* controls=new QWidget;
    auto* extra=new QGridLayout(controls);
    auto* split=new QComboBox;split->setObjectName("absSplit");
    split->addItems({"Historical • bypass","58/42","Fixed front %","Axle loads","Wheel loads","Bank reserve"});
    auto* absMode=new QComboBox;absMode->setObjectName("absMode");
    absMode->addItems({"ABS off","ABS four channels","ABS axle pairs"});
    auto* profile=new QComboBox;profile->addItems({"Emergency","Progressive","Release cycles","Steer pulse"});
    auto* rate=number(10,200,100," Hz");
    auto* buildRate=number(.1,50,6," build/s");
    auto* dumpRate=number(.1,100,20," release/s");
    auto* friction=number(.05,1,.267949," grip");
    friction->setDecimals(6);friction->setValue(.267949);friction->setSingleStep(.05);
    auto* reference=new QComboBox;reference->addItems({"Local truth","Fastest","Bounded"});
    auto* sensor=new QComboBox;sensor->addItems({"Direct","Delayed","FL dropout"});
    extra->addWidget(split,0,0);extra->addWidget(absMode,0,1);extra->addWidget(profile,0,2);
    extra->addWidget(rate,1,0);extra->addWidget(buildRate,1,1);extra->addWidget(dumpRate,1,2);
    extra->addWidget(friction,2,0);extra->addWidget(reference,2,1);extra->addWidget(sensor,2,2);
    grid->addWidget(controls,2,0,1,3);
    auto* start=new QPushButton(tr("Start + record CSV"));
    auto* stop=new QPushButton(tr("Stop"));
    auto* reset=new QPushButton(tr("Reset"));
    reset->setObjectName("contactReset");
    grid->addWidget(start,3,0);grid->addWidget(stop,3,1);grid->addWidget(reset,3,2);
    auto* info=new QLabel;info->setWordWrap(true);grid->addWidget(info,4,0,1,3);
    auto* slider=new QSlider(Qt::Horizontal);grid->addWidget(slider,5,0,1,3);
    auto* view=new QPlainTextEdit;view->setReadOnly(true);view->setMinimumHeight(184);
    view->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    view->setLineWrapMode(QPlainTextEdit::NoWrap);grid->addWidget(view,6,0,1,3);
    auto* job=new QProcess(box);job->setObjectName("absStudyJob");
    auto frames=std::make_shared<QStringList>();
    auto sync=[=]{
        const int mode=model->currentIndex();
        const bool stunt=road->currentIndex()>2;
        const bool idle=job->state()==QProcess::NotRunning;
        controls->setVisible(!stunt && (mode==6 || mode==7));
        controls->setEnabled(idle);
        for(QWidget* w:controls->findChildren<QWidget*>(QString(),Qt::FindDirectChildrenOnly))
            if(w!=split)w->setEnabled(split->currentIndex()>0);
        model->setEnabled(idle);road->setEnabled(idle);speed->setEnabled(idle);
        inertia->setEnabled(idle && mode>=3);front->setEnabled(idle && !stunt && (mode==3 || mode>=6));
        demand->setEnabled(idle && !stunt && mode>0);
        start->setEnabled(idle && (mode<8 || stunt));stop->setEnabled(!idle);reset->setEnabled(idle);
    };
    auto setup=[=]{
        const int mode=model->currentIndex();
        frames->clear();slider->setRange(0,0);view->clear();
        inertia->setValue(mode>=6?1.6:2);front->setValue(mode==1?58:65);
        demand->setValue(100);
        info->setText(tr("Isolated 60 Hz run. B0 uses the original spin law. 4F-F uses loop / jump coasts. Choose a managed results folder."));
        sync();
    };
    connect(split,&QComboBox::currentIndexChanged,box,sync);
    connect(model,&QComboBox::currentIndexChanged,setup);
    connect(road,&QComboBox::currentIndexChanged,setup);
    connect(job,&QProcess::stateChanged,box,sync);
    connect(stop,&QPushButton::clicked,job,&QProcess::terminate);
    connect(reset,&QPushButton::clicked,box,[=]{
        split->setCurrentIndex(0);absMode->setCurrentIndex(0);profile->setCurrentIndex(0);
        sensor->setCurrentIndex(0);reference->setCurrentIndex(0);
        rate->setValue(100);buildRate->setValue(6);dumpRate->setValue(20);friction->setValue(.267949);
        model->setCurrentIndex(0);road->setCurrentIndex(0);speed->setValue(20);
        frames->clear();view->clear();slider->setRange(0,0);setup();
    });
    connect(slider,&QSlider::valueChanged,view,[=](int i){view->setPlainText(frames->value(i));});
    connect(start,&QPushButton::clicked,box,[=]{
        const auto parent=QFileDialog::getExistingDirectory(box,tr("New telemetry under"),_directory);
        if(parent.isEmpty())return;
        const auto dir=parent+"/Brake_"+QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz");
        if(!QDir().mkdir(dir)){info->setText(tr("Cannot create output"));return;}
        const int mode=model->currentIndex(),surface=road->currentIndex();
        QFile plan(dir+"/Plan.csv");
        if(!plan.open(QIODevice::NewOnly|QIODevice::WriteOnly))return;
        QTextStream out(&plan);
        QStringList args{"--runtime-flow-test",dir,"--heathrow"};
        if(surface>2){
            args<<"--stunt"<<plan.fileName()<<"--study"<<"--joint-ledger";
            out<<"Coast,"<<(surface==3?0:3)<<",15,"<<(surface==5?2:1)<<','<<speed->value()
               <<",60,12,0,none,0,0,0,2,"<<(mode?inertia->value():0)<<','<<mode;
        }else{
            args<<"--circle"<<"Audi"<<"--circle-run"<<"--tyre-study"<<"--brake-plan"<<plan.fileName();
            const bool enabled=(mode==6 || mode==7) && split->currentIndex();
            const double scale=enabled?friction->value()/.267949192431:1.;
            out.setRealNumberPrecision(12);
            out<<(surface?"ringBrake":"planeSlopeBrake")
               <<(enabled?QStringList{"","Ramp","Cycle","Pulse"}[profile->currentIndex()]:QString())<<','<<mode<<','<<front->value()/100
               <<','<<inertia->value()<<','<<demand->value()/100<<",60,"<<(surface==2?-1:1)
               <<','<<speed->value()<<",40,0,0,"<<scale<<','<<scale<<','<<(enabled && profile->currentIndex()==3?1:0)<<",0,0,0";
            if(enabled)out<<','<<split->currentIndex()<<','<<absMode->currentIndex()<<','<<int(rate->value())
                <<','<<reference->currentIndex()<<','<<sensor->currentIndex()<<','<<buildRate->value()
                <<','<<dumpRate->value()<<",0,0.04";
        }
        out.flush();plan.close();
        job->setProperty("folder",dir);info->setText(dir);
        job->setStandardErrorFile(dir+"/Process.log");job->start(QCoreApplication::applicationFilePath(),args);
    });
    connect(job,&QProcess::finished,box,[=](int rc,QProcess::ExitStatus status){
        if(rc || status!=QProcess::NormalExit){info->setText(tr("Incomplete · ")+job->property("folder").toString());return;}
        auto read=[=](QString name){
            QFile f(job->property("folder").toString()+"/"+name+".csv");
            QList<QStringList> rows;
            if(f.open(QIODevice::ReadOnly)){
                f.readLine();
                while(!f.atEnd())rows.append(QString::fromUtf8(f.readLine()).trimmed().split(','));
            }
            return rows;
        };
        auto m=read("Motion"),d=read("Dynamics"),ch=read("Chassis"),pressure=read("Pressure");
        frames->clear();double path=0;
        for(int i=0;i<m.size();++i){
            const auto& x=m[i];
            QString line;
            QTextStream t(&line);t.setRealNumberPrecision(5);
            const double dt=i?x[2].toDouble()-m[i-1][2].toDouble():0;
            t<<x[2].toDouble()<<" s   ";
            if(road->currentIndex()>2){
                t<<x[10].toDouble()<<" m/s   arc "<<x[18]<<" deg   spin "<<x[36]<<" J   loaded "<<x[21];
                t<<"   spring J "<<x[37]<<"   stop J "<<x[44]<<"   KE J "<<x[34]<<"   PE J "<<x[38]
                 <<"   structure Ns "<<x[26]<<"   excess m "<<x[27];
                for(int j=0;j<4;++j){
                    int k=45+11*j;
                    t<<"\n"<<QStringList{"FL","FR","RL","RR"}[j]<<" face "<<x[k+4]<<" N "<<x[k]
                     <<" length "<<x[k+1]<<" slip "<<x[k+2]<<" n "<<x[k+5]<<','<<x[k+6]<<','<<x[k+7]
                     <<" p "<<x[k+8]<<','<<x[k+9]<<','<<x[k+10];
                }
                if(x.size()>=93)t<<"\nIterations "<<x[89]<<" residual "<<x[90]<<" exhausted "<<x[91]<<" work J "<<x[92];
            }else{
                if(i && x[2].toDouble()>2)path+=dt*(x[8].toDouble()+m[i-1][8].toDouble())*.5;
                t<<x[8].toDouble()<<" m/s   yaw "<<x[11].toDouble()<<" rad/s   path "<<path<<" m";
                if(dt>0)t<<"   decel "<<(m[i-1][8].toDouble()-x[8].toDouble())/dt;
                if(i<ch.size())t<<"\nHeading change "<<std::remainder(ch[i][2].toDouble()-ch[0][2].toDouble(),360.)
                    <<" deg   "<<(road->currentIndex()?"radial ":"lateral ")<<(road->currentIndex()?x[6].toDouble()-x[7].toDouble():x[3].toDouble()-m[0][3].toDouble())<<" m";
                if(4*i+3<pressure.size()){
                    t<<"  "<<3.6*x[8].toDouble()<<" km/h";
                    t<<"\nPressure   state    pedal / target / actual    road / ref / slip / side   Nm";
                    for(int j=0;j<4;++j){
                        const auto& a=pressure[4*i+j];
                        t<<"\n"<<QStringList{"FL","FR","RL","RR"}.value(a.value(2).toInt())
                         <<" "<<QString(qRound(10*a.value(10).toDouble()),'|').leftJustified(10,'.')
                         <<" "<<QStringList{"Off","Build","Hold","Release","Recover"}.value(a.value(8).toInt());
                        for(int k:{3,9,10,30,5,6,34,35})t<<" "<<a.value(k).toDouble();
                        if(a.value(12).toDouble()>0)t<<" lock s "<<a.value(12).toDouble();
                    }
                }
                if(4*i+3<d.size()){
                    double frontN=0,rearN=0,spin=0,bf=0,bt=0;
                    t<<"\nWheel   rad/s  rim  R  I  N  brake/max  reaction  slip  angle  grip  heat J\n";
                    for(int k=0;k<4;++k){
                        auto& a=d[4*i+k];
                        const bool frontAxle=a[3].contains("Front");
                        (frontAxle?frontN:rearN)+=a[14].toDouble();
                        bt+=a[20].toDouble();if(frontAxle)bf+=a[20].toDouble();
                        spin+=a[36].toDouble();
                        t<<a[3]<<' ';
                        for(int c:{10,11,7,6,14,21,20,23,12,13})t<<a[c].toDouble()<<' ';
                        const double grip=std::hypot(a[16].toDouble(),a[17].toDouble())/std::max(.001,a[15].toDouble());
                        t<<grip<<"  "<<a[25].toDouble();
                        if(grip>.999)t<<" LIMIT";
                        if(std::abs(a[11].toDouble())<.05 && std::abs(a[8].toDouble())>1)t<<" LOCK";
                        t<<'\n';
                    }
                    t<<"F/R N "<<frontN<<'/'<<rearN<<"  front % "<<(bt?100*bf/bt:0)
                     <<"  spin J "<<spin<<"  partial residual J "<<d[4*i][42].toDouble();
                }
            }
            t.flush();frames->append(line);
        }
        slider->setRange(0,std::max(0,int(frames->size())-1));slider->setValue(std::min(40,slider->maximum()));
        view->setPlainText(frames->value(slider->value()));
    });
    setup();
}
