#pragma once
#include "RotationLab.h"
#include "PhysicsKernel.h"
#include <QPainter>
#include <QElapsedTimer>
#include <QTimer>
#include <QFileDialog>
#include <QGridLayout>
#include <QLabel>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QPushButton>
#include <QTextStream>
#include <QDir>
#include <QVBoxLayout>
#include <array>
#include <memory>

namespace RotationStudy {
inline void preset(int index,Setup& s){
    s=Setup{};
    switch(index){
    case 10:s.I=M(.003,0,0,0,.004,0,0,0,.006);break;
    case 11:s.I=M(3e6,0,0,0,4e6,0,0,0,6e6);break;
    case 12:s.I=M(1e-14,0,0,0,1,0,0,0,1);break;
    case 13:s.torque={.2,-.4,.15};s.law="kick";break;
    case 0:s.I=M(5,0,0,0,5,0,0,0,5);break;
    case 1:s.I=M(4,0,0,0,4,0,0,0,6);s.w={.7,.2,2};break;
    case 3:s.w={.01,3,-.005};break;
    case 4:s.I=M(4,0,0,0,4,0,0,0,6);s.w={0,0,10};s.torque={1,0,0};s.law="world";break;
    case 5:s.I=M(5104543,59.2410393,-192.062073,59.2410393,6558638,-322454.875,-192.062073,-322454.875,2382769);s.mass=42800;break;
    case 6:s.I=M(115029264,16361.0293,43649.0234,16361.0293,179224928,-480819.656,43649.0234,-480819.656,99366464);s.mass=276800;break;
    case 7:s.I=M(3000,0,0,0,4650,0,0,0,1800);s.mass=1400;break;
    case 8:s.I=M(136857.359,623.122131,-1211.83386,623.122131,160755.828,5154.53076,-1211.83386,5154.53076,64614.457);s.mass=8000;break;
    case 9:s.I=M(3612.6822,0,0,0,4784.15374,0,0,0,1171.47155);s.mass=1833.5;break;
    }
}
// Display the measured quaternion, never an interpolated flip animation.
inline QImage picture(const Laboratory& l,double ns=0){
    QImage image(900,430,QImage::Format_RGB32);
    image.fill(QColor("#101d2a"));
    QPainter p(&image);p.setRenderHint(QPainter::Antialiasing);
    QFont font("Consolas");font.setPixelSize(14);p.setFont(font);
    const auto& b=l.b;
    auto q=b.getOrientation();
    auto w=b.angularVelocity(),H=momentum(b);
    auto project=[](V v){return QPointF(220+v.x+.37*v.z,215-v.y+.23*v.z);};
    auto line=[&](V v,QColor color,int width,QString label){
        p.setPen(QPen(color,width));auto end=project(v);
        p.drawLine(project({}),end);p.drawText(end,label);
    };
    for(int i:{-1,1})for(int j:{-1,1}){
        auto edge=[&](V x,V y){
            p.setPen(QPen(QColor("#afcee0"),2));
            p.drawLine(project(QVRotate(q,x)),project(QVRotate(q,y)));
        };
        edge({-105.,i*58.,j*26.},{105.,i*58.,j*26.});
        edge({i*105.,-58.,j*26.},{i*105.,58.,j*26.});
        edge({i*105.,j*58.,-26.},{i*105.,j*58.,26.});
    }
    for(auto v:{V{1,0,0},V{0,1,0},V{0,0,1}}){
        QString axis=v.x?"X":v.y?"Y":"Z";
        line(v*145.,QColor("#627990"),1,axis);
        line(QVRotate(q,v)*120.,QColor("#ffbc70"),2,"b"+axis);
    }
    auto vector=[&](V x,double scale,const char* col,const char* title){
        if(x.Magnitude()>1e-12)line(x.Unit()*scale,QColor(col),3,title);
    };
    vector(QVRotate(q,w),144,"#e098ff","w");
    vector(H,175,"#59efcd","H");
    vector(l.torqueW,100,"#ff7066","T");
    p.setPen(QColor("#ecf5ff"));
    p.drawText(18,25,QString("R%1   %2 s   %3 Hz   isolated").arg(l.cfg.mode).arg(l.t,0,'f',3).arg(l.cfg.hz));
    p.drawText(18,400,"World directions   H mint   w violet   T red");
    p.drawText(18,418,"Body axes orange   /   schematic, unit vectors");
    QString text;QTextStream out(&text);out.setRealNumberPrecision(6);
    auto row=[&](QString label,V v){out<<label<<"  "<<v.x<<"  "<<v.y<<"  "<<v.z<<"\n";};
    row("w B rad/s",w);row("w B deg/s",w*57.295779513);
    row("a B rad/s2",l.alpha);row("H B Nms",l.cfg.I*w);row("H W Nms",H);
    row("T B Nm",b.getTorque());row("T W Nm",l.torqueW);row("gyro B Nm",l.gyro);
    row("int T W",l.L);
    double d;auto error=basis(q,d);
    out<<"|H| "<<H.Magnitude()<<"    H residual "<<(H-l.H0-l.L).Magnitude()<<"\n"
       <<"q "<<q.n<<"  "<<q.v.x<<"  "<<q.v.y<<"  "<<q.v.z<<"\n"
       <<"norm "<<q.Magnitude()<<"   pre "<<l.info.rawNorm<<"\n"
       <<"det "<<d<<"   orthogonality "<<error<<"\n"
       <<"K J "<<energy(b)<<"   work J "<<l.work<<"\n"
       <<"K residual J "<<energy(b)-l.E0-l.work<<"\n"
       <<"iterations "<<l.info.iterations<<"   caps "<<l.limits<<"   failures "<<l.failures<<"\n"
       <<"leaf ns "<<ns<<"   outer = leaf "<<l.cfg.hz<<" Hz";
    out.flush();p.drawText(QRect(434,22,465,400),Qt::AlignLeft|Qt::AlignVCenter,text);
    p.end();return image;
}
inline int film(QDir out){
    if(!out.mkpath("."))return 1;
    for(int i:{0,1,2,3,4})for(int mode:{0,4}){
        if(mode==0 && i!=2 && i!=3)continue;
        Setup s;preset(i,s);s.mode=mode;s.hz=180;
        Laboratory lab;lab.reset(s);
        for(int j=0;j<120;++j){
            auto path=out.filePath(QString("Spin%1R%2_%3.jpg").arg(i).arg(mode).arg(j,4,10,QChar('0')));
            if(QFile::exists(path)||!picture(lab).save(path,"JPG",93))return 2;
            for(int k=0;k<12;++k)lab.tick();
        }
    }
    return 0;
}
inline void panel(QVBoxLayout* root){
    auto* controls=new QGridLayout;root->addLayout(controls);
    auto combo=[&](int col,QStringList choices){
        auto* box=new QComboBox;box->addItems(choices);controls->addWidget(box,0,col);return box;
    };
    auto* shape=combo(0,{"Sphere","Symmetric","Asymmetric","Intermediate axis","Gyroscope","A320","A380","SR22","Harrier","Audi","Small inertia","Scaled top","Near singular","Impulse"});
    shape->setObjectName("rotationShape");
    auto* methodBox=combo(1,{"R0 Production","R1 Euler","R2 Midpoint","R3 RK4","R4 Implicit","R5 World H","R6 Exponential","R7 End rate"});
    methodBox->setObjectName("rotationMethod");
    auto* load=combo(2,{"Body torque","World torque","0.25 s pulse"});
    auto* pace=combo(3,{"1x","1/4 speed","1/10 speed"});
    auto field=[&](int i,int j,double low,double high,double n){
        auto* f=new QDoubleSpinBox;f->setRange(low,high);f->setDecimals(5);f->setValue(n);
        controls->addWidget(f,i,j);return f;
    };
    std::array<QDoubleSpinBox*,12> input{};
    for(int i=0;i<4;++i){
        controls->addWidget(new QLabel(QStringList{"w rad/s","I diagonal kg m²","Torque Nm","Axis-angle rad"}[i]),1+i,0);
        for(int j=0;j<3;++j)input[i*3+j]=field(i+1,j+1,i==1?.001:-1e7,2e8,0);
    }
    auto* hz=field(5,0,30,3840,150);hz->setSuffix(" Hz");hz->setDecimals(0);
    auto* duration=field(5,1,1,1200,20);duration->setSuffix(" s");duration->setDecimals(0);
    auto* maths=combo(4,{"M0 Legacy","M1 Corrected","M2 GLM double"});
    maths->setObjectName("rotationMath");
    controls->removeWidget(maths);controls->addWidget(maths,5,2,1,2);
    auto* status=new QLabel;status->setWordWrap(true);root->addWidget(status);
    auto* play=new QPushButton("Run / pause");play->setObjectName("rotationPlay");
    auto* step=new QPushButton("Single step");step->setObjectName("rotationStep");
    auto* reset=new QPushButton("Apply / reset");
    auto* save=new QPushButton("Export run CSV");
    controls->addWidget(play,6,0);controls->addWidget(step,6,1);controls->addWidget(reset,6,2);controls->addWidget(save,6,3);
    auto* view=new QLabel;view->setMinimumSize(480,230);view->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);view->setAlignment(Qt::AlignCenter);
    root->addWidget(view);root->addWidget(new QLabel("Isolated body only. Apply edits with reset. Replay integrator metadata unavailable."));
    root->addStretch();
    auto* timer=new QTimer(view);
    auto lab=std::make_shared<Laboratory>();
    auto show=[=](double ns){
        view->setPixmap(QPixmap::fromImage(picture(*lab,ns)).scaledToWidth(std::clamp(view->width(),480,900),Qt::SmoothTransformation));
    };
    auto credit=std::make_shared<double>(0.);
    auto setup=[=]{
        *credit=0;
        timer->stop();
        Setup s;preset(shape->currentIndex(),s);
        s.mode=methodBox->currentIndex();s.hz=int(hz->value());s.steps=int(duration->value())*s.hz;
        auto read=[=](int i){return V{input[i]->value(),input[i+1]->value(),input[i+2]->value()};};
        s.w=read(0);s.q=rotation(read(9));s.torque=read(6);
        s.law=load->currentIndex()==2?"pulse":load->currentIndex()==1?"world":"body";
        auto d=read(3);
        auto good=shape->currentIndex()>=5 || (d.x+d.y>=d.z && d.y+d.z>=d.x && d.z+d.x>=d.y);
        for(auto* btn:{play,step,save})btn->setEnabled(good);
        if(!good){view->setText("Inertia triangle inequality failed");return;}
        if(shape->currentIndex()<5)s.I=M(d.x,0,0,0,d.y,0,0,0,d.z);
        if(shape->currentIndex()==13)s.law="kick";
        const auto tensor=PhysicsMath::toGL(s.I);
        const auto report=PhysicsMath::invert(tensor);
        const int id=maths->currentIndex();
        if(!report.ok()){
            for(auto* btn:{play,step,save})btn->setEnabled(false);
            view->clear();
            status->setText(QString("Rejected %1 | condition %2").arg(PhysicsMath::label(report.status)).arg(report.condition));
            return;
        }
        auto inv=id?report.inverse:PhysicsMath::toGL(s.I.Inverse());
        status->setText(QString("M%1 | checked %2 | det %3 | cond %4 | inverse diagonal %5, %6, %7 | actual residual %8")
            .arg(id).arg(PhysicsMath::label(report.status)).arg(glm::determinant(tensor)).arg(report.condition)
            .arg(inv[0][0]).arg(inv[1][1]).arg(inv[2][2]).arg(PhysicsMath::norm(tensor*inv-PhysicsMath::M(1.))));
        PhysicsMath::Override scoped(id);
        lab->reset(s);show(0);
    };
    auto select=[=]{
        Setup s;preset(shape->currentIndex(),s);
        int k=0;
        for(double n:{s.w.x,s.w.y,s.w.z,s.I.e11,s.I.e22,s.I.e33,s.torque.x,s.torque.y,s.torque.z,0.,0.,0.})input[k++]->setValue(n);
        for(int i=3;i<6;++i)input[i]->setEnabled(shape->currentIndex()<5);
        load->setCurrentIndex(shape->currentIndex()==4?1:0);setup();
    };
    QObject::connect(shape,&QComboBox::currentIndexChanged,view,select);
    QObject::connect(methodBox,&QComboBox::currentIndexChanged,view,setup);
    QObject::connect(maths,&QComboBox::currentIndexChanged,view,setup);
    QObject::connect(reset,&QPushButton::clicked,view,setup);
    auto advance=[=](int count){
        PhysicsMath::Override scoped(maths->currentIndex());
        QElapsedTimer wall;wall.start();
        int n=0;
        while(n<count && lab->index<lab->cfg.steps){
            lab->tick();++n;
            if(!std::isfinite(energy(lab->b)) || lab->info.failed){timer->stop();break;}
        }
        if(lab->index>=lab->cfg.steps)timer->stop();
        show(n?double(wall.nsecsElapsed())/n:0.);
    };
    QObject::connect(step,&QPushButton::clicked,view,[=]{timer->stop();advance(1);});
    QObject::connect(play,&QPushButton::clicked,view,[=]{if(timer->isActive())timer->stop();else timer->start(40);});
    QObject::connect(timer,&QTimer::timeout,view,[=]() {
        if(!view->isVisible()){timer->stop();return;}
        *credit+=lab->cfg.hz*.04/(pace->currentIndex()==0?1:pace->currentIndex()==1?4:10);
        int n=int(*credit);*credit-=n;if(n)advance(n);
    });
    QObject::connect(save,&QPushButton::clicked,view,[=]{
        timer->stop();
        QFile file(QFileDialog::getSaveFileName(view,"New rotation CSV",{},"CSV (*.csv)"));
        if(!file.open(QIODevice::NewOnly|QIODevice::WriteOnly))return;
        QTextStream out(&file);out.setRealNumberPrecision(16);
        out<<"t,method,wx,wy,wz,qw,qx,qy,qz,Hx,Hy,Hz,K,work,limits,failed,backend\n";
        PhysicsMath::Override scoped(maths->currentIndex());
        Laboratory copy;copy.reset(lab->cfg);
        for(int i=0;i<=lab->index;++i){
            auto q=copy.b.getOrientation();auto w=copy.b.angularVelocity();auto H=momentum(copy.b);
            out<<copy.t<<','<<copy.cfg.mode<<','<<w.x<<','<<w.y<<','<<w.z<<','<<q.n<<','<<q.v.x<<','<<q.v.y
               <<','<<q.v.z<<','<<H.x<<','<<H.y<<','<<H.z<<','<<energy(copy.b)<<','<<copy.work<<','<<copy.limits<<','<<copy.failures<<','<<maths->currentIndex()<<'\n';
            if(i<lab->index)copy.tick();
        }
    });
    select();
}
}
