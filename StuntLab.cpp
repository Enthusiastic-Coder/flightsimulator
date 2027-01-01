#include "stdafx.h"
#include "StuntRoad.h"
#include "QtSimulatorWindow.h"
#include "AudiA8RigidBody.h"
#include "MeshGroupObject.h"
#include "ProceduralMeshModels.h"
#include "WheelSpringForceGenerator.h"

namespace Proving {
class Surface final : public MeshModel {
public:
    void build(const Track& track){
        setName("Proving strip");
        auto* group=addGroup("Ribbon");
        auto& data=group->_meshData;
        int index=0;
        double uv=0;
        for(auto& c:track.cells){
            V side(c.width*.5,0,0);
            double next=uv+(c.b-c.a).Magnitude()/10;
            for(auto v:{c.a-side,c.a+side,c.b-side,c.b+side}){
                data.addVertex(v.toFloat());data.addNormal(c.n.toFloat());
            }
            data.addTexture(0,uv);data.addTexture(1,uv);data.addTexture(0,next);data.addTexture(1,next);
            for(int k:{0,1,2,2,1,3})data.addIndex(index+k);
            index+=4;uv=next;
        }
        group->setVertexFlag();group->setNormalFlag();group->setTexCoordFlag();group->setIndexFlag();
        auto* s=group->addSurface();
        s->setDiffuse(Vector3F(1,1,1));s->setSpecular(Vector3F(.2,.2,.2));s->setShininess(8);
        std::string root(ROOT_APP_DIRECTORY);
        s->setTextureIdx(getTextureIdx(root,"../images/roads/road_doubleyellow_512.png",GL_LINEAR_MIPMAP_LINEAR));
        auto* m=s->addMesh();m->setPrimitveType(GL_TRIANGLES);m->setCountOffset(data.indexSize(),0);
        calcBoundingBox();
    }
};
void observe(JSONRigidBody& body,double h,V force){
    auto& s=lab;
    auto p=local(body.toNonLocalTranslateFrame(body.cg()));
    if(std::abs(p.x)>520 || std::abs(p.z)>1050 || p.y< -16){
        s.car=nullptr;s.wheel={};return;
    }
    s.speed=body.velocity().Magnitude();
    s.vertical=QVRotate(~origin().makeQOrientation(),force).y/body.getMass();
    s.bodyG=body.toLocalFrame(force).y/(body.getMass()*g);
    s.time+=h;
    s.highest=std::max(s.highest,p.y);
    s.total=0;s.loaded=0;
    for(auto& w:s.wheel)if(w.load>0){
        s.total+=w.load;++s.loaded;
        auto& cell=s.track.cells[w.face];
        if(cell.part==1 && !s.entrySpeed)s.entrySpeed=s.speed;
        s.angle=cell.angle;s.part=cell.part;s.curvature=cell.k;
    }
    if(!s.loaded){
        s.air+=h;s.maxAir=std::max(s.maxAir,s.air);
    }else{
        if(s.air>.1 && s.landingTime<0){
            s.landingTime=s.time;
            s.impact=-QVRotate(~origin().makeQOrientation(),body.velocity()).y;
        }
        s.air=0;
    }
    if(s.landingTime>=0 && s.time-s.landingTime<.2)s.landingNs+=s.total*h;
    s.peak=std::max(s.peak,s.total/(body.getMass()*g));
    if(s.path.size()<4096 && (s.path.empty()||(p-s.path.back()).Magnitude()>.35))s.path.push_back(p);
}
}

void QtSimulatorWindow::provingCamera(int camera){
    using namespace Proving;
    if(!lab.visible || !lab.car)return;
    auto& w=_WorldSystem;
    lab.camera=camera;
    if(camera<2)w.selectCamera(camera?WorldSystem::CameraMode::Cockpit:WorldSystem::CameraMode::Chase);
    else {
        w.selectCamera(WorldSystem::CameraMode::Free);
        auto* view=w.getCameraView();
        if(!savedStuntView)savedStuntView=*view;
        auto& t=lab.track;
        V target=camera==4?t.lip+V(0,0,-22):camera==5?t.landing+V(0,0,-55):
                 camera==6?V(-1050,0,0):t.entry+V(0,t.radius,0);
        const double d=camera==6?2900:camera==3?220:camera>=4?72:3.35*t.radius+8;
        V eye=target+(camera==6?V(700,2300,d):V(d,camera==3?90.:7.,camera==3?115.:camera==2?10.:0.));
        GPSLocation pos(origin().position()+QVRotate(origin().makeQOrientation(),eye));
        view->setPosition(pos);
        view->setOrientation(MathSupport<float>::MakeEulerFromLookAt((target-eye).toFloat()));
        view->setSmoothMode(false);
    }
    _cockpitView=w.isCockpitCamera();
    refreshActiveCamera(true);
}

bool QtSimulatorWindow::provingGround(int preset,int ramp,int reset,double speed,int camera,double offset,double yaw){
    using namespace Proving;
    if(preset<0){
        if(stuntScene)stuntScene->setShowState(false);
        if(savedStuntView){
            _WorldSystem.freeView()=*savedStuntView;
            savedStuntView.reset();
            refreshActiveCamera(true);
        }
        lab.visible=false;lab.car=nullptr;
        return true;
    }
    if(_airport!=Airport::EGLL)return false;
    AudiA8RigidBody* car=nullptr;
    for(auto* v:_WorldSystem.replayVehicles())if(auto* a=dynamic_cast<AudiA8RigidBody*>(v))car=a;
    if(!car)return false;
    if(!stuntScene || lab.preset!=preset || lab.launch!=ramp){
        makeCurrent();
        lab.track.build(preset,ramp);
        lab.preset=preset;lab.launch=ramp;
        auto* surface=new Surface;
        surface->build(lab.track);
        bool fresh=!stuntScene;
        if(fresh){
            stuntScene=new JSONRigidBody("stuntRoad");
            stuntScene->setMass(100);stuntScene->setPosition(origin());stuntScene->setEuler(0,0,0);
        }
        stuntScene->setMeshModel(surface);
        if(fresh)_WorldSystem.addStaticJSONBody(stuntScene);
        stuntScene->setPosition(origin());stuntScene->setEuler(0,0,0);
        doneCurrent();
    }
    stuntScene->setShowState(true);lab.visible=true;
    if(reset<0)return true;
    lab.clear();
    car->setShowState(true);_WorldSystem.focusReplayVehicle(car);
    car->setState(JSONRigidBody::STATE::NORMAL);car->reset();car->applyBrakes(false);lab.car=car;
    auto& t=lab.track;
    V p,dir;
    if(reset>=4){p=t.landing+V(0,reset==9?8.:3.,-70);dir=V(0,0,-1);}
    else if(reset==2){p=t.jump;dir=V(preset<3?0.:6.5/(2*pi*t.radius),0,-1).Unit();}
    else if(reset==3){p=t.jump;dir=V(preset<3?0.:-6.5/(2*pi*t.radius),0,1).Unit();}
    else{
        auto& c=t.cells[reset==0?12:630];
        p=c.a;dir=(c.b-c.a).Unit();
        if(reset==1 && preset<3){
            auto i=std::find_if(t.cells.begin(),t.cells.end(),[](auto& b){return b.part==1;});
            int lead=preset==0?26:preset==1?12:3;
            auto& sample=*(i-lead);
            p=sample.a;dir=(sample.b-sample.a).Unit();
            if(preset==0)yaw+=2.;
        }
    }
    p.x+=offset;
    auto q=origin().makeQOrientation();
    const auto rot=MathSupport<double>::MakeQHeading(RadiansToDegrees(std::atan2(dir.x,-dir.z))+yaw)*
                   MathSupport<double>::MakeQ(RadiansToDegrees(std::asin(dir.y))+(reset==5?10:reset==6?-10:0),
                                               0,reset==7?15:reset==8?180:0);
    car->setWorldFrame();
    if(reset>=4)p+=car->cg()-QVRotate(rot,car->cg());
    car->setPosition(GPSLocation(origin().position()+QVRotate(q,p+QVRotate(rot,car->cg())-car->cg())));
    car->setOrientation(q*rot);
    car->setVelocity(QVRotate(q*rot,V(0,0,-speed)));
    car->setAngularVelocity(0,0,0);
    for(auto& [id,f]:car->forceGeneratorMap())
        if(auto* wheel=dynamic_cast<WheelSpringForceGenerator*>(f))wheel->spring().setWheelSpeed(-speed);
    car->GSRigidBody::update(0.);
    provingCamera(camera);
    return true;
}

int testStuntRoad(){
    using namespace Proving;
    if(lab.car || lab.visible)return 1;
    Track t;
    for(int preset=0;preset<5;++preset){
        t.build(preset,15);
        for(int i=0;i<int(t.cells.size());++i){
            auto& c=t.cells[i];
            V p=(c.a+c.b)*.5;
            Hit h;
            if(!t.query(p+c.n*.2,-c.n,h,0,.3) || h.travel>.200001)return 2;
            if(preset>=3 && std::abs(h.travel-.2)>1.e-6)return 10;
            if(i && t.cells[i-1].part==c.part && (t.cells[i-1].b-c.a).Magnitude()>1.e-6)return 3;
            if(i && t.cells[i-1].part==c.part && t.cells[i-1].n*c.n<.95)return 4;
        }
    }
    Hit h;
    if(t.query(t.start+V(0,3,0),{0,-1,0},h,0,.7))return 5;
    t.cells={{{0,0,1},{0,0,-1},{0,1,0},4,0,0,0},{{0,2,-1},{0,2,1},{0,-1,0},4,0,0,0}};
    t.blocks={{{-2,0,-1},{2,2,1},0,2}};
    if(!t.query({0,1,0},{0,1,0},h,0,2)||h.index!=1)return 6;
    if(!t.query({0,1,0},{0,-1,0},h,0,2)||h.index!=0)return 7;
    for(double r:{10.,15.,20.,25.,30.,40.,50.}){
        double v=minimum(r);
        if(std::abs((v*v-4*g*r)/r-g)>1.e-9)return 8;
        double time=flight(12,r);
        if(std::abs(r+12*time-g*time*time/2)>1.e-8)return 9;
    }
    return 0;
}
