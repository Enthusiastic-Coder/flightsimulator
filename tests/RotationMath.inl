#pragma once
#include <glm/gtc/quaternion.hpp>
#include <glm/gtc/matrix_inverse.hpp>

namespace RotationStudy::Comparison {
using Vec=glm::dvec3;
using Mat=glm::dmat3;
using Quat=glm::dquat;
inline Vec cv(V v){return {v.x,v.y,v.z};}
inline Quat cv(Q q){return {q.n,q.v.x,q.v.y,q.v.z};}
inline Mat cv(M a){
    return {{a.e11,a.e21,a.e31},{a.e12,a.e22,a.e32},{a.e13,a.e23,a.e33}};
}
inline M axes(Q q){
    V x=QVRotate(q,V{1,0,0}),y=QVRotate(q,V{0,1,0}),z=QVRotate(q,V{0,0,1});
    return M(x.x,y.x,z.x,x.y,y.y,z.y,x.z,y.z,z.z);
}
inline double diff(Mat a,Mat b){
    return std::max({glm::length(a[0]-b[0]),glm::length(a[1]-b[1]),glm::length(a[2]-b[2])});
}
inline double angle(Quat a,Quat b){
    auto d=glm::conjugate(a)*b;
    return 2*std::atan2(glm::length(Vec(d.x,d.y,d.z)),std::abs(d.w));
}
inline int audit(){
    auto& out=std::cout;
    out<<std::setprecision(17)<<"scale,thinAxis,angle,add,sub,dot,cross,multiply,transpose,inverseDelta,customResidual,glmResidual,worldTensor,qProduct,qNorm,axisAngle,qMatrix,rotate,worldToBody,customRoundTrips,glmRoundTrips,floatRotation,glmFloatRotation\n";
    const V a{.23,-1.2,4.1},b{-.9,1,.005},axis=a.Unit();
    const Q base=rotation(b);const M R=axes(base);
    for(double scale:{1e-6,.001,.01,1.,1e8})for(double thin:{1.,.0001,1e-9})
    for(double theta:{1e-14,.17,1.5707963267948966,3.141592653589793,120.}){
        auto q=rotation(axis*theta);
        const Quat g=glm::angleAxis(theta,glm::normalize(cv(a)));
        M I=R*M(thin*scale,0,0,0,scale,0,0,0,scale)*R.Transpose();
        const M B(1,2,3,4,-5,6,7,8,-9);
        auto G=cv(I),T=glm::mat3_cast(g);auto U=axes(q);
        auto ri=cv(I.Inverse()),gi=glm::inverse(G);
        auto err=diff(ri*G,Mat(1.)),other=diff(gi*G,Mat(1.));
        auto y=QVRotate(q,a);V v=a;Vec w=cv(a);
        for(int i=0;i<10000;++i){
            v=QVRotate(~q,QVRotate(q,v));
            w=glm::conjugate(g)*(g*w);
        }
        auto f=QVRotate(q.toFloat(),a.toFloat());
        out<<scale<<','<<thin<<','<<theta<<','<<glm::length(cv(a+b)-(cv(a)+cv(b)))<<','
           <<glm::length(cv(a-b)-(cv(a)-cv(b)))<<','<<std::abs(a*b-glm::dot(cv(a),cv(b)))<<','
           <<glm::length(cv(a^b)-glm::cross(cv(a),cv(b)))<<','<<diff(cv(I*B),G*cv(B))<<','
           <<diff(cv(B.Transpose()),glm::transpose(cv(B)))<<','<<diff(ri,gi)<<','<<err<<','<<other<<','
           <<diff(cv(U*I*U.Transpose()),T*G*glm::transpose(T))<<','
           <<angle(cv(q*base),g*cv(base))<<','<<glm::length(cv(unit(q*2.5))-glm::normalize(cv(q)*2.5))<<','
           <<angle(cv(q),g)<<','<<diff(cv(U),T)<<','<<glm::length(cv(y)-g*cv(a))<<','
           <<glm::length(cv(QVRotate(~q,y))-glm::conjugate(g)*(g*cv(a)))<<','
           <<(v-a).Magnitude()<<','<<glm::length(w-cv(a))<<','<<(f.toDouble()-y).Magnitude()<<','
           <<glm::length(Vec(glm::quat(g)*glm::vec3(cv(a)))-g*cv(a))<<'\n';
        if(scale==1 && thin==1 && (err>1e-12 || other>1e-12 || angle(cv(q),g)>1e-12 ||
           glm::length(cv(y)-g*cv(a))>1e-12))return 4;
    }
    return 0;
}
struct Mirror {
    Vec w;
    Quat q;
    Mat I,inv;
    explicit Mirror(const Setup& s):w(cv(s.w)),q(glm::normalize(cv(s.q))),I(cv(s.I)),inv(glm::inverse(I)){}
    void step(int mode,Vec T,double dt){
        const auto f=[&](Vec x){return inv*(T-glm::cross(x,I*x));};
        Vec u=w;
        if(mode==0){
            w+=f(w)*dt;
            u=w;
        }else{
            for(int k=0;k<24;++k){
                auto v=w+f(u)*(.5*dt);
                bool done=glm::length(u-v)<=2e-14*(1+glm::length(u));
                u=v;if(done)break;
            }
            w=u*2.-w;
        }
        q=glm::normalize(q+(q*Quat(0.,u))*dt/2.);
    }
};
inline void parallel(const Setup& s){
    if((s.mode!=0 && s.mode!=4) || s.rounded || (s.law!="free" && s.law!="body" &&
       s.law!="world" && s.law!="sine") || s.force.Magnitude()!=0 || s.id.find("Limit")!=std::string::npos)return;
    Laboratory original;original.reset(s);
    Mirror g(s);
    const auto L=g.q*(g.I*g.w);
    const double E=.5*glm::dot(g.w,g.I*g.w);
    Vec J(0.);double work=0,maxH=0,maxE=0;
    for(int i=0;i<s.steps;++i){
        const auto old=g.w;
        Vec T=cv(s.torque);
        if(s.law=="world")T=glm::conjugate(g.q)*T;
        if(s.law=="sine")T*=std::sin(2*original.t);
        // Match the body's force/torque frame round trip.
        T=glm::conjugate(g.q)*(g.q*T);
        original.tick();
        J+=(g.q*T)*original.dt;
        g.step(s.mode,T,original.dt);
        work+=.5*original.dt*glm::dot(T,old+g.w);
        maxH=std::max(maxH,glm::length(g.q*(g.I*g.w)-L-J)/std::max(1.,glm::length(L)));
        maxE=std::max(maxE,std::abs(.5*glm::dot(g.w,g.I*g.w)-E-work)/std::max(1.,E));
    }
    auto& b=original.b;
    auto& o=std::cout;
    o<<s.id<<','<<s.mode<<','<<s.hz<<','<<s.steps<<','<<angle(cv(b.getOrientation()),g.q)<<','
     <<glm::length(cv(b.angularVelocity())-g.w)<<','<<(momentum(b)-original.H0-original.L).Magnitude()<<','
     <<glm::length(g.q*(g.I*g.w)-L-J)<<','<<energy(b)-original.E0-original.work<<','
     <<.5*glm::dot(g.w,g.I*g.w)-E-work<<','<<maxH<<','<<maxE
     <<','<<g.q.w<<','<<g.q.x<<','<<g.q.y<<','<<g.q.z<<'\n';
}
inline int bench(){
    using Clock=std::chrono::steady_clock;
    std::cout<<"library,op,mode,batch,ns,checksum\n";
    Setup cfg;cfg.I=M(3,.2,.1,.2,4,-.3,.1,-.3,6);
    const auto inv=cfg.I.Inverse();
    auto time=[&](const char* library,const char* op,int mode,auto fn){
        for(int j=0;j<300;++j){
            double checksum=0;
            auto start=Clock::now();
            for(int i=0;i<256;++i)checksum+=fn(i);
            auto ns=std::chrono::duration<double,std::nano>(Clock::now()-start).count()/256;
            std::cout<<library<<','<<op<<','<<mode<<','<<j<<','<<ns<<','<<std::setprecision(16)<<checksum<<'\n';
        }
    };
    V x=cfg.w;auto g=cv(x);Q q=cfg.q;auto z=cv(q);
    auto custom=cfg.I;auto matrix=cv(custom);
    for(int mode:{0,4}){
        State state{cfg.w,cfg.q};Mirror mirror(cfg);
        time("custom","step",mode,[&](int){
            if(mode==0){
                state.w+=rate(cfg.I,inv,state.w,{})/180.;
                state.q=unit(state.q+state.q*state.w*(.5/180));
            }else{Step s;state=advance(4,state,cfg.I,inv,{},1./180,s);state.q.Normalize();}
            return state.q.n+state.w.x;
        });
        time("glm","step",mode,[&](int){mirror.step(mode,Vec(0.),1./180);return mirror.q.w+mirror.w.x;});
    }
    time("custom","inverse",0,[&](int i){custom.e11=3.+i*.001;return custom.Inverse().e11;});
    time("glm","inverse",0,[&](int i){matrix[0][0]=3.+i*.001;return glm::inverse(matrix)[0][0];});
    time("custom","gyro",0,[&](int i){x.z=i*.001;return (x^(custom*x)).x;});
    time("glm","gyro",0,[&](int i){g.z=i*.001;return glm::cross(g,matrix*g).x;});
    time("custom","normalize",0,[&](int i){q.v.x=.001*i;q.Normalize();return q.n;});
    time("glm","normalize",0,[&](int i){z.x=.001*i;z=glm::normalize(z);return z.w;});
    time("custom","diagnostic",0,[&](int i){x.z=.001*i;return QVRotate(q,custom*x).x+.5*(x*(custom*x));});
    time("glm","diagnostic",0,[&](int i){g.z=.001*i;return (z*(matrix*g)).x+.5*glm::dot(g,matrix*g);});
    return 0;
}
}
