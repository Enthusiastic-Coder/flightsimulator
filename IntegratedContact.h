#pragma once
#include "CoupledImpact.h"
#include "SpringModel.h"

// Opt-in 4F-F. All vectors use the common frozen body basis. Positive
// wheel spin has angular momentum -I*w*side. Torques below are impulses.
namespace JointLab {
using V=Vector3D;
// K3A only. A contact block solves rolling, lateral friction and brake
// together. Remove the old impulse, eliminate an unsaturated brake and
// redo the 2x2 solve on the active brake face if its budget is exceeded.
struct TangentBlock {
    double xx,xy,yy,xb,yb,bb,u,v,g,budget,cap;
    struct Solution { double x,y,b; };
    Solution solve() const {
        auto trial=[&](double lambda){
            const double a=xx+lambda,d=yy+lambda;
            auto planar=[](double A,double B,double D,double U,double V){
                const double x=(B*V/D-U)/(A-B*B/D);
                return Solution{x,(-V-B*x)/D,0};
            };
            if(!budget)return planar(a,xy,d,u,v);
            auto s=planar(a-xb*xb/bb,xy-xb*yb/bb,d-yb*yb/bb,u-xb*g/bb,v-yb*g/bb);
            s.b=-(g+xb*s.x+yb*s.y)/bb;
            if(std::abs(s.b)>budget){
                const double bound=std::copysign(budget,s.b);
                s=planar(a,xy,d,u+xb*bound,v+yb*bound);
                s.b=bound;
            }
            return s;
        };
        if(cap<=0)return {0,0,std::clamp(-g/bb,-budget,budget)};
        auto s=trial(0);
        if(std::hypot(s.x,s.y)<=cap)return s;
        double lo=0,hi=(std::hypot(u,v)+budget*std::hypot(xb,yb))/cap;
        for(int i=0;i<48;++i){
            const double mid=(lo+hi)*.5;
            s=trial(mid);
            if(std::hypot(s.x,s.y)>cap)lo=mid;else hi=mid;
        }
        return trial(hi);
    }
};
struct Row {
    V r{},n{},v{},t{},side{},previous{},deck{};
    // J2. Projection maps axial travel into the frozen normal coordinate.
    double projection=1,stroke=0,stopJ=0;
    int mechanical=0;
    // K3 only. Incremental compliance beyond the strut, in normal metres.
    double backing=0;
    double extension(double d) const {return backing>0?std::max(0.,d-limit()):0.;}
    double stored(double d) const {return energy(d)+.5*backing*extension(d)*extension(d)
        +elastic(limit())*extension(d);}
    double reactionN(double d) const {return elastic(d)+backing*extension(d);}
    double compliantImpulse(double freeSpeed,double inverseMass,double h) const {
        // Solve d = depth - h*(u+KJ). Elastic law is continuous at full stroke.
        // The same path dashpot sees total closure speed, including post-travel.
        const double d0=depth-h*freeSpeed;
        if(d0<=0)return 0;
        double den=1+h*inverseMass*(c+h*k);
        double d=(d0+h*inverseMass*c*depth)/den;
        if(d>onset && bump>0){
            const double u=d-onset;
            d=onset+2*u/(1+std::sqrt(1+4*h*h*inverseMass*bump*u/den));
        }
        if(backing>0 && d>limit()){
            const double f=elastic(limit())+backing*(d0-limit())-c*freeSpeed;
            return std::max(0.,h*f/(1+h*inverseMass*(c+h*backing)));
        }
        return d>0?std::max(0.,(d0-d)/(h*inverseMass)):0.;
    }
    // Integrate the elastic polynomial piecewise to avoid subtracting
    // nearly equal potentials. Outside contact its derivative is zero.
    double averageForce(double a,double b) const {
        if(a>b)std::swap(a,b);
        if(a==b)return reactionN(a);
        const double lo=std::max(0.,a);
        const double hi=mechanical?std::min(b,limit()):b;
        double integral=0;
        if(hi>lo){
            integral=.5*k*(hi+lo)*(hi-lo);
            const double x=std::max(0.,lo-onset),y=std::max(0.,hi-onset);
            integral+=bump*(y-x)*(x*x+x*y+y*y)/3;
        }
        if(backing>0 && b>limit()){
            const double x=extension(a),y=extension(b);
            integral+=(y-x)*(elastic(limit())+.5*backing*(x+y));
        }
        return integral/(b-a);
    }
    // Dissipate only over the engaged fraction. On release the damper
    // cannot pull the tyre toward the road.
    double midpointJ(double speed,double h) const {
        const double end=depth-h*speed;
        if(std::max(depth,end)<=0)return 0;
        const double fraction=std::min(depth,end)>=0?1.:std::max(depth,end)/std::abs(end-depth);
        return h*std::max(0.,averageForce(depth,end)-c*speed*fraction);
    }
    double solveMid(double freeMid,double kn,double h) const {
        double lo=0,hi=midpointJ(freeMid,h);
        if(hi<=0)return 0;
        for(int i=0;i<44;++i){
            const double j=.5*(lo+hi);
            if(j<midpointJ(freeMid+.5*kn*j,h))lo=j;else hi=j;
        }
        return .5*(lo+hi);
    }
    bool outside(double end,double allowance) const {
        return !std::isfinite(end) || std::max(depth,end)>(mechanical?limit():0.)+allowance;
    }
    bool compliantHull=false;
    double limit() const {return projection*stroke;}
    double demand() const {return std::max(0.,depth)/projection;}
    double travel() const {return std::min(stroke,demand());}
    double excess() const {return std::max(0.,depth-limit());}
    void finiteTravel(int method){
        if(!(projection>.2 && projection<1.00001 && stroke>0 && k>0))
            throw std::domain_error("invalid strut geometry");
        mechanical=method;
        // Fnormal dxNormal = Faxial dxAxial. Transform stiffness and damping.
        k/=projection*projection;
        c/=projection*projection;
        onset=.8*limit();
        bump=3*k/limit();
    }
    double stopStiffness=0,mu=0,depth=0,k=0,c=0,onset=0,bump=0,target=0;
    double inertia=0,radius=0,spin=0,drive=0,brake=0;
    double j=0,x=0,y=0,b=0,initial=0;
    SpringModel* spring=nullptr;
    V* force=nullptr;
    double* stop=nullptr;
    int corner=-1;
    double elastic(double d) const {
        if(mechanical)d=std::min(d,limit());
        double u=std::max(0.,d-onset);
        return k*std::max(d,0.)+bump*u*u;
    }
    double energy(double d) const {
        if(mechanical)d=std::min(d,limit());
        double u=std::max(0.,d-onset);
        return .5*k*std::pow(std::max(0.,d),2)+bump*u*u*u/3;
    }
    V impulse() const {return n*j+t*x+side*y;}
    V reaction() const {return side*(drive-b-radius*x);}
    void basis(V forward){
        t=forward-n*(forward*n);
        if(t.Magnitude()<1e-8)t=std::abs(n.x)<.9?V(1,0,0)^n:V(0,1,0)^n;
        t=t.Unit();side=t^n;
    }
};
struct Batch {
    Row rows[32];
    int count=0,iterations=0;
    double roadInertia=1.6;
    // 4F-I opt-in pair solve. Leave finite-bound rows to projected sweeps.
    // K3A options are per-solve, never retained by production.
    bool block=false,midpoint=false,shuffled=false;
    double halfGravity=0,history[128]{};
    bool paired=false,hardRoad=false;
    bool strike=false,reverse=false,road=false;
    V dv{},dw{},angular{};
    double error=0,work=0,heat=0,input=0,sliding=0,support=0,loss=0;
    Row& add(){
        if(count>=32)throw std::runtime_error("4FF row capacity");
        return rows[count++];
    }
    V delta(const Row& p)const{return dv+(dw^p.r);}
    void solve(double m,Matrix3x3D inv,double h,V w){
        if(!(h>0 && m>0))throw std::runtime_error("4FF mass or interval");
        auto kick=[&](V f,V a){dv+=f/m;angular+=a;dw=inv*angular;};
        for(int i=0;i<count;++i){
            Row& p=rows[i];
            if(std::abs(p.n*p.n-1)>1e-6 || !(p.mu>=0) || !ForceMeasurement::finiteVector(p.v))
                throw std::runtime_error("4FF basis");
            p.initial=p.spin;
            if(p.inertia>0){
                kick({},p.side*p.drive);
                p.spin+=p.drive/p.inertia;
            }
            // Optional normal warm start. Its full effect is in the iterate.
            kick(p.n*p.j,(p.r^p.n)*p.j);
        }
        for(int pass=0;pass<128;++pass){
            double change=0;
            for(int z=0;z<count;++z){
                auto& p=rows[shuffled?(z+count/2)%count:(reverse?count-1-z:z)];
                V a=p.r^p.n;
                double kn=1/m+a*(inv*a);
                double u=(p.v+delta(p))*p.n-kn*p.j;
                double j=std::max(0.,(p.target-u)/kn);
                if(midpoint && p.k>0){
                    j=p.solveMid(.5*(p.v*p.n+u)+halfGravity,kn,h);
                }else if(p.backing>0 || p.compliantHull){
                    j=p.compliantImpulse(u,kn,h);
                    p.stopJ=std::min(j,h*p.backing*p.extension(p.depth-h*(u+kn*j)));
                }else if(p.k>0){
                    // Backward Euler: j=h max(0,k d+B(d)-c v), d=d0-h v.
                    // Monotone scalar root. Above onset solve the quadratic
                    // in compression using the cancellation-safe positive root.
                    const double start=p.mechanical?std::min(p.depth,p.limit()):p.depth;
                    double d0=start-h*u;
                    double den=1+h*kn*(p.c+h*p.k);
                    double d=(d0+h*kn*p.c*start)/den;
                    if(d>p.onset && p.bump>0){
                        double excess=d-p.onset;
                        d=p.onset+2*excess/(1+std::sqrt(1+4*h*h*kn*p.bump*excess/den));
                    }
                    j=d>0?std::max(0.,(d0-d)/(h*kn)):0;
                    if(p.mechanical && d>p.limit()){
                        // No velocity bias to eject an existing overlap. At the
                        // boundary only the excess over compliant support is rigid.
                        const double target=(start-p.limit())/h;
                        if(p.mechanical==2){
                            j=std::max(0.,(target-u)/kn);
                            p.stopJ=std::max(0.,j-h*std::max(0.,p.elastic(p.limit())-p.c*target));
                        }else{
                            j=std::max(0.,h*(p.elastic(p.limit())-p.c*u)/(1+h*kn*p.c));
                        }
                    }else p.stopJ=0;
                }
                double dj=j-p.j;p.j=j;
                kick(p.n*dj,a*dj);
                change=std::max(change,std::abs(dj)*kn);
                if(block){
                    const V at=(p.r^p.t)-p.side*p.radius,as=p.r^p.side;
                    const double ii=p.inertia>0?1/p.inertia:0;
                    const double kt=1/m+at*(inv*at)+ii*p.radius*p.radius,ks=1/m+as*(inv*as);
                    const double xy=at*(inv*as),kb=ii+p.side*(inv*p.side);
                    const double xb=ii*p.radius-at*(inv*p.side),yb=-as*(inv*p.side);
                    const V vel=p.v+delta(p);
                    const double spin=p.spin+(w+dw)*p.side;
                    TangentBlock eq{kt,xy,ks,xb,yb,kb,
                        vel*p.t-p.radius*spin-kt*p.x-xy*p.y-xb*p.b,
                        vel*p.side-xy*p.x-ks*p.y-yb*p.b,
                        -spin-xb*p.x-yb*p.y-kb*p.b,ii?p.brake:0,p.mu*j};
                    const auto s=eq.solve();
                    const double dx=s.x-p.x,dy=s.y-p.y,db=s.b-p.b;
                    p.x=s.x;p.y=s.y;p.b=s.b;
                    kick(p.t*dx+p.side*dy,at*dx+as*dy-p.side*db);
                    p.spin-=(p.radius*dx+db)*ii;
                    change=std::max({change,kt*std::abs(dx),ks*std::abs(dy),kb*std::abs(db)});
                    continue;
                }
                if(p.inertia>0 && p.brake>0){
                    double kb=1/p.inertia+p.side*(inv*p.side);
                    double b=std::clamp(p.b+(p.spin+(w+dw)*p.side)/kb,-p.brake,p.brake);
                    kick({},p.side*(p.b-b));
                    p.spin+=(p.b-b)/p.inertia;
                    change=std::max(change,kb*std::abs(b-p.b));p.b=b;
                }
                if(!p.mu)continue;
                V at=(p.r^p.t)-p.side*p.radius,as=p.r^p.side;
                double kt=1/m+at*(inv*at)+(p.inertia>0?p.radius*p.radius/p.inertia:0);
                double ks=1/m+as*(inv*as);
                auto vel=p.v+delta(p);
                double ux=vel*p.t-p.radius*(p.spin+(w+dw)*p.side);
                double uy=vel*p.side;
                // Solve the diagonal-scaled projected fixed point with a
                // shared multiplier, preserving circular saturation.
                double tx=kt*p.x-ux,ty=ks*p.y-uy,cap=p.mu*p.j;
                double x=tx/kt,y=ty/ks;
                if(cap==0)x=y=0;
                else if(x*x+y*y>cap*cap){
                    double lo=0,hi=std::hypot(tx,ty)/cap;
                    for(int it=0;it<36;++it){
                        double l=.5*(lo+hi);
                        double xx=tx/(kt+l),yy=ty/(ks+l);
                        if(xx*xx+yy*yy>cap*cap)lo=l;else hi=l;
                    }
                    x=tx/(kt+hi);y=ty/(ks+hi);
                }
                if(paired && p.inertia>0 && std::abs(p.b)<p.brake){
                    // Eliminate the brake row from the rolling row. Increasing b
                    // reduces relative spin, so d(ux)/db = R/I - at.Ibody^-1.side.
                    const double kb=1/p.inertia+p.side*(inv*p.side);
                    const double coupling=p.radius/p.inertia-at*(inv*p.side);
                    const double schur=kt-coupling*coupling/kb;
                    if(schur>0){
                        const double step=-ux/schur;
                        const double db=-coupling*step/kb;
                        if(std::abs(p.b+db)<=p.brake && std::hypot(p.x+step,y)<=cap){
                            x=p.x+step;p.b+=db;
                            kick({},p.side*(-db));p.spin-=db/p.inertia;
                            change=std::max(change,std::abs(db)*kb);
                        }
                    }
                }
                double dx=x-p.x,dy=y-p.y;p.x=x;p.y=y;
                kick(p.t*dx+p.side*dy,at*dx+as*dy);
                if(p.inertia>0)p.spin-=dx*p.radius/p.inertia;
                change=std::max({change,std::abs(dx)*kt,std::abs(dy)*ks});
            }
            iterations=pass+1;error=change;history[pass]=change;
            if(change<1e-9)break;
        }
        // B1 comparator. One sequential residual pass after the bounded
        // compliant solve. B2 instead couples end stops inside every sweep.
        for(int z=0;z<count;++z){
            auto& p=rows[reverse?count-1-z:z];
            if(p.mechanical!=1)continue;
            const V a=p.r^p.n;
            const double target=std::min(0.,(p.depth-p.limit())/h);
            p.stopJ=std::max(0.,(target-(p.v+delta(p))*p.n)/(1/m+a*(inv*a)));
            p.j+=p.stopJ;
            kick(p.n*p.stopJ,a*p.stopJ);
        }
        for(int i=0;i<count;++i){
            auto& p=rows[i];
            auto mid=p.v+delta(p)*.5;
            double relative=.5*(p.initial+p.spin)+(w+dw*.5)*p.side;
            double friction=p.x*(mid*p.t-p.radius*relative)+p.y*(mid*p.side);
            sliding-=friction;heat+=relative*p.b;input+=relative*p.drive;
            work+=p.j*(p.n*mid)+friction+relative*(p.drive-p.b);
            support+=p.impulse()*p.deck;
            double finalSpeed=p.n*(p.v+delta(p));
            if(midpoint && p.k>0){
                const double speed=mid*p.n+halfGravity;
                const double end=p.depth-h*speed;
                loss+=(h*p.averageForce(p.depth,end)-p.j)*speed;
                error=std::max(error,std::abs(p.j-p.midpointJ(speed,h))/m);
            }else if(p.backing>0 || p.compliantHull){
                const double d=p.depth-h*finalSpeed;
                double expected=d>0?h*std::max(0.,p.reactionN(d)-p.c*finalSpeed):0.;
                error=std::max(error,std::abs(p.j-expected)/m);
                loss+=(p.j-h*p.reactionN(d))*(-finalSpeed);
            }else if(p.k>0){
                double d=(p.mechanical?std::min(p.depth,p.limit()):p.depth)-h*finalSpeed;
                loss+=(p.j-p.stopJ-h*p.elastic(d))*(-finalSpeed);
                if(d>0)error=std::max(error,std::abs(p.j-p.stopJ-h*std::max(0.,p.elastic(d)-p.c*finalSpeed))/m);
                if(p.mechanical){
                    const double gap=(p.limit()-d)/h;
                    error=std::max(error,p.stopJ>0?std::abs(gap):std::max(0.,-gap));
                }
            }else error=std::max(error,p.j>0?std::abs(finalSpeed-p.target):std::max(0.,p.target-finalSpeed));
        }
        if(!std::isfinite(work)||!(dv.Magnitude()<200)||!(dw.Magnitude()<20))
            throw std::runtime_error("4FF increment guard");
    }
};
inline thread_local Batch* active=nullptr;
struct Scope {
    Batch* old=active;
    explicit Scope(Batch* v){active=v;}
    ~Scope(){active=old;}
};
}
