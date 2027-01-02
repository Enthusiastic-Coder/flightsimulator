#include "stdafx.h"
#include "AeroFlowDisplay.h"
#include "AerodynamicDiagnostics.h"
#include "OpenGLPipeline.h"
#include "OpenGLRenderer.h"

#include <QMatrix4x4>
#include <QOpenGLContext>
#include <QOpenGLFunctions>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <optional>

namespace AeroFlow
{
namespace
{
using Tint=std::array<float,3>;
constexpr Tint cyan{.22f,.88f,1.f}, green{.35f,.96f,.56f}, orange{1.f,.54f,.26f},
    pink{1.f,.44f,.73f}, violet{.72f,.53f,1.f}, gray{.34f,.43f,.49f}, yellow{1.f,.85f,.26f};
struct Vertex { float x,y,z,r,g,b,a; };
struct Particle { Vector3D point; double age=0; };
struct Anchor { Vector3D point,wind; };
constexpr unsigned maxVertices=100000;
constexpr unsigned maxSeeds=196;
constexpr unsigned maxSteps=112;

Vector3D bounded(Vector3D value,double limit)
{
    if (!finite(value)) return {};
    const double length=value.Magnitude();
    return length>limit ? value*(limit/length) : value;
}

Tint colourRamp(double value,double lo,double hi)
{
    const float x=std::isfinite(value) ? float(std::clamp((value-lo)/(hi-lo),0.,1.)) : 0;
    if (x<.5f) return {.17f+x*.36f,.44f+x,.94f-x*.47f};
    return {.35f+1.30f*(x-.5f),.94f-.98f*(x-.5f),.705f-1.25f*(x-.5f)};
}

Tint fieldColour(Colour option,const FieldSample& value)
{
    if (option==Colour::Ambient) return colourRamp(value.ambient.Magnitude(),0,35);
    if (option==Colour::Vertical) return colourRamp(value.incoming.y,-12,12);
    if (option==Colour::Turbulence) return colourRamp(value.turbulence.Magnitude(),0,8);
    return colourRamp(value.incoming.Magnitude(),0,170);
}

Tint panelColour(Colour option,const Panel& p)
{
    switch (option)
    {
    case Colour::AoA: return colourRamp(p.aoa,-15,20);
    case Colour::Pressure: return colourRamp(p.q,0,12000);
    case Colour::LiftCoefficient: return colourRamp(p.cl,-1,2.5);
    case Colour::DragCoefficient: return colourRamp(p.cd,0,.3);
    case Colour::Force: return colourRamp((p.lift+p.drag).Magnitude(),0,20000);
    case Colour::LiftPerSpan: return p.span>1e-6 ? colourRamp(p.lift.Magnitude()/p.span,0,20000) : gray;
    default: return fieldColour(option,{-p.relative,p.ambient,{},true});
    }
}

void append(std::vector<Vertex>& vertices,const Vector3D& point,Tint tint,double alpha)
{
    if (!finite(point) || vertices.size()>=maxVertices) return;
    vertices.push_back({float(point.x),float(point.y),float(point.z),tint[0],tint[1],tint[2],float(alpha)});
}
void segment(std::vector<Vertex>& vertices,const Vector3D& first,const Vector3D& last,Tint tint,double alpha)
{
    if (!finite(first)||!finite(last)||vertices.size()+2>maxVertices) return;
    append(vertices,first,tint,alpha);
    append(vertices,last,tint,alpha);
}
void arrow(std::vector<Vertex>& vertices,const Vector3D& start,Vector3D offset,Tint tint,double alpha)
{
    const auto end=start+offset;
    const double length=offset.Magnitude();
    if (!(length>.003) || !finite(offset)) return;
    segment(vertices,start,end,tint,alpha);
    const auto d=offset/length;
    const auto side=(d^Vector3D(std::abs(d.y)>.9 ? 1 : 0,std::abs(d.y)>.9 ? 0 : 1,0)).Unit();
    const auto root=end-offset*.24;
    segment(vertices,end,root+side*(length*.1),tint,alpha);
    segment(vertices,end,root-side*(length*.1),tint,alpha);
}

TrackerAircraftExterior::Type exteriorType(Aircraft type)
{
    switch (type)
    {
    case Aircraft::A380: return TrackerAircraftExterior::Type::A380;
    case Aircraft::SR22: return TrackerAircraftExterior::Type::SR22;
    case Aircraft::Harrier: return TrackerAircraftExterior::Type::Harrier;
    default: return TrackerAircraftExterior::Type::A320;
    }
}

void alignLive(OpenGLPipeline& pipeline,const Frame& frame)
{
    const GPSLocation location(frame.worldCG);
    const auto local=~location.makeQOrientation()*frame.bodyToWorld;
    auto& model=pipeline.GetModel();
    model.TranslateLocation(location);
    const auto x=QVRotate(local,Vector3D(1,0,0));
    const auto y=QVRotate(local,Vector3D(0,1,0));
    const auto z=QVRotate(local,Vector3D(0,0,1));
    Matrix4x4D transform;
    transform.LoadIdentity();
    transform.m11=x.x;transform.m12=y.x;transform.m13=z.x;
    transform.m21=x.y;transform.m22=y.y;transform.m23=z.y;
    transform.m31=x.z;transform.m32=y.z;transform.m33=z.z;
    model.Top()*=transform;
    model.Translate(-frame.cg);
}
}

struct Display::Impl
{
    QOpenGLShaderProgram lineShader,meshShader;
    QOpenGLBuffer buffer{QOpenGLBuffer::VertexBuffer};
    bool lineReady=false,meshReady=false;
    int capacity=0;
    std::vector<Vertex> lines,points;
    std::vector<Vector3D> seeds;
    std::vector<Particle> particles;
    std::vector<Anchor> anchors;
    std::unique_ptr<TrackerAircraftExterior> mesh;
    std::optional<Aircraft> meshType;
    double lastTime=std::numeric_limits<double>::quiet_NaN();
    QElapsedTimer clock;
    unsigned cursor=0;
    bool uploaded=false;
    unsigned budgetPenalty=0, underBudget=0;

    void makeSeeds(const Frame& frame,const References& ref,const Options& options,unsigned limit)
    {
        seeds.clear();
        const int n=std::clamp(options.density,2,14);
        const double width=(ref.span>0 ? ref.span : 8.8)*.64*options.spacing;
        const double front=frame.cg.z-ref.length*(.73+options.longitudinal);
        const double y=frame.cg.y+options.vertical;
        auto add=[&](double x,double h,double z) {
            if (seeds.size()<limit) seeds.emplace_back(frame.cg.x+x,h,z);
        };
        for (int i=0;i<n;++i)
        {
            const double u=2.*i/(n-1)-1;
            if (options.seeds&Vertical) add(0,y+u*width*.46,front);
            if (options.seeds&Horizontal) add(u*width,y,front);
            if (options.seeds&LeftWing) add((- .55+.38*u)*width,y,frame.cg.z-ref.length*.25);
            if (options.seeds&RightWing) add((.55+.38*u)*width,y,frame.cg.z-ref.length*.25);
            if (options.seeds&Roots) add(u*width*.22,y,frame.cg.z-ref.length*.22);
            if (options.seeds&Tips) { add(-width*.78,y+u*width*.1,frame.cg.z); add(width*.78,y+u*width*.1,frame.cg.z); }
            if (options.seeds&Tail) add(u*width*.35,y,frame.cg.z+ref.length*.36);
            if (options.seeds&Fin) add(0,y+(u+1)*width*.18,frame.cg.z+ref.length*.37);
            if (options.seeds&Downstream) add(u*width*.55,y,frame.cg.z+ref.length*.65);
        }
        if (options.seeds&(Frontal|Custom))
            for (int j=0;j<n && seeds.size()<limit;++j)
                for (int i=0;i<n;++i)
                    add((2.*i/(n-1)-1)*width,y+(2.*j/(n-1)-1)*width*.44,
                        options.seeds&Custom ? frame.cg.z-ref.length*options.longitudinal : front);
    }

    void renderLines(Renderer& renderer,OpenGLPipeline& pipeline,double width,bool refresh)
    {
        if (lines.empty() && points.empty()) return;
        if (!lineReady)
            lineReady=lineShader.addShaderFromSourceCode(QOpenGLShader::Vertex,R"(
                attribute vec3 vertexIn; attribute vec4 colorIn; varying vec4 color;
                uniform mat4 modelViewProjectionMatrix;
                void main(){ color=colorIn; gl_Position=modelViewProjectionMatrix*vec4(vertexIn,1.); })") &&
                lineShader.addShaderFromSourceCode(QOpenGLShader::Fragment,R"(
                varying vec4 color; void main(){gl_FragColor=color;})") && lineShader.link();
        if (!lineReady) return;
        auto* gl=QOpenGLContext::currentContext()->functions();
        if (!buffer.isCreated() && !buffer.create()) return;
        buffer.setUsagePattern(QOpenGLBuffer::DynamicDraw);
        if (!buffer.bind()) return;
        const int lineBytes=int(lines.size()*sizeof(Vertex)),pointBytes=int(points.size()*sizeof(Vertex));
        const int bytes=lineBytes+pointBytes;
        if (bytes>capacity)
        {
            capacity=std::max(bytes,capacity*2);
            buffer.allocate(capacity);
            refresh=true;
        }
        if (refresh || !uploaded)
        {
            if (lineBytes) buffer.write(0,lines.data(),lineBytes);
            if (pointBytes) buffer.write(lineBytes,points.data(),pointBytes);
            uploaded=true;
        }
        renderer.useProgram(lineShader);
        pipeline.bindMatrices(lineShader);
        const int location=lineShader.attributeLocation("vertexIn"), colour=lineShader.attributeLocation("colorIn");
        lineShader.enableAttributeArray(location); lineShader.enableAttributeArray(colour);
        lineShader.setAttributeBuffer(location,GL_FLOAT,0,3,sizeof(Vertex));
        lineShader.setAttributeBuffer(colour,GL_FLOAT,offsetof(Vertex,r),4,sizeof(Vertex));
        const auto wasBlend=gl->glIsEnabled(GL_BLEND);
        GLint src=0,dst=0,srcAlpha=0,dstAlpha=0;
        gl->glGetIntegerv(GL_BLEND_SRC_RGB,&src); gl->glGetIntegerv(GL_BLEND_DST_RGB,&dst);
        gl->glGetIntegerv(GL_BLEND_SRC_ALPHA,&srcAlpha); gl->glGetIntegerv(GL_BLEND_DST_ALPHA,&dstAlpha);
        GLboolean write=GL_TRUE;
        gl->glGetBooleanv(GL_DEPTH_WRITEMASK,&write);
        GLfloat savedLineWidth=1,savedPointSize=1;
        gl->glGetFloatv(GL_LINE_WIDTH,&savedLineWidth);
        gl->glGetFloatv(GL_POINT_SIZE,&savedPointSize);
        gl->glEnable(GL_BLEND); gl->glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
        gl->glDepthMask(GL_FALSE);
        gl->glLineWidth(static_cast<float>(std::clamp(width,1.,3.)));
        if (lineBytes)
        {
            gl->glDrawArrays(GL_LINES,0,int(lines.size()));
            renderer.countDraw(GL_LINES,static_cast<unsigned>(lines.size()));
        }
        if (pointBytes)
        {
            ::glPointSize(3);
            gl->glDrawArrays(GL_POINTS,int(lines.size()),int(points.size()));
            renderer.countDraw(GL_POINTS,static_cast<unsigned>(points.size()));
        }
        ::glPointSize(savedPointSize);
        gl->glLineWidth(savedLineWidth); gl->glDepthMask(write);
        gl->glBlendFuncSeparate(src,dst,srcAlpha,dstAlpha);
        if (!wasBlend) gl->glDisable(GL_BLEND);
        lineShader.disableAttributeArray(location); lineShader.disableAttributeArray(colour);
        buffer.release(); renderer.releaseProgram();
    }
};

Display::Display() : _state(std::make_unique<Impl>()) {}
Display::~Display() = default;
void Display::reset()
{
    auto& s=*_state;
    s.lastTime=std::numeric_limits<double>::quiet_NaN();
    s.particles.clear(); s.lines.clear(); s.points.clear(); s.cursor=0;
    s.clock.invalidate();
    _dirty=true;
    _stats={};
}
void Display::release()
{
    if (_state->mesh) _state->mesh->release();
    _state=std::make_unique<Impl>();
    _dirty=true;
}
bool Display::previewLoading() const
{
    return _state->mesh && _state->mesh->loading();
}

void Display::orbit(double yaw,double pitch) { _yaw=std::remainder(_yaw+yaw,360.); _pitch=std::clamp(_pitch+pitch,-89.,89.); }
void Display::pan(double x,double y) { _pan.x=std::clamp(_pan.x+x,-2.,2.); _pan.y=std::clamp(_pan.y+y,-2.,2.); }
void Display::zoom(double multiplier) { _zoom=std::clamp(_zoom*multiplier,.32,7.); }
void Display::setView(int view)
{
    constexpr double yaw[]={35,0,180,90,0};
    constexpr double pitch[]={18,0,0,0,89};
    if (view>=0 && view<5) { _yaw=yaw[view]; _pitch=pitch[view]; _pan={}; _zoom=1; }
}

void Display::draw(Renderer& renderer,const Frame& frame,Aircraft type,const Options& options,bool tunnel,bool rebuild)
{
    auto& s=*_state;
    const auto ref=references(type);
    if (!s.clock.isValid()) s.clock.start();
    const double seconds=frame.seconds+(tunnel && options.animateTunnel ? s.clock.elapsed()/1000. : 0);
    const double rate=updateRate(options.quality);
    _stats.refreshHz=rate;
    const double delta=seconds-s.lastTime;
    if (delta<0 || delta>.3)
    {
        s.particles.clear();
        s.cursor=0;
    }
    const bool update=_dirty||rebuild||!std::isfinite(s.lastTime)||delta<0||delta>=.99/rate;
    if (update)
    {
        const auto start=std::chrono::steady_clock::now();
        s.lines.clear(); s.points.clear(); s.anchors.clear();
        _stats.queries=0;
        _stats.streamlines=0;
        const auto requested=static_cast<unsigned>(options.quality);
        const auto quality=requested-std::min(requested,s.budgetPenalty);
        _stats.reduced=quality<requested;
        const unsigned limit=quality==0 ? 42 : quality==1 ? 90 : maxSeeds;
        if (options.estimated)
            for (const auto& p : frame.panels)
            {
                const auto induced=p.downwash+p.slipstream;
                if (s.anchors.size()<48 && induced.Magnitude()>.01)
                    s.anchors.push_back({p.position,bounded(induced,35)});
            }
        const auto toWorld=[&](const Vector3D& point) {
            return frame.worldCG+QVRotate(frame.bodyToWorld,point-frame.cg);
        };
        const auto toBody=[&](const Vector3D& point) {
            return frame.cg+QVRotate(~frame.bodyToWorld,point-frame.worldCG);
        };
        const auto query=[&](const Vector3D& position,double t) {
            ++_stats.queries;
            auto v=sample(frame,position,t);
            double weights=1;
            Vector3D difference;
            const double kernel=std::max(1.,ref.length*.15);
            for (const auto& anchor:s.anchors)
            {
                const auto r=(position-anchor.point).Magnitude()/kernel;
                if (r>=1) continue;
                const double w=(1-r)*(1-r);
                difference+=w*anchor.wind;
                weights+=w;
            }
            v.incoming+=difference/weights;
            return v;
        };
        const auto region=[&](const Vector3D& p) { return (p-frame.cg).Magnitude()<ref.length*4.; };
        const double alpha=std::clamp(options.opacity,.1,1.);
        if (options.layers&(Streams|Particles))
            s.makeSeeds(frame,ref,options,limit);
        const double maxDistance=ref.length*std::clamp(options.length,.25,4.);
        const double step=std::max(maxDistance/maxSteps,options.integrationStep);
        if (frame.ambientAvailable && (options.layers&Streams))
        {
            for (auto p:s.seeds)
            {
                unsigned segments=0;
                for (double distance=0;distance<maxDistance && segments<maxSteps && region(p);distance+=step)
                {
                    const auto a=query(p,seconds);
                    if (!a.valid || a.incoming.Magnitude()<.01) break;
                    const double ds=std::min(step,maxDistance-distance);
                    const auto b=query(p+a.incoming.Unit()*(ds*.5),seconds);
                    if (!b.valid) break;
                    const auto end=midpoint(p,a.incoming,b.incoming,ds,true);
                    if ((end-p).Magnitude()<.001) break;
                    segment(s.lines,p,end,fieldColour(options.colour,b),alpha*.85);
                    p=end;
                    ++segments;
                }
                if (segments) ++_stats.streamlines;
            }
        }
        if (frame.ambientAvailable && (options.layers&Particles) && !s.seeds.empty())
        {
            const auto count=std::min<unsigned>(std::clamp(options.particleLimit,1,720),limit*4);
            if (s.particles.size()>count) s.particles.resize(count);
            if (delta>0 && delta<=.3)
            {
                const auto births=std::min<unsigned>(count-unsigned(s.particles.size()),std::max(1u,count/20));
                const auto particleVelocity=[&](const Vector3D& position,double t) -> std::optional<Vector3D> {
                    const auto local=tunnel ? position : toBody(position);
                    const auto field=query(local,t);
                    if (!field.valid) return {};
                    if (tunnel) return field.incoming*options.particleSpeed;
                    const auto pointVelocity=frame.velocity+(frame.rates^(local-frame.cg));
                    return QVRotate(frame.bodyToWorld,pointVelocity+field.incoming*options.particleSpeed);
                };
                const unsigned substeps=std::min(12u,static_cast<unsigned>(std::ceil(delta/.025)));
                const double dt=delta/substeps;
                for (auto& particle:s.particles)
                {
                    for (unsigned j=0;j<substeps;++j)
                    {
                        const double t=s.lastTime+j*dt;
                        const auto a=particleVelocity(particle.point,t);
                        const auto b=a ? particleVelocity(particle.point+*a*(.5*dt),t+.5*dt) : std::nullopt;
                        if (!a||!b) { particle.age=options.lifetime; break; }
                        particle.point=midpoint(particle.point,*a,*b,dt,false);
                    }
                    particle.age+=delta;
                }
                for (unsigned i=0;i<births;++i)
                {
                    const auto point=s.seeds[s.cursor++%s.seeds.size()];
                    s.particles.push_back({tunnel?point:toWorld(point),0});
                }
            }
            else if (s.particles.empty())
                for (unsigned i=0;i<std::min<unsigned>(count,unsigned(s.seeds.size()));++i)
                    s.particles.push_back({tunnel?s.seeds[i]:toWorld(s.seeds[i]),0});
            s.particles.erase(std::remove_if(s.particles.begin(),s.particles.end(),[&](const Particle& p) {
                return p.age>=options.lifetime || !region(tunnel?p.point:toBody(p.point));
            }),s.particles.end());
            for (const auto& p:s.particles) append(s.points,tunnel?p.point:toBody(p.point),cyan,alpha*(1-p.age/options.lifetime));
        }
        else s.particles.clear();

        double forceScale=ref.length/100000.*options.arrowScale;
        if (options.automaticScale)
        {
            double maximum=100;
            for (const auto& p:frame.panels)
                maximum=std::max({maximum,p.lift.Magnitude(),p.drag.Magnitude()});
            forceScale=ref.length*.16*options.arrowScale/maximum;
        }
        for (const auto& p:frame.panels)
        {
            if (!finite(p.position) || !region(p.position)) continue;
            const auto tint=panelColour(options.colour,p);
            const bool selected=int(p.id)==_selected;
            if (selected || (options.layers&Panels))
                for (unsigned j=0;j<4;++j)
                    segment(s.lines,p.corners[j],p.corners[(j+1)%4],selected ? yellow : p.moving ? violet : tint,alpha);
            if (tunnel && (selected || (options.layers&Normals)) && p.group<4)
            {
                const auto leading=(p.corners[2]+p.corners[3])*.5;
                const auto trailing=(p.corners[0]+p.corners[1])*.5;
                const auto quarter=leading*.75+trailing*.25;
                segment(s.lines,trailing,leading,cyan,alpha);
                const auto chord=p.chord*(leading-trailing).Magnitude();
                segment(s.lines,quarter-chord*.75,quarter+chord*.25,yellow,alpha);
            }
            if (options.layers&Normals)
            {
                arrow(s.lines,p.position,p.normal*(ref.length*.025),cyan,alpha);
                arrow(s.lines,p.position,p.chord*(ref.length*.025),yellow,alpha);
            }
            if (options.layers&LocalVectors)
                arrow(s.lines,p.position,bounded(-p.relative*(ref.length/620),ref.length*.22),tint,alpha);
            if (options.layers&Wake)
            {
                arrow(s.lines,p.position,bounded(p.downwash*(ref.length/70),ref.length*.2),violet,alpha);
                arrow(s.lines,p.position,bounded(p.slipstream*(ref.length/70),ref.length*.2),yellow,alpha);
            }
            if (!options.aggregate)
            {
                if (options.layers&Lift) arrow(s.lines,p.position,bounded(p.lift*forceScale,ref.length*.38),green,alpha);
                if (options.layers&Drag) arrow(s.lines,p.position,bounded(p.drag*forceScale,ref.length*.38),orange,alpha);
                if (options.layers&ProfileDrag) arrow(s.lines,p.position,bounded(p.profileDrag*forceScale,ref.length*.38),yellow,alpha);
                if (options.layers&Side) arrow(s.lines,p.position,bounded(Vector3D(p.lift.x+p.drag.x,0,0)*forceScale,ref.length*.38),pink,alpha);
                if (options.layers&Resultant) arrow(s.lines,p.position,bounded((p.lift+p.drag)*forceScale,ref.length*.38),cyan,alpha);
                if (options.layers&Moments)
                {
                    auto m=(p.armMoment+p.intrinsic)*(forceScale/(ref.length*.25));
                    if (!(options.momentAxes&1)) m.x=0;
                    if (!(options.momentAxes&2)) m.y=0;
                    if (!(options.momentAxes&4)) m.z=0;
                    arrow(s.lines,p.position,bounded(m,ref.length*.25),violet,alpha);
                }
            }
        }
        const bool resolvedNozzles=std::any_of(frame.loads.begin(),frame.loads.end(),[](const Load& g){return g.resolvedNozzle;});
        const double totalScale=options.automaticScale ? ref.length*.17*options.arrowScale/
            std::max(200.,frame.totalForce.Magnitude()) : forceScale;
        Vector3D nozzleForce,nozzleMoment;
        for (const auto& load:frame.loads)
        {
            const auto group=static_cast<ForceGroup>(load.group);
            if (load.resolvedNozzle)
            {
                nozzleForce+=load.force;
                nozzleMoment+=load.moment;
            }
            if ((options.layers&Thrust) && (group==ForceGroup::LeftEngine || group==ForceGroup::RightEngine) &&
                (!resolvedNozzles || load.resolvedNozzle))
                arrow(s.lines,load.position,bounded(load.force*totalScale,ref.length*.42),yellow,alpha);
            if ((options.layers&Gravity) && group==ForceGroup::Gravity)
                arrow(s.lines,frame.cg,bounded(load.force*totalScale,ref.length*.42),gray,alpha);
        }
        if (resolvedNozzles && (options.layers&(NozzleResultant|NozzleComponents|NozzleMoments)) &&
            nozzleForce.Magnitude()>1.)
        {
            const auto scale=options.automaticScale
                ? ref.length*.28*options.arrowScale/std::max(200.,nozzleForce.Magnitude()) : forceScale;
            if (options.layers&NozzleResultant)
            {
                const auto point=frame.cg+(nozzleForce^nozzleMoment)/(nozzleForce*nozzleForce);
                const auto extension=nozzleForce.Unit()*ref.length*.3;
                segment(s.lines,point-extension,point+extension,yellow,alpha*.45);
                arrow(s.lines,point,bounded(nozzleForce*scale,ref.length*.45),yellow,alpha);
            }
            if (options.layers&NozzleComponents)
            {
                arrow(s.lines,frame.cg,bounded(Vector3D(0,0,nozzleForce.z)*scale,ref.length*.4),cyan,alpha);
                arrow(s.lines,frame.cg,bounded(Vector3D(0,nozzleForce.y,0)*scale,ref.length*.4),green,alpha);
            }
            if (options.layers&NozzleMoments)
            {
                const double mscale=scale/(ref.length*.25);
                const Vector3D axes[]{Vector3D(nozzleMoment.x,0,0),Vector3D(0,nozzleMoment.y,0),Vector3D(0,0,nozzleMoment.z)};
                for (unsigned i=0;i<3;++i)
                    if (options.momentAxes&(1u<<i))
                        arrow(s.lines,frame.cg,bounded(axes[i]*mscale,ref.length*.25),violet,alpha);
            }
        }
        if ((options.layers&ReactionThrust) && frame.hasReactionLoads)
        {
            double peak=0;
            for (const auto& jet:frame.reactionLoads) peak=std::max(peak,jet.force.Magnitude());
            const double scale=options.automaticScale ? ref.length*.22*options.arrowScale/std::max(100.,peak) : forceScale;
            for (const auto& jet:frame.reactionLoads)
                arrow(s.lines,jet.position,bounded(jet.force*scale,ref.length*.38),orange,alpha);
        }
        if (options.aggregate)
        {
            struct Sum { Vector3D lift,drag,profileDrag,arm,centre; unsigned n=0; };
            std::array<Sum,5> groups{};
            for (const auto& p:frame.panels)
                if (p.group>=0 && p.group<int(groups.size()))
                {
                    auto& g=groups[std::size_t(p.group)];
                    g.lift+=p.lift; g.drag+=p.drag; g.profileDrag+=p.profileDrag; g.arm+=p.armMoment+p.intrinsic; g.centre+=p.position; ++g.n;
                }
            for (const auto& g:groups)
                if (g.n)
                {
                    const auto centre=g.centre/double(g.n);
                    if (options.layers&Lift) arrow(s.lines,centre,bounded(g.lift*totalScale,ref.length*.42),green,alpha);
                    if (options.layers&Drag) arrow(s.lines,centre,bounded(g.drag*totalScale,ref.length*.42),orange,alpha);
                    if (options.layers&ProfileDrag) arrow(s.lines,centre,bounded(g.profileDrag*totalScale,ref.length*.42),yellow,alpha);
                    if (options.layers&Side) arrow(s.lines,centre,bounded(Vector3D(g.lift.x+g.drag.x,0,0)*totalScale,ref.length*.42),pink,alpha);
                    if (options.layers&Resultant) arrow(s.lines,centre,bounded((g.lift+g.drag)*totalScale,ref.length*.42),cyan,alpha);
                    if (options.layers&Moments) arrow(s.lines,centre,bounded(g.arm*totalScale/ref.length,ref.length*.42),violet,alpha);
                }
        }
        if (options.layers&AeroTotal)
        {
            const auto scale=options.automaticScale ? ref.length*.17*options.arrowScale/
                std::max(200.,frame.aerodynamicForce.Magnitude()) : forceScale;
            arrow(s.lines,frame.cg,bounded(frame.aerodynamicForce*scale,ref.length*.42),cyan,alpha);
        }
        if (options.layers&Total) arrow(s.lines,frame.cg,bounded(frame.totalForce*totalScale,ref.length*.42),pink,alpha);
        if (options.layers&Axes)
        {
            const auto length=ref.length*.14;
            arrow(s.lines,frame.cg,{length,0,0},orange,alpha);
            arrow(s.lines,frame.cg,{0,length,0},green,alpha);
            arrow(s.lines,frame.cg,{0,0,-length},cyan,alpha);
            append(s.points,frame.cg,yellow,1);
        }
        if (tunnel && options.grid)
            for (int i=-8;i<=8;++i)
            {
                const auto span=ref.length*.7;
                const auto n=span*i/8, y=-ref.length*.09;
                segment(s.lines,{n,y,-span},{n,y,span},gray,.26);
                segment(s.lines,{-span,y,n},{span,y,n},gray,.26);
            }
        _stats.particles=static_cast<unsigned>(s.particles.size());
        _stats.vertices=static_cast<unsigned>(s.lines.size()+s.points.size());
        _stats.integrationMs=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
        if (_stats.integrationMs>7.5 && s.budgetPenalty<requested)
        {
            ++s.budgetPenalty;
            s.underBudget=0;
        }
        else if (_stats.integrationMs<2.5 && s.budgetPenalty && ++s.underBudget>=30)
        {
            --s.budgetPenalty;
            s.underBudget=0;
        }
        else if (_stats.integrationMs>=2.5) s.underBudget=0;
        s.lastTime=seconds;
        _dirty=false;
    }

    auto& pipeline=OpenGLPipeline::Get(renderer.camID);
    pipeline.GetModel().Push();
    if (!tunnel) alignLive(pipeline,frame);
    s.renderLines(renderer,pipeline,options.lineWidth,update);
    pipeline.GetModel().Pop();
}

// Project actual corners with the last presented matrix. Normalised window
// coordinates keep the hit test invariant under device pixel scaling.
int Display::pick(const Frame& frame,double u,double v) const
{
    int hit=-1;
    double depth=2;
    for (int index=0;index<int(frame.panels.size());++index)
    {
        const auto& p=frame.panels[index];
        Vector3D t[4];
        bool visible=true;
        for (int i=0;i<4;++i)
        {
            auto c=p.corners[i];
            auto h=_clip*Vector4D(c.x,c.y,c.z,1);
            if (!(h.w>0)) { visible=false; break; }
            t[i]={.5+.5*h.x/h.w,.5-.5*h.y/h.w,h.z/h.w};
        }
        if (!visible) continue;
        for (int j=1;j<=2;++j)
        {
            auto a=t[j]-t[0], b=t[j+1]-t[0];
            double det=a.x*b.y-a.y*b.x;
            if (std::abs(det)<1.e-14) continue;
            double x=u-t[0].x,y=v-t[0].y;
            double s=(x*b.y-y*b.x)/det,r=(a.x*y-a.y*x)/det;
            double z=t[0].z+s*a.z+r*b.z;
            if (s>=0 && r>=0 && s+r<=1 && z>=-1 && z<=1 && z<depth)
            { depth=z; hit=index; }
        }
    }
    return hit;
}

void Display::preview(Renderer& renderer,const Frame& frame,Aircraft type,const AircraftExteriorPose& pose,
                      const Options& options,int width,int height)
{
    auto* gl=QOpenGLContext::currentContext()->functions();
    gl->glViewport(0,0,width,height);
    gl->glClearColor(.038f,.062f,.087f,1);
    gl->glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
    auto& pipeline=OpenGLPipeline::Get(0);
    pipeline.Push();
    pipeline.GetModel().LoadIdentity();
    pipeline.GetView().LoadIdentity();
    pipeline.GetProjection().LoadIdentity();
    pipeline.setViewZoom(1);
    const auto ref=references(type);
    const double pitch=DegreesToRadians(_pitch),yaw=DegreesToRadians(_yaw);
    const auto dist=ref.length*1.72/_zoom;
    const Vector3D offset(std::sin(yaw)*std::cos(pitch),std::sin(pitch),-std::cos(yaw)*std::cos(pitch));
    const auto target=frame.cg+_pan*ref.length;
    pipeline.GetView().LookAt(target+offset*dist,target);
    const double aspect=double(width)/std::max(1,height);
    const double half=dist*std::tan(DegreesToRadians(20.));
    if (options.orthographic)
        pipeline.GetProjection().SetOrthographic(-half*aspect,half*aspect,half,-half,.1,ref.length*20);
    else pipeline.GetProjection().SetPerspective(40.,aspect,.1,ref.length*20);
    _clip=pipeline.GetMVP();
    renderer.camID=0;
    auto& s=*_state;
    if (s.meshType!=type)
    {
        if (s.mesh) s.mesh->release();
        s.mesh=std::make_unique<TrackerAircraftExterior>(exteriorType(type));
        s.meshType=type;
    }
    s.mesh->prepare(ref.length*.5*height*pipeline.GetProjection().Top().m22/dist);
    if (s.mesh->hasModel() && !s.meshReady)
        s.meshReady=s.meshShader.addShaderFromSourceCode(QOpenGLShader::Vertex,R"(
            attribute vec3 vertexIn,normalIn,objDiffuseIn; attribute vec2 textureIn;
            varying vec3 tint,normal; varying vec2 uv;
            uniform mat4 modelViewProjectionMatrix; uniform mat3 normalMatrix;
            uniform int useObjMaterial;
            void main(){ tint=useObjMaterial==1?objDiffuseIn:vec3(.65,.68,.70);
                uv=textureIn; normal=normalMatrix*normalIn;
                gl_Position=modelViewProjectionMatrix*vec4(vertexIn,1.); })") &&
            s.meshShader.addShaderFromSourceCode(QOpenGLShader::Fragment,R"(
            uniform sampler2D texUnit; uniform int useTex;
            uniform float coverage;
            varying vec3 tint,normal; varying vec2 uv;
            void main(){
                // Screen-door transparency retains nearest-fragment depth at
                // covered samples independent of object submission order.
                vec2 cell=mod(floor(gl_FragCoord.xy),4.);
                float rank=mod(5.*cell.x+3.*cell.y,16.);
                if (coverage<1. && rank+.5>16.*coverage) discard;
                vec3 c=useTex==1?texture2D(texUnit,uv).rgb:tint;
                float light=.37+.63*max(0.,dot(normalize(normal),normalize(vec3(.4,.85,.45))));
                gl_FragColor=vec4(c*light,1.); })") && s.meshShader.link();
    if (s.meshReady && options.meshMode!=3)
    {
        renderer.useProgram(s.meshShader);
        s.meshShader.setUniformValue("texUnit",0);
        pipeline.bindMatrices(s.meshShader);
        s.meshShader.setUniformValue("coverage",options.meshMode==1?float(options.meshOpacity):1.f);
        GLint polygon[2]{};
        if (options.meshMode==2)
        {
            gl->glGetIntegerv(GL_POLYGON_MODE,polygon);
            glPolygonMode(GL_FRONT_AND_BACK,GL_LINE);
        }
        s.mesh->render(renderer,pose);
        if (options.meshMode==2) glPolygonMode(GL_FRONT_AND_BACK,polygon[0]);
        renderer.releaseProgram();
    }
    const bool depth=gl->glIsEnabled(GL_DEPTH_TEST);
    if (options.meshMode==4) gl->glDisable(GL_DEPTH_TEST);
    draw(renderer,frame,type,options,true);
    if (depth) gl->glEnable(GL_DEPTH_TEST);
    pipeline.Pop();
}
}
