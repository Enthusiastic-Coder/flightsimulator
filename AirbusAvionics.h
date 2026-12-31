#pragma once
#include "TrackerAirbusRigidBody.h"
#include "PfdRenderer.h"

namespace AirbusFCU {
using Jet=TrackerAirbusRigidBody;
using L=AirbusAP::Lateral;
using V=AirbusAP::Vertical;
enum Item { Law, Trim, Units, SpeedValue, Direction, BearingValue, Alt, HeightValue,
    Climb, RateValue, AP, AT, FD, Att, Current, SpeedSet, Hold, Select, AltHold,
    Arm, Zero, VsSet, VsNow, Energy, Count };

inline std::optional<Field> field(int id,const Targets& t) {
    switch(id) {
    case SpeedValue:return t.speed();
    case BearingValue:return t.bearing();
    case HeightValue:return Altitude;
    case RateValue:return VS;
    default:return {};
    }
}

inline void press(Jet& j,int id) {
    if (j.getState()==JSONRigidBody::STATE::PLAYBACK) return;
    auto& t=j.fcu.targets;
    auto settings=j.flightControlSettings();
    const auto speed=[&]{ j.selectAutothrust(t.mach,t.value[t.speed()]/(t.mach?1000.:1.)); };
    const auto& g=j.cue().path;
    switch(id) {
    case Law:
        settings.law=settings.law==AirbusFBW::Law::Direct ? AirbusFBW::Law::Normal : AirbusFBW::Law::Direct;
        j.setFlightControlSettings(settings); break;
    case Trim: settings.automaticTrim=!settings.automaticTrim; j.setFlightControlSettings(settings); break;
    case AP: if (j.autopilot().requested()) j.disconnectAutopilot("FCU disconnect"); else j.requestAutopilot(); break;
    case AT: if (j.autothrust().requested()) j.disconnectAutothrust(); else speed(); break;
    case FD: j.setDirector(!j.fcu.fd); break;
    case Units: t.mach=!t.mach; break;
    case Direction: t.track=!t.track; break;
    case Current:
        if (j.autothrust().active()) j.selectAutothrust(t.mach);
        else if (j.thrustSample().valid) t.set(t.speed(),std::round(t.mach?1000*j.thrustSample().mach:j.thrustSample().cas));
        break;
    case SpeedSet: if (j.autothrust().active()) speed(); break;
    case Energy: j.thrustOptions.coordinate=!j.thrustOptions.coordinate; break;
    case Zero:t.value[VS]=0;break;
    case Att:j.selectGuidance(L::Attitude); j.selectGuidance(V::Attitude); break;
    case Hold:j.selectGuidance(t.track?L::TrackHold:L::HeadingHold);break;
    case Select:j.selectGuidance(t.track?L::Track:L::Heading,t.value[t.bearing()]);break;
    case AltHold:j.selectGuidance(V::Altitude);break;
    case Arm:
        if (g.armed || g.vertical==V::Capture) j.selectGuidance(V::Speed,g.nav.climb);
        else j.selectGuidance(V::Speed,t.value[VS]*.3048/60,t.value[Altitude]*.3048);
        break;
    case VsSet:j.selectGuidance(V::Speed,t.value[VS]*.3048/60);break;
    case VsNow:j.selectGuidance(V::Speed,g.nav.climb);break;
    }
}

inline QString warning(QString reason) {
    if (reason.contains("Mach")) return "MACH RNG";
    if (reason.contains("pressure")) return "LOW Q";
    if (reason.contains("Envelope")) return "PROTECT";
    if (reason.contains("Normal")) return "LAW";
    if (reason.contains("Pilot")) return "PILOT";
    if (reason.contains("clearance")) return "LOW AGL";
    if (reason.contains("disconnect")) return "DISC";
    return "INVALID";
}

inline void presentState(PfdParameters& p,bool replay,const Panel& panel,const AirbusAP::Diagnostic& ap,
                         const AirbusAT::Diagnostic& at,const AirbusFBW::State& s) {
    p.flightDirector={};
    auto& m=p.modes;
    m={};
    p.thrustTargetKnots=0;
    if (replay) {
        m[0]="A/THR N/A"; m[1]="REPLAY"; m[2]="FD N/A"; m[3]="AP N/A"; return;
    }
    const auto& t=panel.targets;
    const auto& cue=ap.requested() ? ap : panel.director.diagnostics();
    const auto& g=cue.path;
    const bool fd=panel.fd && cue.active() && s.valid;
    const bool valid=fd || ap.active();
    m[0]=at.active()?at.label():at.requested()?"WAIT":at.mode==AirbusAT::Mode::Disconnected?"AT DISC":"MAN";
    m[3]=ap.active()?"AP":ap.requested()?"AP REQ":ap.mode==AirbusAP::Mode::Inhibited?"AP INH":
        QString(ap.reason)=="Off"?"AP OFF":"AP DISC";
    m[4]=fd?"FD":!panel.fd?"FD OFF":cue.requested() && !cue.active()?"FD REQ":"FD INH";
    if (at.active()) {
        p.thrustTargetKnots=qRound(at.target);
        m[5]=QString::number(at.selected,'f',at.mode==AirbusAT::Mode::Mach?3:0);
        m[10]=QString(at.limit()).trimmed();
        if (at.constrained) m[5]+=">"+QString::number(qRound(at.target));
        if (at.energy && (at.high || at.low)) m[10]+=at.high?" MAX":" IDLE";
    } else if (at.mode==AirbusAT::Mode::Disconnected) m[10]=warning(at.reason);
    if (valid) {
        m[1]=g.vertical==V::Speed?"V/S":g.verticalLabel();
        m[2]=g.lateralLabel();
        if (g.armed) m[8]="ALT ARM";
        if (g.energyLimited) m[11]="V/S LIM";
        else if (*g.verticalReason) m[11]="ALT INH";
        else if (g.verticalLimit) m[11]="V LIM";
        if (*g.lateralReason) m[12]="TRK INH";
        else if (g.lateralLimit) m[12]="LAT LIM";
        if (g.vertical==V::Speed) m[6]=QString::number(qRound(g.speed*60/.3048));
        if (g.vertical==V::Altitude || g.vertical==V::Capture) m[6]=QString::number(qRound(g.altitude/.3048));
        if (g.lateral!=L::Attitude) m[7]=QString::number(qRound(g.direction)%360)+" T";
        if (g.armed) m[13]=QString::number(qRound(g.altitude/.3048));
        if (g.energyLimited) m[6]+="/"+QString::number(qRound(g.speedReference*60/.3048));
    }
    if ((ap.mode==AirbusAP::Mode::Inhibited && !valid) || (panel.fd && !fd && !cue.requested())) m[13]=warning(ap.mode==AirbusAP::Mode::Inhibited?ap.reason:cue.reason);
    if (m[3]=="AP INH" && valid) m[3]="AP OFF";
    if (!valid || m[6].isEmpty()) m[6]="A "+QString::number(t.value[Altitude]);
    if (m[7].isEmpty()) m[7]=QString(t.track?"T ":"H ")+QString::number(t.value[t.bearing()])+" T";
    using N=PfdParameters::FlightControlNotice;
    m[9]=p.flightControlNotice==N::Direct?"DIR":"NORM";
    if (p.flightControlNotice==N::Margin) m[14]="SPD LIM";
    if (p.flightControlNotice==N::Unload) m[14]="LOW E";
    if (p.flightControlNotice==N::Alpha) m[14]="ALPHA";
    if (p.flightControlNotice==N::Overspeed) m[14]="OVSPD";
    if (p.flightControlNotice==N::Limited) m[14]="SURF";
    if (fd && s.valid) {
        if (!*g.lateralReason) p.flightDirector.bankCorrectionDegrees=std::clamp(cue.demand.bankTarget-s.bank,-20.,20.);
        // Four-second change of flight-path angle from incremental normal acceleration.
        const double angle=g.vertical==V::Attitude ? cue.reference.pitch-s.pitch :
            cue.demand.deltaNz*9.80665*4/std::max(38.,s.tas)/AirbusAP::radiansPerDegree;
        p.flightDirector.pitchCorrectionDegrees=std::clamp(angle,-6.,6.);
    }
}

inline void present(PfdParameters& p,const Jet& j) {
    presentState(p,j.getState()==JSONRigidBody::STATE::PLAYBACK,j.fcu,j.autopilot(),
                 j.autothrust(),j.flightControlMeasurements());
}
}
