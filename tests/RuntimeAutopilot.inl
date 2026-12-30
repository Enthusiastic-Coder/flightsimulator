// Runs within the existing runtime smoke timer, using the actual simulator window.
const auto airport=recordings.contains("--heathrow") ? Airport::EGLL : Airport::LXGB;
const auto key=[&](Qt::Key k) {
    QKeyEvent down(QEvent::KeyPress,k,Qt::NoModifier),up(QEvent::KeyRelease,k,Qt::NoModifier);
    QApplication::sendEvent(&sim,&down);
    QApplication::sendEvent(&sim,&up);
};
if (phase==0)
{
    aircraft=recordings.contains("--ap-a380") ? 1 : 0;
    sim.setRunning(false);
    report("airport",sim.switchAirport(airport));
    const auto profile=aircraft ? MouseJoystickProfile::A380 : MouseJoystickProfile::A320;
    for (int i=0;i<5 && sim.activeMouseJoystickProfile()!=profile;++i) key(Qt::Key_F);
    body=sim._WorldSystem.focusedRigidBody();
    report("selection",body && sim.activeMouseJoystickProfile()==profile);
    if (!passed) { next(14); return; }
    sim._ilsRunway=airport==Airport::LXGB ? IlsRunway::R09 : IlsRunway::R09R;
    sim.resetApproach(*body);
    next(100);
    return;
}
if (!sim._approachResets.empty()) return;
if (age>20000) { report("phase_timeout",false); next(14); return; }
auto* jet=dynamic_cast<TrackerAirbusRigidBody*>(body);
if (!jet) { report("airbus",false); next(14); return; }
auto& f11=sim.aerodynamicWindow();
auto* engage=f11.findChild<QPushButton*>("airbusApEngage");
auto* disconnectButton=f11.findChild<QPushButton*>("airbusApDisconnect");
const auto camera=[&](bool cockpit){
    sim._WorldSystem.selectCamera(cockpit ? WorldSystem::CameraMode::Cockpit : WorldSystem::CameraMode::Chase);
    sim.refreshActiveCamera(true);
};
if (phase==100)
{
    camera(true);
    jet->setUsingMouse(false);
    auto settings=jet->flightControlSettings();
    settings.law=AirbusFBW::Law::Direct;
    jet->setFlightControlSettings(settings);
    f11.showAndActivate();
    for (auto* tabs:f11.findChildren<QTabWidget*>())
        for (int i=0;i<tabs->count();++i)
            if (tabs->tabText(i)=="Flight Controls") tabs->setCurrentIndex(i);
    next(101);
}
else if (phase==101 && age>650)
{
    if (!engage || !disconnectButton) { report("F11_controls",false); next(14); return; }
    engage->click();
    report("direct_rejection",jet->autopilot().mode==AirbusAP::Mode::Inhibited);
    auto settings=jet->flightControlSettings();
    settings.law=AirbusFBW::Law::Normal;
    settings.automaticTrim=true;
    jet->setFlightControlSettings(settings);
    if (recordings.contains("--guidance-benchmark"))
    {
        f11.hide();
        variant=0;
        next(130);
        return;
    }
    sim.setRunning(true);
    next(116);
}
else if (phase==130)
{
    sim.setRunning(false);
    sim.resetApproach(*body);
    next(131);
}
else if (phase==131)
{
    sim.setRunning(true);
    next(132);
}
else if (phase==132 && age>=1100)
{
    if (variant%5) jet->requestAutopilot();
    next(133);
}
else if (phase==133 && age>=1400)
{
    if (variant%5==2 || variant%5==4)
        jet->selectGuidance(AirbusAP::Lateral::Heading,AirbusAP::bearing(jet->autopilot().path.nav.heading+5));
    if (variant%5>=3) jet->selectGuidance(AirbusAP::Vertical::Altitude);
    next(134);
}
else if (phase==134 && age>=600)
{
    sim.performanceCapture().startCapture();
    next(135);
}
else if (phase==135 && age>=3000)
{
    sim.performanceCapture().drainCapture();
    next(136);
}
else if (phase==136 && (!sim.performanceCapture().captureGpuPending() || age>1800))
{
    const char* modes[]={"Manual","Stage1","Lateral","Vertical","Combined"};
    const auto& ap=jet->autopilot();
    const bool selected=ap.active()==bool(variant%5) &&
        (ap.path.lateral==AirbusAP::Lateral::Heading)==(variant%5==2 || variant%5==4) &&
        (ap.path.vertical==AirbusAP::Vertical::Altitude)==(variant%5>=3);
    QString error;
    const auto frames=sim.performanceCapture().takeCapture();
    const auto path=output.filePath(QString("Matched_%1_%2.csv").arg(modes[variant%5]).arg(variant/5));
    const bool saved=FramePerformance::saveCapture(frames,path,error);
    report(modes[variant%5],saved && frames.size()>5 && selected);
    next(++variant<15 ? 130 : 14);
}
else if (phase==116 && age>1400)
{
    jet->requestAutopilot();
    next(117);
}
else if (phase==117 && age>600)
{
    report("active_before_approach_reset",jet->autopilot().active());
    sim.setRunning(false);
    QFocusEvent loseFocus(QEvent::FocusOut);
    QApplication::sendEvent(&sim,&loseFocus);
    report("focus_preserves_ap",jet->autopilot().active());
    if (recordings.contains("--guidance-cycle"))
    {
        sim.handleSimulatorAction(EnvironmentControls::Action::ResetPosition);
        report("reset_position",!jet->autopilot().requested());
        sim.resetApproach(*body);
        next(119);
        return;
    }
    sim.resetApproach(*body);
    next(118);
}
else if (phase==119 && age>450)
{
    sim.setRunning(true);
    next(120);
}
else if (phase==120 && age>1200)
{
    jet->requestAutopilot();
    next(121);
}
else if (phase==121 && age>650)
{
    const bool active=jet->autopilot().active();
    sim.setRunning(false);
    key(Qt::Key_F);
    report("switch_aircraft",active && !jet->autopilot().requested() && sim._WorldSystem.focusedRigidBody()!=body);
    for (int i=0;i<5 && sim._WorldSystem.focusedRigidBody()!=body;++i) key(Qt::Key_F);
    if (sim._WorldSystem.focusedRigidBody()!=body) {report("restore_aircraft",false);next(14);return;}
    sim.setRunning(true);
    next(122);
}
else if (phase==122 && age>750)
{
    jet->requestAutopilot();
    next(123);
}
else if (phase==123 && age>600)
{
    const bool active=jet->autopilot().active();
    sim.setRunning(false);
    f11.hide();
    const bool changed=sim.switchAirport(airport==Airport::LXGB ? Airport::EGLL : Airport::LXGB);
    body=nullptr; // old scene released
    const auto profile=aircraft ? MouseJoystickProfile::A380 : MouseJoystickProfile::A320;
    for (int i=0;i<5 && sim.activeMouseJoystickProfile()!=profile;++i) key(Qt::Key_F);
    auto* replacement=dynamic_cast<TrackerAirbusRigidBody*>(sim._WorldSystem.focusedRigidBody());
    report("switch_airport",active && changed && replacement && !replacement->autopilot().requested());
    next(14);
}
else if (phase==118 && age>400)
{
    report("approach_trim_clears_ap",!jet->autopilot().requested());
    body->startRecording();
    sim.setRunning(true);
    variant=0;
    next(102);
}
else if (phase==102 && age>650)
{
    sim.performanceCapture().startCapture();
    next(103);
}
else if (phase==103 && age>2400)
{
    sim.performanceCapture().drainCapture();
    next(104);
}
else if (phase==104 && (!sim.performanceCapture().captureGpuPending() || age>1800))
{
    const char* tags[]={"Manual","Capture","PausedChase","MovingCockpit"};
    const auto frames=sim.performanceCapture().takeCapture();
    QString error;
    report(tags[variant],frames.size()>5 && FramePerformance::saveCapture(frames,
           output.filePath(QString("Frames_%1.csv").arg(tags[variant])),error));
    if (variant==0)
    {
        engage->click();
        variant=1;
        next(111);
    }
    else if (variant==1)
    {
        report("capture",jet->autopilot().active());
        sim.setRunning(false);
        report("F11",f11.grab().save(output.filePath("F11.png")));
        report("PFD",shot("_PFD"));
        sim._instrumentOverlays[0].toggle();
        next(105);
    }
    else if (variant==2)
    {
        camera(true);
        body->setPlaybackPaused(false);
        variant=3;
        next(102);
    }
    else
    {
        report("replay_AP_unavailable",!jet->autopilot().requested() && shot("_Replay"));
        sim.toggleMemoryReplay();
        report("replay_exit",body->getState()==JSONRigidBody::STATE::NORMAL && !jet->autopilot().requested());
        sim.toggleMemoryReplay();
        report("replay_return",body->getState()==JSONRigidBody::STATE::PLAYBACK && !jet->autopilot().requested());
        QSettings settings(QStringLiteral("FlightSimulator"),QStringLiteral("ReplayVideo"));
        for (const auto& k:settings.allKeys()) videoPreferences.insert(k,settings.value(k));
        savedVideoPreferences=true;
        variant=0;
        next(12);
    }
}
else if (phase>=111 && phase<=115 && age>600)
{
    using L=AirbusAP::Lateral;
    using V=AirbusAP::Vertical;
    const auto& g=jet->autopilot().path;
    auto press=[&](const char* id) {
        auto* button=f11.findChild<QPushButton*>(id);
        if (!button || !button->isEnabled()) report(id,false);
        else button->click();
    };
    auto target=[&](const char* id,double value){
        if (auto* spin=f11.findChild<QDoubleSpinBox*>(id)) spin->setValue(value);
        else report(id,false);
    };
    if (phase==111)
    {
        target("apHeading",AirbusAP::bearing(g.nav.heading+6));
        press("apHdgSelect");
        press("apAltHold");
    }
    if (phase==112)
    {
        report("heading_altitude",g.lateral==L::Heading && g.vertical==V::Altitude && shot("_Heading"));
        target("apTrack",AirbusAP::bearing(g.nav.track-4));
        press("apTrkSelect");
    }
    if (phase==113)
    {
        report("track_altitude",g.lateral==L::Track && g.vertical==V::Altitude);
        target("apSpeed",-600);
        press("apVsSelect");
    }
    if (phase==114)
    {
        report("track_speed",g.lateral==L::Track && g.vertical==V::Speed && !g.armed);
        target("apAltitude",(g.nav.altitude-22)/.3048);
        press("apArm");
    }
    if (phase==115)
    {
        if (g.vertical!=V::Capture && age<3500) return;
        report("track_capture",g.lateral==L::Track && g.vertical==V::Capture);
        next(102);
        return;
    }
    next(phase+1);
}
else if (phase==105 && age>400)
{
    report("enlarged",shot("_Enlarged"));
    report("paused_capture",jet->autopilot().active());
    sim.setRunning(true);
    sim._instrumentOverlays[0].toggle();
    disconnectButton->click();
    report("disconnect",!jet->autopilot().requested());
    engage->click();
    next(106);
}
else if (phase==106 && age>450)
{
    const bool active=jet->autopilot().active();
    key(Qt::Key_Backspace);
    report("keyboard",active && !jet->autopilot().requested());
    // Keyboard disconnect precedes the next F11 widget refresh.
    next(108);
}
else if (phase==108 && age>300 && engage->isEnabled())
{
    engage->click();
    next(109);
}
else if (phase==109 && age>500)
{
    const bool active=jet->autopilot().active();
    sim.setRunning(false);
    body->setUsingMouse(true);
    sim._mouseFlightInput.suppressed=false;
    sim._mouseFlightInput.normalised.roll=.8;
    sim._mouseFlightInput.processed.roll=.4;
    sim._WorldSystem.onAsyncKeyPress(&sim,1./60.);
    advanceIsolatedFlightStep(*body,1./60.);
    report("processed_mouse_takeover",active && jet->autopilot().overrideByPilot && !jet->autopilot().requested());
    sim._mouseFlightInput={};
    body->setUsingMouse(false);
    jet->setFlightControlPilot({});
    sim.setRunning(true);
    next(110);
}
else if (phase==110 && age>600 && engage->isEnabled())
{
    engage->click();
    next(107);
}
else if (phase==107 && age>450)
{
    const bool active=jet->autopilot().active();
    auto settings=jet->flightControlSettings();
    settings.law=AirbusFBW::Law::Direct;
    jet->setFlightControlSettings(settings);
    report("law_change",active && !jet->autopilot().requested());
    f11.hide();
    body->setState(JSONRigidBody::STATE::NORMAL);
    QString error;
    const auto path=output.filePath("Live.bin");
    const bool saved=ReplayLibrary::save(*body,path,airport==Airport::EGLL?"EGLL":"LXGB",{},&error);
    report("save",saved);
    if (!saved || !sim.loadReplayEntry(ReplayLibrary::inspect(path)).isEmpty())
    { report("reopen",false); next(14); return; }
    body=sim._WorldSystem.focusedRigidBody();
    sim.seekPlayback(*body,2.);
    sim.seekPlayback(*body,1.);
    auto* played=dynamic_cast<TrackerAirbusRigidBody*>(body);
    if (played) played->requestAutopilot();
    const bool isolated=played && !played->autopilot().requested() && body->getState()==JSONRigidBody::STATE::PLAYBACK;
    report("seek_isolation",isolated);
    replay<<"native,"<<names[aircraft]<<",,,"<<(isolated?"PASS":"FAIL")<<'\n';
    camera(false);
    body->setPlaybackPaused(true);
    sim.setRunning(true);
    variant=2;
    next(102);
}
