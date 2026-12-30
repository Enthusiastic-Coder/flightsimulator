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
        next(102);
    }
    else if (variant==1)
    {
        report("capture",jet->autopilot().active());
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
        QSettings settings(QStringLiteral("FlightSimulator"),QStringLiteral("ReplayVideo"));
        for (const auto& k:settings.allKeys()) videoPreferences.insert(k,settings.value(k));
        savedVideoPreferences=true;
        variant=0;
        next(12);
    }
}
else if (phase==105 && age>400)
{
    report("enlarged",shot("_Enlarged"));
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
