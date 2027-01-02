// Runs within the existing runtime smoke timer, using the actual simulator window.
const bool atTest=recordings.contains("--with-autothrust");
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
    // An earlier replay can persist the playback flag in lastpos.json.
    // The test must explicitly leave playback before resetting the approach.
    if (body->getState()==JSONRigidBody::STATE::PLAYBACK)
    {
        if (body->getFlightRecorder().hasRecording()) sim.toggleMemoryReplay();
        else body->setState(JSONRigidBody::STATE::NORMAL);
    }
    report("live_before_reset",body->getState()==JSONRigidBody::STATE::NORMAL);
    if (!passed) { next(14); return; }
    sim.resetApproach(*body);
    next(100);
    return;
}
if (!sim._approachResets.empty()) return;
if (age>(phase==211?90000:(phase>=150 && phase<=154)?60000:20000)) { report("phase_timeout",false); next(14); return; }
auto* jet=dynamic_cast<TrackerAirbusRigidBody*>(body);
if (!jet) { report("airbus",false); next(14); return; }
auto& f11=sim.aerodynamicWindow();
auto* engage=f11.findChild<QPushButton*>("airbusApEngage");
auto* disconnectButton=f11.findChild<QPushButton*>("airbusApDisconnect");
const auto camera=[&](bool cockpit){
    sim._WorldSystem.selectCamera(cockpit ? WorldSystem::CameraMode::Cockpit : WorldSystem::CameraMode::Chase);
    sim.refreshActiveCamera(true);
};
auto atPress=[&](const char* id){
    auto* button=f11.findChild<QPushButton*>(id);
    if (!button || !button->isEnabled()) report(id,false);
    else button->click();
};
if (recordings.contains("--live-recovery"))
{
    auto recordKey=[&] {
        QKeyEvent down(QEvent::KeyPress,Qt::Key_R,Qt::ControlModifier);
        QKeyEvent up(QEvent::KeyRelease,Qt::Key_R,Qt::ControlModifier);
        QApplication::sendEvent(&sim,&down);
        QApplication::sendEvent(&sim,&up);
    };
    if (phase==100)
    {
        camera(true);
        auto settings=jet->flightControlSettings();
        settings.law=AirbusFBW::Law::Normal;
        settings.automaticTrim=true;
        settings.recovery=false;
        settings.handover=recordings.contains("--handover");
        settings.sustained=!settings.handover;
        jet->setFlightControlSettings(settings);
        if (recordings.contains("--study-reserve"))
        {
            jet->selectFeedback(ForceMeasurement::Feedback::LeafMean);
            auto* study=f11.findChild<QComboBox*>("recoveryStudy");
            if (study) study->activated(7);
            report("G8 reserve",jet->flightControlSettings().study==AirbusFBW::RecoveryStudy::TransferReserve);
        }
        // One isolated initial condition before the first integrated step.
        auto v=QVRotate(~body->getQGps(),body->velocity())*(settings.handover && recordings.contains("--ap-a380") ? .84 : .87);
        v.y=4.;
        body->setVelocity(QVRotate(body->getQGps(),v));
        body->setOrientation(body->getOrientation()*MathSupport<double>::MakeQ(7.,0.,0.));
        sim.setRunning(true);
        next(220);
    }
    else if (phase==220 && age>400)
    {
        const auto& diag=jet->flightControlDiagnostic();
        qInfo()<<"Energy test"<<diag.unload<<jet->flightControlMeasurements().cas<<jet->flightControlMeasurements().vls;
        if (diag.unload<=.001 && age<3000) return;
        report("energy active",diag.unload>.001 && shot("_Energy"));
        if (recordings.contains("--handover")) jet->selectAutothrust(false);
        recordKey();
        report("Ctrl R start",f11.isNativeRecording());
        f11.showAndActivate();
        for (auto* tabs:f11.findChildren<QTabWidget*>())
            for (int i=0;i<tabs->count();++i)
                if (tabs->tabText(i)=="Flight Controls") tabs->setCurrentIndex(i);
        next(221);
    }
    else if (phase==221 && age>650)
    {
        auto* box=f11.findChild<QCheckBox*>(recordings.contains("--handover") ? "handover4D" : "energyRecovery4C");
        for (auto* scroll:f11.findChildren<QScrollArea*>())
            if (box && scroll->isAncestorOf(box)) scroll->ensureWidgetVisible(box,10,300);
        report("energy F11",box && box->isChecked() && f11.grab().save(output.filePath("EnergyF11.png")));
        next(224);
    }
    else if (phase==224 && age>400)
    {
        const auto& diag=jet->flightControlDiagnostic();
        const auto& at=jet->autothrust();
        qInfo()<<"Recovery follow-up"<<age<<diag.unload<<diag.energyEligible<<at.extraMargin<<jet->flightControlMeasurements().cas;
        if (at.extraMargin>.01 && age<1100) shot("_Margin");
        if (diag.unload>.001 && age<22000) return;
        report("release",shot("_Release") && diag.unload<=.001 && diag.energyEligible);
        if (f11.isNativeRecording()) recordKey();
        report("Ctrl R stop",!f11.isRecording());
        f11.showRecordingLibrary();
        next(222);
    }
    else if (phase==222 && age>650)
    {
        report("library",f11.grab().save(output.filePath("Library.png")));
        f11.playLastReplay();
        next(223);
    }
    else if (phase==223 && age>600)
    {
        auto* playback=sim._WorldSystem.focusedRigidBody();
        report("library playback",playback && playback->getState()==JSONRigidBody::STATE::PLAYBACK);
        next(14);
    }
    return;
}
#include "RuntimeFCU.inl"
if (phase==100)
{
    camera(true);
    if (recordings.contains("--leaf")) {
        auto* mode=f11.findChild<QComboBox*>("airbusFeedback");
        if (mode) {
            mode->setCurrentIndex(4);
            mode->activated(4);
        }
        report("F4 selection",jet->feedbackMode()==ForceMeasurement::Feedback::LeafMean);
    }
    jet->setUsingMouse(false);
    auto settings=jet->flightControlSettings();
    settings.law=AirbusFBW::Law::Direct;
    if (recordings.contains("--fcu")) settings.automaticTrim=false;
    jet->setFlightControlSettings(settings);
    if (recordings.contains("--fcu")) { next(200);return; }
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
    if (recordings.contains("--energy-options"))
    {
        for (const char* id:{"atSmooth","atEnergy"})
        {
            auto* option=f11.findChild<QCheckBox*>(id);
            if (option && !option->isChecked()) option->click();
        }
        report("energy_options",jet->thrustOptions.coordinate && jet->thrustOptions.smooth);
    }
    if (recordings.contains("--stage3c"))
    {
        auto* box=f11.findChild<QCheckBox*>("atPredict");
        if (box && !box->isChecked()) box->click();
        report("prediction_option",jet->thrustOptions.robust);
    }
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
    if (recordings.contains("--fd-bench")) jet->setDirector(true);
    if (variant%5 && !(atTest && variant%5==3)) jet->requestAutopilot();
    next(133);
}
else if (phase==133 && age>=1400)
{
    if (atTest && variant%5>=3) jet->selectAutothrust(false);
    if (variant%5==2 || variant%5==4)
        jet->selectGuidance(AirbusAP::Lateral::Heading,AirbusAP::bearing(jet->autopilot().path.nav.heading+5));
    if (variant%5>=3 || (atTest && variant%5==2)) jet->selectGuidance(AirbusAP::Vertical::Altitude);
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
    QFile samples(output.filePath(QString("Strip_%1.csv").arg(variant)));
    if (samples.open(QIODevice::WriteOnly|QIODevice::Text)) {
        QTextStream io(&samples);
        io<<"snapshot_ns,fcu_ns,paint_ns,allocation\n";
        for (const auto& f:sim._fcuTimings) io<<f.snapshot<<','<<f.draw<<','<<f.repaint<<','<<int(f.allocated)<<'\n';
        sim._fcuTimings.clear();
    }
    if (variant==4 && recordings.contains("--fd-bench")) {
        // Matched CPU raster samples without swap, upload or changing scene.
        QImage image(1024,1024,QImage::Format_RGBA8888_Premultiplied);
        auto p=sim._pfdParameters;
        AirbusFCU::present(p,*jet);
        QFile timing(output.filePath("PfdRaster.csv"));
        if (timing.open(QIODevice::WriteOnly|QIODevice::Text)) {
            QTextStream log(&timing);
            log<<"iteration,mode,ns\n";
            for (int k=0;k<64;k++) for(int i=0;i<3;i++) {
                const int group=(i+k)%3;
                auto input=p;
                if (group<2) input.flightDirector={};
                if (!group) input.modes={};
                QElapsedTimer timer;
                timer.start();
                QPainter raster(&image);
                PfdRenderer::render(raster,QRectF(image.rect()),input);
                raster.end();
                const auto ns=timer.nsecsElapsed();
                if(k>=4) log<<k<<','<<group<<','<<ns<<'\n';
            }
        }
    }
    const char* modes[]={"Manual","Stage1","Lateral","Vertical","Combined"};
    const auto& ap=jet->autopilot();
    if (atTest) { modes[2]="Stage2"; modes[3]="Alone"; }
    const bool selected=ap.active()==(variant%5!=0 && !(atTest && variant%5==3)) &&
        (!atTest || jet->autothrust().active()==(variant%5>=3)) &&
        (ap.path.lateral==AirbusAP::Lateral::Heading)==(variant%5==2 || variant%5==4) &&
        (ap.path.vertical==AirbusAP::Vertical::Altitude)==(atTest ? variant%5==2 || variant%5==4 : variant%5>=3);
    QString error;
    const auto frames=sim.performanceCapture().takeCapture();
    const auto path=output.filePath(QString("Matched_%1_%2.csv").arg(modes[variant%5]).arg(variant/5));
    const bool saved=FramePerformance::saveCapture(frames,path,error);
    report(modes[variant%5],saved && frames.size()>5 && selected);
    next(++variant<(recordings.contains("--fd-bench")?5:15) ? 130 : 14);
}
else if (phase==116 && age>1400)
{
    jet->requestAutopilot();
    if (atTest) jet->selectAutothrust(false);
    next(117);
}
else if (phase==117 && age>600 && recordings.contains("--limit-screen"))
{
    if (!passed || !jet->autopilot().active() || !jet->autothrust().active())
    {
        report("limit_initialisation",false);
        next(14);
        return;
    }
    f11.hide();
    body->startRecording();
    variant=recordings.contains("--idle-screen") ? -1 : 1;
    jet->selectGuidance(AirbusAP::Vertical::Speed,variant>0 ? 27. : -16.);
    jet->selectAutothrust(false,variant>0 ? 440. : 60.);
    jet->setDirector(true);
    sim._instrumentOverlays[0].toggle();
    next(150);
}
else if (phase>=150 && phase<=154)
{
    const auto& a=jet->autothrust();
    const auto& ap=jet->autopilot();
    const auto& m=jet->thrustSample();
    if (age%500<65)
        qInfo()<<"Limit check"<<phase<<age<<m.cas<<m.vls<<a.command<<a.energy<<ap.reason<<a.relief<<ap.path.energyLimited;
    if (phase==150 && age>450)
    {
        report("bounded",a.constrained && shot("_Bound"));
        next(151);
    }
    else if (phase==151 && (variant>0 ? a.maxSeconds : a.idleSeconds)>.35)
    {
        report("stop",shot("_Stop"));
        next(152);
    }
    else if (phase==152 && a.energy==variant && ap.path.energyLimited && std::abs(a.relief)>.25)
    {
        report("sustained_limit",ap.active() && shot("_Energy"));
        report("live_status",f11.grab().save(output.filePath("Live.png")));
        jet->selectGuidance(AirbusAP::Vertical::Altitude,0);
        jet->selectAutothrust(false);
        next(153);
    }
    else if (phase==153 && age>800 && !a.energy && !ap.path.energyLimited && !a.relief)
    {
        report("release",ap.active() && a.active() && shot("_Release"));
        jet->disconnectAutopilot("Explicit disconnect");
        next(154);
    }
    else if (phase==154 && age>500)
    {
        report("independent",!ap.active() && a.active() && shot("_Independent"));
        sim.setRunning(false);
        body->setState(JSONRigidBody::STATE::NORMAL);
        const auto path=output.filePath("Limit.bin");
        QString error;
        const bool saved=ReplayLibrary::save(*body,path,airport==Airport::EGLL?"EGLL":"LXGB",{},&error);
        report("save_limit",saved);
        if (saved && sim.loadReplayEntry(ReplayLibrary::inspect(path)).isEmpty())
        {
            body=sim._WorldSystem.focusedRigidBody();
            sim.seekPlayback(*body,2.);
            sim.seekPlayback(*body,1.);
            const auto* player=dynamic_cast<TrackerAirbusRigidBody*>(body);
            report("limit_seek",player && body->getState()==JSONRigidBody::STATE::PLAYBACK &&
                !player->autopilot().requested() && !player->autothrust().requested());
            sim.toggleMemoryReplay();
            report("limit_return_live",body->getState()==JSONRigidBody::STATE::NORMAL);
        }
        else report("limit_seek",false);
        next(14);
    }
}
else if (phase==117 && age>600)
{
    report("active_before_approach_reset",jet->autopilot().active());
    sim.setRunning(false);
    QFocusEvent loseFocus(QEvent::FocusOut);
    QApplication::sendEvent(&sim,&loseFocus);
    if (atTest) report("focus_preserves_at",jet->autothrust().active());
    report("focus_preserves_ap",jet->autopilot().active());
    if (recordings.contains("--guidance-cycle"))
    {
        sim.handleSimulatorAction(EnvironmentControls::Action::ResetPosition);
        report("reset_position",!jet->autothrust().requested() && !jet->autopilot().requested());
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
    if (atTest) jet->selectAutothrust(false);
    next(121);
}
else if (phase==121 && age>650)
{
    const bool active=jet->autopilot().active();
    sim.setRunning(false);
    key(Qt::Key_F);
    report("switch_aircraft",!jet->autothrust().requested() && active && !jet->autopilot().requested() && sim._WorldSystem.focusedRigidBody()!=body);
    for (int i=0;i<5 && sim._WorldSystem.focusedRigidBody()!=body;++i) key(Qt::Key_F);
    if (sim._WorldSystem.focusedRigidBody()!=body) {report("restore_aircraft",false);next(14);return;}
    sim.setRunning(true);
    next(122);
}
else if (phase==122 && age>750)
{
    jet->requestAutopilot();
    if (atTest) jet->selectAutothrust(false);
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
    report("switch_airport",active && changed && replacement && !replacement->autothrust().requested() && !replacement->autopilot().requested());
    next(14);
}
else if (phase==118 && age>400)
{
    report("approach_trim_clears_ap",!jet->autothrust().requested() && !jet->autopilot().requested());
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
        if (atTest) report("at_spool",jet->autothrust().active() && jet->thrustEngine(0).n1>0 &&
            std::abs(jet->getPower(0)-jet->autothrust().pilot)>.05);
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
        report("replay_AP_unavailable",!jet->autothrust().requested() && !jet->autopilot().requested() && shot("_Replay"));
        sim.toggleMemoryReplay();
        report("replay_exit",!jet->autothrust().requested() && body->getState()==JSONRigidBody::STATE::NORMAL && !jet->autopilot().requested());
        sim.toggleMemoryReplay();
        report("replay_return",!jet->autothrust().requested() && body->getState()==JSONRigidBody::STATE::PLAYBACK && !jet->autopilot().requested());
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
        if (atTest) atPress("atCaptureSpeed");
        target("apHeading",AirbusAP::bearing(g.nav.heading+6));
        press("apHdgSelect");
        press("apAltHold");
    }
    if (phase==112)
    {
        if (atTest)
        {
            report("at_capture",jet->autothrust().active());
            target("atSpeed",jet->thrustSample().cas+5);
            atPress("atSelectSpeed");
        }
        report("heading_altitude",g.lateral==L::Heading && g.vertical==V::Altitude && shot("_Heading"));
        target("apTrack",AirbusAP::bearing(g.nav.track-4));
        press("apTrkSelect");
    }
    if (phase==113)
    {
        if (atTest) report("at_target",jet->autothrust().active() && jet->autothrust().selected>jet->thrustSample().cas);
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
    if (recordings.contains("--fcu")) report("FD removed",!jet->fcu.fd);
    if (atTest) report("independent_ap_disconnect",jet->autothrust().active());
    report("disconnect",!jet->autopilot().requested());
    engage->click();
    next(106);
}
else if (phase==106 && age>450)
{
    const bool active=jet->autopilot().active();
    if (atTest)
    {
        atPress("atDisconnect");
        report("independent_at_disconnect",active && !jet->autothrust().requested() && jet->autopilot().active());
        atPress("atCaptureMach");
    }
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
    if (atTest)
    {
        const bool was=jet->autothrust().mode==AirbusAT::Mode::Mach;
        jet->moveThrottleLever(jet->getPower(0)+2);
        report("lever_takeover",was && !jet->autothrust().requested());
    }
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
    if (atTest) jet->selectAutothrust(false);
    next(107);
}
else if (phase==107 && age>450)
{
    const bool active=jet->autopilot().active();
    auto settings=jet->flightControlSettings();
    settings.law=AirbusFBW::Law::Direct;
    jet->setFlightControlSettings(settings);
    if (recordings.contains("--fcu")) report("before law change",shot("_BeforeLawChange"));
    report("law_change",!jet->autothrust().requested() && active && !jet->autopilot().requested());
    f11.hide();
    body->setState(JSONRigidBody::STATE::NORMAL);
    QString error;
    const auto path=output.filePath("Live.bin");
    const bool saved=ReplayLibrary::save(*body,path,airport==Airport::EGLL?"EGLL":"LXGB",{},&error);
    report("save",saved);
    const auto source=recordings.contains("--withdrawal-clip") ? output.filePath("Withdrawal.bin") : path;
    if (!saved || !sim.loadReplayEntry(ReplayLibrary::inspect(source)).isEmpty())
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
