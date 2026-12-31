// Run inside the normal simulator event loop and use its existing controls.
const auto vehicle=recordings.at(recordings.indexOf("--measure-live")+1);
QFile samples(output.filePath("Live.csv"));
if (!samples.open(QIODevice::WriteOnly|QIODevice::NewOnly)) return 2;
QTextStream log(&samples);
log<<"vehicle,ms,phase,step,valid,speed_mps,end_g,branch_g\n";
auto key=[&](int k,bool down){
    QKeyEvent event(down ? QEvent::KeyPress : QEvent::KeyRelease,k,Qt::NoModifier);
    QApplication::sendEvent(&sim,&event);
};
auto press=[&](int k){key(k,true);key(k,false);};
auto selected=[&]()->QString {
    auto p=sim.activeMouseJoystickProfile();
    if (!p) return "Audi";
    switch (*p) {
    case MouseJoystickProfile::A320:return "A320";
    case MouseJoystickProfile::A380:return "A380";
    case MouseJoystickProfile::SR22:return "SR22";
    case MouseJoystickProfile::Harrier:return "Harrier";
    }
    return {};
};
QTimer ticks;
QElapsedTimer elapsed;
int phase=0;
bool ok=false;
AerodynamicDiagnosticsWindow* panel=nullptr;
QObject::connect(&ticks,&QTimer::timeout,&sim,[&]{
    if (sim.performanceSample().id<3) return;
    if (!phase) {
        for (int i=0;i<5 && selected()!=vehicle;++i) press(Qt::Key_F);
        if (selected()!=vehicle) { sim.close();return; }
        press(Qt::Key_F5);
        sim.setRunning(true);
        if (vehicle=="Audi") key(Qt::Key_I,true);
        elapsed.start();
        phase=1;
        return;
    }
    auto* body=dynamic_cast<JSONRigidBody*>(sim._WorldSystem.focusedRigidBody());
    if (!body) {sim.close();return;}
    auto s=body->forceSample();
    const auto t=elapsed.elapsed();
    log<<vehicle<<','<<t<<','<<phase<<','<<qulonglong(s.step)<<','<<int(s.valid)<<','<<body->velocity().Magnitude()
       <<','<<s.specificEnd.y/ForceMeasurement::g0<<','<<s.specificBranch.y/ForceMeasurement::g0<<'\n';
    if (phase==1 && t>3000) {
        if (vehicle=="Audi") key(Qt::Key_I,false);
        else press(Qt::Key_F7);
        sim.setRunning(true);
        ++phase;
    } else if (phase==2 && t>5200) {
        sim.grabFramebuffer().save(output.filePath("Scene.png"));
        sim.setRunning(false);
        ++phase;
    } else if (phase==3 && t>6200) {
        sim.setRunning(true);
        press(SimulatorShortcuts::diagnostics);
        for (auto* w:QApplication::topLevelWidgets())
            if (auto* p=dynamic_cast<AerodynamicDiagnosticsWindow*>(w);p && p->isVisible()) panel=p;
        if (panel)
            for (auto* tabs:panel->findChildren<QTabWidget*>())
                for (int i=0;i<tabs->count();++i)
                    if (tabs->tabText(i)=="Flight Controls") tabs->setCurrentIndex(i);
        ++phase;
    } else if (phase==4 && t>7500) {
        if (panel)
            if (auto* label=panel->findChild<QLabel*>("forceMeasurement"))
                for (auto* a:panel->findChildren<QScrollArea*>())
                    if (a->isAncestorOf(label)) a->ensureWidgetVisible(label);
        ++phase;
    } else if (phase==5 && t>8500) {
        if (panel) panel->grab().save(output.filePath("Measurement.png"));
        ok=s.valid && panel;
        ticks.stop();
        sim.close();
    }
});
ticks.start(80);
return sim.run("Force measurement smoke") && ok ? 0 : 1;
