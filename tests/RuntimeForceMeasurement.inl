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
    if (!p) return dynamic_cast<AudiA8RigidBody*>(sim._WorldSystem.focusedRigidBody()) ? "Audi" : "";
    switch (*p) {
    case MouseJoystickProfile::A320:return "A320";
    case MouseJoystickProfile::A380:return "A380";
    case MouseJoystickProfile::SR22:return "SR22";
    case MouseJoystickProfile::Harrier:return "Harrier";
    }
    return {};
};
const bool strike=recordings.contains("--strike-view") && vehicle=="A380";
QTimer ticks;
QElapsedTimer elapsed;
int phase=0;
bool ok=false;
AerodynamicDiagnosticsWindow* panel=nullptr;
QObject::connect(&ticks,&QTimer::timeout,&sim,[&]{
    if (sim.performanceSample().id<3) return;
    if (!phase) {
        for (int i=0;i<8 && selected()!=vehicle;++i) press(Qt::Key_F);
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
        else press(strike ? Qt::Key_F5 : Qt::Key_F7);
        sim.setRunning(true);
        ++phase;
    } else if (phase==2 && t>5200) {
        sim.grabFramebuffer().save(output.filePath("Scene.png"));
        sim.setRunning(false);
        ++phase;
    } else if (phase==3 && t>6200) {
        if (strike)
        {
            // Disposable, paused parking fixture. Bank onto the left pod,
            // apply downward initial velocity and evaluate one production tick.
            const auto q=body->getOrientation();
            body->setWorldFrame();
            body->setOrientation(q*MathSupport<double>::MakeQ(0.,0.,9.));
            body->setVelocity(body->position().Unit()*-4.);
            body->setAngularVelocity(0,0,0);
            body->GSRigidBody::update(0.);
            body->onForceGeneratorCheckActive();
            body->onBeforeUpdate(1./60.);
            body->onUpdate(1./60.);
            body->onAfterUpdate(1./60.);
        }
        else {
            if (recordings.contains("--leaf"))
                if (auto* jet=dynamic_cast<TrackerAirbusRigidBody*>(body))
                    jet->selectFeedback(ForceMeasurement::Feedback::LeafMean);
            sim.setRunning(true);
        }
        press(SimulatorShortcuts::diagnostics);
        for (auto* w:QApplication::topLevelWidgets())
            if (auto* p=dynamic_cast<AerodynamicDiagnosticsWindow*>(w);p && p->isVisible()) panel=p;
        if (panel)
            for (auto* tabs:panel->findChildren<QTabWidget*>())
                for (int i=0;i<tabs->count();++i)
                    if (tabs->tabText(i)==(recordings.contains("--structural-live") ? "Ground Physics" : "Flight Controls")) tabs->setCurrentIndex(i);
        if (panel && recordings.contains("--structural-live"))
            if (auto* view=panel->findChild<QCheckBox*>("structuralView")) view->setChecked(true);
        ++phase;
    } else if (phase==4 && t>7500) {
        if (panel)
            if (auto* label=panel->findChild<QLabel*>(recordings.contains("--structural-live") ? "structuralStatus" : "forceMeasurement"))
                for (auto* a:panel->findChildren<QScrollArea*>())
                    if (a->isAncestorOf(label)) a->ensureWidgetVisible(label);
        ++phase;
    } else if (phase==5 && t>8500) {
        if (panel) panel->grab().save(output.filePath("Measurement.png"));
        ok=s.valid && panel;
        if (recordings.contains("--leaf") && panel) {
            const auto* mode=panel->findChild<QComboBox*>("airbusFeedback");
            const auto* label=panel->findChild<QLabel*>("forceMeasurement");
            ok=ok && mode && mode->currentIndex()==4 && label && label->text().contains("F4 leaf mean");
        }
        if (strike && panel)
        {
            auto* label=panel->findChild<QLabel*>("structuralStatus");
            QFile detail(output.filePath("ImpactView.txt"));
            if (label && detail.open(QIODevice::WriteOnly)) detail.write(label->text().toUtf8());
            ok=ok && label && label->text().contains("engine_under_pod") && label->text().contains("loaded ·");
        }
        ticks.stop();
        sim.close();
    }
});
ticks.start(80);
return sim.run("Force measurement smoke") && ok ? 0 : 1;
