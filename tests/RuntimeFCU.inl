// Exercise the actual hit grid with Qt events, including wheel priority over throttle.
if (phase>=200 && phase<=217) {
    using namespace AirbusFCU;
    const auto point=[&](int i){
        const auto& r=sim._fcuRect;
        return QPointF(r.x()+(i%12+.5)*r.width()/12.,r.y()+(i/12+.5)*r.height()/2.)/sim.devicePixelRatio();
    };
    auto click=[&](int i){
        auto p=point(i);
        QMouseEvent down(QEvent::MouseButtonPress,p,p,Qt::LeftButton,Qt::LeftButton,Qt::NoModifier);
        QMouseEvent up(QEvent::MouseButtonRelease,p,p,Qt::LeftButton,Qt::NoButton,Qt::NoModifier);
        QApplication::sendEvent(&sim,&down);
        QApplication::sendEvent(&sim,&up);
    };
    auto wheel=[&](int i,int ticks){
        auto p=point(i);
        QWheelEvent w(p,p,{},QPoint(0,120*ticks),Qt::NoButton,Qt::NoModifier,Qt::NoScrollPhase,false);
        QApplication::sendEvent(&sim,&w);
    };
    auto& t=jet->fcu.targets;
    const auto& g=jet->cue().path;
    const auto& ap=jet->autopilot();
    const auto& at=jet->autothrust();
    if (age<550) return;
    if (phase==200) {
        if (sim._fcuRect.isEmpty()) { report("grid",false);next(14);return; }
        click(AP);
        report("FCU Direct rejection",ap.mode==AirbusAP::Mode::Inhibited);
        click(Law);
        if (!jet->flightControlSettings().automaticTrim) click(Trim);
        report("FCU Normal trim",jet->flightControlSettings().law==AirbusFBW::Law::Normal && jet->flightControlSettings().automaticTrim);
        sim.setRunning(true);
        next(201);
    } else if (phase==201 && age>1400) {
        if (!recordings.contains("--short-disconnect")) body->startRecording();
        click(Current);
        const auto power=jet->getPower(0);
        const auto old=t.value[CAS];
        wheel(SpeedValue,2);
        report("mouse isolation",t.value[CAS]==old+2 && power==jet->getPower(0) && !sim._relativeMouseBody &&
               !sim._throttleDragBody && !at.requested() && !ap.requested());
        click(FD);
        next(202);
    } else if (phase==202) {
        wheel(BearingValue,qRound(g.nav.heading+7)-t.value[Heading]);
        click(Select);
        wheel(RateValue,-5);
        click(VsSet);
        next(203);
    } else if (phase==203) {
        report("FD only",jet->cue().active() && !ap.requested() && !at.requested() && g.lateral==L::Heading && shot("_FD"));
        click(FD); click(AT); click(AP);
        next(204);
    } else if (phase==204) {
        report("FCU AP AT",ap.active() && at.active());
        if (recordings.contains("--short-disconnect")) {
            click(FD);click(Select);click(AltHold);
            next(215);
            return;
        }
        click(FD);click(Select);click(AltHold);
        next(205);
    } else if (phase==215) {
        report("FD AP guidance",ap.active() && jet->fcu.fd && shot("_Active"));
        sim.setRunning(false);
        const auto area=sim.instrumentOverlayArea(sim.size(),true);
        for (int index=2;index>=0;--index) {
            auto& overlay=sim._instrumentOverlays[index];
            const auto initial=overlay.save();
            if (!overlay.visible()) overlay.toggle();
            const auto first=overlay.bounds(area);
            const auto anchor=first.topLeft()+QPointF(15,12);
            overlay.press(anchor,area);
            overlay.move(area.topLeft()+QPointF(90,45),area);
            overlay.release();
            const auto moved=overlay.bounds(area);
            const auto grip=moved.bottomRight()-QPointF(5,5);
            overlay.press(grip,area);
            overlay.move(grip+QPointF(270,270),area);
            overlay.release();
            const auto resized=overlay.bounds(area);
            const auto persisted=overlay.save();
            overlay.press(resized.topRight()+QPointF(-10,10),area);
            overlay.release();
            const bool closed=!overlay.visible();
            // Placement persistence deliberately excludes visibility.
            overlay.restore(initial);
            overlay.restore(persisted);
            if (!overlay.visible()) overlay.toggle();
            report(index==0?"PFD placement":index==1?"ND placement":"ENG placement",
                closed && overlay.visible() && moved.topLeft()!=first.topLeft() &&
                resized.width()>moved.width() && overlay.save()==persisted);
            if (index) { overlay.toggle(); overlay.restore(initial); }
            else initialPfdPlacement=initial;
        }
        next(216);
    } else if (phase==216) {
        report("resized PFD",shot("_LargeFD"));
        sim._instrumentOverlays[0].toggle();
        sim._instrumentOverlays[0].restore(initialPfdPlacement);
        sim.setRunning(true);
        click(AP);
        next(214);
    } else if (phase==205) {
        report("FCU heading",g.lateral==L::Heading && g.vertical==V::Altitude && shot("_Heading"));
        wheel(BearingValue,-4);click(Select);
        click(Direction); wheel(BearingValue,qRound(g.nav.track)-t.value[Track]);click(Select);
        click(VsSet); wheel(HeightValue,qRound((g.nav.altitude/.3048-t.value[Altitude])/100)-3);click(Arm);
        next(206);
    } else if (phase==206) {
        report("FCU armed",g.armed && g.lateral==L::Track && shot("_Armed"));
        click(Arm);
        next(207);
    } else if (phase==207) {
        report("FCU cancel",!g.armed);
        wheel(HeightValue,2); click(Arm);
        next(208);
    } else if (phase==208) {
        if (g.vertical!=V::Capture && age<9000) return;
        report("FCU capture",g.vertical==V::Capture && shot("_Capture"));
        click(Units);click(Current);
        next(209);
    } else if (phase==209) {
        report("FCU Mach",at.mode==AirbusAT::Mode::Mach && shot("_Mach"));
        wheel(SpeedValue,1);click(SpeedSet);
        sim.resize(QSize(1280,720)/sim.devicePixelRatio());
        next(210);
    } else if (phase==210) {
        report("small",shot("_Small"));
        sim.resize(QSize(1920,1080)/sim.devicePixelRatio());
        click(Units);click(Current);
        next(211);
    } else if (phase==211) {
        if (g.vertical!=V::Altitude && age<85000) return;
        // The PFD is independently rate-limited. Let the first held frame reach the texture.
        next(217);
    } else if (phase==217) {
        PfdParameters displayed;
        present(displayed,*jet);
        report("FCU altitude hold",g.vertical==V::Altitude && displayed.modes[1]=="ALT" && shot("_Hold"));
        click(AP);
        report("FCU independent AP",!ap.requested() && at.active());
        next(214);
    } else if (phase==214) {
        report("withdrawal",!ap.requested() && at.active() && shot("_Disconnect"));
        if (recordings.contains("--short-disconnect")) {
            report("manual transfer",!jet->fcu.fd && !ap.active());
            next(14); return;
        }
        click(AP);
        next(212);
    } else if (phase==212) {
        click(AT);
        report("FCU independent AT",ap.active() && !at.requested());
        click(AT);click(Select);click(AltHold);click(FD);
        f11.showAndActivate();
        for (auto* tabs:f11.findChildren<QTabWidget*>())
            for (int i=0;i<tabs->count();++i)
                if (tabs->tabText(i)=="Flight Controls") tabs->setCurrentIndex(i);
        next(213);
    } else if (phase==213) {
        auto* spin=f11.findChild<QDoubleSpinBox*>("apTrack");
        report("FCU to F11",spin && spin->value()==t.value[Track]);
        if(spin) spin->setValue(102);
        report("F11 to FCU",t.value[Track]==102);
        if (recordings.contains("--protection4b"))
        {
            auto* opt=f11.findChild<QCheckBox*>("alphaRecovery4B");
            const bool saved=opt && opt->isChecked();
            auto* energy=f11.findChild<QCheckBox*>("energyRecovery4C");
            const bool savedC=energy && energy->isChecked();
            if (opt) opt->setChecked(true);
            for (auto* scroll:f11.findChildren<QScrollArea*>())
                if (opt && scroll->isAncestorOf(opt))
                    scroll->ensureWidgetVisible(opt,10,300);
            report("4B on",opt && jet->flightControlSettings().recovery);
            if (opt) opt->setChecked(false);
            report("4B off",opt && !jet->flightControlSettings().recovery);
            if (energy) energy->setChecked(true);
            report("4C selected",energy && jet->flightControlSettings().sustained && !jet->flightControlSettings().recovery);
            auto* handover=f11.findChild<QCheckBox*>("handover4D");
            if (handover) handover->setChecked(true);
            report("4D isolated",handover && jet->flightControlSettings().handover &&
                   !jet->flightControlSettings().sustained && !jet->flightControlSettings().recovery);
            if (handover) handover->setChecked(false);
            if (energy) energy->setChecked(savedC);
            if (opt) opt->setChecked(saved);
        }
        report("F11",f11.grab().save(output.filePath("F11.png")));
        sim.setRunning(false);
        sim._instrumentOverlays[0].toggle();
        next(105);
    }
    return;
}
