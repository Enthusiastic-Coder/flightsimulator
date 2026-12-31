// One hit grid for the texture, the cockpit and scripted Qt events.
int QtSimulatorWindow::fcuHit(QPointF point) const
{
    if (!instrumentOverlaysAvailable() || _fcuRect.isEmpty()) return -1;
    const auto p=framebufferPoint(point);
    if (!_fcuRect.contains(p)) return -1;
    const auto area=instrumentOverlayArea(size(),true);
    for (const auto& overlay:_instrumentOverlays)
        if (overlay.blocksMouse(point,area)) return -1;
    return (p.x()-_fcuRect.x())*12/_fcuRect.width()+12*((p.y()-_fcuRect.y())*2/_fcuRect.height());
}

void QtSimulatorWindow::renderFcu(const QRect& rect)
{
    QElapsedTimer clock;
    FcuTiming* timing=_performance.capturing() && !_fcuTimings.empty()?_fcuTimings.data()+_fcuTimings.size()-1:nullptr;
    if (timing) clock.start();
    using namespace AirbusFCU;
    const auto& j=*dynamic_cast<const Jet*>(_WorldSystem.focusedRigidBody());
    const auto& t=j.fcu.targets;
    const auto& ap=j.autopilot();
    const auto& at=j.autothrust();
    const auto& g=j.cue().path;
    const bool replay=j.getState()==JSONRigidBody::STATE::PLAYBACK;
    if (!_videoCapture) _fcuRect=rect;
    const auto& law=j.flightControlSettings();
    const bool normal=law.law==AirbusFBW::Law::Normal;
    const bool cancel=g.armed || g.vertical==V::Capture;
    const auto trim=j.automaticTrimDiagnostic().status;
    const bool ready=j.cue().active();
    QStringList labels={"DIRECT","TRIM","SPD","---","HDG T","---","ALT FT","-----","V/S FPM","----","AP","A/THR",
                        "FD","ATT","CURRENT","SET SPD","HOLD","SELECT","ALT HOLD","ARM ALT","ZERO","SET V/S","V/S NOW","ENERGY"};
    unsigned lights=0,disabled=0;
    if (!replay) {
        if (normal) labels[Law]="NORMAL";
        if (law.automaticTrim) labels[Trim]=trim==AirbusAutoTrim::Status::Manual?"TRIM MAN":
            trim==AirbusAutoTrim::Status::Trimming?"TRIMMING":"TRIM ON";
        labels[Units]=t.mach?"MACH":"SPD KT";
        labels[SpeedValue]=t.mach?QString::number(t.value[Mach]*.001,'f',3):QString::number(t.value[CAS]);
        labels[Direction]=t.track?"TRK TRUE":"HDG TRUE";
        labels[BearingValue]=QString("%1").arg(t.value[t.bearing()],3,10,QChar('0'));
        labels[HeightValue]=QString::number(t.value[Altitude]);
        labels[RateValue]=(t.value[VS]>0?"+":"")+QString::number(t.value[VS]);
        if (cancel) labels[Arm]="CANCEL";
        if (ap.mode==AirbusAP::Mode::Inhibited) labels[AP]="AP INH";
        if (ap.mode==AirbusAP::Mode::Requested) labels[AP]="AP REQ";
        if (j.fcu.fd && !ready) labels[FD]=j.cue().requested()?"FD REQ":"FD INH";
        if (at.mode==AirbusAT::Mode::Pending) labels[AT]="AT REQ";
        if (j.thrustOptions.coordinate && j.thrustOptions.robust) labels[Energy]="ENERGY+";
        if (j.thrustOptions.smooth) labels[Energy]+=" F";
        if (t.mach) labels[SpeedSet]="SET MACH";
        const auto light=[&](int i,bool on){if(on) lights|=1u<<i;};
        light(Law,normal); light(Trim,normal && law.automaticTrim && trim!=AirbusAutoTrim::Status::Manual);
        light(AP,ap.active()); light(AT,at.active()); light(FD,j.fcu.fd && ready);light(Energy,j.thrustOptions.coordinate);
        light(AltHold,ready && g.vertical==V::Altitude); light(Arm,ready && cancel);
        light(VsSet,ready && g.vertical==V::Speed);
        light(Select,ready && (g.lateral==L::Heading || g.lateral==L::Track));
        light(Hold,ready && (g.lateral==L::HeadingHold || g.lateral==L::TrackHold));
        if (!ready) for (int i:{Att,Hold,Select,AltHold,Arm,VsSet,VsNow}) disabled|=1u<<i;
        if (!at.active()) disabled|=1u<<SpeedSet;
    } else {
        for (auto& label:labels) label.clear();
        labels[0]="REPLAY"; labels[3]="FCU N/A"; labels[7]="FD N/A"; labels[10]="AP N/A"; labels[11]="AT N/A";
    }
    labels<<QString::number(lights)<<QString::number(disabled)<<QString::number(_fcuHover);
    if (!_fcuTexture.isCreated()) {
        if (timing) timing->allocated=true;
        _fcuImage=QImage(1920,96,QImage::Format_RGBA8888);
        if (!TextureLoader::allocateRenderTexture(_fcuTexture,1920,96,QOpenGLTexture::RGBA8_UNorm)) return;
        _fcuLast.clear();
    }
    if (_fcuLast!=labels) {
        QElapsedTimer paint;
        if (timing) paint.start();
        _fcuLast=labels;
        QPainter p(&_fcuImage);
        p.translate(0,96); p.scale(1,-1);
        p.setRenderHint(QPainter::Antialiasing);
        p.fillRect(_fcuImage.rect(),QColor("#14181b"));
        static const auto face=[](int pixels){ QFont f("Consolas");f.setPixelSize(pixels);f.setBold(true);return f;};
        static const auto digits=face(35), text=face(26);
        for (int i=0;i<Count;++i) {
            const bool value=field(i,t).has_value(),on=lights&(1u<<i);
            const QRect r(160*(i%12)+3,48*(i/12)+2,154,44);
            const bool hover=!replay && _fcuHover==i;
            p.setPen(QPen(QColor(hover?"#68dafa":on?"#43dd9c":"#455763"),hover?3:1));
            p.setBrush(QColor(value?"#090e13":on?"#113e38":hover?"#395568":"#24313c"));
            p.drawRoundedRect(r,6,6);
            p.setFont(value&&!replay?digits:text);
            p.setPen(QColor(replay?"#abb9bf":value?"#ffcc77":on?"#7dffd1":disabled&(1u<<i)?"#85919b":"#e1edf2"));
            p.drawText(r,Qt::AlignCenter,labels[i]);
        }
        p.end();
        if (timing) timing->repaint=paint.nsecsElapsed();
        _fcuTexture.setData(0,QOpenGLTexture::RGBA,QOpenGLTexture::UInt8,_fcuImage.constBits());
    }
    renderTextureInRect(_fcuTexture,rect,1);
    if (timing) timing->draw=clock.nsecsElapsed();
}
