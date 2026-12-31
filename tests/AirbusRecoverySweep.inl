// Reconstruct longitudinal states only. The input carries measured engine
// moment so we can replace the steady engine component analytically at fixed pose.
static int longitudinalSweep(const QString& directory)
{
    QDir out(directory);
    QFile states(out.filePath("States.csv"));
    if (!states.open(QIODevice::ReadOnly|QIODevice::Text)) return 20;
    ValidationTable table(out,"CombinedTailAuthority",
        "aircraft,time_s,tas,alpha,rate,trim,elevator,engine_Mx,steady_engine_Mx,tail_Mx,steady_total_Mx,matched_Mx,lift,drag");
    QTextStream data(&states);
    data.readLine();
    for (auto type:{Aircraft::A320,Aircraft::A380})
    {
        const bool wide=type==Aircraft::A380;
        const auto ref=lateralReferences(type)[2];
        const auto result=run(ref.input,true,false);
        if (!result.sample || !result.trim.converged) return 21;
        auto aircraft=create(type);
        Evaluation eval(type,*aircraft);
        data.seek(0);
        data.readLine();
        while (!data.atEnd())
        {
            const auto v=data.readLine().split(',');
            if (v.size()!=10 || v[0]!=(wide?"A380":"A320")) continue;
            auto c=result.condition;
            auto point=result.sample->point;
            c.altitudeM=v[2].toDouble();
            c.tasMps=v[3].toDouble();
            point.aoaDeg=v[4].toDouble();
            point.pitchDeg=v[5].toDouble();
            c.flightPathDeg=point.pitchDeg-point.aoaDeg;
            const double mx=v[9].toDouble();
            for (double q:{v[6].toDouble(),0.})
            for (double trim:{v[7].toDouble(),-10.,-5.,-3.57,-2.,0.,2.,5.,10.})
            for (int k=-18;k<=18;++k)
            {
                const double el=k==-18 ? v[8].toDouble() : k==18 ? 35. : k==-17 ? -35. : 2.*k;
                point.throttlePercent=50;
                auto probe=eval.sample(c,point,{trim,el},{0,{q*radians,0,0}},true);
                if (!probe) return 22;
                const auto& s=probe->loads;
                double engines=0;
                for (const auto& e:s.calibrationEngineWrenches) engines+=e.moment.x;
                QStringList row{v[0],v[1]};
                numbers(row,{c.tasMps,point.aoaDeg,q,trim,el,mx,engines,
                    load(s,ForceGroup::LeftTail).wrench.moment.x+load(s,ForceGroup::RightTail).wrench.moment.x,
                    s.total.moment.x,s.total.moment.x-engines+mx,probe->point.liftN,probe->point.dragN});
                table.row(row);
            }
        }
    }
    return 0;
}
