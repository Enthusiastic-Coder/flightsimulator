#pragma once

#include "VirtualWindTunnel.h"

#include <QWidget>
#include <functional>

class QtSimulatorWindow;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QFormLayout;
class QSpinBox;
class QCheckBox;
class QTimer;
class FlowChart;

class AeroFlowPanel final : public QWidget
{
public:
    explicit AeroFlowPanel(QtSimulatorWindow&,QWidget* parent=nullptr);
    void activate();
private:
    void chooseAircraft(bool reset);
    void evaluate();
    void refresh();
    void pushOptions();
    void copyCondition();
    void applyCondition(const AeroFlow::Condition&);
    AeroFlow::Condition readCondition() const;
    void startSweep();
    void stepSweep();
    void exportSweep();
    void exportPanels();
    void displaySweepPoint(int index);
    QDoubleSpinBox* value(QFormLayout*,const QString&,double,double,double,int=2);
    void visibleRow(QWidget*,bool);
    QtSimulatorWindow& _sim;
    AeroFlow::Tunnel _tunnel;
    AeroFlow::TunnelResult _result;
    AeroFlow::Options _options;
    QFormLayout* _stateFields=nullptr;
    QComboBox *_study=nullptr;
    QCheckBox *_balance=nullptr;
    QComboBox *_mode=nullptr,*_aircraft=nullptr,*_configuration=nullptr,*_quality=nullptr,*_colour=nullptr,*_cg=nullptr;
    QComboBox *_sweepType=nullptr,*_sweepPoints=nullptr,*_spanMetric=nullptr,*_plotMetric=nullptr,*_spanGroup=nullptr;
    QDoubleSpinBox *_wingOffset, *_tailOffset, *_path;
    QDoubleSpinBox *_speed=nullptr,*_height=nullptr,*_aoa=nullptr,*_beta=nullptr,*_mass=nullptr,*_heading=nullptr;
    QDoubleSpinBox *_wx=nullptr,*_wy=nullptr,*_wz=nullptr,*_throttle=nullptr,*_elevator=nullptr,*_trim=nullptr,
        *_aileron=nullptr,*_rudder=nullptr,*_nozzle=nullptr,*_spoilerL=nullptr,*_spoilerR=nullptr,*_flap=nullptr,*_slat=nullptr;
    QDoubleSpinBox *_wind=nullptr,*_from=nullptr,*_vertical=nullptr,*_turbulence=nullptr,*_gust=nullptr,*_gustDuration=nullptr,
        *_gustPropagation=nullptr,*_fieldTime=nullptr,*_sweepMin=nullptr,*_sweepMax=nullptr;
    std::array<QDoubleSpinBox*,6> _aileronSix{};
    QCheckBox *_down=nullptr,*_independent=nullptr,*_customAngles=nullptr;
    QCheckBox* _harrierReaction=nullptr;
    QLabel *_notice=nullptr,*_totals=nullptr,*_detail=nullptr,*_performance=nullptr,*_legend=nullptr;
    QSpinBox* _panelId=nullptr;
    FlowChart *_span=nullptr,*_sweepChart=nullptr;
    QTimer *_refresh=nullptr,*_sweepTimer=nullptr;
    std::function<void(AeroFlow::Condition&,double)> _sweepSet;
    AeroFlow::Condition _sweepSeed, _resultCondition;
    double _sweepStart=0,_sweepEnd=0;
    struct Point { double x; AeroFlow::Condition condition; std::optional<std::array<double,7>> coefficients; QString issue; };
    std::vector<Point> _sweep;
    std::shared_ptr<const AeroFlow::Frame> _displayed;
    bool _updating=false;
};
