"""Run after --autothrust-contact and --autothrust-phases-d.

Usage: python tests/report_airbus_handover.py RESULTS
Expects Final/Contact and Final/PhasesD below RESULTS. Keeps the original
sensor sample alongside the corrected prior branch and interval load.
"""
from pathlib import Path
import csv
import sys
import math
from report_airbus_recovery import stream

def write(d, name, rows):
    with (d / (name + '.csv')).open('w', newline='') as f:
        writer = csv.DictWriter(f, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

def analyse(d):
    r = d / 'Final'
    sensitivity = []
    events = []
    samples = []
    bounce = []
    impulse = []
    go = []
    phases = []
    for group in ['PhasesD', 'Contact']:
        for record in stream(r / group / 'PhaseSummary.csv'):
            name = record['test']
            p = r / group / 'Telemetry' / (name + '.csv')
            prev = {}
            last = None
            locked_violations = 0
            locked_seconds = 0
            lock = False
            release = None
            eligible = None
            peak = branch_peak = interval_peak = stop_peak = impulse_error = sensor_error = frame_error = 0
            component = ''
            for row in stream(p):

                def v(k):
                    return float(row[k])
                t = v('seconds')
                dt = v('dt')
                mass = v('mass_kg')
                g = 9.80665
                force = v('net_body_y')
                correct = force / (mass * g) + v('post_up_y')
                avg = v('dv_body_y') / dt / g + v('post_up_y')
                residual = math.sqrt(sum(((v('impulse_world_' + a) - v('delta_p_world_' + a)) ** 2 for a in 'xyz')))
                impulse_error = max(residual, impulse_error)
                peak = max(peak, abs(correct))
                interval_peak = max(interval_peak, abs(avg))
                branch_peak = max(branch_peak, max((abs(v(f'branch_{i}_y') / (mass * g) + v('post_up_y')) for i in range(int(v('branches'))))))
                if v('legacy_body_N') > stop_peak:
                    stop_peak = v('legacy_body_N')
                    component = row['legacy_peak']
                if v('load_valid'):
                    sensor_error = max(sensor_error, abs(v('nz') - v('prior_up_y') - v('prior_force_body_y') / (mass * g)))
                    if last is not None:
                        frame_error = max(frame_error, abs(v('nz') - last))
                if group == 'Contact' and '350000' in name and ('Hz60P0' in name) and (45.8 <= t <= 46.55):
                    samples.append(dict(
                        test=name,
                        time=t,
                        sensor_prior_g=v('nz'),
                        filtered_g=v('nz_filtered'),
                        corrected_prior_branch_g=last,
                        corrected_current_branch_g=correct,
                        interval_body_g=avg,
                        info_g_estimate=1 + force / (mass * g),
                        post_up_y=v('post_up_y'),
                        cached_y=v('post_force_y'),
                        last_branch_y=force))
                    bounce.append(dict(test=name, **row))
                    impulse.append(dict(
                        test=name,
                        time=t,
                        error_Ns=residual,
                        wheels_N=sum((float(x) for k, x in row.items() if k.endswith('_normal_N'))),
                        **{k: x for k, x in row.items() if k.startswith(('impulse', 'delta_p', 'legacy', 'branch', 'dv_body', 'ground_', 'gravity_', 'net_body', 'aero_', 'engine_'))}))
                last = correct
                if v('contact_lock'):
                    lock = True
                    locked_seconds += dt
                    if v('energy_eligible') or v('unload_g') > 1e-06:
                        locked_violations += 1
                elif lock and release is None:
                    release = t
                if release and v('energy_eligible') and (eligible is None):
                    eligible = t
                for k in ['contact_resolved', 'main_loaded', 'nose_loaded', 'flare_mode', 'flare_trim_hold', 'contact_lock', 'energy_eligible', 'go_input', 'auto_status']:
                    if prev.get(k) != row[k]:
                        events.append(dict(
                            test=name,
                            s=t,
                            field=k,
                            old=prev.get(k),
                            new=row[k],
                            centre=v('centre_agl_m'),
                            nz=v('nz'),
                            unload=v('unload_g'),
                            command=v('elevator_target_deg')))
                prev = row
            x = dict(
                **record,
                peak_abs_last_g=peak,
                peak_abs_branch_g=branch_peak,
                peak_abs_interval_g=interval_peak,
                stop_N=stop_peak,
                component=component,
                max_error_Ns=impulse_error,
                raw_reconstruction_error_g=sensor_error,
                max_cached_vs_last_g=frame_error,
                locked_s=locked_seconds,
                locked_unloading_ticks=locked_violations,
                release_s=release,
                reeligible_s=eligible)
            if group == 'Contact':
                sensitivity.append(x)
            else:
                phases.append(x)
                if 'Go' in name:
                    go.append(x)
            print(name, round(interval_peak, 3), round(impulse_error, 6), round(sensor_error, 6), locked_violations, eligible, flush=True)
    write(d, 'ContactSensitivityResults', sensitivity)
    write(d, 'FlightPhaseTransitions', events)
    write(d, 'BounceContactTelemetry', bounce)
    write(d, 'ContactImpulseBreakdown', impulse)
    write(d, 'LoadFactorMeasurementComparison', samples)
    write(d, 'EnabledFlightPhaseRegression', phases)
    write(d, 'BounceInhibitionResults', [x for x in phases + sensitivity if 'Bounce' in x['test']])
    write(d, 'GoAroundReentryResults', go)
if __name__ == '__main__':
    d = Path(sys.argv[1])
    analyse(d)
