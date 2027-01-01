"""Reduce closed Stage 4F-J evidence. Usage: python tests/StructuralReport.py JOB"""
from collections import defaultdict
from itertools import groupby
from pathlib import Path
import sys
import math
import numpy as np
import BrakeReport as br
import RotationReference as ref

root = Path(sys.argv[1])
final = root / 'Verified'
norm = np.linalg.norm


def xyz(row, prefix):
    return np.array([float(row[prefix + k]) for k in 'xyz'])


def data_dir(tag):
    return final if (final / tag).exists() else root / "Final"


def telemetry(tag, part):
    return br.read(next((data_dir(tag) / tag / 'Telemetry').glob('*' + part + '.csv')))


def replay():
    # Replace just the pod reaction, retaining all other measured impulse.
    records = list(telemetry('PodA0', 'Rotation'))
    a = max(records, key=lambda r: norm(xyz(r, 'deficit')))
    hits = [r for r in telemetry('PodA0', 'Leaves') if (r['t'], r['leaf']) == (a['t'], a['leaf'])]
    br.write(root / 'PeakContacts.csv', hits)
    pod = max(hits, key=lambda x: float(x['stop']))
    q = [float(a['qw']), *xyz(a, 'q')]
    R = np.array([ref.rotate(q, axis) for axis in np.eye(3)]).T
    I = np.array([[115029264, 16361.029296875, 43649.0234375],
                  [16361.029296875, 179224928, -480819.65625],
                  [43649.0234375, -480819.65625, 99366464]])
    assert norm(R @ I @ xyz(a, 'w') - xyz(a, 'H0')) < .001
    arm, normal = xyz(pod, 'r_'), xyz(pod, 'n_')
    normal /= norm(normal)
    mass, dt = float(a['mass']), float(a['h'])
    inv = np.linalg.inv(I)
    axis = np.cross(arm, normal)
    K = 1 / mass + axis @ inv @ axis
    pod_j = xyz(pod, 'F_') * dt
    free_j = R.T @ xyz(a, 'J') - pod_j
    free_h = R.T @ xyz(a, 'raw') - np.cross(arm, pod_j)
    out = []
    for mode in ['L0', 'L1', 'L2', 'L3']:
        base = free_h.copy()
        if mode == 'L2' and max(abs(base)) > 1e8 * dt:
            base *= 1e8 * dt / norm(base)
        v = R.T @ xyz(a, 'v') + free_j / mass
        w = xyz(a, 'w') + inv @ base
        vn = normal @ (v + np.cross(w, arm))
        impulse = pod_j if mode in ('L0', 'L1') else normal * max(0., -vn / K)
        h = base + np.cross(arm, impulse)
        if mode == 'L0':
            h = R.T @ xyz(a, 'received')
        post = xyz(a, 'w') + inv @ h
        end = v + impulse / mass
        out.append(dict(mode=mode, t=a['t'], leaf=a['leaf'], mass=mass, effectiveKg=1/K,
                        requiredH=norm(free_h+np.cross(arm, impulse)), deliveredH=norm(h),
                        withheld=norm(free_h+np.cross(arm, impulse)-h),
                        normalNs=impulse@normal, vnFree=vn, vnEnd=normal@(end+np.cross(post, arm)),
                        deltaKPod=.5*(mass*(end@end-v@v)+post@I@post-w@I@w),
                        closureH=norm(R@I@post-xyz(a, 'H0')-R@h)))
    br.write(root / 'IdenticalState.csv', out)
    br.write(root / 'RotationShadows.csv', [r for r in records if abs(float(r['t'])-float(a['t'])) < .15])


def manifold():
    fields = ('step variant index wheel dt depth target rx ry rz nx ny nz vx vy vz vn end spin0 spin j '
              'jx jy jz hx hy hz iterations error work heat slide px py pz qw qx qy qz wx wy wz '
              'Ixx Ixy Ixz Iyy Iyz Izz fx fy fz tx ty tz mu k c radius inertia brake stopK').split()
    rows = []
    hist = []
    for file in sorted(final.glob('*.log')) + [p for p in (root/'Final').glob('Hz*.log') if not (final/p.name).exists()]:
        tag = file.stem
        if tag == "Flare0" or not (file.parent / tag / 'PhaseSummary.csv').exists():
            continue
        batch = []
        for line in file.open(errors='ignore'):
            if line.startswith('ROW,'):
                values = line.strip().split(',')[1:]
                assert len(fields) == len(values)
                batch.append(dict(run=tag, **dict(zip(fields, values))))
        rows.extend(batch)
        phase = next(iter(br.read(file.parent / tag / 'PhaseSummary.csv')), None)
        if not phase:
            continue
        spin = list(telemetry(tag, 'Rotation'))
        leaves = list(telemetry(tag, 'Leaves'))
        dt = float(spin[-1]['h'])
        stops = [r for r in leaves if float(r['stop']) > 1.]
        pod = [r for r in stops if 'pod' in r['name']]
        at = sorted(set(round(float(x['t']) / dt)+int(x['leaf']) for x in stops))
        shadow = [r for r in batch if r['variant']=='2' and r['wheel']=='0']
        pods = [x for x in leaves if 'pod' in x['name']]
        pod_at = sorted(set(round(float(x['t'])/dt)+int(x['leaf']) for x in pod))
        hist.append(dict(run=tag,source=file.parent.name,
                         podExcess=max([0.] + [.1-float(x['gap'])-float(x['separator']) for x in pods]),
                         podEpisodes=sum(y>x+1 for x,y in zip([-100],pod_at)),
                         podSeconds=len(pod_at)*dt, status=phase['status'], duration=phase['seconds'], h=dt,
                         nose=phase['first_nose_s'], main=phase['first_main_s'], peakG=phase['peak_nz'],
                         leaves=len(spin), stopLeaves=len(at), episodes=sum(y>x+1 for x,y in zip([-100],at)),
                         totalStopNs=sum(float(x['stop'])*float(x['dt']) for x in stops),
                         podNs=sum(float(x['stop'])*float(x['dt']) for x in pod),
                         firstPod=pod[0]['t'] if pod else '', features=' '.join(sorted({x['name'] for x in stops})),
                         maxStopN=max([float(x['stop']) for x in stops] or [0]),
                         maxResultantN=max([norm(xyz(x,'F_')) for x in leaves] or [0]),
                         maxDeficit=max(norm(xyz(x,'deficit')) for x in spin),
                         maxDP=max(float(x['Jerr']) for x in spin), maxDH=max(float(x['Herr']) for x in spin),
                         maxDepth=max([float(x['depth']) for x in shadow] or [None]),
                         maxOutgoing=max([float(x['end']) for x in shadow] or [None]),
                         capped=len({x['step'] for x in shadow if x['iterations']=='128'}),
                         worstResidual=max([float(x['error']) for x in shadow] or [None])))
    br.write(root / 'Trajectories.csv', hist)
    br.write(root / 'Manifold.csv', rows)


def road():
    out, traces = [], []
    for tag, plan in [('Road0','Road'),('Hard','Hard'),('Crash','Crash')]:
        path = root/'Verified'/tag
        summaries = {r['id']:r for r in br.loops(path, root/'Plans'/(plan+'.csv'))}
        for name, rows in br.groups(path/'Motion.csv','id'):
            r = summaries[name]
            a,b = rows[0],rows[-1]
            work = sum(float(b[k])-float(a[k]) for k in ['tyreJ','dampingJ','driveJ','brakeJ'])
            r.update(maxDepth=max(float(x['bottom']) for x in rows),
                     wholeResidual=br.energy(b)-br.energy(a)-work,
                     peakG=max(float(x['peakG']) for x in rows),
                     minUp=min(float(x['up']) for x in rows),endUp=b['up'],
                     endY=b['y'],finalStructure=b['structureNs'],exhausted=b['exhausted'],
                     endSpeed=b['speed'],maxIterations=max(int(x['iterations']) for x in rows))
            out.append(r)
            if name.startswith(('6F2','11F2','12F2','11Sequence48','12Sequence48','11Original','12Original')) and r['hz']=='60':
                traces.extend(rows)
    br.write(root/'Audi.csv',out)
    br.write(root/'RoadFailure.csv',traces)


def pitch():
    path = root/'Verified/Fit'
    wheels = defaultdict(list)
    arms = defaultdict(list)
    for x in br.read(path/'Wheels.csv'):
        if x['id']=='nose_wheel':
            wheels[x['case']].append(x)
    for x in br.read(path/'Support.csv'):
        if len(arms[x['case']])<3:
            arms[x['case']].append(x)
    data = []
    for k,a in br.groups(path/'Motion.csv','case'):
        w = wheels[k]
        m = max(arms[k],key=lambda x:float(x['armZ']))
        angle = math.degrees(math.atan2(float(m['armZ']),-float(m['armY'])))
        data.append(dict(case=k,mass=k.split('_')[1],slope=k.split('_')[-1],geometryDeg=angle,
                         initialPitch=a[0]['pitch'],endPitch=a[-1]['pitch'],time=a[-1]['t'],
                         initialNose=w[0]['load'],noseOff=next((r['t'] for r in w if float(r['load'])<1),''),
                         lastNose=w[-1]['load'],peakSpeed=max(float(r['speed']) for r in a),
                         engine=a[0]['engineTangent'],aero=a[0]['aeroTangent'],
                         initialAngularNs=a[0]['angularImpulseX'],screen=abs(float(a[-1]['pitch']))>65))
    br.write(root/'Pitch.csv',data)


if __name__ == '__main__':
    replay()
    manifold()
    road()
    pitch()
