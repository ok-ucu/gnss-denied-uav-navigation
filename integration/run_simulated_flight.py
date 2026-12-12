"""Separate opt-in Linux NVIDIA scenario. Default is offline admission ONLY.

Never changes the DISARMED launcher or an existing stack. All flight commands
remain inside phase1_transport; no second/direct FCU connection is created.
"""
import argparse
import hashlib
import math
import json
from pathlib import Path
import subprocess
import struct
import sys
import time

from launch_phase1 import validate_run_id, validate_vio_dir
from runtime_candidate import ROOT, load_candidate, sha
from simulation_vision import prepare_permit, origin_values
from simulation_flight import verify_proof, decode_dataflash, current_fusion_attestation, SCOPE, PROFILES, SCENARIOS, GT_ABORT_MAX_M, scenario_parameters, route_points
# Visual-only ground fixture arguments (vio_ground_fixture.py). f1/baseline unchanged. 5 m profiles:
# same 2 cm finest detail (the camera starts ~0.1 m above ground) plus coarser octaves with contrast
# for 5 m, on the largest fixture (32 m) so point B (<= 10 m) stays over texture. 5 cm detail alone
# (20261212-f1h5nom2) gave no inliers on the ground: ARM blocked.
_FIXTURE_5M='--size-m 32 --tile-size-m .02 --octaves 7 --persistence .85 --px-per-finest 4'
FIXTURES={'baseline':'--size-m 16 --tile-size-m .02','f1':'--size-m 16 --tile-size-m .02',
          'f1h5':_FIXTURE_5M,'f1route':_FIXTURE_5M,'f1track':_FIXTURE_5M}
from flight_monitor import FlightMonitor
import re

CPUSET_KINDS=('physics','fcu','vio','transport')


def parse_cpusets(values,cpu_count):
    """{'vio': '8-11', ...} from repeated KIND=CPUS options (Linux cpuset list syntax).

    Opt-in (user decision 2026-12-12, audit P10 option B): pins flight containers to host
    CPUs, e.g. the VIO on its own cores. Off by default; E1-E5 never use it."""
    out={}
    for value in values or ():
        kind,sep,cpus=value.partition('=')
        if not sep or kind not in CPUSET_KINDS or kind in out:
            raise ValueError('Invalid --cpuset %r: KIND=CPUS once per kind, KIND in %s'%(value,', '.join(CPUSET_KINDS)))
        if not re.fullmatch(r'\d+(-\d+)?(,\d+(-\d+)?)*',cpus):
            raise ValueError('Invalid CPU list %r (e.g. 0-3,8)'%cpus)
        for part in cpus.split(','):
            lo,_,hi=part.partition('-');lo=int(lo);hi=int(hi or lo)
            if lo>hi or hi>=cpu_count:raise ValueError('CPU range %r outside 0..%d'%(part,cpu_count-1))
        out[kind]=cpus
    return out


# Raspberry Pi 5 (target companion computer, 4x Cortex-A76 2.4 GHz, 8 GB) envelope on an x86 host:
# VIO pinned to 4 cores (--cpuset vio=...) whose frequency the HOST caps at 2.4 GHz, full quota
# (4 CPU). A CPU quota does not slow one core down: on top of the cap it double-counts
# (rog 20261212-tix1: 2.2 CPU at 2.4 GHz throttled 91 % of periods). APPROXIMATE (x86 vs ARM
# NEON code paths); a real Pi 5 run is the proof.
PI5_VIO_CPUS=4.0


def validate_vio_cpus(value):
    if value is not None and not (0.5<=value<=4.0):
        raise ValueError('--vio-cpus must be 0.5..4 (compose default 4)')
    return value


def cpuset_override(cpusets,vio_cpus=None):
    """docker compose override text: cpusets per service; VIO CPU quota (10 ms period as in phase1.compose)."""
    services={k:['    cpuset: "%s"'%cpusets[k]] for k in CPUSET_KINDS if k in cpusets}
    if vio_cpus is not None:services.setdefault('vio',[]).append('    cpu_quota: %d'%round(vio_cpus*10000))
    return 'services:\n'+''.join('  %s:\n%s\n'%(k,'\n'.join(v)) for k,v in services.items())


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run-id',required=True,type=validate_run_id)
    p.add_argument('--runtime-candidate',type=Path,required=True)
    p.add_argument('--vio-dir',type=Path,required=True)
    p.add_argument('--fusion-proof',type=Path,required=True)
    p.add_argument('--origin',required=True,help='Explicit simulation lat,lon,alt_m')
    p.add_argument('--execute-simulation-flight',action='store_true',help='SEPARATE APPROVAL REQUIRED: may ARM ONLY this new owned SITL')
    p.add_argument('--tolerate-single-rejection',action='store_true',
                   help='Opt-in (audit C2), SAFETY OWNER APPROVAL REQUIRED: passed to run_vio_stream.py; '
                        'recorded in evidence/flight-source/configuration.json')
    p.add_argument('--profile',choices=sorted(PROFILES),default='baseline',help='Limits profile; F1 scenarios need f1')
    p.add_argument('--scenario',choices=SCENARIOS,default='nominal',
                   help='dropout: planned 2 s FCU-side vision gap in HOVER; loss: host stops VIO in HOVER, expect LAND')
    p.add_argument('--dropout-after-hover-s',type=float,default=20.0)
    p.add_argument('--dropout-s',type=float,default=2.0)
    p.add_argument('--loss-after-hover-s',type=float,default=20.0)
    p.add_argument('--gt-abort-m',type=float,default=GT_ABORT_MAX_M,help='Live |VIO-GT| abort (host stops VIO -> LAND); <= 2 m')
    p.add_argument('--route-ne',help='f1route only: point B as NORTH,EAST metres from takeoff point A (3..10 m), e.g. 8,0')
    p.add_argument('--route-gpx',type=Path,help='f1track only: fly the SHAPE of a recorded GPX track (gpx_route.py), first fix = A')
    p.add_argument('--cpuset',action='append',metavar='KIND=CPUS',
                   help='Opt-in, repeatable: pin a flight container (physics, fcu, vio, transport) to host CPUs, '
                        'e.g. --cpuset vio=8-11 --cpuset physics=0-5. Off by default; recorded in the plan and checked')
    p.add_argument('--vio-cpus',type=float,help='Opt-in: VIO container CPU quota (default 4 from phase1.compose); '
                   'Raspberry Pi 5 envelope: --cpuset vio=<4 cores> capped at 2.4 GHz by the host, quota %g (default)'%PI5_VIO_CPUS)
    a=p.parse_args()
    import os
    cpusets=parse_cpusets(a.cpuset,os.cpu_count() or 1);vio_cpus=validate_vio_cpus(a.vio_cpus)
    scenario=dict(profile=a.profile,scenario=a.scenario,gt_abort_m=a.gt_abort_m,
        vision_dropout=dict(after_hover_s=a.dropout_after_hover_s,duration_s=a.dropout_s) if a.scenario=='dropout' else None,
        vio_loss_after_hover_s=a.loss_after_hover_s if a.scenario=='loss' else None)
    if a.route_ne is not None:scenario['route_ne_m']=[float(v) for v in a.route_ne.split(',')]
    if a.route_gpx is not None:
        from gpx_route import read_gpx, waypoints
        scenario['route_wps_m'],report=waypoints(read_gpx(a.route_gpx))
        report['gpx_sha256']=hashlib.sha256(a.route_gpx.read_bytes()).hexdigest();report['gpx']=a.route_gpx.name
        scenario['route_source']=report
        print('TRACK from %s: %d fixes -> %d waypoints, scale %.2f, path %.1f m'%(
            a.route_gpx.name,report['fixes'],report['waypoints'],report['scale'],report['path_m']))
    limits,_=scenario_parameters(scenario)
    points=route_points(scenario)
    if points is not None:
        lat0,lon0,_=map(float,a.origin.split(','))
        print('ROUTE: A = takeoff %.7f,%.7f, %.0f m AGL'%(lat0,lon0,limits['target_alt_m']))
        for i,(north,east) in enumerate(points,1):
            print('  %s%d = %+.2f m north, %+.2f m east = %.7f,%.7f'%('B' if i==len(points) else 'P',i,north,east,
                lat0+north/111319.5,lon0+east/(111319.5*math.cos(math.radians(lat0)))))
    # User decision 2026-12-11: F1 flights tolerate ONE image-quality rejection (audit C2);
    # near the ground at takeoff one rejected frame plus readiness hysteresis hit the 500 ms watchdog.
    tolerate=a.tolerate_single_rejection or a.profile in ('f1','f1h5','f1route','f1track')
    total=limits['total_s']
    baseline,permit=verify_proof(a.fusion_proof)
    candidate=load_candidate(a.runtime_candidate);vio=validate_vio_dir(a.vio_dir)
    origin=list(map(float,a.origin.split(',')))
    if candidate['firmware_sha256']!=permit['firmware_sha256'] or origin_values(origin)!=permit['origin']:
        raise ValueError('Flight firmware/origin differ from validated DISARMED baseline')
    if not a.execute_simulation_flight:
        print('OFFLINE ADMISSION ONLY; no containers/ARM/flight. Linux live preflight remains required.');return
    if sys.platform!='linux':raise ValueError('Execution requires the separately approved Linux NVIDIA host')
    # Preparation only; this never invokes the DISARMED validation runtime.
    subprocess.run([sys.executable,'-B',str(ROOT/'launch_phase1.py'),'--run-id',a.run_id,
        '--runtime-candidate',str(a.runtime_candidate),'--vio-dir',str(vio),'--gpu-mode','nvidia',
        '--isolated-imu','--simulation-disarmed-vision','--simulation-origin='+a.origin],check=True,timeout=30)
    run=ROOT/'phase1_runs'/a.run_id
    names={k:'gnss-p1-'+k+'-'+a.run_id for k in ('physics','fcu','vio','transport')}
    compose=['docker','compose','--env-file',str(run/'compose.env'),'-f',str(ROOT/'phase1.compose.yaml'),
             '-f',str(ROOT/'linux_gpu/phase1.gpu.nvidia.yaml')]
    if cpusets or vio_cpus is not None:
        (run/'artifacts/cpuset.override.yaml').write_text(cpuset_override(cpusets,vio_cpus))
        compose+=['-f',str(run/'artifacts/cpuset.override.yaml')]
    owned=None;children=[];handles=[];fixture=False;errors=[];safe_landed=False;monitor=None
    audit=(run/'evidence/flight-host.jsonl').open('x')
    ros='source /opt/ros/jazzy/setup.bash; '
    def command(args,label,timeout=15):
        result=subprocess.run(args,capture_output=True,text=True,timeout=timeout)
        audit.write(json.dumps(dict(command=args,exit=result.returncode,stdout=result.stdout,stderr=result.stderr,host_ns=time.monotonic_ns()))+'\n');audit.flush()
        (run/'evidence'/label).write_text(result.stdout+result.stderr)
        if result.returncode:raise RuntimeError(label+' failed')
        return result.stdout
    def start(label,kind,code):
        f=(run/'evidence'/(label+'.console.txt')).open('x');handles.append(f)
        proc=subprocess.Popen(['docker','exec',names[kind],'bash','-lc',code],stdout=f,stderr=subprocess.STDOUT)
        children.append(proc);return proc
    try:
        command(compose+['up','-d','--no-build','--pull','never'],'flight-compose-up.txt',60)
        owned=json.loads(subprocess.check_output(['docker','inspect',*names.values()],text=True,timeout=10))
        project='gnss-phase1-integrated-'+a.run_id
        if len(owned)!=4 or any(r['Config'].get('Labels',{}).get('com.docker.compose.project')!=project for r in owned):
            owned=None;raise ValueError('Cannot establish owned container identities')
        for kind,cpus in cpusets.items():
            actual=next(r for r in owned if r['Name'].lstrip('/')==names[kind])['HostConfig'].get('CpusetCpus')
            if actual!=cpus:raise ValueError('cpuset of %s is %r, requested %r'%(kind,actual,cpus))
        if vio_cpus is not None:
            quota=next(r for r in owned if r['Name'].lstrip('/')==names['vio'])['HostConfig'].get('CpuQuota')
            if quota!=round(vio_cpus*10000):raise ValueError('VIO cpu_quota is %r, requested %r'%(quota,round(vio_cpus*10000)))
        (run/'evidence/flight-owned.json').write_text(json.dumps(owned,indent=2)+'\n')
        from linux_gpu.run_source_runtime import renderer_preflight
        renderer_preflight(names['physics'],'/usr/share/glvnd/egl_vendor.d/10_nvidia.json',
            lambda cmd,label,timeout:command(cmd,label+'.txt',timeout))
        check=("from pathlib import Path; from vio_source_probe import hardware_renderer; "
               "s=Path('/tmp/render_gl_identity.txt').read_text(); r=hardware_renderer(s); "
               "assert 'vendor=NVIDIA Corporation' in s; assert r in Path('/root/.gz/rendering/ogre2.log').read_text()")
        command(['docker','exec',names['physics'],'python3','-B','-c',check],'flight-renderer.txt')
        command(['docker','exec',names['physics'],'bash','-lc',ros+
            'python3 -B /opt/integration/isolated_blockers/20261109_a/code/probe_experiment.py --run /run/integration --variant integrated --duration 30'],
            'flight-mount.txt',45)
        mount=json.loads((run/'evidence/integrated/summary.json').read_text())
        if mount['mount_status']!='PASS' or not mount['settled_snapshots'] or max(mount['max_angles_deg'])>1 or mount['unexpected_commands']:
            raise ValueError('Actual camera/gimbal mount failed')
        (run/'artifacts/mount_calibration.json').write_text(json.dumps(mount)+'\n')
        simpermit=prepare_permit(run,a.runtime_candidate,origin,approved=True)
        current=json.loads(simpermit.read_text())
        if current['source_hashes']!=permit['source_hashes']:raise ValueError('DISARMED fusion source stack changed')
        proof=a.fusion_proof.resolve()
        plan=dict(schema=1,scope=SCOPE,approved=True,limits=limits,run_id=a.run_id,**scenario,
            reference_nonce=current['reference_nonce'],fusion_proof=str(proof.relative_to(ROOT)),
            fusion_proof_sha256=sha(proof),source_sha256=sha(ROOT/'simulation_flight.py'),
            host_runner_sha256=sha(Path(__file__)),vio_tolerate_single_rejection=tolerate,cpusets=cpusets,vio_cpus=vio_cpus,
            execution_allowed=False,forwarding_enabled=False)
        with (run/'artifacts/flight_plan.json').open('x') as f:json.dump(plan,f,allow_nan=False)
        # Integration-owned visual scene only; no sensor/physics/model change.
        command(['docker','exec',names['vio'],'bash','-lc',ros+
            'python3 -B /opt/integration/vio_ground_fixture.py create --directory /run/integration/artifacts/flight-fixture '+FIXTURES[a.profile]+' --pattern noise'],
            'flight-fixture.txt',30);fixture=True
        camera='/world/iris_runway/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image'
        start('flight-camera','vio',ros+'exec ros2 run ros_gz_bridge parameter_bridge '+camera+'@sensor_msgs/msg/Image[gz.msgs.Image')
        start('flight-mavros','transport',ros+'source /tmp/patch_install/setup.bash; exec /opt/ros/jazzy/lib/mavros/mavros_node --ros-args --params-file /opt/integration/phase1_capture_mavros.yaml')
        start('flight-observer','vio',ros+'exec python3 -B /opt/integration/observe_frame_bridge.py --directory /run/integration/evidence/flight-observer --duration '+str(round(total+40))+' --output-topic /integration/phase1/odometry_enu')
        transport=start('flight-transport','transport',ros+'source /tmp/patch_install/setup.bash; exec python3 -B /opt/integration/phase1_transport.py --run /run/integration --output-name flight-transport --duration '+str(round(total+10))+' --simulation-vision-permit /run/integration/artifacts/simulation_vision_permit.json --simulation-flight-plan /run/integration/artifacts/flight_plan.json')
        transport_started=time.monotonic()
        # The PID file lets the host monitor stop exactly this VIO (loss/GT abort).
        source=start('flight-source','vio',ros+'echo $$ > /run/integration/artifacts/flight-source.pid; exec python3 -B /opt/integration/run_vio_stream.py --vio-dir /opt/vio --output-dir /run/integration/evidence/flight-source --duration '+str(round(total+5))+' --ground-z .001 --mount-calibration /run/integration/artifacts/mount_calibration.json --profile --async-diagnostics --reliable-camera --isolated-imu --min-odom-subscribers 2 --min-epoch-subscribers 1'
            +(' --tolerate-single-rejection' if tolerate else ''))
        source_started=time.monotonic()
        # Current-boot aiding is proven independently from the transport's wire
        # counters. No FCU commands/connections; bounded, immutable log snapshots.
        witness_end=time.monotonic()+35;attempt=0;ready=False
        while transport.poll() is None and time.monotonic()<witness_end:
            bins=sorted((run/'state/fcu/logs').glob('*.BIN'))
            if bins:
                attempt+=1;snapshot=run/'evidence'/('current-fusion-'+str(attempt)+'.BIN')
                with bins[-1].open('rb') as raw:data=raw.read(32*1024*1024+1)
                if len(data)>32*1024*1024:raise ValueError('Current DataFlash snapshot memory bound exceeded')
                with snapshot.open('xb') as f:f.write(data)
                try:
                    records=decode_dataflash(snapshot)
                    trace=run/'evidence/applied.csv'
                    with trace.open('rb') as raw:
                        raw.seek(max(0,trace.stat().st_size-8192));tail=raw.read()
                    lines=tail.split(b'\n')[:-1]
                    latest_applied=int(lines[-1].split(b',')[4])*1000
                    attestation=current_fusion_attestation(records,current,snapshot,latest_applied)
                except (ValueError,EOFError,struct.error) as exc:
                    audit.write(json.dumps(dict(current_fusion='NOT READY',snapshot=snapshot.name,reason=str(exc)))+'\n');audit.flush()
                else:
                    pending=run/'artifacts/current_fusion_ready.pending'
                    with pending.open('x') as f:json.dump(attestation,f)
                    pending.replace(run/'artifacts/current_fusion_ready.json')
                    ready=True;break
            time.sleep(.5)
        if not ready:raise RuntimeError('Current-boot live fusion NOT VERIFIED; ARM remains blocked')
        def stop_vio(reason):
            pid=int((run/'artifacts/flight-source.pid').read_text())
            command(['docker','exec',names['vio'],'kill','-TERM',str(pid)],'flight-vio-stop.txt')
        monitor=FlightMonitor(run,scenario,stop_vio)
        monitor.start()
        transport.wait(timeout=max(1,total+15-(time.monotonic()-transport_started)))
        monitor.stop()
        result=json.loads((run/'evidence/flight-transport/flight_result.json').read_text())
        safe_landed=result.get('landed_disarmed_confirmed') is True
        result['monitor']=monitor.summary()
        if a.scenario=='loss':
            # Expected outcome: the closed interlock lands at once; the flight is not PASS.
            if (not safe_landed or monitor.errors or monitor.stopped is None or monitor.stopped['reason']!='planned VIO loss'
                    or result.get('status')!='FAIL' or not result.get('reason')):
                raise RuntimeError('VIO loss did not end in a confirmed LAND; evidence retained: '+json.dumps(result))
            result['scenario_outcome']='SAFE_LAND_AFTER_VIO_LOSS'
            source.wait(timeout=max(1,total+20-(time.monotonic()-source_started)))
        else:
            if transport.returncode or result['status']!='PASS' or monitor.stopped is not None or monitor.errors:
                raise RuntimeError('Flight failed; LAND/STOP evidence retained: '+json.dumps(result))
            # Allow the bounded source to finish/export normally while DISARMED.
            source.wait(timeout=max(1,total+20-(time.monotonic()-source_started)))
            if source.returncode:raise RuntimeError('Flight source export incomplete')
        print(json.dumps(result))
    finally:
        if monitor is not None:monitor.stop()
        if fixture and safe_landed:
            try:command(['docker','exec',names['vio'],'bash','-lc',ros+'python3 -B /opt/integration/vio_ground_fixture.py remove --directory /run/integration/artifacts/flight-fixture'],'flight-fixture-remove.txt')
            except (OSError,RuntimeError,subprocess.SubprocessError) as exc:errors.append(str(exc))
        # STOP is a simulation containment action, never an airborne FCU DISARM.
        order=('transport','vio','fcu','physics') if safe_landed else ('fcu','physics','transport','vio')
        for kind in order:
            try:
                row=next(r for r in (owned or []) if r['Name'].lstrip('/')==names[kind])
                current=json.loads(subprocess.check_output(['docker','inspect',names[kind]],text=True,timeout=10))[0]
                if current['Id']!=row['Id']:raise ValueError('Container replaced; no signal sent')
                command(['docker','stop','--time','8' if safe_landed else '2',row['Id']],'flight-stop-'+kind+'.txt',15)
                final=json.loads(subprocess.check_output(['docker','inspect',row['Id']],text=True,timeout=10))[0]
                if final['State']['Running']:raise ValueError('Container still running')
            except (OSError,ValueError,StopIteration,RuntimeError,subprocess.SubprocessError) as exc:errors.append(str(exc))
        for proc in children:
            try:proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.terminate()
                try:proc.wait(timeout=2)
                except subprocess.TimeoutExpired:proc.kill();proc.wait(timeout=2)
        for f in handles:f.close()
        audit.write(json.dumps(dict(cleanup='INCOMPLETE' if errors else 'STOPPED_OWN_SIMULATION',errors=errors))+'\n');audit.close()
        if errors:raise RuntimeError('Simulation STOP/cleanup incomplete: '+repr(errors))


if __name__=='__main__':main()
