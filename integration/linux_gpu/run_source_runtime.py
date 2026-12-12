"""NEW NVIDIA source-only runtime, then optionally the existing bounded probe.

Startup belongs here, never in run_vio_source_probe.sh. No MAVROS/ExternalNav,
flight, navigation changes, reuse, rename, image pull/build or container removal.
Always stop only this Compose project's recorded container IDs in finally.
"""
import argparse
import json
from pathlib import Path, PurePosixPath
import shlex
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from linux_gpu import run_camera, prepare_vio
from heartbeat_test_owner import ContainerIdentity, DockerByIdentity


def recorded_command(evidence, audit, cmd, label, timeout=30):
    """Keep separate streams, including partial output on timeout/launch failure."""
    stdout=label+'.txt';stderr=label+'.stderr.txt'
    record=dict(command=cmd,label=label,host_start=time.monotonic(),exit=None,
                stdout=stdout,stderr=stderr)
    try:
        with (evidence/stdout).open('x') as out, (evidence/stderr).open('x') as err:
            answer=subprocess.run(cmd,stdout=out,stderr=err,timeout=timeout)
            record['exit']=answer.returncode
    except Exception as exc:
        record['error']=type(exc).__name__+': '+str(exc)
        record['timed_out']=isinstance(exc,subprocess.TimeoutExpired)
        raise RuntimeError(label+' failed: '+record['error']+'; STOP, evidence retained') from exc
    finally:
        record['host_end']=time.monotonic()
        audit.write(json.dumps(record)+'\n');audit.flush()
    if answer.returncode:
        raise RuntimeError(f'{label} failed (exit {answer.returncode}); STOP, evidence retained')


def renderer_checks(egl_vendor):
    """One operation per label; file checks need no implicit ROS setup shell."""
    vendor_check='''import json, os, sys
from pathlib import Path
p=Path(sys.argv[1])
print(json.dumps(dict(path=str(p), symlink=p.is_symlink(),
    symlink_target=os.readlink(p) if p.is_symlink() else None,
    resolved=str(p.resolve()), is_file=p.is_file())), flush=True)
if not p.is_file():
    raise SystemExit('NVIDIA EGL vendor JSON missing or symlink target unavailable: '+str(p))
'''
    plugin_check='''import json, sys
from pathlib import Path
p=Path(sys.argv[1]);actual=p.read_bytes().rstrip(b'\\n').decode('ascii');expected=sys.argv[2]
print(json.dumps(dict(path=str(p), actual=actual, expected=expected)), flush=True)
if actual != expected:
    raise SystemExit('ArduPilot Gazebo plugin commit mismatch')
'''
    availability_check='''import json, sys, time
from pathlib import Path
p=Path(sys.argv[1]);deadline=time.monotonic()+float(sys.argv[2])
def ready():
    return p.is_file() and p.stat().st_size>0
while not ready() and time.monotonic()<deadline:
    time.sleep(.1)
print(json.dumps(dict(path=str(p), is_file=p.is_file(),
    bytes=p.stat().st_size if p.is_file() else None)), flush=True)
if not ready():
    raise SystemExit('Required renderer evidence missing or empty: '+str(p))
sys.stdout.flush()
sys.stdout.buffer.write(p.read_bytes())
'''
    return [
        ('source-renderer-ros-environment',['bash','-lc',
            'set -e; source /opt/ros/jazzy/setup.bash; printf "ROS environment setup completed\\n"']),
        ('source-renderer-egl-vendor',['python3','-B','-c',vendor_check,egl_vendor]),
        ('source-renderer-plugin-provenance',['python3','-B','-c',plugin_check,
            '/opt/phase1/plugin-commit.txt','f116b03552d05c8d0b0bed5ed67033a1183121d1']),
        ('source-renderer-gimbal-sdf',['cmp',
            '/opt/ardupilot_gazebo/models/gimbal_small_3d/model.sdf',
            '/run/integration/evidence/integrated_gimbal_original.sdf']),
        ('source-renderer-identity',['python3','-B','-c',availability_check,
            '/tmp/render_gl_identity.txt','10']),
        ('source-renderer-ogre-log',['python3','-B','-c',availability_check,
            '/root/.gz/rendering/ogre2.log','0']),
    ]


def renderer_preflight(physics, egl_vendor, call):
    # Keep the original 20s overall command budget and 10s identity wait.
    deadline=time.monotonic()+20
    for label,command in renderer_checks(egl_vendor):
        remaining=deadline-time.monotonic()
        if remaining<=0:
            raise RuntimeError(label+' blocked: renderer preflight 20s budget exhausted')
        call(['docker','exec',physics,*command],label,remaining)


def check_host_egl_vendor(filename):
    """Read only; never create a missing bind source or accept an empty descriptor."""
    path=Path(filename)
    try:
        if not path.is_file():raise FileNotFoundError(str(path))
        text=path.read_text()
    except FileNotFoundError as exc:
        raise ValueError('Host NVIDIA EGL vendor JSON missing or not a regular file: '+str(path)) from exc
    except (OSError,UnicodeError) as exc:
        raise ValueError('Host NVIDIA EGL vendor JSON unreadable: '+str(path)+': '+str(exc)) from exc
    def invalid_constant(value):raise ValueError('Non-JSON constant: '+value)
    try:
        descriptor=json.loads(text,parse_constant=invalid_constant)
    except ValueError as exc:
        raise ValueError('Host NVIDIA EGL vendor JSON invalid: '+str(path)+': '+str(exc)) from exc
    icd=descriptor.get('ICD') if isinstance(descriptor,dict) else None
    if not isinstance(icd,dict) or not isinstance(icd.get('library_path'),str) or not icd['library_path'].strip():
        raise ValueError('Host NVIDIA EGL vendor JSON invalid: require ICD.library_path: '+str(path))


def prepare(run_id, camera_image, fcu_image, egl_vendor, domain):
    if (not PurePosixPath(egl_vendor).is_absolute() or '..' in PurePosixPath(egl_vendor).parts
            or not egl_vendor.endswith('.json') or any(c not in '/._-abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789' for c in egl_vendor)):
        raise ValueError('Require explicit absolute NVIDIA EGL vendor JSON path inside container')
    if type(domain) is not int or not 1 <= domain <= 232:
        raise ValueError('Require dedicated ROS domain 1..232')
    check_host_egl_vendor(egl_vendor)
    run = run_camera.prepare(run_id, 'nvidia', camera_image, fcu_image, 30)
    prepare_vio.export(run/'artifacts/vio')  # Separate pinned dependency; never vio/.
    # Identity of this NEW FCU is explicit, not guessed from the first sender.
    with (run/'artifacts/camera.parm').open('a') as out:
        out.write('SYSID_THISMAV 1\n')
    # Reap orphaned probe descendants before the shell checks that their PGID is gone.
    override = dict(services=dict(physics=dict(init=True, gpus='all', volumes=[dict(
        type='bind',source=egl_vendor,target=egl_vendor,read_only=True,
        bind=dict(create_host_path=False))], environment={
        'LIBGL_ALWAYS_SOFTWARE':'0', 'NVIDIA_VISIBLE_DEVICES':'all',
        'NVIDIA_DRIVER_CAPABILITIES':'graphics,utility,compute',
        '__EGL_VENDOR_LIBRARY_FILENAMES':egl_vendor, '__GLX_VENDOR_LIBRARY_NAME':'nvidia',
        'ROS_DOMAIN_ID':str(domain), 'GNSS_EXPECTED_SYSTEM':'1', 'GNSS_EXPECTED_COMPONENT':'1'})))
    # JSON is valid YAML; no dependency on PyYAML for preparation.
    (run/'device.override.yaml').write_text(json.dumps(override, indent=2)+'\n')
    plan = dict(decision='HOLD',execution_allowed=False,forwarding_enabled=False,
        run_id=run_id,partition='gnss-gpu-'+run_id,ros_domain=domain,
        names=['gnss-gpu-physics-'+run_id,'gnss-gpu-fcu-'+run_id],
        expected_system=1,expected_component=1,egl_vendor=egl_vendor,
        vio_commit=prepare_vio.PIN,scope='DISARMED source-only; no transport/FCU vision route')
    (run/'SOURCE_RUNTIME.json').write_text(json.dumps(plan,indent=2)+'\n')
    preparation=json.loads((run/'PREPARATION.json').read_text())
    preparation.pop('duration_s',None)
    preparation.update(scope=plan['scope'],source_exec_bound_s=240)
    (run/'PREPARATION.json').write_text(json.dumps(preparation,indent=2)+'\n')
    return run,plan


def owned_ids(records, project, names):
    """All ownership checks before any stop; do not trust a name alone."""
    if len(records)!=len(names) or {r['Name'].lstrip('/') for r in records}!=set(names):
        raise RuntimeError('Unexpected runtime container set')
    ids=[]
    for row in records:
        if (row['Config'].get('Labels',{}).get('com.docker.compose.project')!=project or
                row['HostConfig']['RestartPolicy']['Name']!='no'):
            raise RuntimeError('Unexpected container owner/restart policy')
        ids.append(row['Id'])
    return ids


def validate_runtime(records, plan, run):
    ids=owned_ids(records,plan['partition'],plan['names'])
    physics,fcu=({r['Name'].lstrip('/'):r for r in records}[name] for name in plan['names'])
    if (physics['HostConfig']['NanoCpus']!=3_000_000_000 or
            set(physics['NetworkSettings']['Networks'])!={plan['partition']} or
            fcu['HostConfig']['NetworkMode']!='container:'+physics['Id']):
        raise RuntimeError('Wrong CPU/network namespace contract')
    for row in records:
        if row['HostConfig'].get('PortBindings') or row['HostConfig'].get('PublishAllPorts'):
            raise RuntimeError('Runtime must not publish host ports')
        mounts={m['Destination']:m for m in row['Mounts']}
        if (mounts['/opt/integration']['Source']!=str(ROOT) or mounts['/opt/integration']['RW'] or
                mounts['/run/integration']['Source']!=str(run) or not mounts['/run/integration']['RW']):
            raise RuntimeError('Wrong source/state mounts')
    vendor=next((m for m in physics['Mounts'] if m['Destination']==plan['egl_vendor']),None)
    if not vendor or vendor.get('Type')!='bind' or vendor['Source']!=plan['egl_vendor'] or vendor['RW'] is not False:
        raise RuntimeError('Missing or non-read-only physics NVIDIA EGL vendor JSON bind mount')
    env=dict(v.split('=',1) for v in physics['Config']['Env'])
    if any(env.get(k)!=v for k,v in {
            'GZ_PARTITION':plan['partition'],'ROS_DOMAIN_ID':str(plan['ros_domain']),
            '__EGL_VENDOR_LIBRARY_FILENAMES':plan['egl_vendor'],
            'GNSS_EXPECTED_SYSTEM':'1','GNSS_EXPECTED_COMPONENT':'1'}.items()):
        raise RuntimeError('Wrong partition/domain/EGL/expected-source environment')
    return ids


def stop_owned(names, project, evidence, call, initial_records, before_stop=None, drain=True, interrupts=None):
    """Legacy runtime correction, NOT Stage 1 independent recovery.

    Original full IDs are mandatory. Inspect errors/unknown final state never
    mean stopped. Stage 1's separate controller owns its single global deadline;
    this legacy launcher still has its original per-operation bounds.
    An interruption (SIGTERM/Ctrl+C) never skips an owned stop: it is
    re-raised after all of them, or appended to `interrupts` for the caller
    to re-raise once its own cleanup bookkeeping is written.
    """
    if not initial_records:raise RuntimeError('INCOMPLETE: original container IDs unavailable')
    owned_ids(initial_records,project,names)
    identities=[ContainerIdentity.capture(row) for row in initial_records]
    docker=DockerByIdentity();records=[];errors=[];interrupted=None
    # Check the ENTIRE expected set before acting. A same-name replacement must
    # not be adopted, even if its Compose label/restart policy match.
    for identity in identities:
        try:records.append(docker.verify(identity,time.monotonic_ns()+10_000_000_000))
        except Exception:raise
        except BaseException as exc:  # interrupted: verify once more, the owned stop still follows
            errors.append('INCOMPLETE: owned verify interrupted: '+type(exc).__name__)
            interrupted=interrupted or exc
            records.append(docker.verify(identity,time.monotonic_ns()+10_000_000_000))
    owned_ids(records,project,names)
    for row in records:
        if interrupted is not None:break  # stop now; logs are evidence only
        try:call(['docker','logs',row['Id']],'source-log-'+row['Name'].lstrip('/'))
        except Exception as exc:errors.append(str(exc))
        except BaseException as exc:
            errors.append('INCOMPLETE: owned logs interrupted: '+type(exc).__name__)
            interrupted=exc
    if before_stop is not None:
        # SITL stop protocol (e1_gate/sitl_stop.py): drain the FCU log, stop the
        # FCU by full ID and attest. Neither its failure nor an interruption
        # (SIGTERM/Ctrl+C) prevents the owned stop below. drain=False (checks
        # did not complete) stops at once without waiting for log coverage.
        try:before_stop(records,drain and interrupted is None)
        except Exception as exc:errors.append('INCOMPLETE: SITL stop protocol: '+str(exc))
        except BaseException as exc:
            errors.append('INCOMPLETE: SITL stop protocol interrupted: '+type(exc).__name__)
            interrupted=interrupted or exc
    for identity in reversed(identities):
        container=identity.full_id
        try:
            docker.verify(identity,time.monotonic_ns()+10_000_000_000)
            call(['docker','stop','--timeout','8',container],'source-stop-'+container[:12],25)
        except BaseException as exc:
            if isinstance(exc,Exception):errors.append(str(exc))
            else:
                errors.append('INCOMPLETE: owned stop interrupted: '+type(exc).__name__)
                interrupted=interrupted or exc
            # Even a full evidence filesystem must not prevent an owned stop.
            # Revalidate identity again; never retry via a container name.
            try:docker.stop(identity,time.monotonic_ns()+25_000_000_000)
            except Exception as retry:errors.append('Fallback stop failed: '+str(retry))
            except BaseException as retry:
                errors.append('INCOMPLETE: fallback stop interrupted: '+type(retry).__name__)
                interrupted=interrupted or retry
    final_records=[]
    for identity in identities:
        try:
            final=docker.verify(identity,time.monotonic_ns()+10_000_000_000)
            final_records.append(final)
            state=final['State']
            if (any(state.get(key) is True for key in ('Running','Paused','Restarting')) or
                    type(state.get('Pid')) is int and state['Pid']>0):
                errors.append('FAIL: surviving container: '+identity.full_id)
            elif (any(state.get(key) is not False for key in ('Running','Paused','Restarting')) or
                    state.get('Pid')!=0):
                errors.append('INCOMPLETE terminal container state: '+identity.full_id)
        except Exception as exc:errors.append('INCOMPLETE final inspect: '+str(exc))
    (evidence/'source-owned-final.json').write_text(json.dumps(final_records,indent=2)+'\n')
    if interrupted is not None:
        if interrupts is None:raise interrupted
        interrupts.append(interrupted)
    return errors


def cleanup_status(errors):
    """An observed violation remains FAIL even if other evidence is missing."""
    if any(error.startswith('FAIL:') for error in errors):return 'FAIL'
    return 'INCOMPLETE' if errors else 'PASS'


def probe_command(run_id, duration_s=60):
    """Probe shell command and its exec timeout; 60 s keeps the reviewed 240 s bound."""
    if type(duration_s) is not int or not 60 <= duration_s <= 300:
        raise ValueError('probe duration must be an integer 60..300 s')
    return ('PROBE_DURATION_S='+str(duration_s)+' bash /opt/integration/run_vio_source_probe.sh '+
            shlex.quote(run_id)+' /run/integration/artifacts/vio'), duration_s+180


CGROUP_FILES=('cpu.stat','cpu.max','memory.current','memory.peak','memory.max','memory.events','memory.stat',
              'memory.pressure','io.pressure','cpu.pressure')


def cgroup_snapshot(names,evidence,label,run=subprocess.run):
    """Diagnostics only: each container's own cgroup files to cgroup-<label>-<name>.txt.

    Never raises and never changes a verdict (a missing file, e.g. memory.peak on
    an older kernel, is recorded as such).
    """
    code='for f in '+' '.join(CGROUP_FILES)+'; do echo "== $f"; cat /sys/fs/cgroup/$f 2>&1; done'
    for name in names:
        try:
            out=run(['docker','exec',name,'sh','-c',code],capture_output=True,text=True,timeout=10)
            text=out.stdout+out.stderr
        except (OSError,subprocess.SubprocessError) as exc:
            text='snapshot failed: '+str(exc)
        try:(evidence/('cgroup-'+label+'-'+name+'.txt')).write_text(text)
        except OSError:pass


def execute(run, plan, compose, run_probe, probe_duration_s=60, before_stop=None):
    # Recheck immediately before Docker operations; preparation is not a lease.
    check_host_egl_vendor(plan['egl_vendor'])
    names=plan['names'];physics,fcu=names;project=plan['partition']
    # Pre-existing names/networks cause HOLD before any service is started.
    for kind,name in [('container',n) for n in names]+[('network',project)]:
        if subprocess.run(['docker',kind,'inspect',name],capture_output=True).returncode==0:
            raise RuntimeError('Refuse pre-existing resource: '+name)
    evidence=run/'evidence'
    result=dict(decision='HOLD',execution_allowed=False,forwarding_enabled=False,
                startup='BLOCKED',vio_source='NOT TESTED',cleanup='NOT TESTED')
    audit=(evidence/'source-runtime-commands.jsonl').open('x')
    def call(cmd,label,timeout=30):
        recorded_command(evidence,audit,cmd,label,timeout)
    def shell(code,label,timeout=30):
        call(['docker','exec',physics,'bash','-lc','set -e; source /opt/ros/jazzy/setup.bash; '+code],label,timeout)
    attempted=False;initial_records=None;completed=False;pending=[]
    try:
        images=[]
        for name in (json.loads((run/'PREPARATION.json').read_text())[k] for k in ('camera_image','fcu_image')):
            info=json.loads(subprocess.check_output(['docker','image','inspect',name],text=True))[0]
            if (info['Os'],info['Architecture'])!=('linux','amd64'):
                raise RuntimeError('Linux amd64 image required: '+name)
            images.append(info)
        (evidence/'source-images.json').write_text(json.dumps(images,indent=2)+'\n')
        attempted=True
        call(compose+['up','-d','--no-build','--pull','never'],'source-up',60)
        records=json.loads(subprocess.check_output(['docker','inspect',*names],text=True))
        # Record original immutable IDs before any later validation can fail.
        initial_records=records
        (evidence/'source-owned-before.json').write_text(json.dumps(records,indent=2)+'\n')
        validate_runtime(records,plan,run)
        network=json.loads(subprocess.check_output(['docker','network','inspect',project],text=True))[0]
        if not network['Internal']:raise RuntimeError('Internal Docker network required')
        if any(not r['State']['Running'] for r in records):raise RuntimeError('Runtime exited at startup')
        imports=("import sys; sys.path.insert(0,'/run/integration/artifacts/vio'); "
                 "import cv2, numpy, rclpy, gz.transport13; "
                 "from gz.msgs10.image_pb2 import Image; "
                 "from sensor_msgs.msg import Imu; from rosgraph_msgs.msg import Clock; "
                 "from nav_msgs.msg import Odometry; "
                 "import vio_core, vio_frontend, vio_ros_source, vio_ros_out; print('Source imports available')")
        shell('command -v setsid; command -v ps; test -x /opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge; '
              'python3 -B -c '+shlex.quote(imports),'source-dependencies')
        # Build identity, actual model and vendor path must match this experiment.
        call(['docker','exec',fcu,'bash','-lc',
            'set -e; test "$(cat /opt/phase1/ardupilot-commit.txt)" = 9279df6191a772c098b2e4797c95ac954f258d88; '
            'sha256sum -c /opt/phase1/firmware.sha256; cat /opt/phase1/parser-tests.txt; '
            "grep -F '[  PASSED  ] 5 tests.' /opt/phase1/parser-tests.txt"], 'source-firmware')
        renderer_preflight(physics,plan['egl_vendor'],call)
        # Compare the active context with its own Ogre log, not another diagnostic.
        code=("import sys; sys.path.insert(0,'/opt/integration'); from pathlib import Path; "
              "from vio_source_probe import hardware_renderer; "
              "s=Path('/tmp/render_gl_identity.txt').read_text(); r=hardware_renderer(s); "
              "assert 'vendor=NVIDIA Corporation' in s; "
              "assert r in Path('/root/.gz/rendering/ogre2.log').read_text(); print(r)")
        shell('python3 -B -c '+shlex.quote(code),'source-gpu-check')
        heartbeat='python3 -B /opt/integration/linux_gpu/verified_disarmed.py --expected-system 1 --expected-component 1 --directory '
        shell(heartbeat+'/run/integration/evidence/source-disarmed-before','source-disarmed-before',12)
        # Set only the reviewed gimbal topics in this NEW partition. No world pause.
        for axis,value in (('yaw',.000796326795),('roll',-.000796326795),('pitch',1.570796326795)):
            shell('gz topic -t /gimbal/cmd_'+axis+' -m gz.msgs.Double -p '+shlex.quote('data: '+str(value)), 'source-gimbal-'+axis)
        time.sleep(8)
        shell('gz topic -l','source-topic-list')
        advertised=set((evidence/'source-topic-list.txt').read_text().splitlines())
        for label,topic in (
                ('camera','/world/iris_runway/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image'),
                ('imu','/world/iris_runway/model/iris_with_gimbal/model/iris_with_standoffs/link/imu_link/sensor/imu_sensor/imu'),
                ('clock','/clock'),('pose','/world/iris_runway/dynamic_pose/info')):
            if topic not in advertised:raise RuntimeError('Missing native topic: '+topic)
            shell('gz topic -i -t '+shlex.quote(topic),'source-topic-'+label)
        # No ROS bridges yet: probe requires an unused domain and owns /clock.
        shell('ros2 topic list -t','source-ros-before')
        shell('mkdir /run/integration/evidence/source-preflight; python3 -B /opt/integration/vio_source_probe.py preflight '
              '--directory /run/integration/evidence/source-preflight --vio-dir /run/integration/artifacts/vio','source-preflight',15)
        result['startup']='PASS'
        if run_probe:
            result['vio_source']='FAIL'
            cgroup_snapshot(names,evidence,'before-probe')
            try:
                # This script starts NOTHING; simulator is already verified above.
                command,timeout=probe_command(plan['run_id'],probe_duration_s)
                shell(command,'source-probe',timeout)
                result['vio_source']='PASS'
            finally:
                cgroup_snapshot(names,evidence,'after-probe')
                call(['docker','cp',physics+':/tmp/gnss-vio-source-'+plan['run_id'],str(evidence/'source-probe')], 'source-copy',30)
        shell(heartbeat+'/run/integration/evidence/source-disarmed-after','source-disarmed-after',12)
        completed=True
    except BaseException as exc:
        result['error']=str(exc)
        raise
    finally:
        errors=[]
        if attempted:
            try:
                errors=stop_owned(names,project,evidence,call,initial_records,before_stop,
                                  drain=completed,interrupts=pending)
            except Exception as exc:errors.append(str(exc))
        result['cleanup']=cleanup_status(errors)
        result['cleanup_errors']=errors
        (evidence/'SOURCE_RUNTIME_RESULT.json').write_text(json.dumps(result,indent=2)+'\n')
        audit.close()
        if pending:raise pending[0]
        if errors:raise RuntimeError('Owned runtime cleanup '+result['cleanup']+': '+str(errors))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-id',required=True)
    parser.add_argument('--camera-image',default='gnss-phase1-camera:linux-gpu')
    parser.add_argument('--fcu-image',default='gnss-phase1-sitl:linux-gpu')
    parser.add_argument('--egl-vendor-file',required=True,help='Readable host NVIDIA EGL JSON, bound read-only at the same container path')
    parser.add_argument('--ros-domain',type=int,default=123)
    parser.add_argument('--execute',action='store_true')
    parser.add_argument('--probe',action='store_true',help='After startup PASS invoke the existing OFF/ON/OFF probe')
    parser.add_argument('--probe-duration-s',type=int,default=60,help='Source capture seconds for --probe (60..300)')
    args=parser.parse_args()
    if args.probe and not args.execute:parser.error('--probe requires --execute')
    try:probe_command('check',args.probe_duration_s)
    except ValueError as exc:parser.error(str(exc))
    if args.execute and sys.platform!='linux':parser.error('Linux NVIDIA runtime required')
    run,plan=prepare(args.run_id,args.camera_image,args.fcu_image,args.egl_vendor_file,args.ros_domain)
    compose=['docker','compose','--env-file',str(run/'compose.env'),'-f',str(ROOT/'linux_gpu/camera.compose.yaml'),'-f',str(run/'device.override.yaml')]
    with (run/'artifacts/source-resolved-compose.yaml').open('x') as out:
        subprocess.run(compose+['config'],stdout=out,check=True)
    print(str(run),flush=True)
    if args.execute:
        def interrupted(*_):raise KeyboardInterrupt('Interrupted')
        signal.signal(signal.SIGTERM,interrupted)
        execute(run,plan,compose,args.probe,args.probe_duration_s)
    else:print('PREPARED ONLY; execution_allowed=false; forwarding_enabled=false')


if __name__=='__main__':main()
