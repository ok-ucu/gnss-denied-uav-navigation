"""One real ROS -> patched MAVROS -> wire interlock, CAPTURE ONLY by default.

By default only MAVROS TIMESYNC packets may reach the new FCU. This probe also sends its
own fixed read-only parameter queries and SYSTEM_TIME requests. There is no
default vision route. --simulation-vision-permit enables only an explicitly
inspected DISARMED Gazebo/SITL namespace, never production/flight authority.
Persistent stores survive restart. MAVROS still connects ONLY to this interlock.
"""
import argparse
from collections import OrderedDict
import hashlib
import importlib.util
import json
from pathlib import Path
import signal
import os
import socket
import time
from stage_timing import activate,sample,stage,mark,FaultFile,AsyncAudit
from skip_log import SkipLog
import vio_latency_contract as contract
import uuid

from physics_clock_mapping import AppliedClockMapping,PATCHED_SHA
from navigation_lifecycle import NavigationLifecycle
from navigation_egress import VisionEgress
from vio_frame_bridge import convert
from vio_adapter import convert_pair,expand_upper_triangle,validate_covariance


def fcu_allowed(kind):
    return kind=='TIMESYNC'


def heartbeat_fresh(last_fcu_ns,current_fcu_ns):
    """Three nominal 1Hz FCU heartbeat periods, in FCU simulation time.

    At RTF < 1, three host seconds need not contain even one FCU second.
    Applied-clock and ROS watchdogs still enforce their HOST deadlines; this
    additional availability check never extends a vision permission.
    """
    return (type(last_fcu_ns) is int and type(current_fcu_ns) is int
            and 0<=current_fcu_ns-last_fcu_ns<=3_000_000_000)


def ready_datagrams(sock,limit=64):
    """Drain a bounded ready batch before ROS callbacks/file work can intervene.

    Each timestamp is a userspace receive event, NOT NIC/kernel arrival time.
    Remaining datagrams wait for the next iteration and retain their original
    permission deadlines. No packet is retimestamped or granted extra time.
    """
    for _ in range(limit):
        try:data,_=sock.recvfrom(65535)
        except BlockingIOError:return
        yield data,time.monotonic_ns()


def common_watermark(anchors,ros_clock_ns):
    """Newest APPLIED anchor also observed by ROS, not necessarily newest AP anchor."""
    if ros_clock_ns is None:return None
    return next((a for a in reversed(anchors) if a['source_ns']<=ros_clock_ns),None)


def prepared_firmware_digest(run,identity,simulation_route=None):
    if identity.get('runtime_admitted',True) is not True and simulation_route is None:
        raise ValueError('Runtime candidate is not admitted; capture transport remains closed')
    binary=(run/'artifacts/arducopter') if 'firmware_sha256' in identity else Path('/opt/integration/isolated_blockers/20261109_a/evidence/arducopter_patched')
    digest=hashlib.sha256(binary.read_bytes()).hexdigest()
    if 'firmware_sha256' in identity and identity['firmware_sha256']!=digest:
        raise ValueError('Prepared firmware changed')
    if simulation_route is not None and not simulation_route.accepts_firmware(digest):
        raise ValueError('Simulation firmware pin mismatch')
    return digest


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',type=Path,required=True)
    p.add_argument('--duration',type=float,default=150)
    p.add_argument('--output-name',default='transport')
    p.add_argument('--initialize-capture-reference',help='Explicit NEW diagnostic reference UUID; never FCU authorization')
    p.add_argument('--fault-file',type=Path,help='Labelled local capture fault control')
    p.add_argument('--mavros-pid-file',type=Path,help='Owned local MAVROS PID, monitored fail-closed on process death')
    p.add_argument('--simulation-vision-permit',type=Path,help='Explicit run-bound DISARMED Gazebo/SITL permit; default has NO vision FCU route')
    p.add_argument('--simulation-flight-plan',type=Path,help='SEPARATE approval: bounded simulation TAKEOFF/HOVER/LAND; requires fusion proof and simulation permit')
    p.add_argument('--clock-only-permit',type=Path,help='AMD64-R1 E3: clock admission for the live-attested firmware; NO vision route')
    p.add_argument('--anchor-start-offset',type=int,help='Clock-only: start reading applied.csv at this line boundary (fresh anchors after reset)')
    p.add_argument('--capture-only-permit',type=Path,help='AMD64-R1 E4: capture for the live-attested firmware; vision is checked on the wire, NEVER forwarded')
    a=p.parse_args()
    if a.capture_only_permit is not None and (a.simulation_vision_permit is not None or a.simulation_flight_plan is not None
            or a.clock_only_permit is not None or a.initialize_capture_reference is not None or a.fault_file is not None):
        p.error('Capture-only route excludes vision forwarding, flight, clock-only, capture reference initialization and fault injection')
    if a.clock_only_permit is not None and (a.simulation_vision_permit is not None or a.simulation_flight_plan is not None
            or a.initialize_capture_reference is not None or a.fault_file is not None):
        p.error('Clock-only route excludes vision, flight, capture authorization and fault injection')
    if a.anchor_start_offset is not None and (a.clock_only_permit is None or a.anchor_start_offset<0):
        p.error('--anchor-start-offset requires --clock-only-permit and a non-negative offset')
    if a.simulation_flight_plan is not None and a.simulation_vision_permit is None:
        p.error('Simulation flight cannot bypass the inspected vision boundary')
    if Path(a.output_name).name!=a.output_name:raise ValueError('Output name must be a basename')
    out=a.run/'evidence'/a.output_name;out.mkdir(exist_ok=False)
    recorder=activate(out/'stages.jsonl')
    fault_control=FaultFile(a.fault_file)
    if a.initialize_capture_reference is not None:uuid.UUID(a.initialize_capture_reference)
    (out/'pid').write_text(str(os.getpid()))
    identity=json.loads((a.run/'artifacts/run_identity.json').read_text())
    simulation=None;flight=None
    if a.simulation_vision_permit is not None:
        if a.initialize_capture_reference is not None or a.fault_file is not None:
            raise ValueError('Simulation fusion cannot reuse capture authorization or fault injection')
        from simulation_vision import SimulationVisionRoute
        simulation=SimulationVisionRoute(a.run,a.simulation_vision_permit)
    clock_route=None;probe=None
    if a.clock_only_permit is not None:
        from clock_only_route import ClockOnlyRoute
        clock_route=ClockOnlyRoute(a.run,a.clock_only_permit)
    capture_route=None
    if a.capture_only_permit is not None:
        from capture_only_route import CaptureOnlyRoute
        capture_route=CaptureOnlyRoute(a.run,a.capture_only_permit)
    route=simulation if simulation is not None else clock_route if clock_route is not None else capture_route
    # New preparation binds the exact copied firmware. Historical runs keep
    # their legacy path; neither path admits an unknown hash to the mapper.
    digest=prepared_firmware_digest(a.run,identity,route)
    mapping=AppliedClockMapping(identity['clock_epoch'],digest,simulation_route=route)
    state_directory=Path(os.environ.get('PHASE1_GUARD_STATE_DIR',str(a.run/'state')))
    state_path=state_directory/('capture_reference.json' if route is None or route is capture_route else
                                'simulation_reference.json' if simulation is not None else 'clock_only_reference.json')
    gate=NavigationLifecycle(state_path,mapping)
    egress=VisionEgress(state_path)
    # A used reference means restart: never generate another automatically.
    initial_allowed=not gate.durable.state['used_fcu'] or a.initialize_capture_reference is not None
    spec=importlib.util.spec_from_file_location('wire','/opt/integration/mavros_live_runs/20261108/mavlink_v20.py')
    wire=importlib.util.module_from_spec(spec);spec.loader.exec_module(wire)
    import rclpy
    from rclpy.parameter import Parameter
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from rosgraph_msgs.msg import Clock
    from geometry_msgs.msg import PoseWithCovarianceStamped,TwistWithCovarianceStamped
    from mavros_msgs.msg import TimesyncStatus
    from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy
    # Header times are explicitly mapped below. This wrapper does not use the
    # node clock; avoid a second, unused TimeSource subscription/executor load.
    rclpy.init();node=rclpy.create_node('phase1_capture_only_contract')
    poses=node.create_publisher(PoseWithCovarianceStamped,'/mavros/vision_pose/pose_cov',100)
    speeds=node.create_publisher(TwistWithCovarianceStamped,'/mavros/vision_speed/speed_twist_cov',100)
    converted=node.create_publisher(Odometry,'/integration/phase1/odometry_enu',100)
    logs={name:(out/(name+'.jsonl')).open('x') for name in ('events','wire','mapping','fcuwitness','odom','timesync','params')}
    if a.simulation_flight_plan is not None:logs['flight']=(out/'flight.jsonl').open('x')
    (out/'state_location.json').write_text(json.dumps(dict(path=str(state_path),
        persistence='Compose run-scoped named volume when PHASE1_GUARD_STATE_DIR is set; otherwise legacy run state',
        asynchronous_authorization=False))+'\n')
    raw=(out/'vision.mavlink').open('xb');tcpraw=(out/'fcu_tcp.bin').open('xb')
    audit_writer=AsyncAudit(dict(logs,raw=raw,tcpraw=tcpraw))
    def log(name,**row):
        # Preserve a caller's event time; otherwise stamp the logging receipt.
        audit_writer.put(name,{'host_ns':time.monotonic_ns(),**row})
    # Every odometry sample that is not forwarded names its reason in
    # events.jsonl (event='odometry_skipped'), rate-limited per reason.
    skip_log=SkipLog(lambda row:log('events',**row))
    # Diagnostics only: names samples that exceed a vio_latency_contract reserve.
    contract_log=SkipLog(lambda row:log('events',**row),event='latency_contract_exceeded')
    running=[True];clock=[None,None];pending=OrderedDict();tokens={};expected={};last_odom=[None];last_odom_acquisition=[None]
    stats=dict(odom_received=0,mapped_pairs=0,vision_received=0,validated_capture_packets=0,vision_sent_to_fcu=0,
               control_sent_to_fcu=0,heartbeat=0,armed_samples=0,clock_proof_checks=0,system_time_requests=0,
               anchors_validated=0,fcu_egress={})
    def send_fcu(packet,kind):
        # Every byte this interlock writes to the FCU is counted by purpose.
        tcp.sendall(packet);stats['fcu_egress'][kind]=stats['fcu_egress'].get(kind,0)+1
    def block(reason):
        changed=gate.reason!=reason or not gate.durable.state['blocked']
        if changed:gate.block(reason)
        if not egress.authorization.state['blocked']:egress.block()
        if simulation is not None:simulation.failure=reason
        if changed:log('events',event='latched_closed',reason=reason)
    def stop(*_):
        if flight is not None:flight.emergency('Operator stop requested',time.monotonic_ns())
        else:running[0]=False
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
    def on_clock(msg):
        received=time.monotonic_ns()
        ns=msg.clock.sec*10**9+msg.clock.nanosec
        mark('transport_clock_callback',source_ns=ns,callback_host_ns=received)
        if clock[0] is not None and ns<clock[0]:block('ROS simulation clock reset')
        if clock[0] is None or ns>clock[0]:
            clock[:]=[ns,received]
            gate.observe_clock(ns,received)
            if probe is not None:probe.label(ns,received)
    def on_odom(msg):
        ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        callback_entry=time.monotonic_ns()
        mark('odom_arrival_age',source_ns=ns,callback_entry_host_ns=callback_entry,
             ros_clock_ns=clock[0],age_sim_ns=None if clock[0] is None else clock[0]-ns)
        last_odom[0]=callback_entry;last_odom_acquisition[0]=ns
        try:
            with sample(ns),stage('callback_validation'):
                convert(msg)  # invalidate immediately, before waiting for a time bracket
            if clock[0] is not None and clock[0]-ns>200_000_000:
                raise ValueError('stale VIO input')
        except ValueError as exc:
            skip_log(str(exc),ns,'transport_receive',ros_clock_ns=clock[0],
                     age_sim_ns=None if clock[0] is None else clock[0]-ns,gate_blocked=gate.durable.state['blocked'])
            block(str(exc));return
        pending[ns]=(msg,time.monotonic_ns());stats['odom_received']+=1
        if len(pending)>32:
            block('bounded odometry buffer overflow');dropped,_=pending.popitem(last=False)
            skip_log('bounded odometry buffer overflow',dropped,'transport_queue',pending=len(pending))
        pos=msg.pose.pose.position;vel=msg.twist.twist.linear
        log('odom',acquisition_ns=ns,callback_entry_host_ns=callback_entry,position_ned=[pos.x,pos.y,pos.z],velocity_body=[vel.x,vel.y,vel.z],
            pose_covariance=list(msg.pose.covariance),twist_covariance=list(msg.twist.covariance))
    def on_token(msg):
        try:
            row=json.loads(msg.data)
            if row.get('ready') is not True or type(row.get('epoch')) is not int or type(row.get('stamp_ns')) is not int:
                raise ValueError('invalid quality/epoch token')
            if not initial_allowed and (row['session']!=gate.durable.state['producer'] or row['epoch']!=0):
                block('producer session/epoch reset');return
            tokens[row['stamp_ns']]=row
            if len(tokens)>64:tokens.pop(next(iter(tokens)))
        except (ValueError,KeyError,TypeError):block('malformed epoch token')
    # Only the latest clock matters. A reliable 4096-deep queue can make a
    # healthy sensor appear future-dated when this executor shares a CPU cap.
    node.create_subscription(Clock,'/clock',on_clock,QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
    if clock_route is None:
        node.create_subscription(Odometry,'/vio/odom',on_odom,100)
        node.create_subscription(String,'/integration/vio/sample_epoch',on_token,100)
    else:
        from clock_only_route import ClockProbe
        probe=ClockProbe(mapping,lambda **row:log('mapping',**row))
    node.create_subscription(TimesyncStatus,'/mavros/timesync_status',lambda m:log('timesync',remote=m.remote_timestamp_ns,
        observed=m.observed_offset_ns,estimated=m.estimated_offset_ns,rtt=m.round_trip_time_ms),qos_profile_sensor_data)
    udp=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);udp.bind(('127.0.0.1',14890));udp.setblocking(False)
    tcp=socket.create_connection(('127.0.0.1',5760),timeout=10)
    tcp.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
    tcp.setblocking(False)
    dec_tcp=wire.MAVLink(None);dec_udp=wire.MAVLink(None)
    dec_tcp.robust_parsing=dec_udp.robust_parsing=True
    enc=wire.MAVLink(None,srcSystem=255,srcComponent=191)
    flight_requests=[];last_flight_request=0;last_home_request=0;current_fusion_ready=False
    if a.simulation_flight_plan is not None:
        from simulation_flight import (load_plan,FlightController,FlightHeartbeatGuard,verify_current_attestation,read_json,
                                       scenario_parameters,route_points,ROUTE_TYPE_MASK)
        flight_plan=load_plan(a.simulation_flight_plan,simulation)
        limits,dropout=scenario_parameters(flight_plan);route=route_points(flight_plan)
        allowed={176:[1,4,0,0,0,0,0],400:[1,0,0,0,0,0,0],
                 22:[0,0,0,0,0,0,limits['target_alt_m']],21:[0]*7,
                 401:[0]*7,179:[1,0,0,0,0,0,0]}
        if route is not None:  # one fixed ground-speed limit, route flights only
            from simulation_flight import ROUTE_SPEED_MS
            allowed[178]=[1,ROUTE_SPEED_MS,-1,0,0,0,0]
        def flight_command(command,params):
            if command not in allowed or params!=allowed[command]:
                raise ValueError('Flight command outside fixed simulation allowlist')
            packet=wire.MAVLink_command_long_message(1,1,command,0,*params).pack(enc)
            enc.seq=(enc.seq+1)%256
            if tcp.send(packet)!=len(packet):raise OSError('Partial flight command enqueue; STOP required')
            stats['simulation_flight_commands_sent']=stats.get('simulation_flight_commands_sent',0)+1
            log('flight',event='simulation_command_sent',command=command,params=params)
        def flight_target(x,y,z):
            # Position targets only from the plan, in order, each exactly once: point k = takeoff point A
            # (EKF local NED at the pre-arm snapshot) + the plan's k-th route point, at the profile height.
            if route is None or flight is None or flight.origin is None or flight.origin_z is None:
                raise ValueError('Position target outside a verified route plan')
            k=stats.get('simulation_flight_targets_sent',0)
            if k>=len(route):raise ValueError('Position target outside the fixed route allowlist')
            expected=(flight.origin[0]+route[k][0],flight.origin[1]+route[k][1],flight.origin_z-limits['target_alt_m'])
            if any(abs(v-w)>1e-6 for v,w in zip((x,y,z),expected)):
                raise ValueError('Position target outside the fixed route allowlist')
            packet=wire.MAVLink_set_position_target_local_ned_message(0,1,1,wire.MAV_FRAME_LOCAL_NED,ROUTE_TYPE_MASK,
                x,y,z,0,0,0,0,0,0,0,0).pack(enc)
            enc.seq=(enc.seq+1)%256
            if tcp.send(packet)!=len(packet):raise OSError('Partial route target enqueue; STOP required')
            stats['simulation_flight_targets_sent']=k+1
            log('flight',event='simulation_target_sent',target_ned=[x,y,z],type_mask=ROUTE_TYPE_MASK)
        flight=None
        flight=FlightController(wire,time.monotonic_ns(),flight_command,lambda **row:log('flight',**row),
                                global_origin=simulation.permit['origin'],limits=limits,dropout=dropout,
                                route=route,send_target=None if route is None else flight_target)
        simulation.heartbeat=FlightHeartbeatGuard(1,1,time.monotonic())
        flight_requests=[1,32,33,193,245]
    sent={};witness=[];offset=0;last_ping=0;watermark=None;started=time.monotonic()
    last_heartbeat=None
    parameter_names=['GPS_TYPE','GPS_TYPE2','AHRS_EKF_TYPE','EK3_ENABLE','EK3_SRC_OPTIONS','EK3_SRC1_POSXY',
        'EK3_SRC1_VELXY','EK3_SRC1_POSZ','EK3_SRC1_VELZ','EK3_SRC1_YAW','VISO_TYPE','VISO_DELAY_MS',
        'VISO_POS_M_NSE','VISO_VEL_M_NSE','VISO_YAW_M_NSE','SERIAL0_PROTOCOL']
    last_param=0
    parameter_values={};parameter_times={};flight_param_epoch=None;origin_sent=False;origin_confirmed=False
    if simulation is not None:
        from preflight_ekf3 import EXPECTED
        from analyze_mavros_wire import expected as expected_wire
        parameter_names=list(dict.fromkeys(parameter_names+list(EXPECTED)))
        if flight is not None:parameter_names.append('ARMING_CHECK')
    system_pending=None;last_system=0
    trace=a.run/'evidence/applied.csv'
    if a.anchor_start_offset:
        with trace.open('rb') as f:
            f.seek(a.anchor_start_offset-1)
            if f.read(1)!=b'\n':raise ValueError('Anchor start offset is not a line boundary')
        offset=a.anchor_start_offset
    def refresh():
        nonlocal offset,watermark
        with stage('applied_trace_read'):
            if trace.exists():
                with trace.open() as f:
                    f.seek(offset)
                    while True:
                        start=f.tell();line=f.readline()
                        if not line or not line.endswith('\n'):offset=start;break
                        received=time.monotonic_ns()
                        offset=f.tell();v=line.strip().split(',')
                        try:
                            source_ns=round(float(v[0])*1e9);produced=int(v[6])
                            mark('clock_anchor_received',source_ns=source_ns,produced_host_ns=produced,received_host_ns=received)
                            if produced>received:raise ValueError('future applied production event')
                            with stage('clock_anchor_validate'):
                                mapping.feed(source_ns,int(v[4])*1000,produced,parsed_no_time_sync=int(v[1]),use_time_sync=int(v[2]))
                            stats['anchors_validated']+=1
                            mark('clock_anchor_validated',source_ns=source_ns,produced_host_ns=produced)
                        except ValueError as exc:
                            block(str(exc));continue
        for row in list(witness):
            try:
                if mapping.crosscheck(row['fcu_ns'],row['sent_ns'],row['received_ns']):
                    log('fcuwitness',**row,within_applied_bracket=True);witness.remove(row);stats['clock_proof_checks']+=1
            except ValueError as exc:
                log('fcuwitness',**row,within_applied_bracket=False,reason=str(exc))
                block(str(exc));witness.remove(row)
        if mapping.anchors and clock[0] is not None:
            last=common_watermark(mapping.anchors,clock[0])
            if last is not None and last['source_ns']!=watermark:
                mark('common_clock_watermark',source_ns=last['source_ns'],
                     applied_host_ns=last['host_ns'],ros_clock_ns=clock[0],
                     ros_callback_host_ns=clock[1],latest_applied_ns=mapping.anchors[-1]['source_ns'])
                gate.clock_tick(last['source_ns'],last['host_ns'],validation_host_ns=time.monotonic_ns());watermark=last['source_ns']

    def drain():
        nonlocal initial_allowed
        now=time.monotonic_ns()
        # During initial simulation preflight, expire only old queued samples.
        # Never authorize, retimestamp or forward them.
        if simulation is not None and initial_allowed and gate.durable.state['blocked']:
            for ns, (_, arrival) in list(pending.items()):
                if now - arrival > 200_000_000:
                    pending.pop(ns, None)
                    tokens.pop(ns, None)

        if not mapping.verified or clock[0] is None:
            return
        if simulation is not None and (not simulation.ready(now) or not origin_confirmed):
            return
        if not heartbeat_fresh(last_heartbeat,mapping.anchors[-1]['target_ns']):
            if not initial_allowed:block('FCU heartbeat missing/stale')
            return
        for ns in sorted(list(pending)):
            now=time.monotonic_ns()
            if ns not in tokens:continue
            msg,arrival=pending[ns]
            if fault_control.read().get('fault')=='stale' and now-arrival<300_000_000:
                continue  # delay the ACTUAL sample; never retimestamp or synthesize it
            if now-arrival>200_000_000:
                skip_log('stale queued VIO',ns,'transport_queue',queued_ns=now-arrival,
                         token=ns in tokens,gate_clock_ns=gate.clock,gate_blocked=gate.durable.state['blocked'])
                block('stale queued VIO');pending.pop(ns);tokens.pop(ns,None);continue
            if gate.clock is None or ns>gate.clock:continue  # wait for future bracket, never extrapolate
            token=tokens.pop(ns);pending.pop(ns)
            try:
                if initial_allowed and poses.get_subscription_count() and speeds.get_subscription_count():
                    # Capture remains diagnostic. Simulation additionally requires
                    # its inspected permit, DISARMED/parameter/origin preflight.
                    convert_pair(convert(msg),PoseWithCovarianceStamped,TwistWithCovarianceStamped,clock[0])
                    mapping.map(ns,now,mapping.source_epoch)
                    calibration=json.loads((a.run/'evidence/integrated/summary.json').read_text())
                    if calibration['mount_status']!='PASS':raise ValueError('actual gimbal preflight failed')
                    reference=('CAPTURE_ONLY:' if simulation is None else 'SIMULATION_DISARMED:')+(a.initialize_capture_reference or identity['reference_nonce'])
                    gate.authorize(reference,token,'PASS',now)
                    egress.authorize(reference,token['session'],'PASS')
                    initial_allowed=False
                    log('events',event='diagnostic_reference_initialized',reference=reference,initial_acquisition_ns=ns,
                        authorization_scope='isolated capture contract only' if simulation is None else 'DISARMED Gazebo/SITL vision only',forwarding_enabled=False)
                    continue
                mark('pair_input_age',source_ns=ns,decision_host_ns=now,ros_clock_ns=gate.ros_clock,
                     age_sim_ns=None if gate.ros_clock is None else gate.ros_clock-ns)
                if gate.ros_clock is not None and gate.ros_clock-ns>round((contract.SOURCE_PUBLICATION_MAX_AGE_S+contract.DELIVERY_RESERVE_S)*1e9):
                    contract_log('source publication + delivery reserve exceeded at pairing',ns,'transport_pair',
                                 age_sim_ns=gate.ros_clock-ns,contract=contract.describe())
                with sample(ns),stage('lifecycle_pair'):
                    pair=gate.pair(msg,token,now,True,PoseWithCovarianceStamped,TwistWithCovarianceStamped)
                if pair is None:
                    egress.block()
                    skip_log(gate.reason or 'pair blocked',ns,'transport_pair',gate_blocked=gate.durable.state['blocked'],
                             ros_clock_ns=gate.ros_clock)
                    continue
                pose,speed,meta=pair
                wire_expected=None
                mark('permission_created',source_ns=ns,approved_host_ns=meta['approved_host_ns'],
                     deadline_host_ns=meta['allowed_host_deadline_ns'],remaining_ns=meta['allowed_host_deadline_ns']-time.monotonic_ns())
                if time.monotonic_ns()-meta['approved_host_ns']>round(contract.PAIR_PROCESSING_RESERVE_S*1e9):
                    contract_log('pair processing reserve exceeded',ns,'transport_pair',
                                 pair_processing_ns=time.monotonic_ns()-meta['approved_host_ns'],contract=contract.describe())
                with sample(ns),stage('egress_approve'):
                    if not egress.approve(meta):raise ValueError('wire permission rejected')
                if time.monotonic_ns()>meta['allowed_host_deadline_ns']:
                    mark('permission_expired_before_enqueue',source_ns=ns,deadline_host_ns=meta['allowed_host_deadline_ns'])
                    raise ValueError('permission expired during conversion; never extend it')
                with sample(ns),stage('mavros_enqueue'):
                    poses.publish(pose);speeds.publish(speed)
                # Diagnostic wire conversion happens outside the permission
                # critical path. No deadline is extended or reset.
                if simulation is not None:
                    q=pose.pose.pose.orientation;v=speed.twist.twist.linear;pos=pose.pose.pose.position
                    wire_expected={
                        'VISION_POSITION_ESTIMATE':expected_wire(dict(kind='pose',values=[pos.x,pos.y,pos.z,q.x,q.y,q.z,q.w],covariance=list(pose.pose.covariance))),
                        'VISION_SPEED_ESTIMATE':expected_wire(dict(kind='speed',values=[v.x,v.y,v.z],covariance=list(speed.twist.covariance)))}
                expected[meta['fcu_ns']//1000]=dict(position=[msg.pose.pose.position.x,msg.pose.pose.position.y,msg.pose.pose.position.z],
                    covariance=list(msg.pose.covariance),meta=meta,diagnostic=gate.last_transformed,valid_seen=set(),wire=wire_expected)
                stats['mapped_pairs']+=1
                log('mapping',**meta,source_clock_ns=clock[0],publish_host_ns=time.monotonic_ns(),forwarding_enabled=False)
                # Reuse validated conversion, publish diagnostic only after BOTH
                # packets pass the final wire guard; no repeated matrix work.
            except (ValueError,KeyError,FileNotFoundError) as exc:
                skip_log(str(exc),ns,'transport_pair',gate_blocked=gate.durable.state['blocked'])
                block(str(exc))
    try:
        while running[0] and time.monotonic()-started<a.duration:
            # Consume actual clock receipts and AP evidence before any new
            # authorization/wire decision, rather than after the wire drain.
            rclpy.spin_once(node,timeout_sec=.002)
            refresh()
            if probe is not None:probe.drain(time.monotonic_ns())
            now=time.monotonic_ns()
            if now-last_ping>100_000_000:
                request=wire.MAVLink_timesync_message(0,now)
                send_fcu(request.pack(enc),'TIMESYNC_PROBE');enc.seq=(enc.seq+1)%256;sent[now]=now;last_ping=now
            if stats['heartbeat'] and parameter_names and now-last_param>200_000_000:
                name=parameter_names.pop(0)
                request=wire.MAVLink_param_request_read_message(1,1,name.encode(),-1)
                send_fcu(request.pack(enc),'PARAM_REQUEST_READ');enc.seq=(enc.seq+1)%256;last_param=now
            if stats['heartbeat'] and (system_pending is None or now-system_pending>1_000_000_000) and now-last_system>200_000_000:
                # Fixed read-only REQUEST_MESSAGE(SYSTEM_TIME); never arm/mode.
                request=wire.MAVLink_command_long_message(1,1,512,0,2,0,0,0,0,0,0)
                send_fcu(request.pack(enc),'REQUEST_MESSAGE_SYSTEM_TIME');enc.seq=(enc.seq+1)%256
                system_pending=now;last_system=now;stats['system_time_requests']+=1
            if flight is not None and stats['heartbeat']:
                if flight_requests and now-last_flight_request>200_000_000:
                    request=wire.MAVLink_command_long_message(1,1,511,0,flight_requests.pop(0),200000,0,0,0,0,0)
                    send_fcu(request.pack(enc),'FLIGHT_SET_MESSAGE_INTERVAL');enc.seq=(enc.seq+1)%256;last_flight_request=now
                if now-last_home_request>1_000_000_000:
                    request=wire.MAVLink_command_long_message(1,1,512,0,242,0,0,0,0,0,0)
                    send_fcu(request.pack(enc),'FLIGHT_REQUEST_HOME');enc.seq=(enc.seq+1)%256;last_home_request=now
            try:
                data=tcp.recv(65535)
                if not data:raise RuntimeError('FCU stream closed')
            except BlockingIOError:data=b''
            if data:
                audit_writer.put('tcpraw',data)
                received=time.monotonic_ns()
                if simulation is not None:simulation.heartbeat.feed(data,received/1e9)
                for msg in dec_tcp.parse_buffer(data) or []:
                    kind=msg.get_type()
                    if kind=='BAD_DATA':continue
                    if flight is not None:
                        flight.observe(msg,received)
                        if flight.failure:block(flight.failure)
                    if kind=='HEARTBEAT':
                        # The latest already-applied label is a conservative
                        # lower timestamp witness, not a forged packet stamp.
                        if mapping.anchors:last_heartbeat=mapping.anchors[-1]['target_ns']
                        mark('heartbeat_observed',last_applied_fcu_ns=last_heartbeat)
                        stats['heartbeat']+=1
                        if msg.base_mode&128:
                            stats['armed_samples']+=1
                            if flight is None:raise RuntimeError('Unexpected ARMED FCU')
                    if kind=='TIMESYNC' and msg.tc1>0 and msg.ts1 in sent:
                        log('fcuwitness',kind='TIMESYNC_UART_CONSTRAINT',fcu_ns=msg.tc1,
                            sent_ns=sent.pop(msg.ts1),received_ns=received,used_for_clock_proof=False)
                        continue  # our monotonic token must NEVER reach MAVROS
                    if kind=='SYSTEM_TIME' and system_pending is not None:
                        witness.append(dict(kind='SYSTEM_TIME',fcu_ns=msg.time_boot_ms*1_000_000,
                            sent_ns=system_pending,received_ns=received))
                        system_pending=None
                    if kind=='PARAM_VALUE':
                        log('params',message=msg.to_dict())
                        name=msg.param_id.decode() if isinstance(msg.param_id,bytes) else msg.param_id
                        parameter_values[name.rstrip('\0')]=msg.param_value
                        parameter_times[name.rstrip('\0')]=received
                    if simulation is not None and kind=='GPS_GLOBAL_ORIGIN':
                        origin_confirmed=[msg.latitude,msg.longitude,msg.altitude]==simulation.permit['origin']
                        if not origin_confirmed:block('FCU origin readback mismatch')
                    udp.sendto(bytes(msg.get_msgbuf()),('127.0.0.1',14891))
            if simulation is not None:
                simulation.heartbeat.assert_fresh(time.monotonic())
                if not origin_sent and simulation.ready(time.monotonic_ns()) and all(k in parameter_values for k in (*EXPECTED,'SERIAL0_PROTOCOL')):
                    if any(parameter_values[k]!=v for k,v in EXPECTED.items()) or parameter_values.get('SERIAL0_PROTOCOL')!=2:
                        raise ValueError('FCU ExternalNav/GPS/MAVLink parameter readback mismatch')
                    origin=wire.MAVLink_set_gps_global_origin_message(1,*simulation.permit['origin'])
                    send_fcu(origin.pack(enc),'SIM_SET_GPS_GLOBAL_ORIGIN');enc.seq=(enc.seq+1)%256
                    request=wire.MAVLink_command_long_message(1,1,512,0,49,0,0,0,0,0,0)
                    send_fcu(request.pack(enc),'SIM_REQUEST_GPS_GLOBAL_ORIGIN');enc.seq=(enc.seq+1)%256
                    origin_sent=True
                    stats['simulation_origin_initializations']=1
                    log('events',event='explicit_simulation_origin_requested',origin=simulation.permit['origin'])
            for data,wire_arrival in ready_datagrams(udp):
                for msg in dec_udp.parse_buffer(data) or []:
                    kind=msg.get_type()
                    if kind=='BAD_DATA':continue
                    if fcu_allowed(kind):send_fcu(bytes(msg.get_msgbuf()),'MAVROS_'+kind)
                    elif kind in ('VISION_POSITION_ESTIMATE','VISION_SPEED_ESTIMATE'):
                        stats['vision_received']+=1;audit_writer.put('raw',bytes(msg.get_msgbuf()))
                        valid=False;reason=None;usec=getattr(msg,'usec',None);wire_checked=None
                        try:
                            covariance=list(msg.covariance)
                            validate_covariance(expand_upper_triangle(covariance) if kind=='VISION_POSITION_ESTIMATE' else covariance,
                                                6 if kind=='VISION_POSITION_ESTIMATE' else 3)
                            usec=msg.usec if kind=='VISION_POSITION_ESTIMATE' else msg.usec
                            gate.clock_evidence(time.monotonic_ns(),'wire')
                            if not gate.watchdog(time.monotonic_ns()):
                                raise ValueError(gate.reason)
                            with stage('wire_guard',usec=usec,kind=kind):
                                valid=egress.check(kind,usec,msg.reset_counter,time.monotonic_ns(),clock=time.monotonic_ns)
                            wire_checked=time.monotonic_ns()
                            if not valid:
                                reason='wire permission absent, revoked or expired';block(reason)
                            if msg.get_msgbuf()[0]!=253:raise ValueError('Not MAVLink2')
                            ex=expected.get(usec)
                            if valid and kind=='VISION_POSITION_ESTIMATE' and ex:
                                if max(abs(a-b) for a,b in zip([msg.x,msg.y,msg.z],ex['position']))>1e-5:raise ValueError('Wire frame/position mismatch')
                        except (ValueError,AttributeError) as exc:reason=str(exc);block(reason);valid=False
                        wire_checked=time.monotonic_ns()
                        ex=expected.get(usec)
                        if valid and not gate.watchdog(wire_checked):
                            reason=gate.reason;block(reason);valid=False
                        clock_at_boundary=gate.clock_evidence(time.monotonic_ns(),'wire_final')
                        wire_checked=time.monotonic_ns()
                        if valid and ex and wire_checked>ex['meta']['allowed_host_deadline_ns']:
                            reason='permission expired at final wire boundary';block(reason);valid=False
                        forwarded=False
                        if valid and flight is not None and flight.withhold(time.monotonic_ns()):
                            # Planned F1 dropout: a validated packet is dropped, never queued.
                            reason='withheld_by_dropout_plan';simulation.last_send=None
                            stats['vision_withheld_by_plan']=stats.get('vision_withheld_by_plan',0)+1
                        elif simulation is not None and valid:
                            before_writes=simulation.writes
                            try:
                                forwarded=simulation.forward(msg,ex,gate,last_odom[0],tcp.send)
                            except ValueError as exc:
                                forwarded=simulation.writes>before_writes
                                reason=str(exc);block(reason);valid=False
                            stats['vision_sent_to_fcu']=simulation.writes
                        stats['validated_capture_packets']+=int(valid)
                        log('wire',message=msg.to_dict(),valid_capture=valid,reason=reason,
                            arrival_host_ns=wire_arrival,checked_host_ns=wire_checked,
                            deadline_host_ns=None if expected.get(usec) is None else expected[usec]['meta']['allowed_host_deadline_ns'],
                            clock=clock_at_boundary,
                            forwarded_to_fcu=forwarded,global_forwarding_enabled=False,
                            simulation_send=None if simulation is None else simulation.last_send)
                        if forwarded and ex and flight is not None:
                            ex.setdefault('forwarded_seen',set()).add(kind)
                            if len(ex['forwarded_seen'])==2:flight.last_delivered=time.monotonic_ns()
                        if valid and ex:
                            ex['valid_seen'].add(kind)
                            if len(ex['valid_seen'])==2:
                                with stage('diagnostic_ros_publish',usec=usec):converted.publish(ex['diagnostic'])
                                if flight is not None:flight.last_pair=time.monotonic_ns()
            if flight is None or not simulation.failure:drain()
            if flight is not None:
                now=time.monotonic_ns()
                if not current_fusion_ready:
                    ready_file=a.run/'artifacts/current_fusion_ready.json'
                    if ready_file.exists():
                        if not mapping.verified or not mapping.anchors:raise ValueError('Current fusion witness requires verified clock anchors')
                        current_fusion_ready=verify_current_attestation(read_json(ready_file),simulation.permit,now,mapping.anchors[-1]['target_ns'])
                        log('flight',event='current_DataFlash_fusion_witness_verified')
                vision_valid=(not initial_allowed and not simulation.failure and not gate.durable.state['blocked']
                    and flight.last_pair is not None and 0<=now-flight.last_pair<=500_000_000 and gate.watchdog(now))
                if simulation.failure:flight.interlock_closed(simulation.failure,now)
                parameter_fresh=all(parameter_times.get(k,-1)>=flight.since for k in (*EXPECTED,'ARMING_CHECK','SERIAL0_PROTOCOL'))
                flight.tick(now,parameter_values,origin_confirmed,vision_valid and current_fusion_ready,parameters_fresh=parameter_fresh)
                if flight.state=='GUIDED' and flight_param_epoch!=flight.since:
                    parameter_names=list(dict.fromkeys([*EXPECTED,'ARMING_CHECK','SERIAL0_PROTOCOL']))
                    flight_param_epoch=flight.since
                if flight.failure:block(flight.failure)  # LAND continues; vision stays latched closed.
                if flight.done:running[0]=False
            elif simulation is not None and simulation.failure:raise RuntimeError(simulation.failure)
            if not initial_allowed and not gate.durable.state['blocked']:
                if not heartbeat_fresh(last_heartbeat,mapping.anchors[-1]['target_ns']):block('FCU heartbeat missing/stale')
                elif not poses.get_subscription_count() or not speeds.get_subscription_count():block('MAVROS disconnected')
                elif last_odom[0] is not None and time.monotonic_ns()-last_odom[0]>500_000_000:

                    # Names the last sample that DID arrive; the source's own
                    # skips.jsonl/stream.jsonl say why the following ones did not.
                    skip_log('VIO availability watchdog',last_odom_acquisition[0],'transport_watchdog',
                             odom_age_host_ns=time.monotonic_ns()-last_odom[0],ros_clock_ns=clock[0],
                             flight_state=None if flight is None else flight.state)

                    watchdog_now=time.monotonic_ns()
                    mark(
                        'vio_watchdog_diagnostic',
                        odom_age_ns=watchdog_now-last_odom[0],
                        pair_age_ns=(watchdog_now-flight.last_pair
                                     if flight is not None and flight.last_pair is not None
                                     else None),
                        clock_mapping_verified=mapping.verified,
                        gate_blocked=gate.durable.state['blocked']
                    )

                    block('VIO availability watchdog')
                elif a.mavros_pid_file is not None:
                    try:
                        pid=int(a.mavros_pid_file.read_text())
                        if pid<=1 or Path('/proc/'+str(pid)+'/stat').read_text().split(') ')[1][0]=='Z':raise ValueError('MAVROS exited')
                        if not gate.watchdog(time.monotonic_ns()):egress.block()
                    except (OSError,ValueError,IndexError):block('owned MAVROS process stopped')
                elif not gate.watchdog(time.monotonic_ns()):egress.block()
    except BaseException as exc:
        if simulation is not None:simulation.failure=str(exc)
        if flight is not None:flight.emergency('Transport failure: '+str(exc),time.monotonic_ns())
        raise
    finally:
        skip_log.flush('transport')
        gate.close();egress.close();tcp.close();udp.close()
        # Evidence copy only. The named-volume originals remain authoritative
        # across restart and are never restored from this diagnostic snapshot.
        with (out/'closed_guard_state.json').open('x') as f:
            json.dump({name:json.loads(path.read_text()) for name,path in
                       (('upstream',gate.durable.path),('egress',egress.authorization.path))},f,indent=2)
        node.destroy_node();rclpy.shutdown()
        audit_writer.close();raw.close();tcpraw.close()
        for f in logs.values():f.close()
        recorder.close()
        if clock_route is not None:
            with (out/'clock_only_result.json').open('x') as f:
                json.dump(dict(scope='AMD64-R1 E3 clock-only; no vision route',firmware_sha256=clock_route.firmware_sha256,
                    clock_mapping_verified=mapping.verified,clock_latched=mapping.broken,mapping_reason=mapping.reason,
                    anchors_validated=stats['anchors_validated'],fcu_brackets=mapping.remote_checks,
                    probe=probe.stats,fcu_egress=stats['fcu_egress'],vision_received=stats['vision_received'],
                    vision_sent_to_fcu=stats['vision_sent_to_fcu'],heartbeat=stats['heartbeat'],
                    armed_samples=stats['armed_samples'],anchor_start_offset=a.anchor_start_offset,
                    applied_trace_offset_end=offset,execution_allowed=False,forwarding_enabled=False),f,indent=2)
        with (out/'summary.json').open('x') as f:json.dump(dict(stats,clock_mapping_verified=mapping.verified,
            clock_latched=mapping.broken,gate_reason=gate.reason,decision='HOLD',execution_allowed=False,
            forwarding_enabled=False,scope='Live candidate-wire capture; no FCU vision reception/fusion' if simulation is None else
                ('SIMULATION flight vision ingress; no production authority' if flight is not None else
                 'DISARMED simulation-only vision ingress; fusion requires independent DataFlash evidence')),f,indent=2)
        if simulation is not None:
            with (out/'simulation_result.json').open('x') as f:
                json.dump(dict(scope='SIMULATION flight vision ingress' if flight is not None else 'DISARMED Gazebo/SITL ONLY',vision_socket_writes=simulation.writes,
                    failure=simulation.failure,origin_confirmed=origin_confirmed,
                    complete_forwarded_pairs=sum(len(e.get('forwarded_seen',set()) if flight is not None else e['valid_seen'])==2
                                               for e in expected.values()),
                    fcu_reception_and_fusion='NOT VERIFIED: inspect DataFlash VISP/VISV/XKF logs',
                    execution_allowed=False,forwarding_enabled=False),f,indent=2)
        if flight is not None:
            with (out/'flight_result.json').open('x') as f:
                json.dump(dict(status=flight.result if flight.done else 'INCOMPLETE',state=flight.state,
                    reason=flight.failure,armed_seen=flight.armed_seen,deadline_host_ns=flight.deadline,
                    landed_disarmed_confirmed=flight.done and flight.state=='DONE',
                    vision_withheld_by_plan=stats.get('vision_withheld_by_plan',0),dropout_events=sorted(flight.dropout_marks),
                    land_vision_loss=flight.land_vision_loss,
                    scope='SIMULATION ONLY; runtime telemetry result, not Phase1 flight GO',
                    execution_allowed=False,forwarding_enabled=False),f,indent=2)
    if flight is not None and (not flight.done or flight.result!='PASS'):
        raise RuntimeError('Simulation flight FAIL/INCOMPLETE; LAND or owned simulator STOP required')
    if simulation is not None and not simulation.writes:
        raise RuntimeError('No live vision forwarded; simulation fusion NOT TESTED')


if __name__=='__main__':main()
