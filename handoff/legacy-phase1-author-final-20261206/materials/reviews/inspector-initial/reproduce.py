"""Targeted synthetic review checks; never accesses a Docker daemon."""
import json
import os
import socket
import subprocess
import sys
import tempfile
from pathlib import Path
from unittest.mock import patch

import inspect_identity as tool
import test_container

with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    sock = socket.socket(socket.AF_UNIX)
    try:
        sock.bind(str(root/'socket'))
        cid, image = 'a'*64, 'sha256:'+'b'*64
        record = {'Id':cid,'Image':image,'State':{'Pid':123,'Running':True,'Paused':False,
                    'Restarting':False,'OOMKilled':False,'StartedAt':'fixture'},
                  'HostConfig':{'NetworkMode':'none','PortBindings':{},'Privileged':False,
                                'CapDrop':['ALL'],'PidMode':'','IpcMode':'private'},
                  'NetworkSettings':{'Networks':{'none':{}}},
                  'Mounts':[{'Destination':'/fixture','Source':tmp,'Type':'bind','RW':False}]}
        with patch.object(tool, 'command', side_effect=[json.dumps([record]),'PID\n123\n']):
            assert tool.docker_state(cid, dict(image_id=image,mounts=[
                dict(source=tmp,destination='/fixture')]))[2] == 123
        print('REPRO mount containing an actual Unix socket passes the Docker guard')
    finally:
        sock.close()

    fake_pid = root/'123'
    (fake_pid/'net').mkdir(parents=True)
    (fake_pid/'net/dev').write_text('header\nheader\n lo: 0\n')
    (fake_pid/'cmdline').write_bytes(b'program\0--defaults\0/a.parm\0')
    expected_file = fake_pid/'root/a.parm'
    expected_file.parent.mkdir()
    expected_file.write_text('initial')
    (fake_pid/'exe').write_text('synthetic executable')
    expected = dict(source_commit='a'*40,source_tree='b'*40,container_id=cid,image_id=image,
                    mounts=[],exe_sha256=tool.sha(fake_pid/'exe'),libraries={},
                    parameter_files=[dict(path='/a.parm',sha256=tool.sha(expected_file))])
    state = 123,'fixture',123,[]
    def changed_on_final_check(*_):
        if docker_side.call_count == 2:
            expected_file.write_text('changed')
            (fake_pid/'net/dev').write_text('header\nheader\n lo: 0\n eth0: 0\n')
        return state
    with patch.object(tool,'Path',side_effect=lambda s: root if s=='/proc' else Path(s)), \
         patch.object(tool,'start_time',return_value='123'), \
         patch.object(tool,'command',side_effect=['a'*40+' '+'b'*40,'']), \
         patch.object(tool,'docker_state',side_effect=changed_on_final_check) as docker_side:
        report={}
        tool.inspect(expected,report)
        assert report['network_interfaces']==['lo'] and expected_file.read_text()=='changed'
    print('REPRO snapshot returns success despite parameter replacement and a new interface at final check')

    fifo = root/'manifest.fifo'
    os.mkfifo(fifo)
    report_file = root/'snapshot.json'
    try:
        subprocess.run([sys.executable,'-B',tool.__file__,'--manifest',str(fifo),
            '--manifest-sha256','0'*64,'--output',str(report_file)],timeout=0.5,check=True)
    except subprocess.TimeoutExpired:
        assert report_file.is_file() and not report_file.read_bytes()
        print('REPRO unbounded FIFO manifest read leaves an empty report until caller timeout')
    else:
        raise AssertionError('Expected FIFO timeout')

calls=[]
def create_timeout(*args):
    calls.append(args)
    # Model daemon creating the resource, with the response failing to arrive.
    raise subprocess.TimeoutExpired(args,8)
with patch.object(test_container,'command',side_effect=create_timeout):
    try:
        test_container.run('sha256:'+'b'*64)
    except subprocess.TimeoutExpired:
        assert len(calls)==1 and calls[0][1]=='create'
    else:
        raise AssertionError('Expected create timeout')
print('REPRO fixture does not attempt reconciliation after a create-response timeout')
