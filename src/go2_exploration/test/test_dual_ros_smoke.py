"""Both virtual bases follow preview velocities, expand the common map, then lose a peer."""
import os
from pathlib import Path
import subprocess
import sys
import time


def test_two_ros_domains(tmp_path):
    from ament_index_python.packages import get_package_share_directory
    config=Path(get_package_share_directory('go2_exploration'))/'config/dual_site.example.json'
    import socket
    with socket.socket() as sock:
        sock.bind(('127.0.0.1',0))
        port=sock.getsockname()[1]
    procs=[]
    def spawn(name,args,env):
        with (tmp_path/(name+'.log')).open('w') as log:
            proc=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,env=env,start_new_session=True)
        procs.append(proc)
        return proc
    def wait(files,timeout):
        until=time.monotonic()+timeout
        while time.monotonic()<until:
            if all((tmp_path/p).exists() for p in files):
                return
            time.sleep(.2)
        raise AssertionError({p.name:p.read_text()[-2000:] for p in tmp_path.glob('*.log')})
    def halt(p):
        import signal
        if p.poll() is None:
            os.killpg(p.pid,signal.SIGTERM)
            try:
                p.wait(timeout=4.)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid,signal.SIGKILL)
                p.wait()
    try:
        spawn('hub',['ros2','run','go2_exploration','dual_hub.py','--port',str(port),'--site',str(config)],os.environ.copy())
        workers={}
        for role,domain in [('r1','77'),('r2','78')]:
            env={**os.environ,'ROS_DOMAIN_ID':domain,'ROS_LOCALHOST_ONLY':'1',
                 'RMW_IMPLEMENTATION':'rmw_fastrtps_cpp','PYTHONUNBUFFERED':'1'}
            workers[role]=spawn(role,['ros2','run','go2_exploration','dual_agent.py','--ros-args',
                  '-p','role:='+role,'-p','site:='+str(config),'-p','hub_port:='+str(port)],env)
            spawn(role+'-fixture',[sys.executable,str(Path(__file__).with_name('dual_ros_fixture.py')),role,str(tmp_path)],env)
        wait(['r1.ready','r2.ready'],40.)
        halt(workers['r2'])
        (tmp_path/'peer-gone').touch()
        wait(['r1.stopped'],6.)
    finally:
        for p in reversed(procs):
            halt(p)
