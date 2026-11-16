"""Explicit local operations; status never clears stops or starts programs."""
import argparse
import importlib.util
import json
from pathlib import Path
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import rclpy
from rclpy.node import Node
from controller_manager_msgs.srv import ListControllers, SwitchController,UnloadController
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import TwistStamped
from std_srvs.srv import Trigger
from sensor_msgs.msg import JointState
from rclpy.qos import qos_profile_sensor_data
import yaml

from .profiles import CARTESIAN, MOTION, load_profiles, controller_parameters
from .launching import RosDumper

BROADCASTERS=['joint_state_broadcaster','io_and_status_controller',
    'speed_scaling_state_broadcaster','force_torque_sensor_broadcaster','ur_configuration_controller']
LOAD_MOTION=['joint_trajectory_controller','scaled_joint_trajectory_controller','forward_velocity_controller',CARTESIAN]


def read_joints(node,profiles,ids,timeout=2.):
    received={}
    def receive(msg,rid):
        received[rid]={'names':list(msg.name),'positions':list(msg.position)}
    subs=[node.create_subscription(JointState,profiles[rid]['namespace']+'/joint_states',
        lambda msg,rid=rid:receive(msg,rid),qos_profile_sensor_data) for rid in ids]
    try:
        end=time.monotonic()+timeout
        while time.monotonic()<end and len(received)<len(ids):
            rclpy.spin_once(node,timeout_sec=min(.1,max(0.,end-time.monotonic())))
        return {rid:received.get(rid,{'names':[],'positions':[],
            'error':'No joint states received; check the broadcaster and driver connection'}) for rid in ids}
    finally:
        for sub in subs:node.destroy_subscription(sub)


def load_controllers(node,arm,*,mock):
    upstream=Path(get_package_share_directory('ur_robot_driver'))/'config/ur_controllers.yaml'
    with tempfile.TemporaryDirectory(prefix='match-ur-load-') as directory:
        file=Path(directory)/'controllers.yaml'
        file.write_text(yaml.dump(controller_parameters(arm,upstream,mock=mock),Dumper=RosDumper))
        output=[]
        for names,inactive in [(BROADCASTERS,False),(LOAD_MOTION,True)]:
            states={c.name:c.state for c in controller_list(node,arm)}
            wanted=[name for name in names if states.get(name) not in (
                ('active','inactive') if inactive else ('active',))]
            if not wanted:continue
            result=subprocess.run(['ros2','run','controller_manager','spawner',*wanted,
                '-c',arm['namespace']+'/controller_manager','--param-file',str(file),
                '--controller-manager-timeout','30','--service-call-timeout','30',
                *(['--inactive'] if inactive else []),
                '--ros-args','-r',f'__ns:={arm["namespace"]}'],capture_output=True,text=True,timeout=180)
            output.append(result.stdout+result.stderr)
            if result.returncode:raise RuntimeError(output[-1][-2500:])
        return '\n'.join(output)[-2500:]


def dashboard(arm):
    path=Path(get_package_prefix('match_mur_gui'))/'lib/match_mur_gui/ur_dashboard_safety_check.py'
    spec=importlib.util.spec_from_file_location('match_dashboard_readonly',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module.query_dashboard(arm['ip'],arm.get('dashboard_port',29999),1.5,clear=False)


def preparation_command(arm,*,play):
    return ['ros2','run','mur_launch_hardware','ur_startup_enable.py','--ros-args',
            '-p',f'arm_namespace:={arm["namespace"]}',
            '-p','target_robot_mode:=7','-p','stop_program:=false',
            '-p',f'play_program:={str(play).lower()}',
            '-p',f'verify_program_running:={str(play).lower()}',
            '-p','recover_dashboard_blockers:=false','-p','set_mode_retries:=0',
            '-p','dashboard_play_retries:=0','-p','wait_timeout:=30.0']


def call(node,kind,name,request,*,timeout=4.,optional=False):
    client=node.create_client(kind,name)
    try:
        if not client.wait_for_service(timeout_sec=2. if optional else 10.):
            if optional:return None
            raise RuntimeError(f'Service unavailable: {name}')
        future=client.call_async(request)
        rclpy.spin_until_future_complete(node,future,timeout_sec=timeout)
        if not future.done() or future.result() is None:
            raise RuntimeError(f'Timed out: {name}')
        return future.result()
    finally:node.destroy_client(client)


def controller_list(node,arm,optional=False):
    response=call(node,ListControllers,arm['namespace']+'/controller_manager/list_controllers',
                  ListControllers.Request(),optional=optional)
    return None if response is None else response.controller


def switch(node,arm,*,target=None):
    controllers=controller_list(node,arm)
    active=[c.name for c in controllers if c.state=='active' and c.name in MOTION]
    if target is not None and not any(c.name==target and c.state in ('active','inactive') for c in controllers):
        raise RuntimeError(f'Controller not configured: {target}')
    request=SwitchController.Request()
    request.strictness=SwitchController.Request.STRICT;request.timeout.sec=5
    request.deactivate_controllers=[name for name in active if name!=target]
    request.activate_controllers=[target] if target and target not in active else []
    if request.deactivate_controllers or request.activate_controllers:
        result=call(node,SwitchController,arm['namespace']+'/controller_manager/switch_controller',request,timeout=7)
        if not result.ok:raise RuntimeError('Controller switch rejected')


def configure_cartesian(node,arm,*,mock):
    # The plugin reads its gains in on_init, so changing a live parameter alone
    # does not apply the new preset. Recreate only this controller while inactive.
    switch(node,arm)
    if any(c.name==CARTESIAN for c in controller_list(node,arm)):
        request=UnloadController.Request();request.name=CARTESIAN
        response=call(node,UnloadController,arm['namespace']+'/controller_manager/unload_controller',request)
        if not response.ok:raise RuntimeError('Could not unload Cartesian controller for the requested compliance preset')
    load_controllers(node,arm,mock=mock)


def stop(node,arm,*,mock):
    errors=[]
    if not mock:
        try:
            call(node,CancelGoal,arm['namespace']+'/ur_robot_state_helper/set_mode/_action/cancel_goal',
                 CancelGoal.Request(),optional=True)
        except Exception as e:errors.append(str(e))
    pub=node.create_publisher(TwistStamped,arm['namespace']+'/'+CARTESIAN+'/equilibrium_twist_cmd',10)
    zero=TwistStamped();zero.header.frame_id=arm['prefix']+'base_link';pub.publish(zero)
    try:switch(node,arm)
    except Exception as e:errors.append(str(e))
    # Recheck after one update window so an already queued activation cannot
    # remain unnoticed when the GUI cancelled its requesting helper.
    time.sleep(.1)
    try:
        remaining=controller_list(node,arm)
        if any(c.name in MOTION and c.state=='active' for c in remaining):
            switch(node,arm)
    except Exception as e:errors.append(str(e))
    if not mock:
        try:
            answer=call(node,Trigger,arm['namespace']+'/dashboard_client/stop',Trigger.Request(),optional=True)
            if answer is None or not answer.success:errors.append('Dashboard stop not confirmed')
        except Exception as e:errors.append(str(e))
    if errors:raise RuntimeError('; '.join(errors))


def run(args):
    profiles=load_profiles(args.inventory)
    if not args.arms or len(args.arms)!=len(set(args.arms)) or not set(args.arms)<=set(profiles):
        raise ValueError('Invalid arm selection')
    mock=args.mode=='mock'
    if not mock and any(not profiles[r]['ip'] for r in args.arms):
        raise ValueError('Hardware IP missing for a selected arm')
    rclpy.init();node=Node('ur_local_operation');out={}
    try:
        return _run_arms(args,profiles,node,out,mock)
    finally:node.destroy_node();rclpy.shutdown()


def _run_arms(args,profiles,node,out,mock):
    failed=False
    if args.operation=='joints':
        out=read_joints(node,profiles,args.arms)
        print(json.dumps({'operation':'joints','mode':args.mode,'arms':out}),flush=True)
        return int(any('error' in arm for arm in out.values()))
    for rid in args.arms:
        arm=profiles[rid]
        try:
            if args.operation=='status':
                state={'mode':args.mode,'namespace':arm['namespace'],'ip':arm['ip']}
                if not mock:state['dashboard']=dashboard(arm)
                cs=controller_list(node,arm,optional=True)
                state['driver_available']=cs is not None
                state['controllers']=[] if cs is None else [{'name':c.name,'state':c.state} for c in cs]
                out[rid]=state
            elif args.operation in ('prepare','play'):
                if mock:out[rid]={'success':True,'message':'Mock: no robot program or brakes exist'};continue
                completed=subprocess.run(preparation_command(arm,play=args.operation=='play'),
                    capture_output=True,text=True,timeout=50)
                if completed.returncode:raise RuntimeError((completed.stdout+completed.stderr)[-2500:])
                out[rid]={'success':True,'message':completed.stdout[-1500:]}
            elif args.operation=='stop':
                stop(node,arm,mock=mock);out[rid]={'success':True}
            elif args.operation=='load':
                out[rid]={'success':True,'message':load_controllers(node,arm,mock=mock)}
            elif args.operation in ('cartesian','trajectory','inactive'):
                if args.operation=='cartesian':configure_cartesian(node,arm,mock=mock)
                target=CARTESIAN if args.operation=='cartesian' else (
                    'joint_trajectory_controller' if mock else 'scaled_joint_trajectory_controller') if args.operation=='trajectory' else None
                switch(node,arm,target=target);out[rid]={'success':True,'controller':target}
                if args.operation=='cartesian':out[rid]['compliance_enabled']=arm['compliance_enabled']
        except Exception as error:
            failed=True;out[rid]={'success':False,'error':str(error)}
    print(json.dumps({'operation':args.operation,'mode':args.mode,'arms':out},ensure_ascii=False),flush=True)
    return int(failed)

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inventory',required=True)
    parser.add_argument('--arms',required=True,type=lambda x:x.split(','))
    parser.add_argument('--mode',choices=['mock','hardware'],default='mock')
    parser.add_argument('operation',choices=['status','prepare','play','stop','inactive','cartesian','trajectory','joints','load'])
    args=parser.parse_args()
    try:return run(args)
    except Exception as e:
        print(json.dumps({'error':str(e)},ensure_ascii=False),flush=True)
        return 1
