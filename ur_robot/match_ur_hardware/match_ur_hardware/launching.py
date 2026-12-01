"""Local drivers only: no MuR, SSH, MiR, lift or automatic power-on."""
from pathlib import Path
import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import GroupAction, IncludeLaunchDescription, RegisterEventHandler, LogInfo, EmitEvent
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, PushRosNamespace, SetRemap
import yaml

from .profiles import CARTESIAN, controller_parameters


class RosDumper(yaml.SafeDumper):
    def ignore_aliases(self,data):return True


def driver_actions(arm,directory,*,mock):
    share=Path(get_package_share_directory('ur_robot_driver'))
    ns=arm['namespace']; file=Path(directory)/(arm['id']+'-controllers.yaml')
    file.write_text(yaml.dump(controller_parameters(arm,share/'config/ur_controllers.yaml',mock=mock),Dumper=RosDumper))
    arguments={'ur_type':arm['ur_type'],'robot_ip':'0.0.0.0' if mock else arm['ip'],
               'name':arm['id'],'tf_prefix':arm['prefix'],'use_mock_hardware':str(mock).lower(),
               'headless_mode':'false','use_tool_communication':'false',
               **{k:str(v) for k,v in arm['ports'].items()}}
    if arm['kinematics_file']:arguments['kinematics_params_file']=arm['kinematics_file']
    # Keep each unregistered raw model's TF local. No four overlapping "world" anchors.
    rsp=GroupAction([PushRosNamespace(ns),
        SetRemap('/tf',ns+'/tf'),SetRemap('/tf_static',ns+'/tf_static'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/ur_rsp.launch.py')),
            launch_arguments=arguments.items())])
    minimal=os.environ.get('UWA_PROTECTION_BACKEND') == 'minimal'
    manager=Node(package='controller_manager',executable='ros2_control_node',namespace=ns,
                 additional_env={'UWA_RTDE_JOINT_STATE_TOPIC':ns+'/rtde_joint_state'}
                 if minimal and not mock else {},
                 parameters=[str(file)],remappings=[('~/robot_description',ns+'/robot_description'),
                     ('robot_description',ns+'/robot_description'),('/tf',ns+'/tf'),('/tf_static',ns+'/tf_static')],output='screen')
    active=['joint_state_broadcaster','io_and_status_controller',
            'speed_scaling_state_broadcaster','force_torque_sensor_broadcaster',
            'ur_configuration_controller']
    inactive=['joint_trajectory_controller','scaled_joint_trajectory_controller',
              'forward_velocity_controller',CARTESIAN]
    if minimal:
        inactive.append('collision_hold_controller')
    def spawner(names,inactive=False):
        return Node(package='controller_manager',executable='spawner',namespace=ns,
            additional_env={'ROS_HOME':str(Path(directory)/'spawner_ros_home')},
            arguments=[*names,'-c',ns+'/controller_manager','--controller-manager-timeout','0',
                       '--service-call-timeout','60',
                       '--param-file',str(file),*(['--inactive'] if inactive else [])],
            output='screen')
    first=spawner(active);second=spawner(inactive,True)
    def after_broadcasters(event,context):
        if event.returncode!=0:return [LogInfo(msg=f'{ns}: broadcaster startup failed; motion controllers not loaded.')]
        return [second]
    # A dead manager must not leave helper nodes and the arm's launch lock behind.
    manager_exit=RegisterEventHandler(OnProcessExit(target_action=manager,
        on_exit=[EmitEvent(event=Shutdown(reason=f'{ns}: controller manager exited; cleaning up its launch'))]))
    actions=[rsp,manager_exit,manager,RegisterEventHandler(OnProcessExit(target_action=first,on_exit=after_broadcasters)),first]
    if not mock:
        actions.extend([
            Node(package='ur_robot_driver',executable='dashboard_client',name='dashboard_client',
                 namespace=ns,parameters=[{'robot_ip':arm['ip'],'receive_timeout':3.0}],output='screen'),
            Node(package='ur_robot_driver',executable='robot_state_helper',name='ur_robot_state_helper',
                 namespace=ns,parameters=[{'robot_ip':arm['ip'],'headless_mode':False}],output='screen'),
            Node(package='ur_robot_driver',executable='controller_stopper_node',name='controller_stopper',
                 namespace=ns,parameters=[{'headless_mode':False,'joint_controller_active':False,
                   'consistent_controllers':active}],output='screen')])
    return actions
