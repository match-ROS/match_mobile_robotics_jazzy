"""Validate local multi-UR identities and derive unique resources."""
from copy import deepcopy
import ipaddress
import os
from pathlib import Path
import re

import yaml

JOINTS=('shoulder_pan_joint','shoulder_lift_joint','elbow_joint',
        'wrist_1_joint','wrist_2_joint','wrist_3_joint')
MODELS={'ur3','ur3e','ur5','ur5e','ur7e','ur10','ur10e','ur12e','ur16e','ur20','ur30'}
CARTESIAN='integrated_cartesian_admittance_controller'
MOTION=(CARTESIAN,'joint_trajectory_controller','scaled_joint_trajectory_controller',
        'forward_velocity_controller','forward_position_controller','forward_effort_controller',
        'freedrive_mode_controller','force_mode_controller','passthrough_trajectory_controller',
        'tool_contact_controller')


def load_profiles(path):
    path=Path(path).expanduser().resolve()
    data=yaml.safe_load(path.read_text())
    if not isinstance(data,dict) or not isinstance(data.get('robots'),dict) or not data['robots']:
        raise ValueError('Inventory must define robot profiles')
    root=str(data.get('ros_namespace','/ur_arms')).rstrip('/')
    if not re.fullmatch(r'/[a-z][a-z0-9_]*(/[a-z][a-z0-9_]*)*',root):
        raise ValueError('Invalid ROS namespace root')
    profiles={}
    ports=set();ips=set()
    for index,rid in enumerate(sorted(data['robots'])):
        if not re.fullmatch(r'[a-z][a-z0-9_]*',rid):raise ValueError('Invalid robot ID')
        arm=deepcopy(data['robots'][rid])
        if not isinstance(arm,dict):raise ValueError(f'{rid}: expected a mapping')
        arm.update(id=rid,namespace=f'{root}/{rid}',prefix=rid+'_',namespace_root=root)
        arm['ur_type']=arm.get('ur_type')
        if arm['ur_type'] not in MODELS:raise ValueError(f'{rid}: unsupported UR type')
        arm['ip']=arm.get('ip') or None
        if arm['ip']:
            ipaddress.IPv4Address(arm['ip'])
            if arm['ip'] in ips:raise ValueError('Duplicate robot IP')
            ips.add(arm['ip'])
        base=arm.get('port_base',51000+1000*index)
        if isinstance(base,bool) or not isinstance(base,int) or not 1024<=base<=65531:
            raise ValueError(f'{rid}: invalid port base')
        arm['ports']={key:base+offset for offset,key in enumerate(
            ('reverse_port','script_sender_port','trajectory_port','script_command_port'),1)}
        if ports & set(arm['ports'].values()):raise ValueError('Overlapping driver ports')
        ports.update(arm['ports'].values())
        arm['joint_names']=[arm['prefix']+j for j in JOINTS]
        arm['external_control_program']=str(arm.get('external_control_program') or '')
        arm['compliance_enabled']=arm.get('compliance_enabled',False)
        if not isinstance(arm['compliance_enabled'],bool):raise ValueError(f'{rid}: compliance_enabled must be boolean')
        kin=arm.get('kinematics_file')
        if kin:
            kin=Path(kin).expanduser()
            if not kin.is_absolute():kin=path.parent/kin
            if not kin.is_file():raise ValueError(f'{rid}: missing kinematics file {kin}')
            kin=str(kin.resolve())
        arm['kinematics_file']=kin or None
        profiles[rid]=arm
    return profiles


def controller_parameters(arm,upstream_file,*,mock):
    source=yaml.safe_load(Path(upstream_file).read_text().replace('$(var tf_prefix)',arm['prefix']))
    source['controller_manager']['ros__parameters'][CARTESIAN]={
        'type':'mur_control/IntegratedCartesianAdmittanceController'}
    prefix=arm['prefix']
    source[CARTESIAN]={'ros__parameters':{
        'robot_name':arm['namespace_root'].strip('/'),'arm':arm['id'],'prefix':prefix,
        'joints':arm['joint_names'],'command_joints':arm['joint_names'],
        'base_link':prefix+'base_link','tip_link':prefix+'tool0',
        'debug_base_frame':prefix+'base_link','command_frame':prefix+'base_link',
        'equilibrium_frame':prefix+'admittance_equilibrium_pose',
        'target_frame':prefix+'admittance_target_pose','inverse_mode':'jparse',
        'use_ft_sensor':arm['compliance_enabled'] and not mock,
        'require_wrench':arm['compliance_enabled'] and not mock,
        'admittance':[.0006,.0006,.0015,0.,0.,0.] if arm['compliance_enabled'] else [0.]*6,
        'wrench_twist_gain':[0.]*6,
        'ft_sensor_name':prefix+'tcp_fts_sensor',
        'max_linear_velocity':0.03,'max_angular_velocity':0.1,
        'max_joint_velocity':0.15,'max_joint_acceleration':0.2,'max_joint_jerk':0.5,
        'command_timeout':0.12,'wrench_bias_duration':1.0,
        # Existing plugin has a single other-arm chain, not a four-arm scene.
        # Loaded inactive; operator activation is separate from driver launch.
        'enable_collision_avoidance':False,
    }}
    if os.environ.get('UWA_PROTECTION_BACKEND') == 'minimal':
        # Candidate opt-in: retain controller names/action endpoints so reviewed
        # execution does not need a different ROS command API.
        for name in ('joint_trajectory_controller','scaled_joint_trajectory_controller'):
            source['controller_manager']['ros__parameters'][name]['type'] = (
                'uwa_cell_protection/PausableJointTrajectoryController')
            source[name]['ros__parameters'].update(
                pause_joint_acceleration=0.2, pause_joint_velocity=0.1,
                allow_trajectory_replacement=False)
        if not mock and arm['namespace'] == '/uwa_hardware/left_rear':
            source['scaled_joint_trajectory_controller']['ros__parameters']['probe_prefix'] = prefix
        source['controller_manager']['ros__parameters']['collision_hold_controller'] = {
            'type':'uwa_cell_motion/CollisionHold'}
        source['collision_hold_controller'] = {'ros__parameters':{
            'joints':arm['joint_names'], 'deceleration':0.2}}
    source['controller_manager']['ros__parameters']['update_rate']=100 if mock else (500 if arm['ur_type'].endswith('e') or arm['ur_type']=='ur7e' else 125)
    result={f'{arm["namespace"]}/controller_manager':source['controller_manager']}
    for key,value in source.items():
        if key!='controller_manager':result[f'{arm["namespace"]}/{key}']=value
    return result
