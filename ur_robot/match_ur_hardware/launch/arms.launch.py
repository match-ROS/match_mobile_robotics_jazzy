"""Start selected local UR driver instances, motion controllers inactive."""
from pathlib import Path
import fcntl
import os
import shutil
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration

from match_ur_hardware.profiles import load_profiles
from match_ur_hardware.launching import driver_actions

_locks=[]


def setup(context):
    inventory=LaunchConfiguration('inventory').perform(context)
    profiles=load_profiles(inventory)
    ids=LaunchConfiguration('arms').perform(context).split(',')
    if not ids or len(ids)!=len(set(ids)) or not set(ids)<=set(profiles):
        raise ValueError('Select unique known arm IDs')
    raw=LaunchConfiguration('mode').perform(context)
    if raw not in ('mock','hardware'):raise ValueError('mode must be mock or hardware')
    mock=raw=='mock'
    if not mock and any(not profiles[rid]['ip'] for rid in ids):
        raise ValueError('Real driver requires a configured IP for every selected arm')
    directory=Path(tempfile.mkdtemp(prefix='match-ur-'))
    acquired=[]
    try:
        for rid in ids:
            key=profiles[rid]['namespace'].strip('/').replace('/','-')
            lock=Path(f'/tmp/match-ur-{os.getuid()}-{os.environ.get("ROS_DOMAIN_ID","0")}-{key}.lock').open('a')
            try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:
                lock.close();raise RuntimeError(f'{rid}: already managed in this domain')
            acquired.append(lock)
    except Exception:
        for lock in acquired:lock.close()
        shutil.rmtree(directory,ignore_errors=True)
        raise
    _locks.extend(acquired)
    def cleanup(event,ctx):
        # Keep descriptors in _locks until launch itself exits, including child teardown.
        shutil.rmtree(directory,ignore_errors=True)
    actions=[RegisterEventHandler(OnShutdown(on_shutdown=cleanup))]
    for rid in ids:actions.extend(driver_actions(profiles[rid],directory,mock=mock))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('inventory'),
        DeclareLaunchArgument('arms'),
        DeclareLaunchArgument('mode',default_value='mock',choices=['mock','hardware']),
        OpaqueFunction(function=setup)])
