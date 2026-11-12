"""Single-arm FollowJointTrajectory execution; no Power/Brake/Play calls."""
import math
import time

import rclpy
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from action_msgs.msg import GoalStatus


def trajectory_goal(joints, points):
    if len(joints)!=6 or len(set(joints))!=6 or len(points)<2:
        raise ValueError('Expected six distinct joints and at least two trajectory points')
    goal=FollowJointTrajectory.Goal();goal.trajectory.joint_names=list(joints)
    previous=-1.
    for point in points:
        t=float(point['time'])
        if not math.isfinite(t) or t<=previous or t<0:
            raise ValueError('Trajectory times must be finite and strictly increasing')
        msg=JointTrajectoryPoint()
        for field in ('positions','velocities','accelerations'):
            values=[float(v) for v in point[field]]
            if len(values)!=6 or not all(math.isfinite(v) for v in values):
                raise ValueError('Trajectory fields must have six finite values')
            setattr(msg,field,values)
        ns=round(t*1e9);msg.time_from_start=Duration(sec=ns//10**9,nanosec=ns%10**9)
        goal.trajectory.points.append(msg);previous=t
    goal.goal_time_tolerance=Duration(sec=5)
    return goal


def execute_trajectory(node, profile, points, *, mock, guard=lambda:None,
                       feedback=lambda msg:None, action_client=None):
    """Caller checks geometry/state. Activate only this arm's native JTC.

    Cancel and deactivate this arm on interruption/telemetry error/timeout.
    Other arms and Dashboard state are never commanded.
    """
    from .operations import switch
    controller='joint_trajectory_controller' if mock else 'scaled_joint_trajectory_controller'
    own_client=action_client is None
    client=action_client or ActionClient(node,FollowJointTrajectory,profile['namespace']+'/'+controller+'/follow_joint_trajectory')
    handle=None;requested=None;completed=False;switched=False
    def wait(future,timeout,check=True):
        end=time.monotonic()+timeout
        while not future.done() and time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.02)
            if check:guard()
        if not future.done():raise RuntimeError('Trajectory action timed out')
        return future.result()
    try:
        goal=trajectory_goal(profile['joint_names'],points)
        guard();switch(node,profile,target=controller);switched=True
        if not client.wait_for_server(timeout_sec=5):
            raise RuntimeError('Native trajectory action unavailable')
        guard()
        requested=client.send_goal_async(goal,feedback_callback=feedback)
        handle=wait(requested,5)
        if handle is None or not handle.accepted:
            raise RuntimeError('Native trajectory goal rejected')
        result=wait(handle.get_result_async(),points[-1]['time']*3+30)
        if result.status!=GoalStatus.STATUS_SUCCEEDED or result.result.error_code!=0:
            raise RuntimeError(f'Trajectory failed: status={result.status}, {result.result.error_string}')
        completed=True
        return {'success':True,'controller':controller,'result_code':result.result.error_code}
    finally:
        # Acknowledgements can arrive after Ctrl+C/error; collect before cancel.
        try:
            if not completed:
                if handle is None and requested is not None:
                    try:handle=wait(requested,3,check=False)
                    except Exception:pass
                if handle is not None and handle.accepted:
                    try:wait(handle.cancel_goal_async(),3,check=False)
                    except Exception:pass
                if switched:switch(node,profile)
        finally:
            if own_client:client.destroy()
