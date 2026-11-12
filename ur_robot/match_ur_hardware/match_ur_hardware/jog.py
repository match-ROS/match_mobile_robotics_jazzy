"""Local Cartesian command transport for the existing MATCH controller."""
import uuid

from geometry_msgs.msg import TwistStamped
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool

from .profiles import CARTESIAN


class JogTransport:
    def __init__(self,profile,domain=66):
        self.profile=profile;self.context=Context();self.context.init(args=[],domain_id=domain)
        self.node=Node('uwa_jog_'+uuid.uuid4().hex[:8],context=self.context,
            parameter_overrides=[Parameter('use_sim_time',value=False)])
        self.publisher=self.node.create_publisher(TwistStamped,
            profile['namespace']+'/'+CARTESIAN+'/equilibrium_twist_cmd',10)
        self.program_running=None
        self.subscription=self.node.create_subscription(Bool,
            profile['namespace']+'/io_and_status_controller/robot_program_running',
            lambda msg:setattr(self,'program_running',msg.data),10)
        self.executor=SingleThreadedExecutor(context=self.context);self.executor.add_node(self.node)

    def publish(self,values):
        msg=TwistStamped();msg.header.stamp=self.node.get_clock().now().to_msg()
        msg.header.frame_id=self.profile['prefix']+'base_link'
        msg.twist.linear.x,msg.twist.linear.y,msg.twist.linear.z=map(float,values[:3])
        msg.twist.angular.x,msg.twist.angular.y,msg.twist.angular.z=map(float,values[3:])
        self.publisher.publish(msg)

    def spin(self):self.executor.spin_once(timeout_sec=0.)
    def subscribers(self):return self.publisher.get_subscription_count()

    def close(self):
        self.executor.shutdown();self.node.destroy_node();self.context.try_shutdown()
