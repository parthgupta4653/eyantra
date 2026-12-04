import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

class JointStateService(Node):
    def __init__(self):
        super().__init__('joint_state_service')
        self.joint_angles = {}
        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_states_callback,
            10
        )

        # Service server to provide joint angles on request
        self.srv = self.create_service(Trigger, '/get_angles', self.handle_get_joint_angles)

    def joint_states_callback(self, msg):
        """Update stored joint angles on each /joint_states message."""
        self.joint_angles = dict(zip(msg.name, msg.position))

    def handle_get_joint_angles(self, request, response):
        """Service handler to return joint angles."""
        if self.joint_angles:
            # Prepare a response string with joint names and angles
            response.success = True
            response.message = "\n".join(f"{angle} " for _, angle in self.joint_angles.items())
        else:
            response.success = False
            response.message = "No joint state data available."

        return response

def main(args=None):
    rclpy.init(args=args)
    node = JointStateService()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
