#!/usr/bin/env python3
"""Para o braco quando o botao de emergencia e acionado (/emergency_stop).

Cancela todos os goals da trajetoria do braco e da task de manipulacao
(mesma logica do stop_motion do fbot_manipulator). NAO mexe no torque:
o braco segura a ultima posicao comandada.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from action_msgs.srv import CancelGoal
from std_msgs.msg import Bool


class ArmEstop(Node):
    def __init__(self):
        super().__init__("arm_estop_node")
        robot = self.declare_parameter("robot_name", "wx200").value
        actions = [f"/{robot}/arm_controller/follow_joint_trajectory",
                   "/fbot_manipulator/manipulation_task"]
        self.cancel_clients = [self.create_client(CancelGoal, f"{a}/_action/cancel_goal") for a in actions]
        self.estop = False
        self.create_subscription(
            Bool, "/emergency_stop", self.on_estop,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # repete enquanto apertado: um goal novo enviado durante a emergencia tambem e cancelado
        self.create_timer(0.2, self.cancel_all)

    def on_estop(self, msg):
        self.estop = msg.data
        if self.estop:
            self.cancel_all()

    def cancel_all(self):
        if not self.estop:
            return
        for c in self.cancel_clients:
            if c.service_is_ready():
                c.call_async(CancelGoal.Request())  # goal_info zerado = cancela todos


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(ArmEstop())


if __name__ == "__main__":
    main()
