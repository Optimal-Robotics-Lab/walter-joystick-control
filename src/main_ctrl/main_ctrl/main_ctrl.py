
# ROS2 Imports:
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Joy

from walter_msgs.msg import (
    Command, MotorCommand, WheelMotorCommand,
)

# Standard Imports:
import numpy as np


class JoyControl(Node):
    def __init__(self):
        super().__init__('joy_control_node')
        # Control Rate:
        self.control_rate_s = 0.01 # 100 Hz

        # Safety variables
        self.safety_on = True
        self.prev_start_button = 0

        # Knee Control variables
        self.max_knee_vel = 0.2 * self.control_rate_s

        # Hip Control variables
        self.des_hip_splay = 0.0
        self.max_hip_vel = 0.2 * self.control_rate_s
        self.max_hip_angle = np.pi / 4  # 45 degrees
        self.min_hip_angle = -np.pi / 4  # -45 degrees

        # Wheel Control variables
        self.max_duty_cycle = 200.0

        # Default joystick values
        self.left_stick_vertical = 0.0
        self.left_stick_horizontal = 0.0
        self.right_stick_vertical = 0.0
        self.right_stick_horizontal = 0.0
        self.dpad_vertical = 0.0
        self.dpad_horizontal = 0.0

        # Motor Names:
        self.motors = {
            "front_right_knee",
            "front_right_hip",
            "front_left_knee",
            "front_left_hip",
            "rear_right_knee",
            "rear_right_hip",
            "rear_left_knee",
            "rear_left_hip",
        }

        # Initial Positions
        self.left_knee_position = 0.0
        self.right_knee_position = 0.0
        self.hip_position = 0.0

        # Create a subscriber to the /joy topic
        qos_profile = QoSProfile(depth=10)
        self.joy_subscriber = self.create_subscription(
            Joy,
            '/joy',
            self.joy_callback,
            qos_profile
        )

        self.command_publisher = self.create_publisher(
            Command,
            '/walter/command',
            qos_profile
        )

        self.command_timer = self.create_timer(self.control_rate_s, callback=self.command_callback)

    def joy_callback(self, msg):
        # Process joystick input
        axes = msg.axes
        buttons = msg.buttons
        self.left_stick_vertical = axes[0]
        self.left_stick_horizontal = axes[1]
        self.right_stick_vertical = axes[3]
        self.right_stick_horizontal = axes[2]
        self.dpad_vertical = msg.axes[5]
        self.dpad_horizontal = msg.axes[4]

    def command_callback(self):
        # Hip and Knee Control:
        for motor in self.motors:
            if "knee" in motor:
                # Knee Control:
                self.left_knee_position += np.clip(
                    self.max_knee_vel * (-self.right_stick_vertical + self.right_stick_horizontal),
                    -self.max_knee_vel,
                    self.max_knee_vel,
                )
                self.right_knee_position += np.clip(
                    self.max_knee_vel * (self.right_stick_vertical + self.right_stick_horizontal),
                    -self.max_knee_vel,
                    self.max_knee_vel,
                )
            elif "hip" in motor:
                # Hip Control:
                self.hip_position += np.clip(
                    self.max_hip_vel * self.dpad_vertical,
                    -self.max_hip_vel,
                    self.max_hip_vel,
                )
                self.hip_position = np.clip(
                    self.hip_position,
                    self.min_hip_angle,
                    self.max_hip_angle,
                )

        # Wheel Control:
        left_wheel_duty_cycle = np.clip(
            self.max_duty_cycle * (-self.left_stick_vertical + self.left_stick_horizontal),
            -self.max_duty_cycle,
            self.max_duty_cycle,
        )
        right_wheel_duty_cycle = np.clip(
            self.max_duty_cycle * (self.left_stick_vertical + self.left_stick_horizontal),
            -self.max_duty_cycle,
            self.max_duty_cycle,
        )

        # Construct Command Message:
        command = self.default_command()
        # Set Command Headers:
        command.high_level_control_mode = 2  # Set to User Control Mode
        # ODrive Control:
        for motor_command in command.motor_commands:
            if "knee" in motor_command.name:
                if "right" in motor_command.name:
                    motor_command.position_setpoint = self.right_knee_position
                else:
                    motor_command.position_setpoint = self.left_knee_position
            elif "hip" in motor_command.name:
                if ("front_right" in motor_command.name) or ("rear_left" in motor_command.name):
                    motor_command.position_setpoint = -self.hip_position
                else:
                    motor_command.position_setpoint = self.hip_position

        # Wheel Control:
        command.wheel_commands.velocity_setpoint = [
            right_wheel_duty_cycle, right_wheel_duty_cycle, left_wheel_duty_cycle, left_wheel_duty_cycle
        ] * 2
        command.wheel_commands.control_mode = 2 # Velocity Control Mode

        # Publish motor commands based on joystick input
        self.command_publisher.publish(command)

    def default_command(self):
        Cmd = Command()
        Cmd.high_level_control_mode = 0
        Cmd.master_gain = 1.0

        MotorCommands = []
        for motor in self.motors:
            MotorCmd = MotorCommand()
            MotorCmd.name = motor
            MotorCmd.position_setpoint = 0.0
            MotorCmd.velocity_setpoint = 0.0
            MotorCmd.feedforward_torque = 0.0
            MotorCmd.kp = 0.0
            MotorCmd.kd = 0.0
            MotorCmd.control_mode = 3
            MotorCmd.input_mode = 1
            MotorCmd.enable = True
            MotorCommands.append(MotorCmd)

        WheelMotorCmd = WheelMotorCommand()
        WheelMotorCmd.control_mode = 1
        WheelMotorCmd.velocity_setpoint = [ 0.0 ] * 8
        WheelMotorCmd.kp = [ 0.0 ] * 8

        Cmd.motor_commands = MotorCommands
        Cmd.wheel_commands = WheelMotorCmd
        return Cmd


def main(args=None):
    rclpy.init(args=args)

    joy_control_node = JoyControl()
    rclpy.spin(joy_control_node)
    joy_control_node.destroy_node()

    rclpy.shutdown()