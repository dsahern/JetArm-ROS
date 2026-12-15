#!/usr/bin/env python3
"""Gamepad teleoperation for the JetArm: direct servo control.

Hiwonder's kinematics solver (forward/inverse_kinematics.so) is a Python 3.10
binary and cannot load under ROS 2 Jazzy (Python 3.12), so each button pair
drives one servo directly instead of moving the gripper in X/Y/Z.

Controls:
    D-Pad Left / Right  rotate base               (servo 1)
    D-Pad Up / Down     shoulder forward / back   (servo 2)
    L1 / L2             elbow up / down           (servo 3)
    R1 / R2             wrist pitch up / down     (servo 4)
    X / B               rotate gripper wrist      (servo 5)
    A / Y               open / close the gripper  (servo 10)
    START               reset the arm to its home posture

Needs the servo stack (controller_manager) running; it does not need the
kinematics node.
"""

import threading
import time

import evdev
import rclpy

from rclpy.node import Node
from servo_controller_msgs.msg import ServosPosition, ServoStateList
from servo_controller.bus_servo_control import set_servo_position


class JetArmGamepad(Node):

    # Linux input event codes -> (button name, label, arm action)
    # This ShanWan pad (USB 2563:0575) does not follow the kernel's BTN_A/B/X/Y
    # naming. Confirmed on the real pad: 304, 306, 308-311.
    # Unconfirmed guesses: 305, 307, 312-316.
    BUTTONS = {
        304: ("y", "Y", "close gripper (servo 10)"),
        305: ("b", "B", "rotate gripper wrist right (servo 5)"),
        306: ("a", "A", "open gripper (servo 10)"),
        307: ("x", "X", "rotate gripper wrist left (servo 5)"),
        308: ("l1", "L1", "elbow up (servo 3)"),
        309: ("r1", "R1", "wrist pitch up (servo 4)"),
        310: ("l2", "L2", "elbow down (servo 3)"),
        311: ("r2", "R2", "wrist pitch down (servo 4)"),
        312: ("select", "SELECT", "no action"),
        313: ("start", "START", "reset arm to home posture"),
        314: ("l3", "L3 (left stick click)", "no action"),
        315: ("r3", "R3 (right stick click)", "no action"),
        316: ("mode", "MODE", "no action"),
    }

    # D-pad (hat) values -> (label, arm action). Up is -1 on HAT0Y.
    HAT_X = {
        -1: ("D-Pad Left", "rotate base left (servo 1)"),
        1: ("D-Pad Right", "rotate base right (servo 1)"),
    }
    HAT_Y = {
        -1: ("D-Pad Up", "shoulder forward (servo 2)"),
        1: ("D-Pad Down", "shoulder back (servo 2)"),
    }

    # Servo id -> (control that increases the pulse, control that decreases it,
    #              pulses per tick).
    # If a servo moves the wrong way, swap its two controls.
    # 'dpad_*' entries are D-pad directions; the rest are button names.
    SERVO_CONTROLS = {
        1: ('dpad_left', 'dpad_right', 10),   # base
        2: ('dpad_down', 'dpad_up', 10),      # shoulder
        3: ('l1', 'l2', 10),                  # elbow
        4: ('r1', 'r2', 10),                  # wrist pitch
        5: ('x', 'b', 10),                    # wrist rotation
        10: ('y', 'a', 15),                   # gripper: higher pulse = more closed
    }

    # Home posture, taken from servo_controller/actions.py go_home()
    HOME_POSTURE = ((1, 500), (2, 560), (3, 130), (4, 115), (5, 500), (10, 200))
    HOME_DURATION = 1.5  # seconds

    TICK = 0.1             # seconds between control updates
    SERVO_MIN = 0          # pulse limits from servo_controller.yaml
    SERVO_MAX = 1000

    def __init__(self):
        super().__init__('jetarm_gamepad')

        self.servo_pub = self.create_publisher(ServosPosition, '/servo_controller', 10)

        self.create_subscription(
            ServoStateList,
            '/controller_manager/servo_states',
            self.servo_callback,
            10
        )

        self.lock = threading.Lock()

        # Gamepad state (written by the input thread)
        self.buttons = set()
        self.hat_x = 0
        self.hat_y = 0
        self.reset_requested = False

        # Commanded servo positions, initialised from the first servo_states message
        self.positions = None
        self.homing_until = 0.0

        self.device_path = '/dev/input/event1'

        threading.Thread(target=self.read_gamepad, daemon=True).start()

        self.create_timer(self.TICK, self.control_loop)
        self.create_timer(5.0, self.check_feedback)

        self.get_logger().info('JetArm gamepad controller started (direct servo control)')

    # ------------------------------------------------------------------
    # Servo feedback
    # ------------------------------------------------------------------

    def servo_callback(self, msg):
        if self.positions is not None:
            return

        states = {servo.id: int(servo.position) for servo in msg.servo_state}
        if set(self.SERVO_CONTROLS).issubset(states):
            self.positions = {sid: states[sid] for sid in self.SERVO_CONTROLS}
            values = ' '.join(f'{sid}:{pos}' for sid, pos in self.positions.items())
            self.get_logger().info(f'Arm ready, starting servo positions {values}')

    def check_feedback(self):
        if self.positions is None:
            self.get_logger().warn(
                'No servo positions on /controller_manager/servo_states yet; '
                'the arm will not move until the servo stack is running '
                '(ros2 launch sdk jetarm_sdk.launch.py)'
            )

    # ------------------------------------------------------------------
    # Gamepad input (runs in its own thread)
    # ------------------------------------------------------------------

    def log_press(self, label, action, raw):
        self.get_logger().info(f'{label} pressed [{raw}] -> {action}')

    def log_release(self, label, raw):
        self.get_logger().info(f'{label} released [{raw}]')

    def read_gamepad(self):
        try:
            device = evdev.InputDevice(self.device_path)

            self.get_logger().info(f'Connected to {device.name}')

            for event in device.read_loop():

                if event.type == evdev.ecodes.EV_KEY:
                    name, label, action = self.BUTTONS.get(
                        event.code,
                        (None, f'Unknown button ({event.code})', 'no action')
                    )
                    raw = f'code {event.code}'

                    if event.value == 1:
                        self.log_press(label, action, raw)
                        if name:
                            with self.lock:
                                self.buttons.add(name)
                                if name == 'start':
                                    self.reset_requested = True
                    elif event.value == 0:
                        self.log_release(label, raw)
                        if name:
                            with self.lock:
                                self.buttons.discard(name)

                elif event.type == evdev.ecodes.EV_ABS:

                    if event.code == evdev.ecodes.ABS_HAT0X:
                        with self.lock:
                            previous = self.hat_x
                            self.hat_x = event.value
                        if event.value != 0:
                            self.log_press(*self.HAT_X[event.value], f'HAT0X {event.value}')
                        elif previous != 0:
                            self.log_release(self.HAT_X[previous][0], f'HAT0X {previous}')

                    elif event.code == evdev.ecodes.ABS_HAT0Y:
                        with self.lock:
                            previous = self.hat_y
                            self.hat_y = event.value
                        if event.value != 0:
                            self.log_press(*self.HAT_Y[event.value], f'HAT0Y {event.value}')
                        elif previous != 0:
                            self.log_release(self.HAT_Y[previous][0], f'HAT0Y {previous}')

        except Exception as exc:
            self.get_logger().error(f'Gamepad input error: {exc}')

    # ------------------------------------------------------------------
    # Control loop (timer)
    # ------------------------------------------------------------------

    def control_loop(self):
        with self.lock:
            active = set(self.buttons)
            hat_x = self.hat_x
            hat_y = self.hat_y
            reset = self.reset_requested
            self.reset_requested = False

        if self.positions is None:
            return

        now = time.time()

        if reset:
            if now < self.homing_until:
                self.get_logger().info('START ignored: already moving home')
            else:
                self.publish_servos(self.HOME_DURATION, self.HOME_POSTURE, 'home')
                self.positions.update(dict(self.HOME_POSTURE))
                self.homing_until = now + self.HOME_DURATION
            return

        if now < self.homing_until:
            return   # let the home move finish

        if hat_x < 0:
            active.add('dpad_left')
        elif hat_x > 0:
            active.add('dpad_right')
        if hat_y < 0:
            active.add('dpad_up')
        elif hat_y > 0:
            active.add('dpad_down')

        commands = []
        for sid, (increase, decrease, step) in self.SERVO_CONTROLS.items():
            direction = int(increase in active) - int(decrease in active)
            if not direction:
                continue
            target = self.clamp(self.positions[sid] + direction * step)
            if target != self.positions[sid]:
                self.positions[sid] = target
                commands.append((sid, target))

        if commands:
            self.publish_servos(self.TICK * 1.5, commands, 'gamepad')

    def publish_servos(self, duration, positions, reason):
        """Log the servo command, then publish it to /servo_controller."""
        values = ' '.join(f'{sid}:{int(pulse)}' for sid, pulse in positions)
        self.get_logger().info(
            f'Publish [{reason}] duration={duration:.2f}s servos {values}'
        )
        set_servo_position(self.servo_pub, duration, positions)

    def clamp(self, value):
        return max(self.SERVO_MIN, min(self.SERVO_MAX, int(value)))


def main(args=None):

    rclpy.init(args=args)

    node = JetArmGamepad()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        if rclpy.ok():   # Jazzy already shuts down on Ctrl-C
            rclpy.shutdown()


if __name__ == '__main__':
    main()
