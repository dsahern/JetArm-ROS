
#!/usr/bin/env python3

import threading

import evdev
import rclpy

from rclpy.node import Node
from servo_controller_msgs.msg import ServoStateList
from servo_controller.bus_servo_control import set_servo_position


class JetArmGamepad(Node):

    # Linux input event codes
    BUTTONS = {
        304: "south",
        305: "east",
        306: "c",
        307: "north",
        308: "west",
        309: "z",
        310: "l1",
        311: "r1",
        312: "l2",
        313: "r2",
        314: "select",
        315: "start",
        316: "mode",
    }

    def __init__(self):
        super().__init__('jetarm_gamepad')

        self.pub = self.create_publisher(
            __import__(
                'servo_controller_msgs.msg',
                fromlist=['ServosPosition']
            ).ServosPosition,
            '/servo_controller',
            10
        )

        self.create_subscription(
            ServoStateList,
            '/controller_manager/servo_states',
            self.servo_callback,
            10
        )

        self.positions = {}
        self.initialized = False

        self.buttons = set()
        self.hat_x = 0
        self.hat_y = 0

        self.lock = threading.Lock()

        # Conservative initial movement limits.
        # These are relative to the positions observed at startup.
        self.max_offset = 30
        self.step = 2

        self.servos = {
            1: ('dpad_x', 1),
            2: ('dpad_y', -1),
            3: ('l1', 'r1'),
            4: ('l2', 'r2'),
            5: ('west', 'east'),
            10: ('south', 'north'),
        }

        self.startup_positions = {}

        self.timer = self.create_timer(0.1, self.control_loop)

        self.device_path = '/dev/input/event1'

        self.device_thread = threading.Thread(
            target=self.read_gamepad,
            daemon=True
        )
        self.device_thread.start()

        self.get_logger().info('JetArm gamepad controller started')

    def servo_callback(self, msg):
        if self.initialized:
            return

        for servo in msg.servo_state:
            self.positions[servo.id] = servo.position

        required = {1, 2, 3, 4, 5, 10}

        if required.issubset(self.positions):
            self.startup_positions = dict(self.positions)
            self.initialized = True

            self.get_logger().info(
                f'Servo feedback initialized: {self.positions}'
            )

    def read_gamepad(self):
        try:
            device = evdev.InputDevice(self.device_path)

            self.get_logger().info(
                f'Connected to {device.name}'
            )

            for event in device.read_loop():

                with self.lock:

                    if event.type == evdev.ecodes.EV_KEY:
                        name = self.BUTTONS.get(event.code)

                        if name:
                            if event.value == 1:
                                self.buttons.add(name)
                            elif event.value == 0:
                                self.buttons.discard(name)

                    elif event.type == evdev.ecodes.EV_ABS:

                        if event.code == evdev.ecodes.ABS_HAT0X:
                            self.hat_x = event.value

                        elif event.code == evdev.ecodes.ABS_HAT0Y:
                            self.hat_y = event.value

        except Exception as exc:
            self.get_logger().error(
                f'Gamepad input error: {exc}'
            )

    def control_loop(self):

        if not self.initialized:
            return

        with self.lock:
            buttons = set(self.buttons)
            hat_x = self.hat_x
            hat_y = self.hat_y

        changes = {}

        # D-pad controls servos 1 and 2
        changes[1] = hat_x * self.step
        changes[2] = hat_y * self.step

        # Shoulder buttons control servos 3 and 4
        changes[3] = (
            int('r1' in buttons) - int('l1' in buttons)
        ) * self.step

        changes[4] = (
            int('r2' in buttons) - int('l2' in buttons)
        ) * self.step

        # Face buttons control gripper rotation and opening
        changes[5] = (
            int('east' in buttons) - int('west' in buttons)
        ) * self.step

        changes[10] = (
            int('north' in buttons) - int('south' in buttons)
        ) * self.step

        commands = []

        for servo_id, delta in changes.items():

            if delta == 0:
                continue

            current = self.positions[servo_id]
            initial = self.startup_positions[servo_id]

            target = current + delta

            lower = initial - self.max_offset
            upper = initial + self.max_offset

            target = max(lower, min(upper, target))

            if target != current:
                self.positions[servo_id] = target
                commands.append((servo_id, target))

        if commands:
            set_servo_position(
                self.pub,
                0.15,
                commands
            )


def main(args=None):

    rclpy.init(args=args)

    node = JetArmGamepad()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

