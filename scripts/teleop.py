#!/usr/bin/env python3
"""Fly the simulated drone from the keyboard, using PX4 offboard mode.

Run inside the container:  python3 /scripts/teleop.py
Do not run it at the same time as waypoint_node: both would send targets.

Keys move a target point, and PX4 flies to it. Directions are relative to the drone's nose.
"""
import math
import os
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLocalPosition, VehicleStatus)

HELP = """
  t  take off          l  land            x  quit (lands first)
  w/s  forward/back    a/d  left/right
  r/f  up/down         q/e  turn left/right
  Hold a key to move; let go to hover.
  Teleop only steers after t, and lets go after l or x. To hand over to the planner, press l.
"""

# key: (forward, right, down, turn), each -1, 0 or 1
MOVES = {'w': (1, 0, 0, 0), 's': (-1, 0, 0, 0), 'a': (0, -1, 0, 0), 'd': (0, 1, 0, 0),
         'r': (0, 0, -1, 0), 'f': (0, 0, 1, 0), 'q': (0, 0, 0, -1), 'e': (0, 0, 0, 1)}

SPEED = 1.5          # m/s
CLIMB = 1.0          # m/s
TURN = 0.8           # rad/s
MAX_LEAD = 1.5       # m the target may run ahead of the drone
KEY_TIMEOUT = 0.6    # s; terminals send no key-release event, only key repeats
TAKEOFF_HEIGHT = 2.0
BRAKE_TIME = 0.3     # s of current velocity left to stop in after a key is released
DT = 0.05


def versioned(msg_type, topic):
    version = getattr(msg_type, 'MESSAGE_VERSION', 0)
    return f'{topic}_v{version}' if version else topic


class Teleop(Node):
    def __init__(self):
        super().__init__('teleop')
        self.mode_pub = self.create_publisher(
            OffboardControlMode, versioned(OffboardControlMode, '/fmu/in/offboard_control_mode'), 10)
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, versioned(TrajectorySetpoint, '/fmu/in/trajectory_setpoint'), 10)
        self.command_pub = self.create_publisher(
            VehicleCommand, versioned(VehicleCommand, '/fmu/in/vehicle_command'), 10)
        self.create_subscription(
            VehicleLocalPosition, versioned(VehicleLocalPosition, '/fmu/out/vehicle_local_position'),
            self.on_position, qos_profile_sensor_data)
        self.create_subscription(
            VehicleStatus, versioned(VehicleStatus, '/fmu/out/vehicle_status'),
            self.on_status, qos_profile_sensor_data)

        self.position = None
        self.status = None
        self.target = [0.0, 0.0, 0.0]   # NED
        self.yaw = 0.0
        self.move = (0, 0, 0, 0)
        self.move_time = 0.0
        self.moving = False
        self.engage_until = 0.0
        self.in_control = False   # True between t and l: only then do we send targets
        self.last_request = 0.0
        self.last_print = 0.0
        self.create_timer(DT, self.step)

    def on_position(self, msg):
        self.position = msg

    def on_status(self, msg):
        self.status = msg

    def armed(self):
        return self.status is not None and self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED

    def offboard(self):
        return (self.status is not None
                and self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)

    def say(self, text):
        print(f'\r\033[K{text}', flush=True)

    def key(self, k):
        now = time.monotonic()
        if k in MOVES:
            self.move, self.move_time = MOVES[k], now
        elif k == 't':
            if self.position is None:
                self.say('No position from PX4 yet. Is the simulator running?')
                return
            p = self.position
            self.target = [p.x, p.y, p.z if (self.armed() and p.z < -1.0) else p.z - TAKEOFF_HEIGHT]
            self.yaw = p.heading
            self.engage_until = now + 10.0
            self.in_control = True
            # PX4 wants setpoints already streaming before it accepts offboard mode.
            self.last_request = now
            self.say('Taking off...')
        elif k == 'l':
            self.engage_until = 0.0
            self.in_control = False
            self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            self.say('Landing...')

    def step(self):
        if self.position is None:
            return
        now = time.monotonic()
        p = self.position

        if now < self.engage_until:
            if self.armed() and self.offboard():
                self.engage_until = 0.0
                self.say('Flying. Use w/a/s/d, r/f, q/e.')
            elif now - self.last_request >= 1.0:
                self.last_request = now
                self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
        elif self.in_control and self.offboard() and self.armed():
            if now - self.move_time < KEY_TIMEOUT:
                self.apply_move()
                self.moving = True
            elif self.moving:
                # Key released: stop near here instead of flying on to the old target.
                self.moving = False
                self.target = [p.x + p.vx * BRAKE_TIME, p.y + p.vy * BRAKE_TIME,
                               p.z + p.vz * BRAKE_TIME]
        else:
            if self.in_control and not now < self.engage_until:
                # Something else took over (a failsafe, or PX4 left offboard mode): let go.
                self.in_control = False
                self.say('Teleop released control.')
            # Not in control: keep the target on the drone so nothing jumps later.
            self.target = [p.x, p.y, p.z]
            self.yaw = p.heading

        # Send targets only after t. Otherwise they would fight the planner, or PX4's own
        # landing setpoints.
        if now < self.engage_until or (self.in_control and self.offboard()):
            self.publish_setpoint()

        if now - self.last_print >= 0.5:
            self.last_print = now
            state = 'armed' if self.armed() else 'disarmed'
            print(f'\r\033[Knorth {p.x:6.2f}  east {p.y:6.2f}  height {-p.z:5.2f}  [{state}]',
                  end='', flush=True)

    def apply_move(self):
        forward, right, down, turn = self.move
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.target[0] += (forward * c - right * s) * SPEED * DT
        self.target[1] += (forward * s + right * c) * SPEED * DT
        self.target[2] = min(self.target[2] + down * CLIMB * DT, self.position.z + MAX_LEAD)
        self.yaw = math.remainder(self.yaw + turn * TURN * DT, math.tau)

        # Keep the target close, so releasing the key stops the drone quickly.
        here = (self.position.x, self.position.y, self.position.z)
        for i in range(3):
            self.target[i] = max(here[i] - MAX_LEAD, min(here[i] + MAX_LEAD, self.target[i]))

    def publish_setpoint(self):
        stamp = self.get_clock().now().nanoseconds // 1000
        self.mode_pub.publish(OffboardControlMode(position=True, timestamp=stamp))
        nan = float('nan')
        self.setpoint_pub.publish(TrajectorySetpoint(
            position=[float(v) for v in self.target], velocity=[nan] * 3, acceleration=[nan] * 3,
            yaw=float(self.yaw), yawspeed=nan, timestamp=stamp))

    def command(self, command, param1=0.0, param2=0.0):
        self.command_pub.publish(VehicleCommand(
            command=command, param1=param1, param2=param2, target_system=1, target_component=1,
            source_system=1, source_component=1, from_external=True,
            timestamp=self.get_clock().now().nanoseconds // 1000))


def main():
    if not sys.stdin.isatty():
        sys.exit('Run this in an interactive terminal (docker exec -it ...).')
    rclpy.init()
    node = Teleop()
    print(HELP)
    settings = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            if select.select([sys.stdin], [], [], 0)[0]:
                keys = os.read(sys.stdin.fileno(), 64).decode(errors='ignore').lower()
                if 'x' in keys:
                    break
                for k in keys:
                    node.key(k)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        if rclpy.ok():
            if node.armed():
                node.say('Landing before exit...')
                node.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                end = time.monotonic() + 1.0
                while time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=0.05)
            rclpy.shutdown()
        print()


if __name__ == '__main__':
    main()
