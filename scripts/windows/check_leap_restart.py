"""Read-only checks used by the desktop LEAP restart command."""
import argparse
import json
import time


def torque_is_off(torque):
    return isinstance(torque, (list, tuple)) and len(torque) == 16 and all(
        value == 0 for value in torque)


def status_matches(status, phase):
    if status.get('simulated') is not False:
        return False
    if phase == 'stopped':
        return (
            status.get('state') in ('FAULT', 'STOPPED')
            and status.get('worker_shutdown_confirmed') is True
        )
    return (
        status.get('state') == 'IDLE' and status.get('healthy') is True
        and torque_is_off(status.get('torque'))
    )


def wait_for_status(phase, timeout):
    import rclpy
    from std_msgs.msg import String

    matched = False

    def receive(message):
        nonlocal matched
        try:
            status = json.loads(message.data)
        except ValueError:
            return
        if (node.count_publishers('/leap_hand/support_status') == 1
                and isinstance(status, dict) and status_matches(status, phase)):
            matched = True

    rclpy.init()
    node = rclpy.create_node('leap_restart_check')
    try:
        if phase == 'absent':
            deadline = time.monotonic() + 2
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.2)
                if ('leap_hand_primitive_server' in node.get_node_names()
                        or node.count_publishers('/leap_hand/support_status')):
                    return False
            return True
        node.create_subscription(String, '/leap_hand/support_status', receive, 10)
        deadline = time.monotonic() + timeout
        while not matched and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
        return matched
    finally:
        node.destroy_node()
        rclpy.shutdown()


def check_torque_off(port):
    from leap_hand_control.dynamixel_reader import DynamixelReader

    reader = DynamixelReader(port)
    try:
        reader.open()
        return torque_is_off(reader.read(time.monotonic()).validate().torque)
    finally:
        reader.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('phase', choices=('stopped', 'ready', 'absent', 'torque_off'))
    parser.add_argument('--port', default='COM6')
    args = parser.parse_args()
    if args.phase == 'torque_off':
        ok = check_torque_off(args.port)
    else:
        ok = wait_for_status(args.phase, 5 if args.phase == 'stopped' else 20)
    raise SystemExit(0 if ok else 1)
