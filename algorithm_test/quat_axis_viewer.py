#!/usr/bin/env python3
"""Visualize a C2E module quaternion as rotated sensor X/Y/Z axes.

UDP mode reads type 0x03 telemetry from can2ethernet_fw (Q14, little-endian,
component order w,x,y,z) and defaults to module 0x101.
The display reference is +X left, +Y forward, +Z out of the board (up).
The default display swaps and negates ZYX roll/pitch and keeps sensor yaw,
then negates each vector's X and Z coordinates.
Use --raw to bypass all display corrections.
"""

import argparse
import math
import socket
import struct
import time


def rotate_vector(q, v):
    """Rotate vector v by unit quaternion q=(w,x,y,z)."""
    w, x, y, z = q
    vx, vy, vz = v
    # q * (0,v) * conjugate(q), expanded.
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (vx + w * tx + y * tz - z * ty,
            vy + w * ty + z * tx - x * tz,
            vz + w * tz + x * ty - y * tx)


def display_axes(q, raw=False):
    """Swap and negate roll/pitch, keep sensor yaw, then negate display X/Z."""
    if not raw:
        w, qx, qy, qz = q
        roll = math.atan2(2.0 * (w * qx + qy * qz),
                          1.0 - 2.0 * (qx * qx + qy * qy))
        pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * qy - qz * qx))))
        yaw = math.atan2(2.0 * (w * qz + qx * qy),
                         1.0 - 2.0 * (qy * qy + qz * qz))
        # Previous display used -yaw; +yaw reverses that rotation again.
        # Rebuild Rz(yaw) Ry(-sensor_roll) Rx(-sensor_pitch), keeping the
        # displayed basis labels and coordinate sign corrections unchanged.
        cr, sr = math.cos(-pitch / 2.0), math.sin(-pitch / 2.0)
        cp, sp = math.cos(-roll / 2.0), math.sin(-roll / 2.0)
        cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
        q = (cr * cp * cy + sr * sp * sy,
             sr * cp * cy - cr * sp * sy,
             cr * sp * cy + sr * cp * sy,
             cr * cp * sy - sr * sp * cy)
    axes = []
    for basis in ((1, 0, 0), (0, 1, 0), (0, 0, 1)):
        x, y, z = rotate_vector(q, basis)
        if not raw:
            x = -x
            z = -z
        axes.append((x, y, z))
    return axes


def decode_type03(packet, module):
    if len(packet) != 86 or packet[0] != 0x03:
        return None
    offset = 1 + (module - 1) * 17
    flags = packet[offset]
    if flags & ~3 or not (flags & 2):
        return None
    # Firmware zeroes fields when their valid flag is clear.
    if not (flags & 1) and any(packet[offset + 1:offset + 9]):
        return None
    if not (flags & 2) and any(packet[offset + 9:offset + 17]):
        return None
    q14 = struct.unpack_from('<4h', packet, offset + 9)
    if any(value < -16384 or value > 16384 for value in q14):
        return None
    q = tuple(value / 16384.0 for value in q14)
    norm = math.sqrt(sum(value * value for value in q))
    if norm < 1e-8:
        return None
    return tuple(value / norm for value in q)


def udp_quaternions(args):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(('0.0.0.0', args.port))
    sock.settimeout(0.25)
    next_register = 0.0
    while True:
        now = time.monotonic()
        if now >= next_register:
            sock.sendto(b'C2E_VIEW', (args.board_ip, args.board_port))
            next_register = now + 1.0
        try:
            packet, peer = sock.recvfrom(1500)
        except socket.timeout:
            continue
        # Accept telemetry from the configured board.
        # The board's UDP source port can differ from its command port.
        if peer[0] != args.board_ip:
            continue
        q = decode_type03(packet, args.module)
        if q is not None:
            yield q


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--module', type=int, default=1, choices=range(1, 6),
                        help='C2E module number (1 is CAN ID 0x101; default: 1)')
    parser.add_argument('--board-ip', default='192.168.1.107')
    parser.add_argument('--board-port', type=int, default=5000)
    parser.add_argument('--port', type=int, default=5001)
    parser.add_argument('--quat', type=float, nargs=4, metavar=('W', 'X', 'Y', 'Z'),
                        help='draw one supplied quaternion instead of reading UDP')
    parser.add_argument('--raw', action='store_true',
                        help='disable roll/pitch swap/negation and X/Z sign flips')
    args = parser.parse_args()

    try:
        import matplotlib.pyplot as plt
    except ImportError as exc:
        raise SystemExit('Matplotlib is required: python3 -m pip install matplotlib') from exc

    figure = plt.figure('BNO quaternion axis viewer')
    ax = figure.add_subplot(111, projection='3d')
    # Left/forward/up is a left-handed display reference. Reflect the plot X
    # direction only; do not infer a sensor mounting rotation from these labels.
    ax.set(xlim=(1.1, -1.1), ylim=(-1.1, 1.1), zlim=(-1.1, 1.1),
           xlabel='reference +X: left', ylabel='reference +Y: forward',
           zlabel='reference +Z: up / out of board',
           title=f'Module 0x{0x100 + args.module:03X}: quaternion axis viewer')
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=30, azim=-90)
    ax.quiver(0, 0, 0, 1, 0, 0, color='0.8', linestyle='dashed', alpha=.7)
    ax.quiver(0, 0, 0, 0, 1, 0, color='0.8', linestyle='dashed', alpha=.7)
    ax.quiver(0, 0, 0, 0, 0, 1, color='0.8', linestyle='dashed', alpha=.7)
    colors = ('red', 'green', 'blue')
    frame_label = 'sensor' if args.raw else 'board'
    labels = tuple(f'{frame_label} +{axis}' for axis in 'XYZ')
    arrows = [ax.quiver(0, 0, 0, 0, 0, 0, color=colors[i], linewidth=3)
              for i in range(3)]
    axis_labels = [ax.text(0, 0, 0, labels[i], color=colors[i]) for i in range(3)]
    info = ax.text2D(.02, .96, '', transform=ax.transAxes, family='monospace', va='top')

    def draw(q):
        norm = math.sqrt(sum(value * value for value in q))
        q = tuple(value / norm for value in q)
        for i, v in enumerate(display_axes(q, raw=args.raw)):
            arrows[i].remove()
            arrows[i] = ax.quiver(0, 0, 0, *v, color=colors[i], linewidth=3,
                                  arrow_length_ratio=.14, label=labels[i])
            axis_labels[i].set_position((v[0], v[1]))
            axis_labels[i].set_3d_properties(v[2], zdir='z')
        label = 'Display: X left, Y forward, Z up (out of board)'
        label += '\nRaw axes' if args.raw else '\nX/Z signs flipped; roll/pitch swapped and negated; sensor yaw'
        info.set_text(label + '\nRaw q (w,x,y,z): '
                      + ', '.join(f'{v:+.4f}' for v in q))
        figure.canvas.draw_idle()

    if args.quat:
        draw(tuple(args.quat))
        ax.legend(loc='upper right')
        plt.show()
        return

    print(f"Listening for type 0x03 telemetry, module 0x{0x100 + args.module:03X}, "
          f"UDP {args.board_ip}:{args.board_port} -> local :{args.port}")
    plt.show(block=False)
    plt.pause(.1)
    for q in udp_quaternions(args):
        print('0x%03X Q(w,x,y,z) = %s' % (
            0x100 + args.module, ', '.join(f'{value:+.4f}' for value in q)), flush=True)
        draw(q)
        figure.canvas.flush_events()
        if not plt.fignum_exists(figure.number):
            break
        plt.pause(.001)


if __name__ == '__main__':
    main()
