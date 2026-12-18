"""Gravity-based lift estimation. Quaternions use (w, x, y, z)."""

from dataclasses import dataclass
import math
import xml.etree.ElementTree as ET


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def normalized(values):
    values = tuple(float(x) for x in values)
    norm = math.sqrt(dot(values, values))
    if not all(math.isfinite(x) for x in values) or norm < 1e-8:
        raise ValueError('Expected a finite, nonzero vector/quaternion')
    return tuple(x / norm for x in values)


def conjugate(q):
    return (q[0], -q[1], -q[2], -q[3])


def multiply(a, b):
    w, x, y, z = a
    v, i, j, k = b
    return (w*v - x*i - y*j - z*k,
            w*i + x*v + y*k - z*j,
            w*j - x*k + y*v + z*i,
            w*k + x*j - y*i + z*v)


def rotate(q, v):
    t = tuple(2.0 * x for x in cross(q[1:], v))
    c = cross(q[1:], t)
    return tuple(v[i] + q[0] * t[i] + c[i] for i in range(3))


def axis_rotation(axis, angle):
    s = math.sin(angle / 2.0)
    return (math.cos(angle / 2.0), *(s * x for x in axis))


def from_rpy(roll, pitch, yaw):
    return multiply(axis_rotation((0, 0, 1), yaw),
                    multiply(axis_rotation((0, 1, 0), pitch),
                             axis_rotation((1, 0, 0), roll)))


def module_orientation(sensor_q, sensor_from_module):
    """Compose physical mounting, without swapping Euler angles."""
    return normalized(multiply(normalized(sensor_q), sensor_from_module))


def local_gravity(world_from_module):
    """Unit downward gravity in module axes; independent of world yaw."""
    return rotate(conjugate(world_from_module), (0.0, 0.0, -1.0))


@dataclass(frozen=True)
class Joint:
    name: str
    parent: str
    child: str
    origin: tuple
    axis: tuple
    lower: float
    upper: float


def read_joints(description):
    joints = {}
    for element in ET.fromstring(description).findall('joint'):
        if element.get('type') == 'fixed':
            continue
        origin = element.find('origin')
        rpy = [float(x) for x in (origin.get('rpy', '0 0 0')
                                 if origin is not None else '0 0 0').split()]
        axis = element.find('axis')
        vector = [float(x) for x in (axis.get('xyz', '1 0 0')
                                    if axis is not None else '1 0 0').split()]
        limit = element.find('limit')
        lower, upper = -math.inf, math.inf
        if element.get('type') != 'continuous' and limit is not None:
            lower, upper = float(limit.get('lower')), float(limit.get('upper'))
        name = element.attrib['name']
        joints[name] = Joint(name, element.find('parent').attrib['link'],
                             element.find('child').attrib['link'],
                             from_rpy(*rpy), normalized(vector), lower, upper)
    return joints


def estimate_lift(parent_g, child_g, steer_angle, lift, steer,
                  min_projection=0.15, max_residual=0.25):
    """Solve g_parent = O_l R_l(theta) O_s R_s(psi) g_child.

    Project onto the plane perpendicular to the lift axis and take its signed
    angle. The yaw joint angle is a command estimate, not IMU world heading.
    Return None for poor observability, inconsistent gravity, or joint limits.
    """
    target = rotate(conjugate(lift.origin), parent_g)
    source = rotate(multiply(steer.origin, axis_rotation(steer.axis, steer_angle)),
                    child_g)
    a = lift.axis
    u = tuple(target[i] - dot(target, a) * a[i] for i in range(3))
    v = tuple(source[i] - dot(source, a) * a[i] for i in range(3))
    if min(math.sqrt(dot(u, u)), math.sqrt(dot(v, v))) < min_projection:
        return None
    angle = math.atan2(dot(a, cross(v, u)), dot(v, u))
    if not lift.lower - 0.05 <= angle <= lift.upper + 0.05:
        return None
    angle = max(lift.lower, min(lift.upper, angle))
    predicted = rotate(axis_rotation(a, angle), source)
    residual = math.sqrt(sum((x - y)**2 for x, y in zip(predicted, target)))
    if residual > max_residual:
        return None
    return angle
