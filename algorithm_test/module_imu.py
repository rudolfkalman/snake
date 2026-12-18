"""Virtual IMUs mounted on the center-top of the snake modules."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math
import re
from typing import Sequence


Vector3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]

STANDARD_GRAVITY = 9.80665
GRAVITY_WORLD_M_S2: Vector3 = (0.0, 0.0, -STANDARD_GRAVITY)
MODULE_LINK_NAMES = (
    "base_start_1",
    "base1_1",
    "base2_1",
    "base3_1",
    "base_end_1",
)


@dataclass(frozen=True)
class ModuleImu:
    name: str
    link_name: str
    link_index: int
    local_mount_position_m: Vector3


@dataclass(frozen=True)
class ImuSample:
    """Gravity-field sample expressed in both world and IMU coordinates."""

    timestamp_s: float
    name: str
    link_name: str
    position_world_m: Vector3
    orientation_world_from_imu_xyzw: Quaternion
    gravity_world_m_s2: Vector3
    gravity_imu_m_s2: Vector3

    def as_dict(self) -> dict[str, object]:
        return asdict(self)


def world_vector_to_local(
    orientation_world_from_local_xyzw: Sequence[float],
    vector_world: Sequence[float],
) -> Vector3:
    """Rotate a world-frame vector into a local frame using a quaternion."""
    x, y, z, w = (float(value) for value in orientation_world_from_local_xyzw)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm == 0.0:
        raise ValueError("Orientation quaternion must not be zero")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm

    # Row-major rotation matrix R maps local vectors to world vectors.
    r00 = 1.0 - 2.0 * (y * y + z * z)
    r01 = 2.0 * (x * y - z * w)
    r02 = 2.0 * (x * z + y * w)
    r10 = 2.0 * (x * y + z * w)
    r11 = 1.0 - 2.0 * (x * x + z * z)
    r12 = 2.0 * (y * z - x * w)
    r20 = 2.0 * (x * z - y * w)
    r21 = 2.0 * (y * z + x * w)
    r22 = 1.0 - 2.0 * (x * x + y * y)

    vx, vy, vz = (float(value) for value in vector_world)
    # local = transpose(R) * world
    return (
        r00 * vx + r10 * vy + r20 * vz,
        r01 * vx + r11 * vy + r21 * vz,
        r02 * vx + r12 * vy + r22 * vz,
    )


def _imu_name(link_name: str) -> str:
    if link_name == "base_start_1":
        return "imu_start"
    if link_name == "base_end_1":
        return "imu_end"
    match = re.fullmatch(r"base(\d+)_1", link_name)
    return f"imu_{match.group(1)}" if match else f"imu_{link_name}"


def _link_pose(pybullet, body_id: int, link_index: int):
    if link_index == -1:
        return pybullet.getBasePositionAndOrientation(body_id)
    state = pybullet.getLinkState(
        body_id, link_index, computeForwardKinematics=True
    )
    return state[4], state[5]


def discover_module_imus(
    pybullet,
    body_id: int,
    link_names: Sequence[str] = MODULE_LINK_NAMES,
    mount_clearance_m: float = 0.008,
) -> list[ModuleImu]:
    """Place each IMU at the center of its module's upper surface."""
    link_indices = {-1: pybullet.getBodyInfo(body_id)[0].decode("utf-8")}
    for index in range(pybullet.getNumJoints(body_id)):
        link_indices[index] = pybullet.getJointInfo(body_id, index)[12].decode(
            "utf-8"
        )
    index_by_name = {name: index for index, name in link_indices.items()}

    missing = [name for name in link_names if name not in index_by_name]
    if missing:
        raise ValueError(f"IMU module link(s) not found: {', '.join(missing)}")

    imus = []
    for link_name in link_names:
        link_index = index_by_name[link_name]
        minimum, maximum = pybullet.getAABB(body_id, link_index)
        mount_world = (
            (minimum[0] + maximum[0]) * 0.5,
            (minimum[1] + maximum[1]) * 0.5,
            maximum[2] + mount_clearance_m,
        )
        link_position, link_orientation = _link_pose(
            pybullet, body_id, link_index
        )
        inverse_position, inverse_orientation = pybullet.invertTransform(
            link_position, link_orientation
        )
        local_position, _ = pybullet.multiplyTransforms(
            inverse_position,
            inverse_orientation,
            mount_world,
            (0.0, 0.0, 0.0, 1.0),
        )
        imus.append(
            ModuleImu(
                name=_imu_name(link_name),
                link_name=link_name,
                link_index=link_index,
                local_mount_position_m=tuple(local_position),
            )
        )
    return imus


class ModuleImuArray:
    """Read gravity vectors from all module-mounted virtual IMUs."""

    def __init__(
        self,
        pybullet,
        body_id: int,
        link_names: Sequence[str] = MODULE_LINK_NAMES,
        gravity_world_m_s2: Vector3 = GRAVITY_WORLD_M_S2,
    ) -> None:
        self.pybullet = pybullet
        self.body_id = body_id
        self.gravity_world_m_s2 = gravity_world_m_s2
        self.imus = discover_module_imus(pybullet, body_id, link_names)

    def sample(self, timestamp_s: float) -> list[ImuSample]:
        samples = []
        for imu in self.imus:
            link_position, link_orientation = _link_pose(
                self.pybullet, self.body_id, imu.link_index
            )
            position, orientation = self.pybullet.multiplyTransforms(
                link_position,
                link_orientation,
                imu.local_mount_position_m,
                (0.0, 0.0, 0.0, 1.0),
            )
            gravity_imu = world_vector_to_local(
                orientation, self.gravity_world_m_s2
            )
            samples.append(
                ImuSample(
                    timestamp_s=float(timestamp_s),
                    name=imu.name,
                    link_name=imu.link_name,
                    position_world_m=tuple(position),
                    orientation_world_from_imu_xyzw=tuple(orientation),
                    gravity_world_m_s2=self.gravity_world_m_s2,
                    gravity_imu_m_s2=gravity_imu,
                )
            )
        return samples


class ImuVisualizer:
    """Draw IMU boxes, names, and downward red gravity vectors."""

    def __init__(
        self,
        pybullet,
        imu_array: ModuleImuArray,
        vector_length_m: float = 0.20,
    ) -> None:
        self.pybullet = pybullet
        self.imu_array = imu_array
        self.vector_length_m = vector_length_m
        visual_shape = pybullet.createVisualShape(
            pybullet.GEOM_BOX,
            halfExtents=(0.018, 0.012, 0.006),
            rgbaColor=(1.0, 0.55, 0.0, 1.0),
        )
        self.marker_ids = {
            imu.name: pybullet.createMultiBody(
                baseMass=0.0, baseVisualShapeIndex=visual_shape
            )
            for imu in imu_array.imus
        }
        self.line_ids = {imu.name: -1 for imu in imu_array.imus}
        self.text_ids = {imu.name: -1 for imu in imu_array.imus}

    def update(self, samples: Sequence[ImuSample]) -> None:
        gx, gy, gz = self.imu_array.gravity_world_m_s2
        magnitude = math.sqrt(gx * gx + gy * gy + gz * gz)
        direction = (gx / magnitude, gy / magnitude, gz / magnitude)

        for sample in samples:
            position = sample.position_world_m
            self.pybullet.resetBasePositionAndOrientation(
                self.marker_ids[sample.name],
                position,
                sample.orientation_world_from_imu_xyzw,
            )
            vector_end = tuple(
                position[axis] + self.vector_length_m * direction[axis]
                for axis in range(3)
            )
            self.line_ids[sample.name] = self.pybullet.addUserDebugLine(
                position,
                vector_end,
                lineColorRGB=(1.0, 0.0, 0.0),
                lineWidth=4.0,
                replaceItemUniqueId=self.line_ids[sample.name],
            )
            gravity = sample.gravity_imu_m_s2
            text_position = (position[0], position[1], position[2] + 0.035)
            text = (
                f"{sample.name}  g_imu="
                f"[{gravity[0]:+.2f}, {gravity[1]:+.2f}, {gravity[2]:+.2f}]"
            )
            self.text_ids[sample.name] = self.pybullet.addUserDebugText(
                text,
                text_position,
                textColorRGB=(0.8, 0.0, 0.0),
                textSize=0.8,
                replaceItemUniqueId=self.text_ids[sample.name],
            )
