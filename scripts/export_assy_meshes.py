#!/usr/bin/env python3
"""Convert 全体ASSY.step into localized, lightweight binary STL meshes for snake URDF.

Features:
- Reads the STEP assembly hierarchy & placements via STEPCAFControl_Reader (OCCT 7.x / 8.0).
- Extracts exact wheel axles, steer (yaw) pivot axes, lift (pitch) axes, LiDAR & camera poses.
- Applies -90 deg Z rotation (STEP +Y forward -> URDF +X forward) and localizes each link
  to its URDF joint origin (in millimeters, matching URDF scale="0.001 0.001 0.001").
- Excludes invisible internal parts (snake_pcb, motors, batteries, internal gears, screws)
  to keep every visual mesh lightweight (~2k-10k triangles per link).
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import struct
import sys

from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Builder
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.StlAPI import StlAPI_Writer
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label
try:
    from OCP.TDF import TDF_LabelSequence
except ImportError:
    from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS, TopoDS_Compound
from OCP.XCAFDoc import XCAFDoc_DocumentTool


DEFAULT_STEP = Path("/run/media/yu-rei/8DA3-B0DA/全体ASSY.step")
DEFAULT_OUT_DIR = Path(__file__).resolve().parents[1] / "src/snake_description/meshes"


def to_face(shape):
    fn = getattr(TopoDS, "Face_s", None) or TopoDS.Face
    return fn(shape)


def label_name(label: TDF_Label) -> str:
    attr = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), attr):
        return attr.Get().ToExtString()
    return "<unnamed>"


def shape_bbox_step(shape) -> tuple[float, float, float, float, float, float] | None:
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, box, True, False)
    if box.IsVoid():
        return None
    pmin = box.CornerMin()
    pmax = box.CornerMax()
    return (pmin.X(), pmin.Y(), pmin.Z(), pmax.X(), pmax.Y(), pmax.Z())


def bbox_step_to_urdf(b: tuple[float, float, float, float, float, float]):
    xmin, ymin, zmin, xmax, ymax, zmax = b
    return (ymin, ymax, -xmax, -xmin, zmin, zmax)


def make_urdf_local_trsf(origin_urdf_mm: tuple[float, float, float], extra_pitch_rad: float = 0.0) -> gp_Trsf:
    """Build transform: STEP world -> URDF world (Rz -90 deg) -> local frame at origin_urdf_mm.

    Optionally applies inverse pitch rotation (for end_lidar_link whose frame is pitched +90 deg).
    """
    # 1) Rotate -90 deg about Z: (x, y, z)_step -> (y, -x, z)_urdf
    rot_z = gp_Trsf()
    rot_z.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), -math.pi / 2.0)

    # 2) Translate by -origin_urdf_mm
    trans = gp_Trsf()
    trans.SetTranslation(gp_Vec(-origin_urdf_mm[0], -origin_urdf_mm[1], -origin_urdf_mm[2]))

    trsf = trans.Multiplied(rot_z)

    if abs(extra_pitch_rad) > 1e-12:
        # Express points in a child frame rotated by +extra_pitch_rad about Y -> apply -extra_pitch_rad
        rot_y = gp_Trsf()
        rot_y.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 1.0, 0.0)), -extra_pitch_rad)
        trsf = rot_y.Multiplied(trsf)

    return trsf


def extract_all_leaf_parts(step_path: Path):
    """Load STEP via XCAF and return list of (path_list, TopoDS_Shape_located)."""
    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.SetColorMode(False)
    reader.SetLayerMode(False)

    status = reader.ReadFile(str(step_path))
    if status != IFSelect_RetDone:
        raise RuntimeError(f"Failed to read STEP file '{step_path}' (status={status})")
    reader.Transfer(doc)

    shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots = TDF_LabelSequence()
    shape_tool.GetFreeShapes(roots)

    leaves = []

    def walk(label: TDF_Label, parent_loc: TopLoc_Location, path: list[str]):
        name = label_name(label)
        loc = parent_loc
        if shape_tool.IsReference_s(label):
            loc = parent_loc.Multiplied(shape_tool.GetLocation_s(label))
            ref = TDF_Label()
            shape_tool.GetReferredShape_s(label, ref)
            ref_name = label_name(ref)
            node_name = name if name != "<unnamed>" else ref_name
            target = ref
        else:
            node_name = name
            target = label

        cur_path = path + [node_name]

        # Skip PCB subtree completely
        if any("snake_pcb" in seg for seg in cur_path):
            return

        if shape_tool.IsAssembly_s(target):
            comps = TDF_LabelSequence()
            shape_tool.GetComponents_s(target, comps)
            for i in range(1, comps.Length() + 1):
                walk(comps.Value(i), loc, cur_path)
        else:
            shp = shape_tool.GetShape_s(target)
            if shp.IsNull():
                return
            shp_loc = shp.Located(loc)
            bb = shape_bbox_step(shp_loc)
            if bb is None:
                return
            leaves.append((cur_path, shp_loc, bb))

    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i), TopLoc_Location(), [])

    return leaves


def read_stl_stats(stl_path: Path) -> tuple[int, tuple[float, float, float], tuple[float, float, float]]:
    """Read binary STL triangle count and XYZ bounding box."""
    data = stl_path.read_bytes()
    tri_count = struct.unpack_from("<I", data, 80)[0]
    xmin = ymin = zmin = float("inf")
    xmax = ymax = zmax = float("-inf")
    offset = 84
    for _ in range(tri_count):
        vals = struct.unpack_from("<12fH", data, offset)
        for vi in range(3):
            x, y, z = vals[3 + 3 * vi], vals[4 + 3 * vi], vals[5 + 3 * vi]
            if x < xmin: xmin = x
            if x > xmax: xmax = x
            if y < ymin: ymin = y
            if y > ymax: ymax = y
            if z < zmin: zmin = z
            if z > zmax: zmax = z
        offset += 50
    return tri_count, (xmin, ymin, zmin), (xmax, ymax, zmax)


def export_compound_stl(
    shapes: list,
    origin_urdf_mm: tuple[float, float, float],
    out_path: Path,
    linear_deflection: float,
    angular_deflection: float,
    extra_pitch_rad: float = 0.0,
) -> dict:
    trsf = make_urdf_local_trsf(origin_urdf_mm, extra_pitch_rad=extra_pitch_rad)
    builder = BRep_Builder()
    comp = TopoDS_Compound()
    builder.MakeCompound(comp)

    for shp in shapes:
        transformed = BRepBuilderAPI_Transform(shp, trsf, True).Shape()
        builder.Add(comp, transformed)

    BRepTools.Clean_s(comp)
    mesher = BRepMesh_IncrementalMesh(comp, linear_deflection, False, angular_deflection, True)
    mesher.Perform()

    writer = StlAPI_Writer()
    writer.ASCIIMode = False
    out_path.parent.mkdir(parents=True, exist_ok=True)
    ok = writer.Write(comp, str(out_path))
    if not ok:
        raise RuntimeError(f"StlAPI_Writer failed for {out_path}")

    tri_count, bmin, bmax = read_stl_stats(out_path)
    size_kb = out_path.stat().st_size / 1024.0
    return {
        "file": out_path.name,
        "triangles": tri_count,
        "size_kb": round(size_kb, 1),
        "bbox_min_mm": [round(v, 2) for v in bmin],
        "bbox_max_mm": [round(v, 2) for v in bmax],
        "size_mm": [round(bmax[i] - bmin[i], 2) for i in range(3)],
    }


def analyze_kinematics(leaves) -> dict:
    """Measure exact wheel axles, steer pivots, lift axes, LiDAR & cameras from STEP geometry."""
    def find_cyl(shape, target_r: float, axis_dir_urdf: tuple[float, float, float], r_tol=0.3):
        exp = TopExp_Explorer(shape, TopAbs_FACE)
        pts = []
        while exp.More():
            f = to_face(exp.Current())
            surf = BRepAdaptor_Surface(f, True)
            if surf.GetType() == GeomAbs_Cylinder:
                cyl = surf.Cylinder()
                if abs(cyl.Radius() - target_r) <= r_tol:
                    ax = cyl.Axis()
                    d = ax.Direction()
                    ud = (d.Y(), -d.X(), d.Z())
                    dot = abs(ud[0] * axis_dir_urdf[0] + ud[1] * axis_dir_urdf[1] + ud[2] * axis_dir_urdf[2])
                    if dot > 0.98:
                        loc = ax.Location()
                        ux, uy, uz = loc.Y(), -loc.X(), loc.Z()
                        fb = bbox_step_to_urdf(shape_bbox_step(f))
                        cx, cy, cz = 0.5 * (fb[0] + fb[1]), 0.5 * (fb[2] + fb[3]), 0.5 * (fb[4] + fb[5])
                        t = (cx - ux) * ud[0] + (cy - uy) * ud[1] + (cz - uz) * ud[2]
                        pts.append((ux + t * ud[0], uy + t * ud[1], uz + t * ud[2]))
            exp.Next()
        if not pts:
            return None
        return (
            sum(p[0] for p in pts) / len(pts),
            sum(p[1] for p in pts) / len(pts),
            sum(p[2] for p in pts) / len(pts),
        )

    # Identify each of the 5 modules by their top-level prefix
    module_specs = [
        ("base_start_1", ("全体ASSY", "左右1 Copy:2")),
        ("base1_1", ("全体ASSY", "No.2:4", "左右1:1")),
        ("base2_1", ("全体ASSY", "No.3:2", "左右1:1")),
        ("base3_1", ("全体ASSY", "No.2:3", "左右1:1")),
        ("base_end_1", ("全体ASSY", "No.1:2", "Front:1")),
    ]
    modules_info = {}
    for mod_name, prefix in module_specs:
        t1 = t2 = None
        t1_bb = t2_bb = None
        for p, shp, bb in leaves:
            if tuple(p[: len(prefix)]) == prefix:
                if p[-1] == "tire:1":
                    t1 = find_cyl(shp, 40.0, (0, 1, 0))
                    t1_bb = bbox_step_to_urdf(bb)
                elif p[-1] == "tire:2":
                    t2 = find_cyl(shp, 40.0, (0, 1, 0))
                    t2_bb = bbox_step_to_urdf(bb)
        assert t1 and t2 and t1_bb and t2_bb, f"Missing tires for {mod_name}"
        y_outer_max = max(t1_bb[3], t2_bb[3])
        y_outer_min = min(t1_bb[2], t2_bb[2])
        y_mid = 0.5 * (y_outer_max + y_outer_min)
        x_axle = 0.5 * (t1[0] + t2[0])
        z_axle = 0.5 * (t1[2] + t2[2])
        modules_info[mod_name] = {
            "axle_x_mm": round(x_axle, 3),
            "axle_z_mm": round(z_axle, 3),
            "tire_mid_y_mm": round(y_mid, 3),
            "outer_width_mm": round(y_outer_max - y_outer_min, 3),
            "tire_left_center_y_mm": round(0.5 * (t1_bb[2] + t1_bb[3]), 3),
            "tire_right_center_y_mm": round(0.5 * (t2_bb[2] + t2_bb[3]), 3),
            "tire_width_mm": round(t1_bb[3] - t1_bb[2], 3),
            "tire_bottom_z_mm": round(min(t1_bb[4], t2_bb[4]), 3),
        }

    # Identify each of the 4 inter-module joints
    joint_specs = [
        ("joint_0_base", ("全体ASSY", "No.2:4", "上下1:1"), "base_start_1", "base1_1", "left (+Y)"),
        ("joint_1", ("全体ASSY", "No.3:2", "上下1 Copy:1"), "base1_1", "base2_1", "right (-Y)"),
        ("joint_2", ("全体ASSY", "No.2:3", "上下1:1"), "base2_1", "base3_1", "left (+Y)"),
        ("joint_3", ("全体ASSY", "No.1:2", "上下1 Copy:1"), "base3_1", "base_end_1", "right (-Y)"),
    ]
    joints_info = {}
    for jname, prefix, rear_mod, front_mod, servo_side in joint_specs:
        steer_pivot = lift_axis = sts_axis = None
        for p, shp, bb in leaves:
            if tuple(p[: len(prefix)]) == prefix:
                if "コンポーネント12" in p[-1]:
                    steer_pivot = find_cyl(shp, 10.0, (0, 0, 1))
                elif "DSSERVO" in p[-1]:
                    lift_axis = find_cyl(shp, 15.0, (0, 1, 0))
                elif p[-1] == "Composant3:1":
                    sts_axis = find_cyl(shp, 10.0, (0, 0, 1))
        assert steer_pivot and lift_axis and sts_axis, f"Missing axes for {jname}"
        rx = modules_info[rear_mod]["axle_x_mm"]
        fx = modules_info[front_mod]["axle_x_mm"]
        joints_info[jname] = {
            "order_tail_to_head": "steer (Z) -> lift (Y)",
            "lift_servo_side": servo_side,
            "steer_pivot_x_mm": round(steer_pivot[0], 3),
            "steer_pivot_y_mm": round(steer_pivot[1], 3),
            "sts3215_shaft_x_mm": round(sts_axis[0], 3),
            "lift_axis_x_mm": round(lift_axis[0], 3),
            "lift_axis_z_mm": round(lift_axis[2], 3),
            "dx_rear_wheel_to_steer_mm": round(steer_pivot[0] - rx, 3),
            "dx_steer_to_lift_mm": round(lift_axis[0] - steer_pivot[0], 3),
            "dx_lift_to_front_wheel_mm": round(fx - lift_axis[0], 3),
            "module_pitch_mm": round(fx - rx, 3),
        }

    # Sensors: mid-360S, front camera, rear camera
    lidar_info = {}
    rear_cam_info = {}
    front_cam_info = {}
    front_axle = modules_info["base_end_1"]
    tail_axle = modules_info["base_start_1"]

    for p, shp, bb in leaves:
        ubb = bbox_step_to_urdf(bb)
        if p[:3] == ["全体ASSY", "No.1:2", "Front:1"] and p[-1] == "OUT_SHELL:1":
            dome = find_cyl(shp, 25.5, (1, 0, 0))
            lidar_info = {
                "urdf_bbox_mm": [round(v, 2) for v in ubb],
                "dome_center_urdf_mm": [round(v, 3) for v in dome],
                "rel_to_base_end_mm": [
                    round(dome[0] - front_axle["axle_x_mm"], 3),
                    round(dome[1] - front_axle["tire_mid_y_mm"], 3),
                    round(dome[2] - front_axle["axle_z_mm"], 3),
                ],
            }
        elif p[:3] == ["全体ASSY", "No.1:2", "Front:1"] and p[-1].startswith("=>[0:1:1:167]"):
            cx = 0.5 * (ubb[0] + ubb[1])
            cy = 0.5 * (ubb[2] + ubb[3])
            cz = 0.5 * (ubb[4] + ubb[5])
            front_cam_info = {
                "urdf_bbox_mm": [round(v, 2) for v in ubb],
                "front_face_rel_to_base_end_mm": [
                    round(ubb[1] - front_axle["axle_x_mm"], 3),
                    round(cy - front_axle["tire_mid_y_mm"], 3),
                    round(cz - front_axle["axle_z_mm"], 3),
                ],
            }
        elif p[:2] == ["全体ASSY", "左右1 Copy:2"] and p[-1] == "カメラ:1":
            lens = find_cyl(shp, 10.0, (1, 0, 0))
            rear_cam_info = {
                "urdf_bbox_mm": [round(v, 2) for v in ubb],
                "lens_axis_urdf_mm": [round(v, 3) for v in lens],
                "rear_face_rel_to_base_start_mm": [
                    round(ubb[0] - tail_axle["axle_x_mm"], 3),
                    round(lens[1] - tail_axle["tire_mid_y_mm"], 3),
                    round(lens[2] - tail_axle["axle_z_mm"], 3),
                ],
            }

    return {
        "modules": modules_info,
        "joints": joints_info,
        "lidar_mid360": lidar_info,
        "front_camera": front_cam_info,
        "rear_camera": rear_cam_info,
    }


def select_shapes(leaves, prefix: tuple[str, ...], include_fn) -> list:
    out = []
    for p, shp, _bb in leaves:
        if tuple(p[: len(prefix)]) == prefix:
            rel = p[len(prefix) :]
            if include_fn(rel):
                out.append(shp)
    return out


def main():
    parser = argparse.ArgumentParser(description="Export v2 snake visual STLs from 全体ASSY.step")
    parser.add_argument("--step", type=Path, default=DEFAULT_STEP, help="Input STEP file path")
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR, help="Output meshes directory")
    parser.add_argument("--report-json", type=Path, default=None, help="Optional JSON kinematics report path")
    args = parser.parse_args()

    print(f"Loading STEP assembly: {args.step}")
    leaves = extract_all_leaf_parts(args.step)
    print(f"Loaded {len(leaves)} non-PCB leaf parts.")

    kin = analyze_kinematics(leaves)

    # ---- Filter rules (visible external parts only) ----
    # 1) base_start_1 (左右1 Copy:2)
    def keep_base_start(rel: list[str]) -> bool:
        top = rel[0]
        return top in {
            "Body:1",
            "Futa:1",
            "Axis:1",
            "SCS1010CP2 v1(ミラー):1",
            "SCS1010CP2 v1(ミラー):2",
            "スイッチングハブ:1",
            "カメラ:1",
            "コンポーネント26:1",
        }

    # 2) base_mid (No.3:2 / 左右1:1)
    def keep_base_mid(rel: list[str]) -> bool:
        top = rel[0]
        return top in {
            "BodyLeft:1",
            "BodyRight:1",
            "Futa:1",
            "コンポーネント48:1",
            "Axis:1",
            "SCS1010CP2 v1(ミラー):1",
            "SCS1010CP2 v1(ミラー):2",
        }

    # 3) base_end_1 (No.1:2 / Front:1) -- includes fixed 本番用_回収機構, excludes mid-360S (exported separately)
    def keep_base_end(rel: list[str]) -> bool:
        top = rel[0]
        if top in {
            "bodyleft:1",
            "BodyRight:1",
            "Futa:1",
            "Axis:1",
            "SCS1010CP2 v1(ミラー):1",
            "SCS1010CP2 v1(ミラー):2",
            "コンポーネント25:1",
            "lidarいた:1",
            "lidarいた:3",
            "コンポーネント26:1",
        }:
            return True
        if top.startswith("=>[0:1:1:167]"):
            return True
        if top == "本番用_回収機構:1":
            return True
        return False

    # 4) mid-360S shell (for end_lidar_link)
    def keep_lidar(rel: list[str]) -> bool:
        return rel[0] == "mid-360S:2" and rel[-1] == "OUT_SHELL:1"

    # 5) arm_yaw (上下1 / 上下1 Copy) -- excludes stray screws & Composant4
    def keep_arm_yaw(rel: list[str]) -> bool:
        top = rel[0]
        if top in {
            "DSSERVO_150kg_80kg_60kg:1",
            "SCS1010CP2:1",
            "コンポーネント12:1",
            "コンポーネント12(ミラー):1",
            "コンポーネント15:1",
            "コンポーネント17:1",
            "コンポーネント18:1",
        }:
            return True
        if top == "servo-motor_sts3215-v10:1":
            leaf = rel[-1]
            return leaf.startswith("=>") or leaf in {"Composant2:1", "Composant3:1"}
        return False

    # Origins in URDF-rotated STEP world (mm)
    m_start = kin["modules"]["base_start_1"]
    m_mid = kin["modules"]["base2_1"]
    m_end = kin["modules"]["base_end_1"]
    j_left = kin["joints"]["joint_2"]   # No.2:3/上下1:1 (DSSERVO on +Y)
    j_right = kin["joints"]["joint_3"]  # No.1:2/上下1 Copy:1 (DSSERVO on -Y)
    lidar_dome = kin["lidar_mid360"]["dome_center_urdf_mm"]

    export_jobs = [
        (
            "v2_base_start.stl",
            select_shapes(leaves, ("全体ASSY", "左右1 Copy:2"), keep_base_start),
            (m_start["axle_x_mm"], m_start["tire_mid_y_mm"], m_start["axle_z_mm"]),
            1.20,
            0.85,
            0.0,
        ),
        (
            "v2_base_mid.stl",
            select_shapes(leaves, ("全体ASSY", "No.3:2", "左右1:1"), keep_base_mid),
            (m_mid["axle_x_mm"], m_mid["tire_mid_y_mm"], m_mid["axle_z_mm"]),
            1.20,
            0.85,
            0.0,
        ),
        (
            "v2_base_end.stl",
            select_shapes(leaves, ("全体ASSY", "No.1:2", "Front:1"), keep_base_end),
            (m_end["axle_x_mm"], m_end["tire_mid_y_mm"], m_end["axle_z_mm"]),
            2.00,
            1.15,
            0.0,
        ),
        (
            "v2_lidar_mid360.stl",
            select_shapes(leaves, ("全体ASSY", "No.1:2", "Front:1"), keep_lidar),
            (lidar_dome[0], lidar_dome[1], lidar_dome[2]),
            2.20,
            1.25,
            math.pi / 2.0,  # end_lidar_joint has rpy="0 1.5708 0" so dome +X becomes local +Z
        ),
        (
            "v2_arm_yaw_left.stl",
            select_shapes(leaves, ("全体ASSY", "No.2:3", "上下1:1"), keep_arm_yaw),
            (j_left["steer_pivot_x_mm"], j_left["steer_pivot_y_mm"], j_left["lift_axis_z_mm"]),
            2.00,
            1.20,
            0.0,
        ),
        (
            "v2_arm_yaw_right.stl",
            select_shapes(leaves, ("全体ASSY", "No.1:2", "上下1 Copy:1"), keep_arm_yaw),
            (j_right["steer_pivot_x_mm"], j_right["steer_pivot_y_mm"], j_right["lift_axis_z_mm"]),
            2.00,
            1.20,
            0.0,
        ),
        (
            "v2_wheel_left.stl",
            select_shapes(leaves, ("全体ASSY", "No.3:2", "左右1:1"), lambda r: r[0] == "tire:1"),
            (m_mid["axle_x_mm"], m_mid["tire_left_center_y_mm"], m_mid["axle_z_mm"]),
            0.70,
            0.55,
            0.0,
        ),
        (
            "v2_wheel_right.stl",
            select_shapes(leaves, ("全体ASSY", "No.3:2", "左右1:1"), lambda r: r[0] == "tire:2"),
            (m_mid["axle_x_mm"], m_mid["tire_right_center_y_mm"], m_mid["axle_z_mm"]),
            0.70,
            0.55,
            0.0,
        ),
    ]

    mesh_stats = []
    for fname, shps, origin, ldef, adef, epitch in export_jobs:
        assert shps, f"No shapes selected for {fname}"
        out_path = args.out_dir / fname
        st = export_compound_stl(shps, origin, out_path, ldef, adef, extra_pitch_rad=epitch)
        st["part_count"] = len(shps)
        mesh_stats.append(st)
        print(
            f"Exported {fname:<22} parts={len(shps):2d}  tris={st['triangles']:6d}  "
            f"size={st['size_kb']:6.1f} KB  "
            f"X=[{st['bbox_min_mm'][0]:7.2f}..{st['bbox_max_mm'][0]:6.2f}] "
            f"Y=[{st['bbox_min_mm'][1]:6.2f}..{st['bbox_max_mm'][1]:6.2f}] "
            f"Z=[{st['bbox_min_mm'][2]:6.2f}..{st['bbox_max_mm'][2]:6.2f}] mm"
        )

    kin["exported_meshes"] = mesh_stats

    print("\n=== KINEMATICS SUMMARY (URDF frame, mm) ===")
    for k, v in kin["modules"].items():
        print(f"  {k:<14}: axle_x={v['axle_x_mm']:8.2f}, axle_z={v['axle_z_mm']:5.2f}, width={v['outer_width_mm']:6.2f}, tire_w={v['tire_width_mm']:5.2f}")
    for k, v in kin["joints"].items():
        print(
            f"  {k:<14}: {v['order_tail_to_head']} | servo={v['lift_servo_side']} | "
            f"wheel->steer={v['dx_rear_wheel_to_steer_mm']:.2f}, steer->lift={v['dx_steer_to_lift_mm']:.2f}, "
            f"lift->wheel={v['dx_lift_to_front_wheel_mm']:.2f} (pitch={v['module_pitch_mm']:.2f})"
        )
    print(f"  mid-360S rel to base_end_1: {kin['lidar_mid360']['rel_to_base_end_mm']} mm")
    print(f"  front_cam rel to base_end_1: {kin['front_camera']['front_face_rel_to_base_end_mm']} mm")
    print(f"  rear_cam rel to base_start_1: {kin['rear_camera']['rear_face_rel_to_base_start_mm']} mm")

    if args.report_json:
        args.report_json.parent.mkdir(parents=True, exist_ok=True)
        args.report_json.write_text(json.dumps(kin, indent=2, ensure_ascii=False), encoding="utf-8")
        print(f"\nSaved JSON report to: {args.report_json}")


if __name__ == "__main__":
    main()
