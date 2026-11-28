"""Parametric generator for Tamiya Oval Home Circuit 94893 with 3D Lane Change."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

# Official Tamiya 94893 Oval Home Circuit dimensions [m]
STRAIGHT_L = 0.960
LANE_W = 0.115
DIV_T = 0.004
WALL_T = 0.010
WALL_H = 0.050
FLOOR_T = 0.012
DECK_T = 0.006

# Radii measured from curve centers (+/- 0.480, 0.0)
R_INNER_EDGE = 0.364
R_IN_CENTER = R_INNER_EDGE + LANE_W * 0.5          # 0.4215
R_DIV_CENTER = R_INNER_EDGE + LANE_W + DIV_T * 0.5 # 0.4810
R_OUT_CENTER = R_DIV_CENTER + DIV_T * 0.5 + LANE_W * 0.5  # 0.5405
R_OUTER_EDGE = R_OUT_CENTER + LANE_W * 0.5         # 0.5980
R_INNER_WALL = R_INNER_EDGE - WALL_T * 0.5         # 0.3590
R_OUTER_WALL = R_OUTER_EDGE + WALL_T * 0.5         # 0.6030

# 3D Lane Change parameters
LC_HEIGHT = 0.078          # Top surface height at bridge crest [m]
LC_COVER_CLEARANCE = 0.052 # Ceiling cover underside height above deck [m]
LC_COVER_T = 0.004

N_CURVE_SEGS = 24
SEG_OVERLAP = 0.0015


@dataclass(frozen=True)
class BoxPart:
    """Single oriented analytical collision/visual box."""

    name: str
    category: str  # "floor" or "wall"
    size: tuple[float, float, float]
    pos: tuple[float, float, float]
    rpy: tuple[float, float, float]
    rgba: tuple[float, float, float, float]


@dataclass(frozen=True)
class CircuitMetadata:
    """Generated course paths and verified geometric metrics."""

    obj_path: Path
    floor_urdf_path: Path
    walls_urdf_path: Path
    bbox_min: tuple[float, float, float]
    bbox_max: tuple[float, float, float]
    outer_length_m: float
    outer_width_m: float
    lc_clearance_m: float
    num_floor_boxes: int
    num_wall_boxes: int


def _rot_zyx_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Build 3x3 rotation matrix corresponding to URDF rpy=(roll, pitch, yaw)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    return rz @ ry @ rx


def _add_segment_corridor(
    parts: list[BoxPart],
    prefix: str,
    p0: tuple[float, float, float],
    p1: tuple[float, float, float],
    deck_t: float,
    floor_rgba: tuple[float, float, float, float],
    wall_rgba: tuple[float, float, float, float],
    include_left_wall: bool = True,
    include_right_wall: bool = True,
    include_cover: bool = False,
) -> None:
    """Append a road deck box and side wall boxes from p0 to p1 (top road centerline)."""
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    dz = p1[2] - p0[2]
    ds_xy = math.hypot(dx, dy)
    seg_len = math.hypot(ds_xy, dz) + SEG_OVERLAP

    yaw = math.atan2(dy, dx)
    pitch = -math.atan2(dz, ds_xy) if ds_xy > 1e-9 else 0.0

    mid = np.array([(p0[0] + p1[0]) * 0.5, (p0[1] + p1[1]) * 0.5, (p0[2] + p1[2]) * 0.5])
    rot = _rot_zyx_matrix(0.0, pitch, yaw)
    local_y = rot[:, 1]
    local_z = rot[:, 2]

    floor_center = mid - local_z * (deck_t * 0.5)
    parts.append(
        BoxPart(
            name=f"{prefix}_floor",
            category="floor",
            size=(seg_len, LANE_W, deck_t),
            pos=(float(floor_center[0]), float(floor_center[1]), float(floor_center[2])),
            rpy=(0.0, pitch, yaw),
            rgba=floor_rgba,
        )
    )

    wall_lat_offset = (LANE_W + WALL_T) * 0.5
    if include_left_wall:
        lw_center = mid + local_y * wall_lat_offset + local_z * (WALL_H * 0.5)
        parts.append(
            BoxPart(
                name=f"{prefix}_lwall",
                category="wall",
                size=(seg_len, WALL_T, WALL_H),
                pos=(float(lw_center[0]), float(lw_center[1]), float(lw_center[2])),
                rpy=(0.0, pitch, yaw),
                rgba=wall_rgba,
            )
        )
    if include_right_wall:
        rw_center = mid - local_y * wall_lat_offset + local_z * (WALL_H * 0.5)
        parts.append(
            BoxPart(
                name=f"{prefix}_rwall",
                category="wall",
                size=(seg_len, WALL_T, WALL_H),
                pos=(float(rw_center[0]), float(rw_center[1]), float(rw_center[2])),
                rpy=(0.0, pitch, yaw),
                rgba=wall_rgba,
            )
        )

    if include_cover:
        cov_center = mid + local_z * (LC_COVER_CLEARANCE + LC_COVER_T * 0.5)
        parts.append(
            BoxPart(
                name=f"{prefix}_cover",
                category="wall",
                size=(seg_len, LANE_W + 2.0 * WALL_T, LC_COVER_T),
                pos=(float(cov_center[0]), float(cov_center[1]), float(cov_center[2])),
                rpy=(0.0, pitch, yaw),
                rgba=(0.85, 0.92, 1.0, 0.35),
            )
        )


def _lc_overpass_yz(u: float) -> tuple[float, float]:
    """Return (y, z) on the 3D lane-change overpass for normalized u in [0, 1].

    Uses a C1 entry fillet followed by a constant ~17.8 deg straight ramp to the
    bridge crest so overspeeding cars realistically launch when the roof is removed.
    """
    if u <= 0.28:
        s = u / 0.28
        if s <= 0.2:
            z = LC_HEIGHT * (s * s / 0.36)
        else:
            z = LC_HEIGHT * ((s - 0.1) / 0.9)
        y = R_OUT_CENTER
    elif u <= 0.72:
        s = (u - 0.28) / 0.44
        smooth = 3.0 * s * s - 2.0 * s * s * s
        y = R_OUT_CENTER + (R_IN_CENTER - R_OUT_CENTER) * smooth
        z = LC_HEIGHT
    else:
        s = (1.0 - u) / 0.28
        if s <= 0.2:
            z = LC_HEIGHT * (s * s / 0.36)
        else:
            z = LC_HEIGHT * ((s - 0.1) / 0.9)
        y = R_IN_CENTER
    return y, z


def _lc_underpass_y(u: float) -> float:
    """Return y on the flat underpass for normalized u in [0, 1]."""
    if u <= 0.28:
        return R_IN_CENTER
    if u <= 0.72:
        s = (u - 0.28) / 0.44
        smooth = 3.0 * s * s - 2.0 * s * s * s
        return R_IN_CENTER + (R_OUT_CENTER - R_IN_CENTER) * smooth
    return R_OUT_CENTER


def _build_circuit_parts() -> tuple[list[BoxPart], float]:
    """Construct all floor/wall box parts and compute minimum LC vertical clearance."""
    parts: list[BoxPart] = []

    red = (0.82, 0.18, 0.18, 1.0)
    blue = (0.16, 0.40, 0.80, 1.0)
    white = (0.90, 0.90, 0.92, 1.0)
    dark_grey = (0.25, 0.27, 0.30, 1.0)

    # 1. Bottom straight (y < 0, x from -0.480 to +0.480)
    _add_segment_corridor(
        parts,
        "bot_in",
        (-STRAIGHT_L * 0.5, -R_IN_CENTER, 0.0),
        (STRAIGHT_L * 0.5, -R_IN_CENTER, 0.0),
        FLOOR_T,
        blue,
        dark_grey,
        include_left_wall=False,
        include_right_wall=False,
    )
    _add_segment_corridor(
        parts,
        "bot_out",
        (-STRAIGHT_L * 0.5, -R_OUT_CENTER, 0.0),
        (STRAIGHT_L * 0.5, -R_OUT_CENTER, 0.0),
        FLOOR_T,
        red,
        dark_grey,
        include_left_wall=False,
        include_right_wall=False,
    )
    # Bottom straight walls: inner, divider, outer
    for tag, y_pos, thick, col in [
        ("bot_w_in", -R_INNER_WALL, WALL_T, white),
        ("bot_w_div", -R_DIV_CENTER, DIV_T, white),
        ("bot_w_out", -R_OUTER_WALL, WALL_T, white),
    ]:
        parts.append(
            BoxPart(
                name=tag,
                category="wall",
                size=(STRAIGHT_L + SEG_OVERLAP, thick, WALL_H),
                pos=(0.0, y_pos, WALL_H * 0.5),
                rpy=(0.0, 0.0, 0.0),
                rgba=col,
            )
        )

    # 2. Right curve (+0.480, theta -pi/2 -> +pi/2) & Left curve (-0.480, theta +pi/2 -> +3pi/2)
    curves = [
        ("rcurve", STRAIGHT_L * 0.5, -math.pi * 0.5, math.pi * 0.5),
        ("lcurve", -STRAIGHT_L * 0.5, math.pi * 0.5, math.pi * 1.5),
    ]
    for cname, cx, th_start, th_end in curves:
        thetas = np.linspace(th_start, th_end, N_CURVE_SEGS + 1)
        for i in range(N_CURVE_SEGS):
            t0, t1 = float(thetas[i]), float(thetas[i + 1])
            tm = 0.5 * (t0 + t1)
            yaw = tm + math.pi * 0.5
            # Inner & outer road deck
            for lane_tag, r_c, col in [("in", R_IN_CENTER, blue), ("out", R_OUT_CENTER, red)]:
                p0x = cx + r_c * math.cos(t0)
                p0y = r_c * math.sin(t0)
                p1x = cx + r_c * math.cos(t1)
                p1y = r_c * math.sin(t1)
                chord = math.hypot(p1x - p0x, p1y - p0y) + SEG_OVERLAP
                parts.append(
                    BoxPart(
                        name=f"{cname}_{lane_tag}_{i}_floor",
                        category="floor",
                        size=(chord, LANE_W, FLOOR_T),
                        pos=(0.5 * (p0x + p1x), 0.5 * (p0y + p1y), -FLOOR_T * 0.5),
                        rpy=(0.0, 0.0, yaw),
                        rgba=col,
                    )
                )
            # Inner, divider, outer walls
            for w_tag, r_w, thick in [
                ("win", R_INNER_WALL, WALL_T),
                ("wdiv", R_DIV_CENTER, DIV_T),
                ("wout", R_OUTER_WALL, WALL_T),
            ]:
                p0x = cx + r_w * math.cos(t0)
                p0y = r_w * math.sin(t0)
                p1x = cx + r_w * math.cos(t1)
                p1y = r_w * math.sin(t1)
                chord = math.hypot(p1x - p0x, p1y - p0y) + SEG_OVERLAP
                parts.append(
                    BoxPart(
                        name=f"{cname}_{w_tag}_{i}",
                        category="wall",
                        size=(chord, thick, WALL_H),
                        pos=(0.5 * (p0x + p1x), 0.5 * (p0y + p1y), WALL_H * 0.5),
                        rpy=(0.0, 0.0, yaw),
                        rgba=white,
                    )
                )

    # 3. Top straight 3D Lane Change (x from +0.480 to -0.480, u from 0 to 1)
    u_breaks = list(np.linspace(0.0, 0.28, 9))[:-1] + list(np.linspace(0.28, 0.72, 11))[:-1] + list(np.linspace(0.72, 1.00, 9))
    min_clearance = float("inf")
    for i in range(len(u_breaks) - 1):
        u0, u1 = float(u_breaks[i]), float(u_breaks[i + 1])
        um = 0.5 * (u0 + u1)
        x0 = STRAIGHT_L * 0.5 - u0 * STRAIGHT_L
        x1 = STRAIGHT_L * 0.5 - u1 * STRAIGHT_L

        oy0, oz0 = _lc_overpass_yz(u0)
        oy1, oz1 = _lc_overpass_yz(u1)
        uy0 = _lc_underpass_y(u0)
        uy1 = _lc_underpass_y(u1)

        if 0.28 <= um <= 0.72:
            min_clearance = min(min_clearance, 0.5 * (oz0 + oz1) - DECK_T)

        _add_segment_corridor(
            parts,
            f"lc_over_{i}",
            (x0, oy0, oz0),
            (x1, oy1, oz1),
            DECK_T,
            white,
            white,
            include_left_wall=True,
            include_right_wall=True,
            include_cover=False,
        )
        _add_segment_corridor(
            parts,
            f"lc_under_{i}",
            (x0, uy0, 0.0),
            (x1, uy1, 0.0),
            FLOOR_T,
            blue if um < 0.5 else red,
            dark_grey,
            include_left_wall=True,
            include_right_wall=True,
            include_cover=False,
        )

    return parts, float(min_clearance)


def _write_parts_urdf(parts: list[BoxPart], robot_name: str, urdf_path: Path) -> None:
    """Serialize BoxPart list as a fixed single-root-link URDF for Genesis."""
    robot = ET.Element("robot", name=robot_name)
    root_link = ET.SubElement(robot, "link", name="course_base")
    inertial = ET.SubElement(root_link, "inertial")
    ET.SubElement(inertial, "origin", xyz="0 0 0", rpy="0 0 0")
    ET.SubElement(inertial, "mass", value="50.0")
    ET.SubElement(inertial, "inertia", ixx="10.0", ixy="0", ixz="0", iyy="10.0", iyz="0", izz="10.0")

    for p in parts:
        origin_xyz = f"{p.pos[0]:.6f} {p.pos[1]:.6f} {p.pos[2]:.6f}"
        origin_rpy = f"{p.rpy[0]:.6f} {p.rpy[1]:.6f} {p.rpy[2]:.6f}"
        box_size = f"{p.size[0]:.6f} {p.size[1]:.6f} {p.size[2]:.6f}"
        rgba_str = f"{p.rgba[0]:.3f} {p.rgba[1]:.3f} {p.rgba[2]:.3f} {p.rgba[3]:.3f}"

        vis = ET.SubElement(root_link, "visual")
        ET.SubElement(vis, "origin", xyz=origin_xyz, rpy=origin_rpy)
        geom_v = ET.SubElement(vis, "geometry")
        ET.SubElement(geom_v, "box", size=box_size)
        mat = ET.SubElement(vis, "material", name=f"mat_{p.name}")
        ET.SubElement(mat, "color", rgba=rgba_str)

        col = ET.SubElement(root_link, "collision")
        ET.SubElement(col, "origin", xyz=origin_xyz, rpy=origin_rpy)
        geom_c = ET.SubElement(col, "geometry")
        ET.SubElement(geom_c, "box", size=box_size)

    tree = ET.ElementTree(robot)
    ET.indent(tree, space="  ")
    tree.write(urdf_path, encoding="utf-8", xml_declaration=True)


def _export_trimesh_obj(parts: list[BoxPart], obj_path: Path) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Build combined trimesh OBJ from parts and return its axis-aligned bounds."""
    meshes: list[trimesh.Trimesh] = []
    for p in parts:
        m = trimesh.creation.box(extents=p.size)
        tf = np.eye(4)
        tf[:3, :3] = _rot_zyx_matrix(*p.rpy)
        tf[:3, 3] = np.array(p.pos)
        m.apply_transform(tf)
        meshes.append(m)

    combined = trimesh.util.concatenate(meshes)
    combined.export(obj_path)
    bmin = tuple(float(v) for v in combined.bounds[0])
    bmax = tuple(float(v) for v in combined.bounds[1])
    return bmin, bmax  # type: ignore[return-value]


def generate_oval_circuit(output_dir: Path | None = None) -> CircuitMetadata:
    """Generate Tamiya 94893 Oval Home Circuit OBJ and floor/wall URDF assets."""
    if output_dir is None:
        output_dir = Path(__file__).resolve().parents[3] / "assets" / "courses"
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    parts, lc_clearance = _build_circuit_parts()
    floor_parts = [p for p in parts if p.category == "floor"]
    wall_parts = [p for p in parts if p.category == "wall"]

    obj_path = output_dir / "oval_home_circuit.obj"
    floor_urdf_path = output_dir / "oval_home_circuit_floor.urdf"
    walls_urdf_path = output_dir / "oval_home_circuit_walls.urdf"

    bmin, bmax = _export_trimesh_obj(parts, obj_path)
    _write_parts_urdf(floor_parts, "oval_home_circuit_floor", floor_urdf_path)
    _write_parts_urdf(wall_parts, "oval_home_circuit_walls", walls_urdf_path)

    return CircuitMetadata(
        obj_path=obj_path,
        floor_urdf_path=floor_urdf_path,
        walls_urdf_path=walls_urdf_path,
        bbox_min=bmin,
        bbox_max=bmax,
        outer_length_m=bmax[0] - bmin[0],
        outer_width_m=bmax[1] - bmin[1],
        lc_clearance_m=lc_clearance,
        num_floor_boxes=len(floor_parts),
        num_wall_boxes=len(wall_parts),
    )
