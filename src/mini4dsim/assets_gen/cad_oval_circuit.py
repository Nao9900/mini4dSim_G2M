"""Importer and analytical-box collision builder for the Blender CAD Oval Home Circuit."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import zipfile

import numpy as np
import trimesh

DEFAULT_CAD_ZIP_PATH: Path | None = None
DEFAULT_COURSE_DIR = Path(__file__).resolve().parents[3] / "assets" / "courses"

# Transform from Blender Y-up OBJ (x in [-0.598, 1.558], y_up, z in [-0.598, 0.598])
# to centered Z-up Genesis frame (x in [-1.078, 1.078], y in [-0.598, 0.598], z=y_up):
#   X_gen = X_obj - 0.480
#   Y_gen = -Z_obj
#   Z_gen = Y_obj
CENTER_OFFSET_X = 0.480
CAD_OUTER_LANE_Y = -0.5387
CAD_INNER_LANE_Y = -0.4217


@dataclass(frozen=True)
class CadCircuitMetadata:
    """Generated CAD visual OBJ/MTL and invisible analytical-box collision URDFs."""

    visual_obj_path: Path
    mtl_path: Path
    floor_col_urdf_path: Path
    walls_col_urdf_path: Path
    outer_length_m: float
    outer_width_m: float
    lc_max_z_m: float
    num_floor_boxes: int
    num_wall_boxes: int


@dataclass(frozen=True)
class _BoxSpec:
    name: str
    size: tuple[float, float, float]
    pos: tuple[float, float, float]
    rpy: tuple[float, float, float]


def _rot_matrix_to_rpy(R: np.ndarray) -> tuple[float, float, float]:
    """Extract URDF ZYX Euler angles (roll, pitch, yaw) from a 3x3 rotation matrix."""
    sy = math.hypot(float(R[0, 0]), float(R[1, 0]))
    if sy > 1e-6:
        roll = math.atan2(float(R[2, 1]), float(R[2, 2]))
        pitch = math.atan2(-float(R[2, 0]), sy)
        yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
    else:
        roll = math.atan2(-float(R[1, 2]), float(R[1, 1]))
        pitch = math.atan2(-float(R[2, 0]), sy)
        yaw = 0.0
    return (roll, pitch, yaw)


def _convert_mtl_and_obj(
    mtl_bytes: bytes,
    obj_bytes: bytes,
    mtl_out: Path,
    obj_out: Path,
) -> None:
    """Convert Shift-JIS/UTF-8 Blender MTL+OBJ to centered Z-up ASCII-material UTF-8 assets."""
    mtl_text = mtl_bytes.decode("cp932", errors="replace")
    mat_map: dict[str, str] = {}
    out_mtl_lines: list[str] = ["# Converted UTF-8 MTL for Mini 4WD Oval Home Circuit"]
    current_orig: str | None = None
    mat_idx = 0

    for raw_line in mtl_text.splitlines():
        line = raw_line.strip()
        if line.startswith("newmtl "):
            orig = line[7:].strip()
            alias = f"mat_{mat_idx}"
            mat_map[orig] = alias
            current_orig = alias
            mat_idx += 1
            out_mtl_lines.append(f"newmtl {alias}")
        elif line.startswith("#"):
            continue
        else:
            if line:
                out_mtl_lines.append(line)
            elif current_orig is not None:
                out_mtl_lines.append("")

    mtl_out.write_text("\n".join(out_mtl_lines) + "\n", encoding="utf-8")

    obj_text = obj_bytes.decode("cp932", errors="replace")
    out_obj_lines: list[str] = [
        "# Converted centered Z-up OBJ for Mini 4WD Oval Home Circuit",
        f"mtllib {mtl_out.name}",
    ]
    obj_idx = 0
    for raw_line in obj_text.splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#") or line.startswith("mtllib "):
            continue
        if line.startswith("o ") or line.startswith("g "):
            prefix = line[:2]
            out_obj_lines.append(f"{prefix}oval_part_{obj_idx}")
            obj_idx += 1
        elif line.startswith("usemtl "):
            orig = line[7:].strip()
            alias = mat_map.get(orig, f"mat_unknown")
            out_obj_lines.append(f"usemtl {alias}")
        elif line.startswith("v "):
            parts = line.split()
            x, y, z = float(parts[1]), float(parts[2]), float(parts[3])
            gx = x - CENTER_OFFSET_X
            gy = -z
            gz = y
            out_obj_lines.append(f"v {gx:.6f} {gy:.6f} {gz:.6f}")
        elif line.startswith("vn "):
            parts = line.split()
            nx, ny, nz = float(parts[1]), float(parts[2]), float(parts[3])
            out_obj_lines.append(f"vn {nx:.6f} {-nz:.6f} {ny:.6f}")
        elif line.startswith("f "):
            toks = line[2:].split()
            for k in range(1, len(toks) - 1):
                out_obj_lines.append(f"f {toks[0]} {toks[k]} {toks[k + 1]}")
        else:
            out_obj_lines.append(line)

    obj_out.write_text("\n".join(out_obj_lines) + "\n", encoding="utf-8")


def _pair_coplanar_faces(
    mesh: trimesh.Trimesh,
    candidate_indices: np.ndarray,
    normal_dot_min: float = 0.995,
) -> list[list[int]]:
    """Group adjacent coplanar triangles into quads (or singletons) without distorting curves."""
    cand_set = set(int(i) for i in candidate_indices)
    adj_map: dict[int, list[int]] = {i: [] for i in cand_set}
    normals = mesh.face_normals
    for a, b in mesh.face_adjacency:
        ia, ib = int(a), int(b)
        if ia in cand_set and ib in cand_set:
            if float(np.dot(normals[ia], normals[ib])) >= normal_dot_min:
                adj_map[ia].append(ib)
                adj_map[ib].append(ia)

    used: set[int] = set()
    groups: list[list[int]] = []
    for f in sorted(cand_set):
        if f in used:
            continue
        used.add(f)
        partner = None
        for nb in adj_map[f]:
            if nb not in used:
                partner = nb
                break
        if partner is not None:
            used.add(partner)
            groups.append([f, partner])
        else:
            groups.append([f])
    return groups


def _fit_floor_box(mesh: trimesh.Trimesh, face_ids: list[int], idx: int) -> _BoxSpec:
    """Fit a flush thin collision box under upward-facing floor/LC triangles."""
    verts = mesh.vertices[np.unique(mesh.faces[face_ids].reshape(-1))]
    n = np.mean(mesh.face_normals[face_ids], axis=0)
    n = n / np.linalg.norm(n)

    # Pick tangent axis along longest edge of first triangle
    tri_pts = mesh.vertices[mesh.faces[face_ids[0]]]
    edges = [tri_pts[1] - tri_pts[0], tri_pts[2] - tri_pts[1], tri_pts[0] - tri_pts[2]]
    longest = max(edges, key=lambda e: float(np.linalg.norm(e)))
    u = longest - np.dot(longest, n) * n
    if np.linalg.norm(u) < 1e-8:
        u = np.array([1.0, 0.0, 0.0]) - n[0] * n
    u = u / np.linalg.norm(u)
    v = np.cross(n, u)
    v = v / np.linalg.norm(v)

    R = np.column_stack([u, v, n])
    local = verts @ R
    pu_min, pv_min = float(local[:, 0].min()), float(local[:, 1].min())
    pu_max, pv_max = float(local[:, 0].max()), float(local[:, 1].max())
    pn_max = float(local[:, 2].max())

    thickness = 0.008
    lu = max(pu_max - pu_min, 0.004) + 0.002
    lv = max(pv_max - pv_min, 0.004) + 0.002
    c_local = np.array([0.5 * (pu_min + pu_max), 0.5 * (pv_min + pv_max), pn_max - thickness * 0.5])
    c_world = R @ c_local
    return _BoxSpec(
        name=f"floor_{idx}",
        size=(lu, lv, thickness),
        pos=(float(c_world[0]), float(c_world[1]), float(c_world[2])),
        rpy=_rot_matrix_to_rpy(R),
    )


def _fit_wall_boxes(mesh: trimesh.Trimesh, wall_indices: np.ndarray) -> list[_BoxSpec]:
    """Build deduplicated solid wall collision boxes from CAD vertical wall faces."""
    groups = _pair_coplanar_faces(mesh, wall_indices, normal_dot_min=0.9998)
    normals = mesh.face_normals
    group_info: list[tuple[np.ndarray, np.ndarray, np.ndarray]] = []
    for g in groups:
        v_ids = np.unique(mesh.faces[g].reshape(-1))
        verts = mesh.vertices[v_ids]
        n = np.mean(normals[g], axis=0)
        n = n / np.linalg.norm(n)
        center = verts.mean(axis=0)
        group_info.append((verts, n, center))

    used = [False] * len(group_info)
    specs: list[_BoxSpec] = []

    for i, (verts_a, n_a, center_a) in enumerate(group_info):
        if used[i]:
            continue
        used[i] = True

        # Try to match opposite face of the same ~1.6 mm CAD wall
        best_j = None
        best_dist = 0.012
        for j in range(i + 1, len(group_info)):
            if used[j]:
                continue
            _, n_b, center_b = group_info[j]
            if float(np.dot(n_a, n_b)) > -0.98:
                continue
            delta = center_b - center_a
            perp_dist = abs(float(np.dot(delta, n_a)))
            tang_dist = float(np.linalg.norm(delta - np.dot(delta, n_a) * n_a))
            if perp_dist <= 0.006 and tang_dist < best_dist:
                best_dist = tang_dist
                best_j = j

        if best_j is not None:
            used[best_j] = True
            all_verts = np.vstack([verts_a, group_info[best_j][0]])
        else:
            all_verts = verts_a

        # Build orthonormal frame: X=tangent, Y=normal(thickness), Z=wall_up
        z_world = np.array([0.0, 0.0, 1.0])
        u = np.cross(z_world, n_a)
        if np.linalg.norm(u) < 1e-6:
            continue
        u = u / np.linalg.norm(u)
        w_up = np.cross(n_a, u)
        w_up = w_up / np.linalg.norm(w_up)
        # Ensure w_up points +Z
        if w_up[2] < 0:
            w_up = -w_up
            u = -u
        # Right-handed frame: X=u, Y=cross(w_up, u) = n_a (or -n_a), Z=w_up
        y_ax = np.cross(w_up, u)
        y_ax = y_ax / np.linalg.norm(y_ax)
        R = np.column_stack([u, y_ax, w_up])

        local = all_verts @ R
        pu_min, py_min, pz_min = float(local[:, 0].min()), float(local[:, 1].min()), float(local[:, 2].min())
        pu_max, py_max, pz_max = float(local[:, 0].max()), float(local[:, 1].max()), float(local[:, 2].max())

        lu = max(pu_max - pu_min, 0.004) + 0.001
        ly = max(py_max - py_min, 0.003)
        lz = max(pz_max - pz_min, 0.010)
        if best_j is None:
            # Single unmatched wall face: offset slightly into wall body
            cy = 0.5 * (py_min + py_max) - float(np.dot(n_a, y_ax)) * 0.001
        else:
            cy = 0.5 * (py_min + py_max)

        c_local = np.array([0.5 * (pu_min + pu_max), cy, 0.5 * (pz_min + pz_max)])
        c_world = R @ c_local
        specs.append(
            _BoxSpec(
                name=f"wall_{len(specs)}",
                size=(lu, ly, lz),
                pos=(float(c_world[0]), float(c_world[1]), float(c_world[2])),
                rpy=_rot_matrix_to_rpy(R),
            )
        )
    return specs


def _write_collision_urdf(boxes: list[_BoxSpec], robot_name: str, urdf_path: Path) -> None:
    """Write an analytical-box fixed URDF for crisp Genesis collision."""
    robot = ET.Element("robot", name=robot_name)
    link = ET.SubElement(robot, "link", name="course_base")
    inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "origin", xyz="0 0 0", rpy="0 0 0")
    ET.SubElement(inertial, "mass", value="50.0")
    ET.SubElement(inertial, "inertia", ixx="10.0", ixy="0", ixz="0", iyy="10.0", iyz="0", izz="10.0")

    for b in boxes:
        col = ET.SubElement(link, "collision")
        ET.SubElement(
            col,
            "origin",
            xyz=f"{b.pos[0]:.6f} {b.pos[1]:.6f} {b.pos[2]:.6f}",
            rpy=f"{b.rpy[0]:.6f} {b.rpy[1]:.6f} {b.rpy[2]:.6f}",
        )
        geom = ET.SubElement(col, "geometry")
        ET.SubElement(geom, "box", size=f"{b.size[0]:.6f} {b.size[1]:.6f} {b.size[2]:.6f}")

    tree = ET.ElementTree(robot)
    ET.indent(tree, space="  ")
    tree.write(urdf_path, encoding="utf-8", xml_declaration=True)


def rebuild_cad_collision_urdfs(
    output_dir: Path = DEFAULT_COURSE_DIR,
) -> CadCircuitMetadata:
    """Rebuild analytical floor/wall collision URDFs from an existing oval_home_cad.obj."""
    output_dir = Path(output_dir)
    mtl_out = output_dir / "oval_home_cad.mtl"
    obj_out = output_dir / "oval_home_cad.obj"
    floor_urdf_out = output_dir / "oval_home_cad_floor_col.urdf"
    walls_urdf_out = output_dir / "oval_home_cad_walls_col.urdf"

    if not obj_out.exists():
        raise FileNotFoundError(f"CAD visual OBJ not found: {obj_out}")

    mesh = trimesh.load(obj_out, force="mesh")
    mesh.merge_vertices()

    normals = mesh.face_normals
    areas = mesh.area_faces
    centers = mesh.triangles_center

    floor_idx = np.where((normals[:, 2] > 0.5) & (areas > 1e-4))[0]
    wall_idx = np.where((np.abs(normals[:, 2]) < 0.35) & (areas > 1e-4))[0]

    floor_groups = _pair_coplanar_faces(mesh, floor_idx, normal_dot_min=0.995)
    floor_boxes = [_fit_floor_box(mesh, g, i) for i, g in enumerate(floor_groups)]
    wall_boxes = _fit_wall_boxes(mesh, wall_idx)

    _write_collision_urdf(floor_boxes, "oval_home_cad_floor_col", floor_urdf_out)
    _write_collision_urdf(wall_boxes, "oval_home_cad_walls_col", walls_urdf_out)

    bmin, bmax = mesh.bounds[0], mesh.bounds[1]
    lc_max_z = float(centers[floor_idx, 2].max())

    return CadCircuitMetadata(
        visual_obj_path=obj_out,
        mtl_path=mtl_out,
        floor_col_urdf_path=floor_urdf_out,
        walls_col_urdf_path=walls_urdf_out,
        outer_length_m=float(bmax[0] - bmin[0]),
        outer_width_m=float(bmax[1] - bmin[1]),
        lc_max_z_m=lc_max_z,
        num_floor_boxes=len(floor_boxes),
        num_wall_boxes=len(wall_boxes),
    )


def import_oval_cad_from_zip(
    zip_path: Path,
    output_dir: Path = DEFAULT_COURSE_DIR,
) -> CadCircuitMetadata:
    """Import Blender CAD OBJ/MTL from zip and build visual OBJ + floor/wall collision URDFs."""
    zip_path = Path(zip_path)
    output_dir = Path(output_dir)
    if not zip_path.exists():
        raise FileNotFoundError(f"CAD zip not found: {zip_path}")
    output_dir.mkdir(parents=True, exist_ok=True)

    with zipfile.ZipFile(zip_path, "r") as zf:
        obj_names = [i.filename for i in zf.infolist() if not i.is_dir() and i.filename.lower().endswith(".obj")]
        mtl_names = [i.filename for i in zf.infolist() if not i.is_dir() and i.filename.lower().endswith(".mtl")]
        if not obj_names or not mtl_names:
            raise ValueError(f"Expected .obj and .mtl inside {zip_path}")
        obj_bytes = zf.read(obj_names[0])
        mtl_bytes = zf.read(mtl_names[0])

    mtl_out = output_dir / "oval_home_cad.mtl"
    obj_out = output_dir / "oval_home_cad.obj"

    _convert_mtl_and_obj(mtl_bytes, obj_bytes, mtl_out, obj_out)
    return rebuild_cad_collision_urdfs(output_dir)


def ensure_cad_oval_circuit(
    output_dir: Path | None = None,
    zip_path: Path | None = None,
) -> CadCircuitMetadata:
    """Return existing converted CAD assets or build them from zip_path if missing."""
    out_dir = Path(output_dir) if output_dir is not None else DEFAULT_COURSE_DIR
    obj_out = out_dir / "oval_home_cad.obj"
    mtl_out = out_dir / "oval_home_cad.mtl"
    floor_urdf_out = out_dir / "oval_home_cad_floor_col.urdf"
    walls_urdf_out = out_dir / "oval_home_cad_walls_col.urdf"

    if all(p.exists() for p in (obj_out, mtl_out, floor_urdf_out, walls_urdf_out)):
        mesh = trimesh.load(obj_out, force="mesh")
        bmin, bmax = mesh.bounds[0], mesh.bounds[1]
        normals = mesh.face_normals
        areas = mesh.area_faces
        floor_idx = np.where((normals[:, 2] > 0.5) & (areas > 1e-4))[0]
        lc_max_z = float(mesh.triangles_center[floor_idx, 2].max())
        num_floor = len(ET.parse(floor_urdf_out).findall(".//collision"))
        num_wall = len(ET.parse(walls_urdf_out).findall(".//collision"))
        return CadCircuitMetadata(
            visual_obj_path=obj_out,
            mtl_path=mtl_out,
            floor_col_urdf_path=floor_urdf_out,
            walls_col_urdf_path=walls_urdf_out,
            outer_length_m=float(bmax[0] - bmin[0]),
            outer_width_m=float(bmax[1] - bmin[1]),
            lc_max_z_m=lc_max_z,
            num_floor_boxes=num_floor,
            num_wall_boxes=num_wall,
        )

    src_zip = Path(zip_path) if zip_path is not None else DEFAULT_CAD_ZIP_PATH
    if src_zip is None:
        raise FileNotFoundError(
            f"Pre-converted CAD assets not found in {out_dir}. "
            "Provide zip_path to import_oval_cad_from_zip() or launch with --course procedural."
        )
    return import_oval_cad_from_zip(src_zip, out_dir)
