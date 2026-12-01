"""Unit tests for Tamiya 94893 Oval Home Circuit mesh/URDF generator (T2-2)."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

from mini4dsim.assets_gen.cad_oval_circuit import ensure_cad_oval_circuit
from mini4dsim.assets_gen.oval_circuit import generate_oval_circuit


def test_oval_circuit_dimensions_and_lc_clearance(tmp_path: Path) -> None:
    meta = generate_oval_circuit(tmp_path)
    assert meta.obj_path.exists()
    assert meta.floor_urdf_path.exists()
    assert meta.walls_urdf_path.exists()

    # Tamiya 94893 outer dimensions ~ 2.16 m x 1.20 m (including 10 mm outer walls -> ~2.176 x 1.216)
    assert 2.13 <= meta.outer_length_m <= 2.22, f"Unexpected course length: {meta.outer_length_m}"
    assert 1.18 <= meta.outer_width_m <= 1.25, f"Unexpected course width: {meta.outer_width_m}"

    # 3D lane-change clearance must comfortably fit ~42 mm tall Mini 4WD (>= 65 mm)
    assert meta.lc_clearance_m >= 0.065, f"LC clearance too small: {meta.lc_clearance_m}"

    # Roofless LC: verify no anti-flyout cover exists in walls URDF
    walls_xml = meta.walls_urdf_path.read_text(encoding="utf-8")
    assert "_cover" not in walls_xml

    mesh = trimesh.load(meta.obj_path, force="mesh")
    assert len(mesh.vertices) > 0
    assert len(mesh.faces) > 0
    assert np.all(np.isfinite(mesh.vertices))
    assert np.all(mesh.area_faces > 0.0)


def test_cad_oval_circuit_assets_valid() -> None:
    meta = ensure_cad_oval_circuit()
    assert meta.visual_obj_path.exists()
    assert meta.mtl_path.exists()
    assert meta.floor_col_urdf_path.exists()
    assert meta.walls_col_urdf_path.exists()
    assert 2.14 <= meta.outer_length_m <= 2.18, f"Unexpected CAD length: {meta.outer_length_m}"
    assert 1.18 <= meta.outer_width_m <= 1.22, f"Unexpected CAD width: {meta.outer_width_m}"
    assert meta.lc_max_z_m >= 0.080
    assert meta.num_floor_boxes > 100
    assert meta.num_wall_boxes > 100

    tree = ET.parse(meta.walls_col_urdf_path)
    outer_curve_sizes = []
    for col in tree.findall(".//collision"):
        pos = [float(v) for v in col.find("origin").attrib["xyz"].split()]
        size = [float(v) for v in col.find("geometry/box").attrib["size"].split()]
        if pos[0] < -0.48 and pos[1] > 0.0 and math.hypot(pos[0] + 0.48, pos[1]) > 0.55:
            outer_curve_sizes.append(size[0])
    assert len(outer_curve_sizes) >= 15
    assert max(outer_curve_sizes) < 0.055, f"Overlapping outer-curve wall box found: {max(outer_curve_sizes)}"
