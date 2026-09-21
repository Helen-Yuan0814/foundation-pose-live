#!/usr/bin/env python3
"""Check an exported marker with the same trimesh loading call as interactive.py.

This verifies asset structure and units, not physical accuracy or live tracking.
Dependencies: numpy, trimesh, Pillow.
"""

import argparse
import json
from pathlib import Path

import numpy as np
import trimesh


def validate(path):
    metadata = json.loads(path.with_suffix(".json").read_text())
    mesh = trimesh.load(str(path), force="mesh")
    assert isinstance(mesh, trimesh.Trimesh), "Expected one triangle mesh"
    assert np.isfinite(mesh.vertices).all(), "Nonfinite positions"
    assert mesh.faces.shape[1] == 3 and len(mesh.faces) > 0
    assert mesh.area_faces.min() > 0, "Degenerate triangle"
    assert np.isfinite(mesh.vertex_normals).all(), "Nonfinite normals"
    np.testing.assert_allclose(np.linalg.norm(mesh.vertex_normals, axis=1), 1, atol=1e-6)
    np.testing.assert_allclose(mesh.bounds.mean(axis=0), 0, atol=1e-9)
    np.testing.assert_allclose(mesh.extents[2], metadata["length_mm"] / 1000, atol=1e-9)
    np.testing.assert_allclose(mesh.extents[:2], metadata["maximum_diameter_mm"] / 1000, atol=1e-9)
    assert isinstance(mesh.visual, trimesh.visual.texture.TextureVisuals)
    assert mesh.visual.uv.shape == (len(mesh.vertices), 2)
    assert np.isfinite(mesh.visual.uv).all()
    assert mesh.visual.uv.min() >= 0 and mesh.visual.uv.max() <= 1
    assert mesh.visual.material.image is not None, "MTL map_Kd did not load"
    texture = np.asarray(mesh.visual.material.image.convert("RGB"))
    assert texture.min() < 40 and texture.max() > 200, "Texture lacks ink or plastic"

    # trimesh splits vertices at UV seams. Weld a COPY only for topology checks;
    # the render mesh must retain the UV seam to avoid stretched textures.
    welded = mesh.copy()
    welded.merge_vertices(merge_tex=True, merge_norm=True)
    assert welded.is_watertight, "Exterior has an open boundary"
    assert welded.is_winding_consistent, "Inconsistent triangle orientation"
    assert welded.volume > 0, "Inward normals or invalid signed volume"
    assert len(welded.split()) == 1, "Disconnected geometry"
    assert welded.euler_number == 2, "Expected a closed genus-zero exterior"
    # The smooth barrel normals must point radially outward, away from the axis.
    barrel = np.abs(mesh.vertices[:, 2]) < metadata["length_mm"] / 10000
    assert np.all(np.sum(mesh.vertices[barrel, :2] * mesh.vertex_normals[barrel, :2], axis=1) > 0)
    result = {
        "mesh": path.name, "trimesh_version": trimesh.__version__,
        "triangles": len(mesh.faces), "vertices_with_uv_seams": len(mesh.vertices),
        "extents_m": mesh.extents.tolist(), "texture_size": list(mesh.visual.material.image.size),
        "closed_connected_exterior": True, "outward_winding": True,
        "finite_unit_normals": True, "texture_loaded": True,
        "physical_accuracy_verified": False, "live_tracking_tested": False
    }
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mesh", type=Path)
    parser.add_argument("--report", type=Path)
    args = parser.parse_args()
    result = validate(args.mesh)
    output = json.dumps(result, indent=2) + "\n"
    if args.report:
        args.report.write_text(output)
    print(output, end="")
