#!/usr/bin/env python3
"""Build an adjustable, UV-textured Clarus OBJ for FoundationPose.

Dependencies: numpy, scipy, Pillow; OpenCV only when extracting the photo logo.
No generative imagery or third-party marker mesh is used.
"""

import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageOps
from scipy.interpolate import PchipInterpolator


ROOT = Path(__file__).resolve().parent


def make_texture(photo_path, destination, landmarks):
    """Project the photographed ink into cylindrical UVs, normalizing lighting.

    Coordinates refer to the EXIF-oriented IMG_8816 displayed at 1368 x 1824.
    Only the logo area is sampled; unseen surfaces get a neutral plastic color.
    This is a partial appearance reconstruction, not a full photogrammetry scan.
    """
    import cv2

    photo = ImageOps.exif_transpose(Image.open(photo_path)).convert("RGB")
    if abs(photo.width / photo.height - 0.75) > 0.01:
        raise ValueError("Expected the portrait IMG_8816 photograph (3:4 aspect).")
    rgb = np.asarray(photo, dtype=np.float32)
    sx, sy = photo.width / 1368, photo.height / 1824
    # Morphological closing estimates the white plastic under the printed ink.
    kernel = np.ones((int(100 * sy) | 1, int(35 * sx) | 1), np.uint8)
    background = cv2.morphologyEx(rgb, cv2.MORPH_CLOSE, kernel)
    reflectance = np.clip(rgb / np.maximum(background, 1), 0, 1)

    width, height = 1024, 2048
    axial = np.linspace(1, 0, height)[:, None]
    theta = np.linspace(-np.pi, np.pi, width)[None, :]
    texture = np.full((height, width, 3), 237.0, dtype=np.float32)
    texture[axial[:, 0] < landmarks["rear_plug_end"]] = [216, 220, 219]
    texture[(axial[:, 0] > landmarks["collar_front"]) &
            (axial[:, 0] < landmarks["nib_start"])] = [231, 234, 232]
    texture[axial[:, 0] >= landmarks["nib_start"]] = [20, 19, 18]

    # Weak-perspective mapping from the front photo. The source is not calibrated.
    source_y = 1543 - axial * (1543 - 101)
    source_center = 576 + (1543 - source_y) * (615 - 576) / (1543 - 101)
    source_radius = 84 + (1543 - source_y) * 5 / (1543 - 101)
    source_x = source_center + source_radius * np.sin(theta)
    sample = cv2.remap(reflectance, (source_x * sx).astype(np.float32),
                       np.broadcast_to(source_y * sy, source_x.shape).astype(np.float32),
                       cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    region = ((source_y >= 799) & (source_y <= 1185) & (abs(theta) <= 0.94))
    # Remove residual low-contrast shading but preserve antialiased ink boundaries.
    ink = np.clip((1 - sample) * 1.12 - 0.025, 0, 1)
    coverage = np.clip((np.max(1 - sample, axis=2) - .08) / .14, 0, 1)
    coverage = coverage * coverage * (3 - 2 * coverage)
    ink *= coverage[..., None]
    texture[region] = (237 * (1 - ink))[region]
    Image.fromarray(texture.clip(0, 255).astype(np.uint8)).save(destination)
    return {"file": Path(photo_path).name,
            "sha256": hashlib.sha256(Path(photo_path).read_bytes()).hexdigest(),
            "method": "Cylindrical projection of logo pixels with local lighting normalization"}


def make_surface(profile, length_mm, diameter_mm, sections):
    knots = np.asarray(profile, dtype=np.float64)
    curve = PchipInterpolator(knots[:, 0], knots[:, 1])
    axial = np.unique(np.r_[knots[:, 0], np.linspace(0, 1, 241)])
    rings = axial[1:-1]
    radii = np.maximum(curve(rings), 0) * diameter_mm / 2000
    theta = np.arange(sections) * (2 * np.pi / sections) - np.pi
    vertices = [[0, 0, -length_mm / 2000]]
    for t, radius in zip(rings, radii):
        vertices.extend(np.column_stack((radius * np.cos(theta),
                                         radius * np.sin(theta),
                                         np.full(sections, (t - .5) * length_mm / 1000))))
    vertices.append([0, 0, length_mm / 2000])
    vertices = np.asarray(vertices)

    # OBJ positions share seam vertices; texture indices are separate at the seam.
    uv = np.array([[j / sections, t] for t in rings for j in range(sections + 1)])
    bottom_uv = len(uv)
    uv = np.vstack((uv, [[(j + .5) / sections, 0] for j in range(sections)],
                    [[(j + .5) / sections, 1] for j in range(sections)]))
    faces, face_uv = [], []
    for j in range(sections):
        k = (j + 1) % sections
        faces.append([0, 1 + k, 1 + j])
        face_uv.append([bottom_uv + j, j + 1, j])
    for i in range(len(rings) - 1):
        a, b = 1 + i * sections, 1 + (i + 1) * sections
        u, v = i * (sections + 1), (i + 1) * (sections + 1)
        for j in range(sections):
            k = (j + 1) % sections
            faces.extend([[a + j, a + k, b + k], [a + j, b + k, b + j]])
            face_uv.extend([[u + j, u + j + 1, v + j + 1],
                            [u + j, v + j + 1, v + j]])
    last = 1 + (len(rings) - 1) * sections
    last_uv = (len(rings) - 1) * (sections + 1)
    for j in range(sections):
        k = (j + 1) % sections
        faces.append([last + j, last + k, len(vertices) - 1])
        face_uv.append([last_uv + j, last_uv + j + 1, bottom_uv + sections + j])
    faces, face_uv = np.asarray(faces), np.asarray(face_uv)
    normals = np.zeros_like(vertices)
    triangles = vertices[faces]
    face_normals = np.cross(triangles[:, 1] - triangles[:, 0],
                            triangles[:, 2] - triangles[:, 0])
    for j in range(3):
        np.add.at(normals, faces[:, j], face_normals)
    normals /= np.maximum(np.linalg.norm(normals, axis=1)[:, None], 1e-20)
    return vertices, faces, uv, face_uv, normals


def write_obj(path, vertices, faces, uv, face_uv, normals, draft):
    with path.open("w") as f:
        f.write("# Clarus uncapped marker. Coordinates in METERS.\n")
        f.write("# +Z toward nib; origin at axial midpoint; +X toward logo.\n")
        f.write(f"# Measurement status: {'DRAFT: overall dimensions incomplete' if draft else 'overall dimensions supplied; profile photo-estimated'}\n")
        f.write("mtllib clarus_marker.mtl\no clarus_marker_uncapped\n")
        for xyz in vertices:
            f.write("v %.10f %.10f %.10f\n" % tuple(xyz))
        for st in uv:
            f.write("vt %.10f %.10f\n" % tuple(st))
        for normal in normals:
            f.write("vn %.10f %.10f %.10f\n" % tuple(normal))
        f.write("usemtl clarus_surface\ns 1\n")
        for vs, ts in zip(faces + 1, face_uv + 1):
            f.write("f " + " ".join(f"{v}/{t}/{v}" for v, t in zip(vs, ts)) + "\n")


def make_preview(directory, profile, length_mm, diameter_mm, draft):
    """Render the axisymmetric surface with its actual UV texture, on the CPU."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    texture = np.asarray(Image.open(directory / "clarus_marker_texture.png")) / 255
    curve = PchipInterpolator(*np.asarray(profile).T)
    fig, axes = plt.subplots(1, 3, figsize=(9, 9), facecolor="#eef1f4")
    for ax, angle, label in zip(axes, [0, np.pi / 2, np.pi],
                                 ["Logo side (+X)", "Side (+Y)", "Back (-X)"]):
        nx, nz = 280, 1400
        x = np.linspace(-diameter_mm * .57, diameter_mm * .57, nx)[None, :]
        t = np.linspace(1, 0, nz)[:, None]
        radius = np.maximum(curve(t), 1e-9) * diameter_mm / 2
        visible = np.abs(x) <= radius
        theta = np.arcsin(np.clip(x / radius, -1, 1)) + angle
        uu = ((theta + np.pi) / (2 * np.pi)) % 1
        vv = np.broadcast_to(1 - t, uu.shape)
        colors = texture[(vv * (texture.shape[0] - 1)).astype(int),
                         (uu * (texture.shape[1] - 1)).astype(int)]
        lighting = .66 + .34 * np.sqrt(np.maximum(0, 1 - (x / radius) ** 2))
        rgba = np.dstack((colors * lighting[..., None], visible.astype(float)))
        ax.set_facecolor("#eef1f4")
        ax.imshow(rgba, extent=[-diameter_mm*.57, diameter_mm*.57, 0, length_mm])
        ax.set_title(label)
        ax.set_xlabel("mm")
        ax.set_ylim(-2, length_mm + 2)
        ax.spines[["top", "right"]].set_visible(False)
    axes[0].set_ylabel("Distance from rear end (mm)")
    status = "DRAFT — overall size not fully measured" if draft else "Supplied overall size — photo-estimated profile"
    fig.suptitle(f"Clarus marker, cap removed\n{status}\n{length_mm:g} mm long / {diameter_mm:g} mm barrel")
    fig.tight_layout(rect=(0, 0, 1, .91))
    fig.savefig(directory / "preview.png", dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--length-mm", type=float)
    radial = parser.add_mutually_exclusive_group()
    radial.add_argument("--barrel-diameter-mm", type=float)
    radial.add_argument("--barrel-circumference-mm", type=float)
    parser.add_argument("--draft", action="store_true", help="Use explicit placeholder dimensions")
    parser.add_argument("--photo", type=Path, help="Original IMG_8816.jpeg, for rebuilding the logo texture")
    parser.add_argument("--profile", type=Path, default=ROOT / "profile.json")
    parser.add_argument("--output-dir", type=Path, default=ROOT)
    parser.add_argument("--sections", type=int, default=96)
    args = parser.parse_args()
    config = json.loads(args.profile.read_text())
    supplied_diameter = args.barrel_diameter_mm
    if args.barrel_circumference_mm is not None:
        supplied_diameter = args.barrel_circumference_mm / math.pi
    if not args.draft and (args.length_mm is None or supplied_diameter is None):
        parser.error("Supply --length-mm and a barrel diameter/circumference, or explicitly use --draft.")
    length = args.length_mm if args.length_mm is not None else config["draft_length_mm"]
    diameter = supplied_diameter if supplied_diameter is not None else config["draft_barrel_diameter_mm"]
    if not (math.isfinite(length) and math.isfinite(diameter) and 0 < diameter < length):
        parser.error("Expected finite dimensions with 0 < barrel diameter < length.")
    if args.sections < 16 or args.sections % 4:
        parser.error("--sections must be a multiple of four, at least 16.")
    out = args.output_dir
    out.mkdir(parents=True, exist_ok=True)
    texture_path = out / "clarus_marker_texture.png"
    if args.photo:
        photo_info = make_texture(args.photo, texture_path, config["landmarks"])
    else:
        source = ROOT / "clarus_marker_texture.png"
        if not source.is_file():
            parser.error("No existing texture; provide --photo pointing to IMG_8816.jpeg.")
        if source.resolve() != texture_path.resolve():
            texture_path.write_bytes(source.read_bytes())
        photo_info = {"file": "IMG_8816.jpeg", "method": "Reused shipped photo-derived logo texture"}
    vertices, faces, uv, face_uv, normals = make_surface(config["profile"], length, diameter, args.sections)
    name = "clarus_marker_uncapped_draft.obj" if args.draft else "clarus_marker_uncapped.obj"
    write_obj(out / name, vertices, faces, uv, face_uv, normals, args.draft)
    (out / "clarus_marker.mtl").write_text(
        "newmtl clarus_surface\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nd 1\nillum 1\n"
        "map_Kd clarus_marker_texture.png\n")
    metadata = {
        "mesh": name, "units": "meters", "draft": args.draft,
        "overall_dimensions_supplied": not args.draft,
        "dimension_sources": {
            "length": "supplied" if args.length_mm is not None else "placeholder",
            "barrel_diameter": ("derived from supplied circumference" if args.barrel_circumference_mm is not None
                                else "supplied" if supplied_diameter is not None else "placeholder")
        },
        "supplied_barrel_circumference_mm": args.barrel_circumference_mm,
        "accuracy": "No metric accuracy established; local profile estimated from uncalibrated photos.",
        "length_mm": length, "barrel_diameter_mm": diameter,
        "maximum_diameter_mm": float(np.ptp(vertices[:, 0]) * 1000),
        "vertices_before_uv_splitting": len(vertices), "triangles": len(faces),
        "frame": {"origin": "Midpoint between rear end and nib tip", "axis": "+Z toward nib", "logo": "+X"},
        "tip_in_object_m": [0, 0, length / 2000],
        "rear_in_object_m": [0, 0, -length / 2000],
        "texture_source": photo_info, "assumptions": config["assumptions"],
        "profile_sha256": hashlib.sha256(args.profile.read_bytes()).hexdigest()
    }
    (out / (Path(name).stem + ".json")).write_text(json.dumps(metadata, indent=2) + "\n")
    make_preview(out, config["profile"], length, diameter, args.draft)
    print(json.dumps(metadata, indent=2))


if __name__ == "__main__":
    main()
