#!/usr/bin/env python3
"""Replay exported command samples and their midpoints with MuJoCo FK and contacts."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import coal
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def mesh_obj(path):
    """Keep the DAE axes and units produced by the planner's mesh loader."""
    mesh = coal.MeshLoader().load(str(path), np.ones(3))
    vertices = np.asarray(mesh.vertices())
    lines = ["v %.17g %.17g %.17g" % tuple(point) for point in vertices]
    for face in range(mesh.num_tris):
        indices = mesh.tri_indices(face)
        lines.append("f %d %d %d" % tuple(int(indices[i]) + 1 for i in range(3)))
    return ("\n".join(lines) + "\n").encode()


def make_model(urdf, scene):
    if scene["mode"] != 1 or scene["external"]:
        raise ValueError("expected a self-collision scene with no external objects")
    pairs = scene["pairs"]
    geom_names = {name for pair in pairs for name in pair}
    if not geom_names:
        raise ValueError("empty collision pair list")
    root = ET.parse(urdf).getroot()
    if root.find("mujoco") is not None:
        raise ValueError("review existing MuJoCo import settings")
    compiler = ET.SubElement(ET.SubElement(root, "mujoco"), "compiler")
    compiler.set("fusestatic", "false")
    limits = {}
    for joint in root.findall("joint"):
        if joint.get("type") == "fixed":
            continue
        if joint.get("type") not in ("revolute", "prismatic") or joint.find("mimic") is not None:
            raise ValueError("unsupported joint " + joint.get("name"))
        lim = joint.find("limit")
        lower, upper = (float(lim.get(key)) for key in ("lower", "upper"))
        limits[joint.get("name")] = (lower, upper)
        if lower == upper:
            if lower != 0:
                raise ValueError("locked nonzero joint needs an explicit transform")
            joint.set("type", "fixed")

    assets, hashes, imported_names = {}, {}, set()
    for link in root.findall("link"):
        for visual in link.findall("visual"):
            link.remove(visual)
        for index, collision in enumerate(link.findall("collision")):
            name = f"{link.get('name')}_{index}"
            if name not in geom_names:
                link.remove(collision)
                continue
            imported_names.add(name)
            collision.set("name", name)
            mesh = collision.find("geometry/mesh")
            if mesh is None:
                continue
            uri = mesh.get("filename")
            path = ((urdf.parents[2] / uri.removeprefix("package://"))
                    if uri.startswith("package://") else urdf.parent / uri).resolve(strict=True)
            key = "asset_" + hashlib.sha256(str(path).encode()).hexdigest()[:16] + ".obj"
            if key not in assets:
                assets[key] = mesh_obj(path)
                hashes[uri] = digest(path)
            mesh.set("filename", key)
    if imported_names != geom_names:
        raise ValueError("URDF geometry missing: " + str(sorted(geom_names - imported_names)))
    spec = mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"), assets=assets)
    for geom in spec.geoms:
        geom.contype = 0
        geom.conaffinity = 0
    for first, second in pairs:
        spec.add_pair(geomname1=first, geomname2=second, margin=0, gap=0)
    model = spec.compile()
    if model.npair != len(pairs):
        raise ValueError("explicit pair count mismatch")
    return model, limits, hashes


def check_path(path, model, limits, sdk_limits):
    meta = json.loads(path.with_suffix(".json").read_text())
    with path.open() as f:
        rows = csv.reader(f)
        time_name, *names = next(rows)
        if time_name != "time_s" or len(names) != len(set(names)) or set(names) != set(limits):
            raise ValueError("CSV time or joint name mismatch")
        array = np.array(list(rows), dtype=float)
    if array.ndim != 2 or len(array) < 2 or array.shape[1] != len(names) + 1 or not np.isfinite(array).all():
        raise ValueError("invalid trajectory")
    t, q = array[:, 0], array[:, 1:]
    if abs(t[0]) > 1e-9 or not np.allclose(np.diff(t), 0.004, rtol=0, atol=1e-8):
        raise ValueError("expected time in seconds with 4 ms command spacing")
    start = np.asarray(meta["start_q"], dtype=float)
    target = np.asarray(meta["target_q"], dtype=float)
    if any(x.shape != (len(names),) or not np.isfinite(x).all() for x in (start, target)):
        raise ValueError("invalid endpoint metadata")
    arm = meta["arm"]
    if arm not in ("left", "right") or meta["case"] not in ("movep", "movej"):
        raise ValueError("invalid action metadata")
    active = {f"Joint{i}_{'L' if arm == 'left' else 'R'}" for i in range(1, 8)}
    if not active <= set(names):
        raise ValueError("missing active joints")
    frozen_columns = [i for i, name in enumerate(names) if name not in active]
    source, dest = [], []
    for i, name in enumerate(names):
        if limits[name][0] != limits[name][1]:
            source.append(i)
            dest.append(model.joint(name).qposadr.item())
    if len(set(dest)) != model.nq or len(dest) != model.nq:
        raise ValueError("MuJoCo qpos not fully mapped")
    offset = np.array(meta["tcp_offset_xyz"], dtype=float)
    if offset.shape != (3,) or not np.isfinite(offset).all():
        raise ValueError("invalid TCP offset")
    data = mujoco.MjData(model)
    body = model.body("gripper_base_" + ("l" if arm == "left" else "r") + "_link").id

    def forward(sample):
        data.qpos[dest] = sample[source]
        mujoco.mj_forward(model, data)

    def tcp():
        rotation = data.xmat[body].reshape(3, 3).copy()
        return data.xpos[body].copy() + rotation @ offset, rotation

    def contact_pairs():
        return sorted({tuple(sorted((model.geom(c.geom1).name, model.geom(c.geom2).name)))
                       for c in data.contact if c.dist <= 0})

    if meta["case"] == "movej" or meta["target_valid"]:
        witness = np.asarray(meta["original_collision_q"], dtype=float)
        if witness.shape != start.shape or not np.isfinite(witness).all():
            raise ValueError("invalid baseline collision sample")
    else:
        witness = target
    forward(witness)
    baseline_contacts = contact_pairs()
    forward(target)
    target_pos, target_rot = tcp()
    target_contacts = contact_pairs()
    if meta["case"] == "movep":
        matrix = np.asarray(meta["target_tcp_matrix"], dtype=float)
        if (matrix.shape != (4, 4) or not np.isfinite(matrix).all() or
                not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-10) or
                not np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1e-8) or
                abs(np.linalg.det(matrix[:3, :3]) - 1) > 1e-8):
            raise ValueError("invalid requested TCP transform")
        target_pos, target_rot = matrix[:3, 3], matrix[:3, :3]
    collision_frames = 0
    first_collision = None
    components = np.empty((2 * len(q) - 1, len(names)))
    components[::2] = q
    components[1::2] = 0.5 * (q[:-1] + q[1:])
    # mj_geomDistance returns distmax when a pair is outside the query radius.
    # Only report an actual minimum if some pair falls below that cutoff.
    distance_cutoff = 0.03
    closest_distance = distance_cutoff
    closest = None
    pair_ids = list(zip(model.pair_geom1.tolist(), model.pair_geom2.tolist()))
    for i, sample in enumerate(components):
        forward(sample)
        for first, second in pair_ids:
            distance = mujoco.mj_geomDistance(model, data, first, second, closest_distance, None)
            if 0 < distance < closest_distance:
                closest_distance = distance
                closest = dict(distance_m=distance, time_s=float(i * 0.002),
                               pair=[model.geom(first).name, model.geom(second).name])
        pairs = contact_pairs()
        if pairs:
            collision_frames += 1
            if first_collision is None:
                first_collision = dict(time_s=float(i * 0.002), pairs=pairs)

    pos, rot = tcp()
    translation_error = float(np.linalg.norm(pos - target_pos))
    rotation_error = float(Rotation.from_matrix(rot.T @ target_rot).magnitude())
    frozen_error = float(np.abs(q[:, frozen_columns] - start[frozen_columns]).max())
    joint_error = float(np.abs(q[-1] - target).max())
    start_error = float(np.abs(q[0] - start).max())
    required = {f"Joint{i}_{side}" for i in range(1, 8) for side in ("L", "R")}
    if set(sdk_limits) != required:
        raise ValueError("exported SDK position limits incomplete")
    effective_bounds = {**limits, **sdk_limits}
    bounds = np.asarray([effective_bounds[name] for name in names], dtype=float)
    if bounds.shape != (len(names), 2) or not np.isfinite(bounds).all() or (bounds[:, 1] < bounds[:, 0]).any():
        raise ValueError("invalid effective limits")
    def excursions(b):
        return np.maximum(0, np.maximum((b[:, 0]-q).max(axis=0), (q-b[:, 1]).max(axis=0)))
    max_violation = float(excursions(bounds).max())
    raw_excursions = excursions(np.asarray([limits[name] for name in names]))
    urdf_violations = {name: float(value) for name, value in zip(names, raw_excursions) if value > 1e-8}
    ok = (start_error < 1e-8 and frozen_error < 1e-10 and bool(baseline_contacts) and max_violation < 1e-8 and
          collision_frames == 0 and translation_error <= 1e-4 and rotation_error <= 1e-4 and
          (meta["case"] != "movej" or joint_error < 1e-8))
    return dict(passed=ok, arm=arm, case=meta["case"], command_points=len(q), midpoints=len(q)-1,
                duration_s=float(t[-1]), target_tcp_xyz_m=target_pos.tolist(), final_tcp_xyz_m=pos.tolist(),
                tcp_offset_xyz_m=offset.tolist(), tcp_position_error_m=translation_error,
                tcp_rotation_error_rad=rotation_error, max_joint_goal_difference_rad=joint_error,
                start_max_joint_error_rad=start_error, frozen_joints_max_drift_rad=frozen_error,
                max_effective_joint_limit_violation=max_violation, raw_urdf_limit_excursions=urdf_violations,
                target_configuration_contacts=target_contacts,
                baseline_witness_contacts=baseline_contacts, minimum_positive_clearance=closest,
                clearance_query_radius_m=distance_cutoff,
                contact_frames=collision_frames, first_contact=first_collision,
                csv_sha256=digest(path), metadata_sha256=digest(path.with_suffix(".json")))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output_dir", type=Path)
    parser.add_argument("--urdf", type=Path, help="override the model recorded by the planner")
    parser.add_argument("--csv", nargs="+", help="trajectory basenames to verify (default: all CSVs)")
    args = parser.parse_args()
    scene_file = args.output_dir / "scene.json"
    scene = json.loads(scene_file.read_text())
    legacy_model = Path(__file__).resolve().parents[2] / "src/onecube_robot_description/urdf/onecube_robot_description.urdf"
    urdf = (args.urdf or Path(scene.get("urdf_path", legacy_model))).resolve(strict=True)
    model, limits, hashes = make_model(urdf, scene)
    paths = ([args.output_dir / name for name in args.csv] if args.csv
             else sorted(args.output_dir.glob("*.csv")))
    if not paths:
        parser.error("no trajectories found")
    results = {p.stem: check_path(p, model, limits, scene["sdk_position_limits"]) for p in paths}
    report = dict(mujoco_version=mujoco.__version__, method="fixed-base mj_forward with convex mesh contacts",
                  limits="sampled at commands and linear joint midpoints; no dynamics or continuous collision certificate",
                  urdf=str(urdf), urdf_sha256=digest(urdf), scene_sha256=digest(scene_file),
                  mesh_sha256=hashes, explicit_pairs=model.npair, cases=results)
    report["passed"] = all(case["passed"] for case in results.values())
    (args.output_dir / "mujoco_report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(json.dumps(results, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
