# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""Lightweight OpenUSD (.usda) export for Omniverse Realtime Viewer, Newton and usdview.

Uses only Python and NumPy so the core package stays free of USD runtime dependencies.
Stages use mm (metersPerUnit = 0.001) and +Z up (upAxis = "Z").
"""
import json
import math
from pathlib import Path
import re

import numpy as np

from .measurements import NOMINAL
from .mesh import pour_mesh
from .replay import load_run


def _prim_names(names):
    """Map scene names to unique, valid OpenUSD identifiers."""
    used = set()
    mapping = {}
    for name in names:
        ident = re.sub(r"[^A-Za-z0-9_]", "_", name)
        if not ident or ident[0].isdigit():
            ident = "_" + ident
        candidate = ident
        suffix = 2
        while candidate in used:
            candidate = f"{ident}_{suffix}"
            suffix += 1
        used.add(candidate)
        mapping[name] = candidate
    return mapping


def _vec3(v, digits=5):
    return f"({v[0]:.{digits}f}, {v[1]:.{digits}f}, {v[2]:.{digits}f})"


def _vec3_array(arr, digits=4):
    return "[" + ", ".join(_vec3(row, digits) for row in arr) + "]"


def _quat_array(xyzw, digits=5):
    # OpenUSD quath/quatf uses (w, x, y, z); bean_simulation uses (x, y, z, w).
    return "[" + ", ".join(
        f"({q[3]:.{digits}f}, {q[0]:.{digits}f}, {q[1]:.{digits}f}, {q[2]:.{digits}f})"
        for q in xyzw
    ) + "]"


def _extent(points):
    pts = np.asarray(points, dtype=float).reshape(-1, 3)
    return f"[{_vec3(pts.min(0), 4)}, {_vec3(pts.max(0), 4)}]"


def _disk_mesh(radius, segments=32):
    angles = np.arange(segments) * (2.0 * math.pi / segments)
    ring = np.column_stack((radius * np.cos(angles), radius * np.sin(angles), np.zeros(segments)))
    v = np.vstack(([0.0, 0.0, 0.0], ring))
    i = np.arange(1, segments + 1)
    j = np.roll(i, -1)
    f = np.column_stack((np.zeros(segments, dtype=int), i, j))
    return v, f


def _mesh_prim(ident, orig_name, v, f, pivot, *, color, opacity=1.0, extra_attrs=(),
               motion_lines=(), xform_order=('"xformOp:translate"',), indent="        "):
    counts = ", ".join(["3"] * len(f))
    indices = ", ".join(str(int(x)) for x in f.ravel())
    lines = [
        f'{indent}def Mesh "{ident}"',
        f"{indent}{{",
        f'{indent}    custom string beansim:name = {json.dumps(orig_name)}',
        *[f"{indent}    {attr}" for attr in extra_attrs],
        f"{indent}    float3[] extent = {_extent(v)}",
        f"{indent}    int[] faceVertexCounts = [{counts}]",
        f"{indent}    int[] faceVertexIndices = [{indices}]",
        f"{indent}    point3f[] points = {_vec3_array(v, 5)}",
        f'{indent}    color3f[] primvars:displayColor = [{_vec3(color, 3)}] (',
        f'{indent}        interpolation = "constant"',
        f"{indent}    )",
        f"{indent}    float[] primvars:displayOpacity = [{opacity:.3f}] (",
        f'{indent}        interpolation = "constant"',
        f"{indent}    )",
        f'{indent}    uniform token subdivisionScheme = "none"',
    ]
    if motion_lines:
        lines.extend(f"{indent}    {line}" for line in motion_lines)
    else:
        lines.append(f"{indent}    double3 xformOp:translate = {_vec3(pivot, 5)}")
    lines.append(f'{indent}    uniform token[] xformOpOrder = [{", ".join(xform_order)}]')
    lines.append(f"{indent}}}")
    return lines


def _wall_motion_lines(pivot, drive, frame_indices, settle_ms, drive_ms):
    if not drive:
        return (), ('"xformOp:translate"',)
    if "rpm" in drive:
        samples = []
        for ms in frame_indices:
            elapsed = max(0.0, min(ms - settle_ms, drive_ms)) / 1000.0
            deg = drive["rpm"] * 6.0 * elapsed
            samples.append(f"        {ms}: {deg:.4f},")
        return (
            [f"double3 xformOp:translate = {_vec3(pivot, 5)}",
             "float xformOp:rotateX.timeSamples = {", *samples, "    }"],
            ('"xformOp:translate"', '"xformOp:rotateX"'),
        )
    amp = np.asarray(drive["amplitude_mm"], dtype=float)
    omega = 2.0 * math.pi * drive["hz"]
    samples = []
    for ms in frame_indices:
        elapsed = max(0.0, min(ms - settle_ms, drive_ms)) / 1000.0
        pos = pivot + amp * (1.0 - math.cos(omega * elapsed))
        samples.append(f"        {ms}: {_vec3(pos, 5)},")
    return (
        ["double3 xformOp:translate.timeSamples = {", *samples, "    }"],
        ('"xformOp:translate"',),
    )


def _header(*, doc, end_time=None):
    meta = [
        '    defaultPrim = "World"',
        f"    doc = {json.dumps(doc)}",
        "    metersPerUnit = 0.001",
        '    upAxis = "Z"',
    ]
    if end_time is not None:
        meta[2:2] = [
            f"    endTimeCode = {end_time}",
            "    framesPerSecond = 1000",
            "    startTimeCode = 0",
            "    timeCodesPerSecond = 1000",
        ]
    return ["#usda 1.0", "(", *meta, ")", ""]


def export_scene(scene, path):
    """Write a static OpenUSD (.usda) stage for a validated Scene (mm, +Z up)."""
    scene.validate()
    path = Path(path)
    wall_ids = _prim_names(scene.walls)
    sensor_ids = _prim_names(scene.sensors)
    lines = _header(doc="Bean Simulation collision scene (mm, +Z up)")
    lines.extend(['def Xform "World"', "{", '    def Xform "Walls"', "    {"])
    for name, (v, f, pivot) in scene.walls.items():
        lines.extend(_mesh_prim(wall_ids[name], name, v, f, pivot, color=(0.75, 0.84, 0.85), opacity=0.4))
    lines.extend(["    }", '    def Xform "Sensors"', "    {"])
    for name, (center, radius) in scene.sensors.items():
        dv, df = _disk_mesh(radius)
        lines.extend(_mesh_prim(
            sensor_ids[name], name, dv, df, center, color=(0.44, 0.86, 0.67), opacity=0.5,
            extra_attrs=[f"custom double beansim:radius_mm = {radius:.6g}"],
        ))
    lines.extend(["    }", "}", ""])
    path.write_text("\n".join(lines), encoding="utf-8")
    return path


def contact_segments(positions, frame_hits, obstacle_points=None):
    """Convert per-frame opposed() or bridges() maps into 3D (p0_mm, p1_mm, load_N) segment lists."""
    pos = np.asarray(positions, dtype=float)
    if pos.ndim != 3 or pos.shape[2] != 3 or len(frame_hits) != len(pos):
        raise ValueError("expected (frames, beans, 3) positions matching frame_hits length")
    obs_pts = {k: np.asarray(v, dtype=float) for k, v in (obstacle_points or {}).items()}
    result = []
    for t, hits in enumerate(frame_hits):
        segs = []
        for (key, obs), load in hits.items():
            chain = key if isinstance(key, tuple) else (key,)
            val = float(load)
            for a, b in zip(chain, chain[1:]):
                segs.append((pos[t, int(a)], pos[t, int(b)], val))
            if obs in obs_pts:
                segs.append((pos[t, int(chain[-1])], obs_pts[obs], val))
            elif len(chain) == 1:
                c = pos[t, int(chain[0])]
                segs.append((c - np.array([0.0, 0.0, 2.5]), c + np.array([0.0, 0.0, 2.5]), val))
        result.append(segs)
    return result


def _contact_curves_prim(contact_frames, frame_indices, fallback_extent):
    """Author a UsdGeomBasisCurves prim for time-sampled pinch and multi-bean arch overlays."""
    all_pts = [pt for ms in frame_indices for p0, p1, _ in contact_frames[ms] for pt in (p0, p1)]
    extent = _extent(all_pts) if all_pts else fallback_extent
    max_load = max((float(load) for ms in frame_indices for _, _, load in contact_frames[ms]), default=1.0)
    max_load = max(max_load, 1e-12)
    lines = [
        '    def Xform "Contacts"',
        "    {",
        '        def BasisCurves "ForceChains"',
        "        {",
        f"            float3[] extent = {extent}",
        '            uniform token type = "linear"',
        '            uniform token wrap = "nonperiodic"',
        "            float[] widths = [0.8] (",
        '                interpolation = "constant"',
        "            )",
        "            int[] curveVertexCounts.timeSamples = {",
    ]
    for ms in frame_indices:
        n = len(contact_frames[ms])
        lines.append(f"                {ms}: [{', '.join(['2'] * n)}],")
    lines.extend(["            }", "            point3f[] points.timeSamples = {"])
    for ms in frame_indices:
        pts = [pt for p0, p1, _ in contact_frames[ms] for pt in (p0, p1)]
        lines.append(f"                {ms}: {_vec3_array(pts, 4) if pts else '[]'},")
    lines.extend([
        "            }",
        "            color3f[] primvars:displayColor (",
        '                interpolation = "uniform"',
        "            )",
        "            color3f[] primvars:displayColor.timeSamples = {",
    ])
    for ms in frame_indices:
        cols = []
        for _, _, load in contact_frames[ms]:
            u = min(1.0, max(0.0, float(load) / max_load))
            cols.append((1.0, 0.72 * (1.0 - u) + 0.12 * u, 0.10))
        lines.append(f"                {ms}: {_vec3_array(cols, 3) if cols else '[]'},")
    lines.extend([
        "            }",
        "            custom double[] beansim:load_N.timeSamples = {",
    ])
    for ms in frame_indices:
        vals = ", ".join(f"{float(load):.6g}" for _, _, load in contact_frames[ms])
        lines.append(f"                {ms}: [{vals}],")
    lines.extend(["            }", "        }", "    }"])
    return lines


def export_run(folder, out=None, *, stride=1, bean_shape="grooved", contact_frames=None):
    """Write an animated OpenUSD (.usda) replay stage from a hash-verified run folder."""
    if type(stride) is not int or stride < 1:
        raise ValueError("stride must be a positive integer")
    folder = Path(folder)
    report, scene, positions, rotations = load_run(folder)
    params = report["parameters"]
    n_frames, n_beans, _ = positions.shape
    if contact_frames is not None and len(contact_frames) != n_frames:
        raise ValueError("contact_frames must match trace frame count")
    frame_indices = sorted({*range(0, n_frames, stride), n_frames - 1})

    wall_ids = _prim_names(scene.walls)
    sensor_ids = _prim_names(scene.sensors)
    bean_v, bean_f, _ = pour_mesh(bean_shape, scale=1.0, segments=16)

    # Identify beans that crossed any sensor for visual feedback in Omniverse viewers.
    exited = set()
    for sensor_report in report["sensors"].values():
        exited.update(sensor_report["arrival_ids"])
    colors = np.array([(0.44, 0.86, 0.67) if i in exited else (0.85, 0.56, 0.35) for i in range(n_beans)])

    if report.get("lot"):
        scales = np.array([
            (b["length_mm"] / NOMINAL.length_mm,
             b["width_mm"] / NOMINAL.width_mm,
             b["thickness_mm"] / NOMINAL.thickness_mm)
            for b in report["lot"]["beans"]
        ])
        masses = [float(b["mass_g"]) for b in report["lot"]["beans"]]
    else:
        scales = np.ones((n_beans, 3))
        masses = [float(NOMINAL.mass_g)] * n_beans

    lines = _header(
        doc=f"Bean Simulation replay ({report['backend']} {report['solver_version']}, mm, +Z up)",
        end_time=frame_indices[-1],
    )
    lines.extend([
        'def Xform "World"',
        "{",
        f'    custom string beansim:backend = {json.dumps(report["backend"])}',
        f'    custom string beansim:solver_version = {json.dumps(report["solver_version"])}',
        f'    custom bool beansim:settling_suspect = {"true" if report["settling_suspect"] else "false"}',
        '    def Xform "Walls"',
        "    {",
    ])
    for name, (v, f, pivot) in scene.walls.items():
        drive = params["motion"].get(name)
        motion_lines, xform_order = _wall_motion_lines(
            pivot, drive, frame_indices, params["settle_ms"], params["drive_ms"]
        )
        lines.extend(_mesh_prim(
            wall_ids[name], name, v, f, pivot,
            color=(0.88, 0.94, 0.96) if drive else (0.75, 0.84, 0.85),
            opacity=0.65 if drive else 0.35,
            motion_lines=motion_lines,
            xform_order=xform_order,
        ))
    lines.extend(["    }", '    def Xform "Sensors"', "    {"])
    for name, (center, radius) in scene.sensors.items():
        dv, df = _disk_mesh(radius)
        sr = report["sensors"][name]
        lines.extend(_mesh_prim(
            sensor_ids[name], name, dv, df, center, color=(0.44, 0.86, 0.67), opacity=0.45,
            extra_attrs=[
                f"custom double beansim:radius_mm = {radius:.6g}",
                f"custom int beansim:exited = {int(sr['exited'])}",
                f"custom int beansim:retained = {int(sr['retained'])}",
                f"custom double beansim:delivered_g = {float(sr['delivered_g']):.6g}",
            ],
        ))
    lines.extend([
        "    }",
        '    def Scope "Prototypes"',
        "    {",
    ])
    lines.extend(_mesh_prim(
        "Bean", bean_shape, bean_v, bean_f, np.zeros(3), color=(0.76, 0.50, 0.32), opacity=1.0,
    ))
    lines.extend([
        "    }",
        '    def PointInstancer "Beans"',
        "    {",
        f"        custom int[] beansim:exited = [{', '.join('1' if i in exited else '0' for i in range(n_beans))}]",
        f"        custom double[] beansim:mass_g = [{', '.join(f'{m:.6g}' for m in masses)}]",
        f"        float3[] extent = {_extent(positions[frame_indices])}",
        f"        int64[] ids = [{', '.join(str(i) for i in range(n_beans))}]",
        f"        int[] protoIndices = [{', '.join(['0'] * n_beans)}]",
        "        rel prototypes = [</World/Prototypes/Bean>]",
        f"        color3f[] primvars:displayColor = {_vec3_array(colors, 3)} (",
        '            interpolation = "vertex"',
        "        )",
        f"        float3[] scales = {_vec3_array(scales, 4)}",
    ])
    if rotations is not None:
        lines.append("        quath[] orientations.timeSamples = {")
        for ms in frame_indices:
            lines.append(f"            {ms}: {_quat_array(rotations[ms], 4)},")
        lines.append("        }")
    else:
        ident = ", ".join(["(1, 0, 0, 0)"] * n_beans)
        lines.append(f"        quath[] orientations = [{ident}]")
    lines.append("        point3f[] positions.timeSamples = {")
    for ms in frame_indices:
        lines.append(f"            {ms}: {_vec3_array(positions[ms], 4)},")
    lines.extend(["        }", "    }"])
    if contact_frames is not None:
        lines.extend(_contact_curves_prim(contact_frames, frame_indices, _extent(positions[frame_indices])))
    lines.extend(["}", ""])

    path = Path(out) if out is not None else folder / "replay.usda"
    path.write_text("\n".join(lines), encoding="utf-8")
    return path
