# SPDX-FileCopyrightText: 2026 Stas Alekseev
# SPDX-License-Identifier: MPL-2.0
"""Command line for scene archives and declarative JSON studies."""
import argparse
import json
import shutil
from importlib.metadata import version
from importlib.resources import files
from pathlib import Path
from zipfile import BadZipFile

from .measurements import calibrate
from .replay import read_result, render
from .scene import Scene
from .study import Study, available, compare, run, run_batch
from .usd import export_run, export_scene


def parser():
    root = argparse.ArgumentParser(prog="bean-simulation", description=__doc__)
    commands = root.add_subparsers(dest="command", required=True)
    commands.add_parser("doctor", help="check optional dependencies without running a solver")
    commands.add_parser("calibrate", help="estimate wall parameters from bench CSV").add_argument(
        "csv", type=Path)
    for name in ("inspect", "check"):
        p = commands.add_parser(name)
        p.add_argument("scene", type=Path)
        if name == "check":
            p.add_argument("--strict", action="store_true")
            p.add_argument("--json", action="store_true", help="JSON is the default")
    p = commands.add_parser("run")
    p.add_argument("scene", type=Path)
    p.add_argument("--study", type=Path, help="JSON object of Study parameters")
    p.add_argument("--lot", type=Path, help="resample measured dimensions and mass from CSV")
    p.add_argument("--calibration", type=Path, help="steady sliding and rebound measurements CSV")
    p.add_argument("--backend", choices=("auto", "deme", "cpu", "xpbd"))
    p.add_argument("--seeds", nargs="+", type=int, help="one subdirectory per seed (batched on DEME)")
    p.add_argument("--out", type=Path, required=True)
    p = commands.add_parser("compare")
    p.add_argument("baseline", type=Path)
    p.add_argument("candidate", type=Path)
    commands.add_parser("replay").add_argument("folder", type=Path)
    p = commands.add_parser("usd", help="export a scene archive or run folder to OpenUSD (.usda)")
    p.add_argument("source", type=Path, help="scene .npz file or run folder")
    p.add_argument("--out", type=Path, help="output .usda path")
    p.add_argument("--stride", type=int, default=1, help="frame stride in ms for run exports")
    p.add_argument("--shape", choices=("grooved", "ellipsoid"), default="grooved",
                   help="prototype bean mesh for run exports")
    p = commands.add_parser("skill")
    p.add_argument("action", choices=["install"])
    p.add_argument("directory", type=Path, help="parent directory for bean-simulation/")
    return root


def _cmd_run(args):
    params = json.loads(args.study.read_text()) if args.study else {}
    if not isinstance(params, dict):
        raise ValueError("study must be a JSON object")
    if args.backend:
        params["backend"] = args.backend
    inputs = {"lot": args.lot, "calibration": args.calibration}
    if not args.seeds:
        return run(args.scene, Study(**params), args.out, **inputs)
    return run_batch(args.scene, Study(**params), args.seeds, args.out, **inputs)


def _cmd_scene(args):
    scene = Scene.load(args.scene)
    if args.command == "inspect":
        scene.validate()
        return scene.summary()
    findings = scene.check()
    return {"ok": not any(args.strict or f["severity"] == "error" for f in findings),
            "findings": findings}


def _cmd_usd(args):
    if args.source.is_dir():
        path = export_run(args.source, args.out, stride=args.stride, bean_shape=args.shape)
    else:
        out = args.out or args.source.with_suffix(".usda")
        path = export_scene(Scene.load(args.source), out)
    return {"usd": str(path)}


def _cmd_skill(args):
    path = args.directory / "bean-simulation"
    shutil.copytree(files("bean_simulation.skills") / "bean-simulation", path)
    return {"installed": str(path)}


_HANDLERS = {
    "doctor": lambda _args: {"version": version("bean-simulation"), **available()},
    "calibrate": lambda args: calibrate(args.csv),
    "skill": _cmd_skill,
    "replay": lambda args: {"html": str(render(args.folder))},
    "compare": lambda args: compare(read_result(args.baseline), read_result(args.candidate)),
    "run": _cmd_run,
    "inspect": _cmd_scene,
    "check": _cmd_scene,
    "usd": _cmd_usd,
}


def execute(args):
    return _HANDLERS[args.command](args)


def main():
    args = parser().parse_args()
    try:
        result = execute(args)
        print(json.dumps(result, allow_nan=False))
        return 1 if result.get("ok") is False else 0
    except (OSError, ValueError, TypeError, KeyError, RuntimeError, ImportError,
            BadZipFile, EOFError, OverflowError) as exc:
        print(json.dumps({"ok": False, "error": str(exc)}))
        return 2
