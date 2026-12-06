#!/usr/bin/env python3
"""Reproducible team map generator wrapper around generate_world.py.

Generates an identical indoor world SDF across all collaborator laptops and Colab
workers from a single integer seed, while resolving local repository mesh paths
(models/props/* and models/target/*) for the current machine.

Usage:
    # Generate the default Speed Test 2 map (seed=602) into world.sdf:
    python3 generate_map.py

    # Generate any custom seed into world.sdf:
    python3 generate_map.py --seed 89

    # Restore the original Speed Test 1 map (seed=7):
    python3 generate_map.py --seed 7

    # Write to a custom path without touching world.sdf:
    python3 generate_map.py --seed 602 --output world_test2.sdf
"""
import argparse
from dataclasses import asdict
import math
from pathlib import Path
import re
import sys

import generate_world as gw

ROOT = Path(__file__).resolve().parent
DEFAULT_SEED = 602


def render_ascii_floorplan(rooms, types, walls, doors, spawns, width: int = 79, height: int = 29) -> str:
    """Render a compact readable ASCII floorplan showing rooms, doors, and spawns."""
    xmin = min(r.x for r in rooms)
    xmax = max(r.x + r.w for r in rooms)
    ymin = min(r.y for r in rooms)
    ymax = max(r.y + r.h for r in rooms)
    grid = [[" "] * width for _ in range(height)]

    def to_rc(x: float, y: float) -> tuple[int, int]:
        c = int(round((x - xmin) / max(1e-6, xmax - xmin) * (width - 1)))
        r = int(round((ymax - y) / max(1e-6, ymax - ymin) * (height - 1)))
        return max(0, min(height - 1, r)), max(0, min(width - 1, c))

    for w in walls:
        for (cx, cy, cz), (sx, sy, _) in gw.wall_boxes(w, doors):
            if cz > gw.DOOR_HEIGHT:
                continue
            if sx >= sy:
                r, c0 = to_rc(cx - sx / 2.0, cy)
                _, c1 = to_rc(cx + sx / 2.0, cy)
                for c in range(min(c0, c1), max(c0, c1) + 1):
                    grid[r][c] = "-" if grid[r][c] == " " else "+"
            else:
                r0, c = to_rc(cx, cy + sy / 2.0)
                r1, _ = to_rc(cx, cy - sy / 2.0)
                for r in range(min(r0, r1), max(r0, r1) + 1):
                    grid[r][c] = "|" if grid[r][c] == " " else "+"

    for di, d in enumerate(doors):
        r, c = to_rc(d.coord, d.centre) if d.axis == "x" else to_rc(d.centre, d.coord)
        lbl = f"d{di}"
        for k, ch in enumerate(lbl):
            if 0 <= c + k < width:
                grid[r][c + k] = ch

    for ri, rm in enumerate(rooms):
        r, c = to_rc(rm.x + rm.w / 2.0, rm.y + rm.h / 2.0)
        lbl = f"R{ri}({types[ri][:3]})"
        c_start = max(1, min(width - len(lbl) - 1, c - len(lbl) // 2))
        for k, ch in enumerate(lbl):
            if grid[r][c_start + k] == " ":
                grid[r][c_start + k] = ch

    for si, sp in enumerate(spawns):
        r, c = to_rc(sp.x, sp.y)
        grid[r][c] = str(si + 1)

    return "\n".join("".join(row) for row in grid)


def read_sdf_seed(sdf_path: Path) -> int | None:
    """Return the integer seed recorded in the header comment of a generated SDF, or None."""
    if not sdf_path.is_file():
        return None
    try:
        with open(sdf_path, "r", encoding="utf-8") as f:
            for _ in range(5):
                line = f.readline()
                if not line:
                    break
                m = re.search(r"generate_world\.py\b.*?:\s*seed=(-?\d+)", line)
                if m:
                    return int(m.group(1))
    except OSError:
        return None
    return None


def generate_world_file(
    seed: int = DEFAULT_SEED,
    output_path: Path | None = None,
    colour_rooms: bool = False,
    quiet: bool = False,
) -> dict:
    """Deterministically generate the world SDF for `seed` and return parsed layout metadata."""
    out = Path(output_path).resolve() if output_path else (ROOT / "world.sdf")
    s = gw.Settings()
    rooms, types, walls, doors, furniture, targets, spawns, decor, notes = gw.generate(
        seed, s, colour_rooms=colour_rooms
    )
    door_count = gw.validate(rooms, types, doors)
    tree = gw.build_sdf(rooms, types, walls, doors, furniture, targets, spawns, decor, s, "generated_world")
    settings_text = " ".join(f"{k}={v}" for k, v in asdict(s).items())

    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        f.write("<?xml version='1.0' encoding='UTF-8'?>\n")
        f.write(f"<!-- generate_world.py v{gw.GENERATOR_VERSION}: seed={seed} {settings_text} -->\n")
        tree.write(f, encoding="unicode")
        f.write("\n")

    if not quiet:
        print(f"=== Generated Map (seed={seed}, generator v{gw.GENERATOR_VERSION}) ===")
        print(f"Output : {out}")
        print(f"Counts : {len(rooms)} rooms, {len(doors)} doors, {len(walls)} walls, "
              f"{sum(len(it) for it in furniture)} furniture/props, {len(targets)} targets")
        print("\nRooms:")
        for i, (rm, kind) in enumerate(zip(rooms, types)):
            print(
                f"  R{i:2d} ({kind:<11}): x=[{rm.x:5.1f}, {rm.x + rm.w:5.1f}] "
                f"y=[{rm.y:5.1f}, {rm.y + rm.h:5.1f}] ({rm.w:4.1f}x{rm.h:4.1f}m = {rm.w * rm.h:4.1f} m^2) "
                f"| {door_count[i]} door(s), {len(furniture[i])} items"
            )
        print("\nDoors:")
        for di, d in enumerate(doors):
            if d.axis == "x":
                print(
                    f"  d{di:2d}: R{d.a}<->R{d.b} (vertical   x={d.coord:6.2f}, "
                    f"y_center={d.centre:6.2f}, span y=[{d.centre - gw.DOOR_WIDTH / 2:6.2f}, {d.centre + gw.DOOR_WIDTH / 2:6.2f}])"
                )
            else:
                print(
                    f"  d{di:2d}: R{d.a}<->R{d.b} (horizontal y={d.coord:6.2f}, "
                    f"x_center={d.centre:6.2f}, span x=[{d.centre - gw.DOOR_WIDTH / 2:6.2f}, {d.centre + gw.DOOR_WIDTH / 2:6.2f}])"
                )
        print("\nDrone Spawns (world / SLAM map frame):")
        for k, sp in enumerate(spawns):
            print(
                f"  drone{k + 1} (drone_spawn_{k}): room=R{sp.room} ({types[sp.room]}) | "
                f"x={sp.x:6.2f}, y={sp.y:6.2f}, z={gw.SPAWN_HEIGHT:.2f}, "
                f"yaw={sp.yaw:.4f} rad ({math.degrees(sp.yaw):5.1f} deg)"
            )
        slam_args = " ".join(
            f"drone{k + 1}_spawn:={sp.x:.4f},{sp.y:.4f},0.0,{sp.yaw:.4f}"
            for k, sp in enumerate(spawns)
        )
        print(f"\nSLAM launch spawn args:\n  {slam_args}")
        for note in notes:
            print(f"Note: {note}")
        print("\nASCII Floorplan (1,2,3 = drone spawns, d0..dN = doors):")
        print(render_ascii_floorplan(rooms, types, walls, doors, spawns))

    return {
        "seed": seed,
        "output": out,
        "rooms": rooms,
        "types": types,
        "walls": walls,
        "doors": doors,
        "furniture": furniture,
        "targets": targets,
        "spawns": spawns,
        "notes": notes,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument(
        "--seed",
        type=int,
        default=DEFAULT_SEED,
        help=f"Integer seed for deterministic world generation (default: {DEFAULT_SEED})",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=ROOT / "world.sdf",
        help="Destination SDF path (default: ./world.sdf, loaded automatically by start.py)",
    )
    parser.add_argument(
        "--colour-rooms",
        action="store_true",
        help="Tint room floors by room type for visual inspection in Gazebo",
    )
    parser.add_argument(
        "--quiet",
        action="store_true",
        help="Suppress console summary and ASCII floorplan",
    )
    args = parser.parse_args(argv)
    generate_world_file(
        seed=args.seed,
        output_path=args.output,
        colour_rooms=args.colour_rooms,
        quiet=args.quiet,
    )


if __name__ == "__main__":
    sys.exit(main())
