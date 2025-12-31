#!/usr/bin/env python3
"""
Script to check and decimate STL meshes for MuJoCo compatibility.
MuJoCo has a limit of 200,000 faces per mesh.

Usage:
    python decimate_simple.py           # Check all STL files and decimate if needed
    python decimate_simple.py --check   # Only check, don't modify
    python decimate_simple.py --file assets/main_body.stl  # Decimate specific file
"""

import argparse
import shutil
from pathlib import Path

try:
    import pymeshlab
except ImportError:
    print("Error: pymeshlab is required. Install with: pip install pymeshlab")
    exit(1)

MUJOCO_FACE_LIMIT = 200000
TARGET_FACES = 150000  # Safe margin under the limit


def get_face_count(stl_path: Path) -> int:
    """Get the number of faces in an STL file."""
    ms = pymeshlab.MeshSet()
    ms.load_new_mesh(str(stl_path))
    return ms.current_mesh().face_number()


def decimate_mesh(stl_path: Path, target_faces: int = TARGET_FACES) -> bool:
    """Decimate a mesh to target face count. Creates backup automatically."""

    backup_path = stl_path.with_name(stl_path.stem + "_original" + stl_path.suffix)

    # Create backup if it doesn't exist
    if not backup_path.exists():
        print(f"  Creating backup: {backup_path.name}")
        shutil.copy2(stl_path, backup_path)

    try:
        ms = pymeshlab.MeshSet()
        ms.load_new_mesh(str(stl_path))

        original_faces = ms.current_mesh().face_number()

        if original_faces <= MUJOCO_FACE_LIMIT:
            print(f"  Already within limit ({original_faces:,} faces)")
            return True

        print(f"  Original: {original_faces:,} faces")
        print(f"  Decimating to {target_faces:,} faces...")

        ms.meshing_decimation_quadric_edge_collapse(targetfacenum=target_faces)

        new_faces = ms.current_mesh().face_number()
        reduction = ((original_faces - new_faces) / original_faces) * 100

        ms.save_current_mesh(str(stl_path))

        print(f"  Result: {new_faces:,} faces ({reduction:.1f}% reduction)")
        return True

    except Exception as e:
        print(f"  Error: {e}")
        # Restore from backup on failure
        if backup_path.exists():
            shutil.copy2(backup_path, stl_path)
            print("  Restored from backup")
        return False


def check_all_meshes(assets_dir: Path, fix: bool = True) -> dict:
    """Check all STL files and optionally fix those exceeding the limit."""

    results = {"ok": [], "exceeds": [], "fixed": [], "failed": []}

    stl_files = sorted(assets_dir.glob("*.stl"))
    stl_files = [f for f in stl_files if "_original" not in f.name and "_backup" not in f.name]

    if not stl_files:
        print(f"No STL files found in {assets_dir}")
        return results

    print(f"Checking {len(stl_files)} STL files in {assets_dir}/\n")
    print(f"{'File':<40} {'Faces':>12} {'Status':<15}")
    print("-" * 70)

    for stl_file in stl_files:
        faces = get_face_count(stl_file)

        if faces <= MUJOCO_FACE_LIMIT:
            status = "OK"
            results["ok"].append(stl_file.name)
        else:
            status = "EXCEEDS LIMIT!"
            results["exceeds"].append(stl_file.name)

        print(f"{stl_file.name:<40} {faces:>12,} {status:<15}")

    print("-" * 70)
    print(f"Total: {len(results['ok'])} OK, {len(results['exceeds'])} exceeding limit")

    # Fix files that exceed the limit
    if fix and results["exceeds"]:
        print(f"\nDecimating {len(results['exceeds'])} file(s)...\n")

        for filename in results["exceeds"]:
            stl_path = assets_dir / filename
            print(f"Processing {filename}:")

            if decimate_mesh(stl_path):
                results["fixed"].append(filename)
            else:
                results["failed"].append(filename)
            print()

        if results["fixed"]:
            print(f"Successfully decimated: {', '.join(results['fixed'])}")
        if results["failed"]:
            print(f"Failed to decimate: {', '.join(results['failed'])}")

    return results


def main():
    parser = argparse.ArgumentParser(
        description="Check and decimate STL meshes for MuJoCo (max 200k faces)"
    )
    parser.add_argument(
        "--check", action="store_true",
        help="Only check files, don't modify"
    )
    parser.add_argument(
        "--file", type=Path,
        help="Decimate a specific file"
    )
    parser.add_argument(
        "--target", type=int, default=TARGET_FACES,
        help=f"Target face count (default: {TARGET_FACES})"
    )

    args = parser.parse_args()

    if args.file:
        if not args.file.exists():
            print(f"Error: File not found: {args.file}")
            return 1

        print(f"Decimating {args.file.name}:")
        success = decimate_mesh(args.file, args.target)
        return 0 if success else 1

    assets_dir = Path("assets")
    if not assets_dir.exists():
        print("Error: assets/ directory not found. Run from robot_model/ directory.")
        return 1

    results = check_all_meshes(assets_dir, fix=not args.check)

    if args.check and results["exceeds"]:
        print(f"\nTo fix, run: python {Path(__file__).name}")
        return 1

    return 0 if not results.get("failed") else 1


if __name__ == "__main__":
    exit(main())