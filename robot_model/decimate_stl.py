#!/usr/bin/env python3
"""
Script to check STL face counts and decimate meshes with >200k faces for MuJoCo compatibility.
"""

import os
import struct
import subprocess
import tempfile
from pathlib import Path

def get_stl_face_count(stl_path):
    """Get the number of faces (triangles) in a binary STL file."""
    try:
        with open(stl_path, 'rb') as f:
            # Skip 80-byte header
            f.read(80)
            # Read 4-byte face count (little endian unsigned int)
            face_count_bytes = f.read(4)
            if len(face_count_bytes) != 4:
                return None
            face_count = struct.unpack('<I', face_count_bytes)[0]
            return face_count
    except Exception as e:
        print(f"Error reading {stl_path}: {e}")
        return None

def decimate_with_meshlab(input_path, output_path, target_faces):
    """Decimate STL using MeshLab's meshlabserver command."""
    
    # Create MeshLab script for decimation
    script_content = f"""<?xml version="1.0" encoding="UTF-8"?>
<FilterScript>
    <filter name="Simplification: Quadric Edge Collapse Decimation">
        <Param name="TargetFaceNum" value="{target_faces}" description="Target number of faces" type="RichInt"/>
        <Param name="TargetPerc" value="0" description="Percentage reduction (0..1)" type="RichFloat"/>
        <Param name="QualityThr" value="0.3" description="Quality threshold" type="RichFloat"/>
        <Param name="PreserveBoundary" value="false" description="Preserve Boundary of the mesh" type="RichBool"/>
        <Param name="BoundaryWeight" value="1" description="Boundary Preserving Weight" type="RichFloat"/>
        <Param name="PreserveNormal" value="false" description="Preserve Normal" type="RichBool"/>
        <Param name="PreserveTopology" value="false" description="Preserve Topology" type="RichBool"/>
        <Param name="OptimalPlacement" value="true" description="Optimal position of simplified vertices" type="RichBool"/>
        <Param name="PlanarQuadric" value="false" description="Planar Simplification" type="RichBool"/>
        <Param name="QualityWeight" value="false" description="Weighted Simplification" type="RichBool"/>
        <Param name="AutoClean" value="true" description="Post-simplification cleaning" type="RichBool"/>
        <Param name="Selected" value="false" description="Simplify only selected faces" type="RichBool"/>
    </filter>
</FilterScript>"""
    
    # Write script to temporary file
    with tempfile.NamedTemporaryFile(mode='w', suffix='.mlx', delete=False) as script_file:
        script_file.write(script_content)
        script_path = script_file.name
    
    try:
        # Run MeshLab decimation
        cmd = [
            '/Applications/MeshLab2025.07.app/Contents/MacOS/meshlabserver',
            '-i', str(input_path),
            '-o', str(output_path),
            '-s', script_path
        ]
        
        result = subprocess.run(cmd, capture_output=True, text=True)
        
        if result.returncode == 0:
            print(f"Successfully decimated {input_path.name}")
            return True
        else:
            print(f"Error decimating {input_path.name}: {result.stderr}")
            return False
            
    except Exception as e:
        print(f"Failed to run MeshLab: {e}")
        return False
    finally:
        # Clean up script file
        os.unlink(script_path)

def process_assets_folder(assets_dir, max_faces=190000):
    """Process all STL files in assets folder, decimating those with >200k faces."""
    
    assets_path = Path(assets_dir)
    if not assets_path.exists():
        print(f"Assets directory {assets_dir} not found!")
        return
    
    stl_files = list(assets_path.glob("*.stl"))
    if not stl_files:
        print("No STL files found in assets directory!")
        return
    
    print(f"Checking {len(stl_files)} STL files...")
    print("-" * 60)
    
    files_to_process = []
    
    # Check face counts
    for stl_file in stl_files:
        face_count = get_stl_face_count(stl_file)
        if face_count is None:
            print(f"{stl_file.name:<30} - ERROR reading file")
            continue
            
        print(f"{stl_file.name:<30} - {face_count:>8,} faces", end="")
        
        if face_count > 200000:
            print(" - NEEDS DECIMATION")
            files_to_process.append((stl_file, face_count))
        else:
            print(" - OK")
    
    print("-" * 60)
    
    if not files_to_process:
        print("All STL files are within MuJoCo's 200k face limit!")
        return
    
    print(f"Processing {len(files_to_process)} files that exceed 200k faces...")
    
    # Process oversized files
    for stl_file, current_faces in files_to_process:
        backup_file = stl_file.with_suffix('.stl.backup')
        
        # Create backup
        print(f"\nProcessing {stl_file.name} ({current_faces:,} faces)")
        print(f"Creating backup: {backup_file.name}")
        stl_file.rename(backup_file)
        
        # Decimate mesh
        target_faces = min(max_faces, int(current_faces * 0.7))  # Target 70% reduction or max_faces
        print(f"Decimating to {target_faces:,} faces...")
        
        success = decimate_with_meshlab(backup_file, stl_file, target_faces)
        
        if success:
            # Verify the decimation worked
            new_count = get_stl_face_count(stl_file)
            if new_count:
                reduction = ((current_faces - new_count) / current_faces) * 100
                print(f"Success! Reduced from {current_faces:,} to {new_count:,} faces ({reduction:.1f}% reduction)")
            else:
                print("Decimation completed but couldn't verify face count")
        else:
            # Restore backup if decimation failed
            print("Decimation failed, restoring backup...")
            stl_file.unlink(missing_ok=True)
            backup_file.rename(stl_file)

if __name__ == "__main__":
    assets_dir = "assets"
    process_assets_folder(assets_dir)
    print("\nDecimation complete! You can now try running onshape-to-robot-mujoco again.")