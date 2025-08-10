#!/usr/bin/env python3
"""
Simple script to decimate the main_body.stl file using pymeshlab.
"""

import pymeshlab
from pathlib import Path

def decimate_main_body():
    """Decimate main_body.stl to under 200k faces."""
    
    stl_file = Path("assets/main_body.stl")
    backup_file = Path("assets/main_body_backup.stl")
    
    if not stl_file.exists():
        print("main_body.stl not found in assets directory!")
        return False
    
    # Create backup
    if not backup_file.exists():
        print(f"Creating backup: {backup_file.name}")
        stl_file.rename(backup_file)
    else:
        print("Backup already exists, using existing backup")
    
    try:
        # Load mesh
        print("Loading mesh...")
        ms = pymeshlab.MeshSet()
        ms.load_new_mesh(str(backup_file))
        
        # Get current face count
        original_faces = ms.current_mesh().face_number()
        print(f"Original faces: {original_faces:,}")
        
        if original_faces <= 200000:
            print("Mesh already within limit, no decimation needed")
            backup_file.rename(stl_file)
            return True
        
        # Calculate target faces (aim for 150k to be safe)
        target_faces = 150000
        target_percentage = target_faces / original_faces
        
        print(f"Decimating to {target_faces:,} faces ({target_percentage:.1%} of original)...")
        
        # Apply quadric edge collapse decimation
        ms.meshing_decimation_quadric_edge_collapse(targetfacenum=target_faces)
        
        # Get new face count
        new_faces = ms.current_mesh().face_number()
        reduction = ((original_faces - new_faces) / original_faces) * 100
        
        print(f"Decimated to {new_faces:,} faces ({reduction:.1f}% reduction)")
        
        # Save decimated mesh
        ms.save_current_mesh(str(stl_file))
        
        print(f"Successfully saved decimated mesh to {stl_file.name}")
        return True
        
    except Exception as e:
        print(f"Error during decimation: {e}")
        # Restore original if decimation failed
        if stl_file.exists():
            stl_file.unlink()
        if backup_file.exists():
            backup_file.rename(stl_file)
        return False

if __name__ == "__main__":
    print("Decimating main_body.stl for MuJoCo compatibility...")
    success = decimate_main_body()
    
    if success:
        print("\nDecimation complete! You can now try running onshape-to-robot-mujoco again.")
    else:
        print("\nDecimation failed. The original file has been restored.")