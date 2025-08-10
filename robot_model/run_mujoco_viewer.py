#!/usr/bin/env python3
"""
Run MuJoCo viewer for the JaQ robot model using mjpython compatibility.
"""

import mujoco
import mujoco.viewer
import time
import sys
from pathlib import Path

def main():
    """Load and run MuJoCo simulation with viewer."""
    
    # Check if scene.xml exists
    scene_path = Path("scene.xml")
    if not scene_path.exists():
        print("Error: scene.xml not found in current directory!")
        print("Make sure you're running this from the robot_model directory.")
        return 1
    
    try:
        print("Loading MuJoCo model from scene.xml...")
        
        # Load the MuJoCo model
        model = mujoco.MjModel.from_xml_path("scene.xml")
        data = mujoco.MjData(model)
        
        print(f"Model loaded successfully!")
        print(f"- Bodies: {model.nbody}")
        print(f"- Joints: {model.njnt}")
        print(f"- Actuators: {model.nu}")
        print(f"- Degrees of freedom: {model.nv}")
        
        print("\nLaunching MuJoCo viewer...")
        print("Controls:")
        print("- Left mouse: rotate view")
        print("- Right mouse: zoom")
        print("- Middle mouse: pan")
        print("- Space: pause/resume simulation")
        print("- Esc: exit viewer")
        
        # Launch the passive viewer
        with mujoco.viewer.launch_passive(model, data) as viewer:
            # Run simulation
            start_time = time.time()
            step = 0
            
            while viewer.is_running():
                step_start = time.time()
                
                # Step the simulation
                mujoco.mj_step(model, data)
                step += 1
                
                # Sync with real time (approximately)
                time_until_next_step = model.opt.timestep - (time.time() - step_start)
                if time_until_next_step > 0:
                    time.sleep(time_until_next_step)
                
                # Update viewer every few steps
                if step % 10 == 0:
                    viewer.sync()
                
                # Print some stats every few seconds
                if step % 1000 == 0:
                    elapsed = time.time() - start_time
                    sim_time = step * model.opt.timestep
                    print(f"Step: {step}, Sim time: {sim_time:.2f}s, Real time: {elapsed:.2f}s, "
                          f"Speed: {sim_time/elapsed:.1f}x real-time")
        
        print("Viewer closed.")
        return 0
        
    except Exception as e:
        print(f"Error running MuJoCo simulation: {e}")
        return 1

if __name__ == "__main__":
    sys.exit(main())