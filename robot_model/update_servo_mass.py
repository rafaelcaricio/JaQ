#!/usr/bin/env python3
"""
Script to update servo mass in robot URDF/XML file.
Sets the mass of e19_sts3215 servo parts to 56g (0.056 kg).
"""

import xml.etree.ElementTree as ET
import argparse
import os

def update_servo_mass(xml_file_path, servo_mass_kg=0.056):
    """
    Update the mass attribute of e19_sts3215 servo geom elements.
    
    Args:
        xml_file_path (str): Path to the robot XML/URDF file
        servo_mass_kg (float): Mass in kilograms (default: 0.056 kg = 56g)
    """
    # Parse the XML file
    tree = ET.parse(xml_file_path)
    root = tree.getroot()
    
    # Counter for updated elements
    updated_count = 0
    
    # Find all geom elements with e19_sts3215 mesh
    for geom in root.findall(".//geom[@mesh='e19_sts3215']"):
        # Add or update the mass attribute
        geom.set('mass', str(servo_mass_kg))
        updated_count += 1
        
        # Print info about the updated element
        pos = geom.get('pos', 'N/A')
        geom_type = geom.get('type', 'N/A')
        class_attr = geom.get('class', 'N/A')
        print(f"Updated {geom_type} geom (class: {class_attr}) at pos: {pos}")
    
    # Save the updated XML
    # Preserve XML declaration and formatting
    tree.write(xml_file_path, encoding='utf-8', xml_declaration=True)
    
    print(f"\nUpdated {updated_count} servo geom elements with mass = {servo_mass_kg} kg")
    print(f"Saved changes to: {xml_file_path}")

def main():
    parser = argparse.ArgumentParser(description="Update servo mass in robot URDF/XML file")
    parser.add_argument("xml_file", nargs='?', default="robot.xml", 
                       help="Path to robot XML/URDF file (default: robot.xml)")
    parser.add_argument("--mass", type=float, default=0.056,
                       help="Servo mass in kg (default: 0.056 kg = 56g)")
    
    args = parser.parse_args()
    
    # Check if file exists
    if not os.path.exists(args.xml_file):
        print(f"Error: File '{args.xml_file}' not found!")
        return 1
    
    # Create backup
    backup_file = args.xml_file + ".backup"
    if not os.path.exists(backup_file):
        import shutil
        shutil.copy2(args.xml_file, backup_file)
        print(f"Created backup: {backup_file}")
    
    # Update the servo mass
    try:
        update_servo_mass(args.xml_file, args.mass)
        print("\nServo mass update completed successfully!")
    except Exception as e:
        print(f"Error updating servo mass: {e}")
        return 1
    
    return 0

if __name__ == "__main__":
    exit(main())