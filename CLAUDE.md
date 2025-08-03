# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

JaQ (Just another Quadruped) is a robotic quadruped dog project with both CAD files and a C++ desktop application for control. The project includes 3D printable parts and a cross-platform GUI application built with FLTK.

## Build System

This project uses CMake for building the desktop application:

- **Build directory**: `DesktopApp/`
- **Primary build command**: `cmake . && make` (from DesktopApp directory)
- **Cross-platform support**: macOS, Linux, Windows
- **GUI Framework**: FLTK (Fast Light Toolkit)

### Platform-specific requirements:
- **macOS**: Requires FLTK installation, uses x86_64 architecture
- **Linux**: Requires FLTK installation
- **Windows**: Uses static FLTK linking, requires Windows-specific libraries

## Architecture

### Core Components:
- **JQBot**: Main robot controller class managing 4 legs and 12 servos
- **JQLeg**: Individual leg control (4 instances per robot)
- **JQServo**: Individual servo motor control (12 servos total - 3 per leg)
- **JQServoController**: High-level servo coordination
- **SCServo**: Low-level servo communication protocol
- **JaqUI**: FLTK-based GUI interface (generated from .fl files)

### File Structure:
- `CADFiles/`: 3D printable STL files and FreeCAD source files
- `DesktopApp/`: C++ application source code
- `html/`: Project images and documentation assets

### Key Files:
- `DesktopApp/CMakeLists.txt`: Build configuration
- `DesktopApp/JaqUI.fl`: FLTK GUI layout file (generates .h/.cpp)
- Platform-specific serial communication files (darwin/linux/win32)

## Development Notes

- The GUI uses FLTK's Fluid tool to generate UI code from .fl files
- Serial communication is platform-specific with separate implementations
- The robot uses 12 servos arranged as 3 servos per leg (shoulder, knee, ankle)
- CMake automatically handles platform detection and library linking