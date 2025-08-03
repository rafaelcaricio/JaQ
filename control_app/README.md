# JaQ Robot Control App

A modern desktop application for controlling the JaQ quadruped robot, built with Tauri, React, TypeScript, and Rust. This application provides real-time control of 12 Feetech SCS servos through a professional user interface.

## 🚀 Features

- **Modern Tech Stack**: Tauri + React + TypeScript + Rust
- **Servo Control**: Real-time control of 12 Feetech SCS servos
- **Serial Communication**: Robust serial port management with error handling
- **Professional UI**: Clean, responsive interface with Tailwind CSS
- **Cross-Platform**: Supports macOS, Linux, and Windows
- **Hot Reload**: Fast development with automatic reloading

## 📋 Development Stages

This project follows a staged development approach:

- ✅ **Stage 1**: Foundation and Core Setup (Current)
- 🔄 **Stage 2**: Serial Communication and Port Management
- 📅 **Stage 3**: Basic Servo Control Interface
- 📅 **Stage 4**: Robot Kinematics and Leg Control
- 📅 **Stage 5**: Advanced Graphing and Data Analysis
- 📅 **Stage 6**: Advanced Robot Control Features
- 📅 **Stage 7**: Performance Optimization and Polish

## 🛠️ Prerequisites

### System Requirements

- **Node.js**: Version 18+ (we use v23.3.0)
- **Rust**: Latest stable version
- **Platform**: macOS M1 Pro (primary), Linux, or Windows

### Dependencies

- **Frontend**: React 18, TypeScript, Vite, Tailwind CSS
- **Backend**: Tauri v2, rustypot (servo communication), serialport
- **Hardware**: JaQ quadruped robot with 12 Feetech SCS servos

## 🚦 Getting Started

### 1. Clone and Setup

```bash
# Navigate to the control app directory
cd /Users/rafaelcaricio/development/JaQ_robotdog/control_app

# Install frontend dependencies
npm install

# The Rust dependencies will be handled automatically by Tauri
```

### 2. Development Mode

```bash
# Start development server with hot reload
npm run tauri dev

# This will:
# - Start Vite development server (frontend)
# - Compile and run Rust backend
# - Open the application window
# - Enable hot reload for both frontend and backend changes
```

### 3. Production Build

```bash
# Build for production
npm run tauri build

# This creates:
# - Optimized frontend bundle
# - Compiled Rust binary
# - Platform-specific installers
# - macOS: .app bundle and .dmg installer
```

## 📁 Project Structure

```
control_app/
├── src/                          # React frontend
│   ├── App.tsx                  # Main application component
│   ├── App.css                  # Tailwind CSS imports
│   └── main.tsx                 # React entry point
├── src-tauri/                   # Rust backend
│   ├── src/
│   │   ├── main.rs              # Tauri app entry point
│   │   ├── lib.rs               # Main library with command handlers
│   │   ├── commands/            # Tauri command modules
│   │   │   ├── mod.rs
│   │   │   └── servo_commands.rs # Servo control commands
│   │   └── hardware/            # Hardware abstraction
│   │       ├── mod.rs
│   │       └── servo_controller.rs # Servo communication wrapper
│   ├── Cargo.toml              # Rust dependencies
│   └── tauri.conf.json         # Tauri configuration
├── package.json                 # Node.js dependencies and scripts
├── tailwind.config.js          # Tailwind CSS configuration
├── postcss.config.js           # PostCSS configuration
└── README.md                   # This file
```

## 🔧 Development Workflow

### Available Scripts

```bash
# Development
npm run dev          # Start Vite dev server only
npm run tauri dev    # Start full Tauri development environment

# Building
npm run build        # Build frontend only
npm run tauri build  # Build complete application with installers

# Preview
npm run preview      # Preview production build (frontend only)
```

### Hot Reload

The development environment supports hot reload for both:
- **Frontend**: React components, CSS, and TypeScript changes
- **Backend**: Rust code changes automatically recompile and restart

### Debugging

1. **Frontend**: Use browser dev tools (accessible in development mode)
2. **Backend**: Add `println!` statements or use `cargo run` directly
3. **Tauri Commands**: Monitor the console for command execution logs

## 🔌 Hardware Connection

### Serial Port Configuration

The application communicates with the robot via serial port:

- **Default Port**: `/dev/cu.usbmodem5A680113791` (macOS)
- **Baud Rate**: 1,000,000 (1M)
- **Protocol**: SCServo v1 (via rustypot library)
- **Servos**: 12 Feetech SCS225-C006 servos

### Connection Process

1. Power on the JaQ robot
2. Connect via USB cable
3. Launch the application
4. Navigate to "Connection" tab
5. Select the correct serial port
6. Click "Connect"

## 🏗️ Architecture Details

### Backend (Rust)

**Servo Controller** (`servo_controller.rs`):
- Wraps rustypot library for servo communication
- Handles connection management and error recovery
- Provides high-level servo operations

**Tauri Commands** (`servo_commands.rs`):
- Exposes Rust functions to the frontend
- Manages servo controller state
- Handles async operations

### Frontend (React + TypeScript)

**Main App** (`App.tsx`):
- Navigation system with tabs for different stages
- Connection status management
- Professional UI components

**Styling** (Tailwind CSS):
- Utility-first CSS framework
- Responsive design
- Professional appearance

## 🐛 Troubleshooting

### Common Issues

1. **Compilation Errors**:
   ```bash
   # Clean and rebuild
   cd src-tauri
   cargo clean
   cd ..
   npm run tauri dev
   ```

2. **Serial Port Not Found**:
   - Check USB connection
   - Verify robot is powered on
   - Try different USB ports
   - Check port permissions (Linux)

3. **Build Failures**:
   ```bash
   # Update dependencies
   npm update
   cargo update
   ```

### Development Tips

- Use `cargo check` to quickly verify Rust code
- Monitor the console for Tauri command errors
- Test servo communication with individual commands first
- Keep the development server running for fastest iteration

## 🤝 Contributing

### Code Style

- **Frontend**: Follow React/TypeScript best practices
- **Backend**: Use `cargo fmt` for Rust formatting
- **Commits**: Use descriptive commit messages
- **Never**: Commit secrets or hardcoded paths

### Testing

- Test all servo commands before committing
- Verify both development and production builds work
- Test on target hardware when possible

## 📝 License

This project is part of the JaQ quadruped robot project. See the main repository for license information.

## 🔗 Related Projects

- **JaQ Main Repository**: `../` (CAD files, original C++ app)
- **rustypot Library**: `/Users/rafaelcaricio/development/rustypot`
- **Development Plan**: `DEVELOPMENT_PLAN.md`

## 🆔 Recommended IDE Setup

- [VS Code](https://code.visualstudio.com/) + [Tauri](https://marketplace.visualstudio.com/items?itemName=tauri-apps.tauri-vscode) + [rust-analyzer](https://marketplace.visualstudio.com/items?itemName=rust-lang.rust-analyzer)

---

**Current Status**: Stage 1 Complete ✅  
**Next**: Implementing Stage 2 - Serial Communication and Port Management
