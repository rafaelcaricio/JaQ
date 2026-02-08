// TypeScript interfaces for servo control functionality
// Matches the Rust backend structures

export interface ServoStatus {
  id: number;
  position: number | null;
  torque_enabled: boolean;
  connected: boolean;
}

export interface ConnectionInfo {
  port: string;
  connected: boolean;
  servo_count: number;
}

export interface ServoControlState {
  targetPosition: number;
  currentPosition: number | null;
  isMoving: boolean;
  torqueEnabled: boolean;
  connected: boolean;
  lastUpdate: Date;
}

export interface ServoControlProps {
  servoId: number;
  connectionStatus: "disconnected" | "connecting" | "connected";
  onPositionChange: (servoId: number, position: number) => void;
  onTorqueToggle: (servoId: number, enable: boolean) => void;
  onTestServo: (servoId: number) => void;
}

export interface BulkOperationsProps {
  connectionStatus: "disconnected" | "connecting" | "connected";
  onEnableAll: () => void;
  onDisableAll: () => void;
  onResetAllPositions: () => void;
  onTestAll: () => void;
  onEmergencyStop: () => void;
}

export interface ServoTabProps {
  connectionStatus: "disconnected" | "connecting" | "connected";
}

export type ServoOperation = 
  | { type: 'SET_POSITION'; servoId: number; position: number }
  | { type: 'SET_TORQUE'; servoId: number; enable: boolean }
  | { type: 'TEST_SERVO'; servoId: number }
  | { type: 'UPDATE_POSITION'; servoId: number; position: number }
  | { type: 'UPDATE_STATUS'; servoId: number; status: ServoStatus };

// Constants for servo control
export const SERVO_CONFIG = {
  COUNT: 12,
  MIN_ANGLE: -180,
  MAX_ANGLE: 180,
  DEFAULT_ANGLE: 0,
  POSITION_UPDATE_INTERVAL: 1000, // milliseconds
  IDS: [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12] as const,
} as const;

// Per-joint angle ranges (from C++ JaqUI.fl calibration)
export type JointType = 'hip' | 'knee' | 'ankle';

export const JOINT_RANGES: Record<JointType, { min: number; max: number }> = {
  hip:   { min: -90,  max: 90 },
  knee:  { min: -180, max: 90 },
  ankle: { min: 0,    max: 163 },
} as const;

// Index within a leg's servo array [hip=0, knee=1, ankle=2]
export const JOINT_ORDER: JointType[] = ['hip', 'knee', 'ankle'];

// Servo grouping for robot legs (hardware IDs from C++ JQBot.cpp)
// IDs are interleaved by joint type, not sequential per leg
export const LEG_SERVOS = {
  FRONT_LEFT:  [10, 6, 2],   // hip, knee, ankle
  FRONT_RIGHT: [12, 8, 4],
  BACK_LEFT:   [11, 7, 3],
  BACK_RIGHT:  [9, 5, 1],
} as const;

export const SERVO_LABELS: Record<number, string> = {
  1: 'Back Right Ankle',
  2: 'Front Left Ankle',
  3: 'Back Left Ankle',
  4: 'Front Right Ankle',
  5: 'Back Right Knee',
  6: 'Front Left Knee',
  7: 'Back Left Knee',
  8: 'Front Right Knee',
  9: 'Back Right Hip',
  10: 'Front Left Hip',
  11: 'Back Left Hip',
  12: 'Front Right Hip',
} as const;