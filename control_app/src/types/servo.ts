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

// Servo grouping for robot legs
export const LEG_SERVOS = {
  FRONT_LEFT: [1, 2, 3],
  FRONT_RIGHT: [4, 5, 6], 
  BACK_LEFT: [7, 8, 9],
  BACK_RIGHT: [10, 11, 12],
} as const;

export const SERVO_LABELS = {
  1: 'Front Left Hip',
  2: 'Front Left Knee', 
  3: 'Front Left Ankle',
  4: 'Front Right Hip',
  5: 'Front Right Knee',
  6: 'Front Right Ankle',
  7: 'Back Left Hip',
  8: 'Back Left Knee',
  9: 'Back Left Ankle',
  10: 'Back Right Hip',
  11: 'Back Right Knee',
  12: 'Back Right Ankle',
} as const;