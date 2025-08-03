import { useState, useEffect } from 'react';
import { invoke } from '@tauri-apps/api/core';
import { SERVO_CONFIG, SERVO_LABELS } from '../types/servo';

interface FullServoGridProps {
  connectionStatus: "disconnected" | "connecting" | "connected";
}

interface ServoState {
  id: number;
  position: number | null;
  targetPosition: number;
  connected: boolean;
  isMoving: boolean;
}

export function FullServoGrid({ connectionStatus }: FullServoGridProps) {
  const [servos, setServos] = useState<Record<number, ServoState>>(() => {
    const initial: Record<number, ServoState> = {};
    SERVO_CONFIG.IDS.forEach(id => {
      initial[id] = {
        id,
        position: null,
        targetPosition: 0,
        connected: false,
        isMoving: false
      };
    });
    return initial;
  });

  const [foundServos, setFoundServos] = useState<number[]>([]);
  const [isScanning, setIsScanning] = useState(false);
  const [logs, setLogs] = useState<string[]>([]);

  const addLog = (message: string) => {
    const timestamp = new Date().toLocaleTimeString();
    setLogs(prev => [`[${timestamp}] ${message}`, ...prev.slice(0, 9)]);
  };

  const scanServos = async () => {
    if (connectionStatus !== 'connected') return;
    
    setIsScanning(true);
    addLog('Scanning for servos...');
    
    try {
      const foundServoIds = await invoke('scan_for_servos') as number[];
      setFoundServos(foundServoIds);
      
      const updatedServos = { ...servos };
      SERVO_CONFIG.IDS.forEach(id => {
        updatedServos[id] = {
          ...updatedServos[id],
          connected: foundServoIds.includes(id)
        };
      });
      setServos(updatedServos);
      
      if (foundServoIds.length > 0) {
        addLog(`Found ${foundServoIds.length} servo(s): ${foundServoIds.join(', ')}`);
      } else {
        addLog('No servos found - check power and connections');
      }
      
    } catch (error) {
      addLog(`Scan failed: ${error}`);
      setFoundServos([]);
    } finally {
      setIsScanning(false);
    }
  };

  const moveServo = async (servoId: number, targetDegrees: number) => {
    if (connectionStatus !== 'connected') return;
    
    setServos(prev => ({
      ...prev,
      [servoId]: { ...prev[servoId], isMoving: true, targetPosition: targetDegrees }
    }));
    
    try {
      const result = await invoke<string>('move_servo_to_position', {
        servoId,
        targetDegrees
      });
      
      addLog(result);
      
      const match = result.match(/to ([\d.-]+)°/);
      const finalPosition = match ? parseFloat(match[1]) : targetDegrees;
      
      setServos(prev => ({
        ...prev,
        [servoId]: { 
          ...prev[servoId], 
          position: Math.round(finalPosition),
          isMoving: false,
          connected: true
        }
      }));
      
    } catch (error) {
      addLog(`Servo ${servoId} move failed: ${error}`);
      setServos(prev => ({
        ...prev,
        [servoId]: { ...prev[servoId], isMoving: false }
      }));
    }
  };

  useEffect(() => {
    if (connectionStatus === 'connected') {
      scanServos();
    }
  }, [connectionStatus]);

  const isConnected = connectionStatus === 'connected';

  return (
    <div className="space-y-6">
      {/* Header */}
      <div>
        <h2 className="text-lg font-medium text-gray-900">Servo Control</h2>
        <p className="mt-1 text-sm text-gray-600">
          Individual control for all {SERVO_CONFIG.COUNT} servos. Scan to detect connected servos.
        </p>
      </div>

      {/* Connection Warning */}
      {!isConnected && (
        <div className="bg-yellow-50 border border-yellow-200 rounded-md p-4">
          <div className="flex">
            <div className="text-yellow-600">
              <svg className="h-5 w-5" fill="currentColor" viewBox="0 0 20 20">
                <path fillRule="evenodd" d="M8.257 3.099c.765-1.36 2.722-1.36 3.486 0l5.58 9.92c.75 1.334-.213 2.98-1.742 2.98H4.42c-1.53 0-2.493-1.646-1.743-2.98l5.58-9.92zM11 13a1 1 0 11-2 0 1 1 0 012 0zm-1-8a1 1 0 00-1 1v3a1 1 0 002 0V6a1 1 0 00-1-1z" clipRule="evenodd" />
              </svg>
            </div>
            <div className="ml-3">
              <h3 className="text-sm font-medium text-yellow-800">Connection Required</h3>
              <p className="mt-1 text-sm text-yellow-700">
                Connect to the robot first in the Connection tab.
              </p>
            </div>
          </div>
        </div>
      )}

      {/* Servo Scanner */}
      <div className="servo-card p-4">
        <div className="flex justify-between items-center mb-3">
          <h3 className="text-base font-medium text-gray-900">Servo Scanner</h3>
          <button
            onClick={scanServos}
            disabled={!isConnected || isScanning}
            className="btn-primary text-sm"
          >
            {isScanning ? 'Scanning...' : '🔍 Scan Servos (1-12)'}
          </button>
        </div>
        
        {foundServos.length > 0 ? (
          <div className="bg-green-50 border border-green-200 rounded p-3">
            <p className="text-green-800 text-sm">
              <strong>Found {foundServos.length} servo(s):</strong> {foundServos.join(', ')}
            </p>
          </div>
        ) : (
          <div className="bg-gray-50 border border-gray-200 rounded p-3">
            <p className="text-gray-700 text-sm">
              No servos found yet. Click scan to search for connected servos.
            </p>
          </div>
        )}
      </div>

      {/* Servo Grid */}
      <div className="grid grid-cols-1 md:grid-cols-2 lg:grid-cols-3 xl:grid-cols-4 gap-4">
        {SERVO_CONFIG.IDS.map((servoId) => {
          const servo = servos[servoId];
          const servoLabel = SERVO_LABELS[servoId as keyof typeof SERVO_LABELS] || `Servo ${servoId}`;
          
          return (
            <div key={servoId} className="servo-card p-4">
              {/* Header */}
              <div className="flex justify-between items-center mb-3">
                <div>
                  <h4 className="font-medium text-gray-900 text-sm">{servoLabel}</h4>
                  <p className="text-xs text-gray-500">ID: {servoId}</p>
                </div>
                <div className="flex items-center">
                  <span className={`w-2 h-2 rounded-full mr-1 ${
                    servo.connected ? 'bg-green-500' : 'bg-red-500'
                  }`}></span>
                  <span className="text-xs text-gray-600">
                    {servo.connected ? 'Connected' : 'Not Found'}
                  </span>
                </div>
              </div>

              {/* Position Display */}
              <div className="mb-3">
                <div className="flex justify-between text-xs mb-1">
                  <span className="text-gray-600">Target: {servo.targetPosition}°</span>
                  <span className="text-blue-600">
                    Current: {servo.position !== null ? `${servo.position}°` : '---'}
                  </span>
                </div>
                
                <input
                  type="range"
                  min="-140"
                  max="140"
                  value={servo.targetPosition}
                  onChange={(e) => {
                    const target = parseInt(e.target.value);
                    setServos(prev => ({
                      ...prev,
                      [servoId]: { ...prev[servoId], targetPosition: target }
                    }));
                  }}
                  onMouseUp={(e) => {
                    const target = parseInt((e.target as HTMLInputElement).value);
                    moveServo(servoId, target);
                  }}
                  disabled={!isConnected || !servo.connected || servo.isMoving}
                  className="servo-slider"
                />
              </div>

              {/* Control Buttons */}
              <div className="grid grid-cols-3 gap-2">
                <button
                  onClick={() => moveServo(servoId, -90)}
                  disabled={!isConnected || !servo.connected || servo.isMoving}
                  className="btn-secondary text-xs"
                >
                  -90°
                </button>
                <button
                  onClick={() => moveServo(servoId, 0)}
                  disabled={!isConnected || !servo.connected || servo.isMoving}
                  className="btn-primary text-xs"
                >
                  0°
                </button>
                <button
                  onClick={() => moveServo(servoId, 90)}
                  disabled={!isConnected || !servo.connected || servo.isMoving}
                  className="btn-secondary text-xs"
                >
                  90°
                </button>
              </div>

              {/* Status */}
              {servo.isMoving && (
                <div className="mt-2 text-xs text-blue-600 flex items-center">
                  <svg className="animate-spin h-3 w-3 mr-1" fill="none" viewBox="0 0 24 24">
                    <circle cx="12" cy="12" r="10" stroke="currentColor" strokeWidth="4" className="opacity-25"></circle>
                    <path fill="currentColor" className="opacity-75" d="m4 12a8 8 0 018-8V0C5.373 0 0 5.373 0 12h4zm2 5.291A7.962 7.962 0 014 12H0c0 3.042 1.135 5.824 3 7.938l3-2.647z"></path>
                  </svg>
                  Moving...
                </div>
              )}
            </div>
          );
        })}
      </div>

      {/* Activity Log */}
      {logs.length > 0 && (
        <div className="servo-card p-4">
          <h3 className="text-base font-medium text-gray-900 mb-3">Activity Log</h3>
          <div className="bg-gray-50 rounded p-3 max-h-32 overflow-y-auto text-xs font-mono">
            {logs.map((log, index) => (
              <div key={index} className="text-gray-800 mb-1">{log}</div>
            ))}
          </div>
        </div>
      )}
    </div>
  );
}