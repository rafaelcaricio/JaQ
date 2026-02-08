import { useState, useEffect, useRef, useCallback } from 'react';
import { invoke } from '@tauri-apps/api/core';
import { SERVO_CONFIG, LEG_SERVOS, JOINT_RANGES, JOINT_ORDER } from '../types/servo';

interface FullServoGridProps {
  connectionStatus: "disconnected" | "connecting" | "connected";
}

interface TelemetryData {
  voltage: number | null;
  temperature: number | null;
  load: number | null;
}

interface ServoState {
  id: number;
  position: number | null;
  targetPosition: number;
  connected: boolean;
  isMoving: boolean;
  telemetry: TelemetryData;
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
        isMoving: false,
        telemetry: { voltage: null, temperature: null, load: null },
      };
    });
    return initial;
  });

  const [foundServos, setFoundServos] = useState<number[]>([]);
  const [isScanning, setIsScanning] = useState(false);
  const [logs, setLogs] = useState<string[]>([]);
  const [pollingEnabled, setPollingEnabled] = useState(true);
  const pollingRef = useRef<ReturnType<typeof setInterval> | null>(null);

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
      await invoke('set_servo_torque', { servoId, enable: true });
      await invoke('set_servo_angle', { servoId, angleDegrees: targetDegrees });

      setServos(prev => ({
        ...prev,
        [servoId]: {
          ...prev[servoId],
          position: targetDegrees,
          isMoving: false,
          connected: true
        }
      }));

      addLog(`Servo ${servoId} → ${targetDegrees}°`);
    } catch (error) {
      addLog(`Servo ${servoId} move failed: ${error}`);
      setServos(prev => ({
        ...prev,
        [servoId]: { ...prev[servoId], isMoving: false }
      }));
    }
  };

  const pollPositions = useCallback(async () => {
    if (connectionStatus !== 'connected' || foundServos.length === 0) return;
    try {
      const results = await invoke<[number, number | null][]>('read_all_positions');
      setServos(prev => {
        const next = { ...prev };
        for (const [id, posDeg] of results) {
          if (next[id]?.connected && !next[id].isMoving && posDeg !== null) {
            next[id] = { ...next[id], position: Math.round(posDeg) };
          }
        }
        return next;
      });
    } catch (_) { /* polling is best-effort */ }
  }, [connectionStatus, foundServos]);

  const fetchTelemetry = useCallback(async () => {
    if (connectionStatus !== 'connected') return;
    for (const id of foundServos) {
      try {
        const t = await invoke<{
          voltage: number | null;
          temperature: number | null;
          load: number | null;
        }>('read_servo_telemetry', { servoId: id });
        setServos(prev => ({
          ...prev,
          [id]: { ...prev[id], telemetry: { voltage: t.voltage, temperature: t.temperature, load: t.load } },
        }));
      } catch (_) { /* best-effort */ }
    }
  }, [connectionStatus, foundServos]);

  useEffect(() => {
    if (connectionStatus === 'connected') {
      scanServos();
    }
  }, [connectionStatus]);

  useEffect(() => {
    if (pollingRef.current) clearInterval(pollingRef.current);

    if (connectionStatus === 'connected' && pollingEnabled && foundServos.length > 0) {
      pollPositions();
      fetchTelemetry();
      pollingRef.current = setInterval(() => {
        pollPositions();
        fetchTelemetry();
      }, 2000);
    }

    return () => {
      if (pollingRef.current) clearInterval(pollingRef.current);
    };
  }, [connectionStatus, pollingEnabled, foundServos, pollPositions, fetchTelemetry]);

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
          <div className="flex items-center gap-3">
            <label className="flex items-center gap-1 text-xs text-gray-600">
              <input
                type="checkbox"
                checked={pollingEnabled}
                onChange={(e) => setPollingEnabled(e.target.checked)}
                className="rounded"
              />
              Live
            </label>
            <button
              onClick={scanServos}
              disabled={!isConnected || isScanning}
              className="btn-primary text-sm"
            >
              {isScanning ? 'Scanning...' : 'Scan Servos (1-12)'}
            </button>
          </div>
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

      {/* Servo Grid - organized by leg */}
      <div className="grid grid-cols-1 md:grid-cols-2 gap-6">
        {(Object.entries(LEG_SERVOS) as [string, readonly number[]][]).map(([legName, servoIds]) => {
          const legLabel = legName.replace(/_/g, ' ');
          const jointLabels = ['Hip', 'Knee', 'Ankle'];

          return (
            <div key={legName} className="servo-card p-4">
              <h3 className="text-sm font-semibold text-gray-700 uppercase tracking-wide mb-3 border-b pb-2">
                {legLabel}
              </h3>
              <div className="space-y-4">
                {servoIds.map((servoId, jointIdx) => {
                  const servo = servos[servoId];
                  const jointType = JOINT_ORDER[jointIdx];
                  const range = JOINT_RANGES[jointType];

                  return (
                    <div key={servoId} className="bg-gray-50 rounded-lg p-3">
                      {/* Header */}
                      <div className="flex justify-between items-center mb-2">
                        <div className="flex items-center gap-2">
                          <h4 className="font-medium text-gray-900 text-sm">{jointLabels[jointIdx]}</h4>
                          <span className="text-xs text-gray-400">ID {servoId}</span>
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
                      <div className="mb-2">
                        <div className="flex justify-between text-xs mb-1">
                          <span className="text-gray-600">Target: {servo.targetPosition}°</span>
                          <span className="text-blue-600">
                            Current: {servo.position !== null ? `${servo.position}°` : '---'}
                          </span>
                        </div>

                        <input
                          type="range"
                          min={range.min}
                          max={range.max}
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
                          onClick={() => moveServo(servoId, range.min)}
                          disabled={!isConnected || !servo.connected || servo.isMoving}
                          className="btn-secondary text-xs"
                        >
                          {range.min}°
                        </button>
                        <button
                          onClick={() => moveServo(servoId, Math.max(0, range.min))}
                          disabled={!isConnected || !servo.connected || servo.isMoving}
                          className="btn-primary text-xs"
                        >
                          {Math.max(0, range.min)}°
                        </button>
                        <button
                          onClick={() => moveServo(servoId, range.max)}
                          disabled={!isConnected || !servo.connected || servo.isMoving}
                          className="btn-secondary text-xs"
                        >
                          {range.max}°
                        </button>
                      </div>

                      {/* Telemetry */}
                      {servo.connected && servo.telemetry.voltage !== null && (
                        <div className="mt-2 flex gap-3 text-xs text-gray-500">
                          <span>{servo.telemetry.voltage?.toFixed(1)}V</span>
                          <span>{servo.telemetry.temperature ?? '--'}°C</span>
                          <span>Load: {servo.telemetry.load ?? '--'}</span>
                        </div>
                      )}

                      {servo.isMoving && (
                        <div className="mt-1 text-xs text-blue-600 flex items-center">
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