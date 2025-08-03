import { useState, useEffect } from 'react';
import { invoke } from '@tauri-apps/api/core';
import { ServoControlProps, ServoStatus, SERVO_LABELS } from '../types/servo';

export function ServoControl({ 
  servoId, 
  connectionStatus, 
  onPositionChange, 
  onTorqueToggle, 
  onTestServo 
}: ServoControlProps) {
  const [status, setStatus] = useState<ServoStatus>({
    id: servoId,
    position: null,
    torque_enabled: false,
    connected: false,
  });
  const [targetPosition, setTargetPosition] = useState<number>(0);
  const [isLoading, setIsLoading] = useState<boolean>(false);
  const [lastError, setLastError] = useState<string>('');

  // Update position from servo
  const updatePosition = async () => {
    if (connectionStatus !== 'connected') return;
    
    try {
      const position = await invoke<number>('get_servo_angle', { servoId });
      setStatus(prev => ({ ...prev, position: Math.round(position) }));
      setLastError('');
    } catch (error) {
      setLastError(`Failed to read position: ${error}`);
    }
  };

  // Set servo position
  const handlePositionChange = async (newPosition: number) => {
    if (connectionStatus !== 'connected') return;
    
    setIsLoading(true);
    setTargetPosition(newPosition);
    
    try {
      await invoke('set_servo_angle', { 
        servoId, 
        angleDegrees: newPosition 
      });
      onPositionChange(servoId, newPosition);
      setLastError('');
      // Update position after a brief delay
      setTimeout(updatePosition, 200);
    } catch (error) {
      setLastError(`Failed to set position: ${error}`);
    } finally {
      setIsLoading(false);
    }
  };

  // Toggle torque
  const handleTorqueToggle = async () => {
    if (connectionStatus !== 'connected') return;
    
    setIsLoading(true);
    const newTorqueState = !status.torque_enabled;
    
    try {
      await invoke('set_servo_torque', { 
        servoId, 
        enable: newTorqueState 
      });
      setStatus(prev => ({ ...prev, torque_enabled: newTorqueState }));
      onTorqueToggle(servoId, newTorqueState);
      setLastError('');
    } catch (error) {
      setLastError(`Failed to toggle torque: ${error}`);
    } finally {
      setIsLoading(false);
    }
  };

  // Test servo communication
  const handleTestServo = async () => {
    if (connectionStatus !== 'connected') return;
    
    setIsLoading(true);
    
    try {
      const testResult = await invoke<ServoStatus>('test_servo', { servoId });
      setStatus(testResult);
      onTestServo(servoId);
      setLastError('');
    } catch (error) {
      setLastError(`Test failed: ${error}`);
      setStatus(prev => ({ ...prev, connected: false }));
    } finally {
      setIsLoading(false);
    }
  };

  // Auto-update position periodically
  useEffect(() => {
    if (connectionStatus === 'connected') {
      const interval = setInterval(updatePosition, 2000);
      return () => clearInterval(interval);
    }
  }, [connectionStatus, servoId]);

  // Initial test when connected
  useEffect(() => {
    if (connectionStatus === 'connected') {
      handleTestServo();
    }
  }, [connectionStatus]);

  const isConnected = connectionStatus === 'connected';
  const servoLabel = SERVO_LABELS[servoId as keyof typeof SERVO_LABELS] || `Servo ${servoId}`;

  return (
    <div className="servo-card p-4">
      {/* Header with servo info and status */}
      <div className="flex justify-between items-center mb-3">
        <div>
          <h3 className="font-semibold text-gray-900">
            {servoLabel}
          </h3>
          <p className="text-sm text-gray-500">ID: {servoId}</p>
        </div>
        <div className="flex items-center">
          <span className={`status-indicator ${
            status.connected ? 'status-connected' : 'status-disconnected'
          }`}></span>
          <span className="text-sm text-gray-600">
            {status.connected ? 'Connected' : 'Disconnected'}
          </span>
        </div>
      </div>

      {/* Position Control */}
      <div className="mb-4">
        <div className="flex justify-between items-center mb-2">
          <label className="text-sm font-medium text-gray-700">
            Position
          </label>
          <div className="flex items-center space-x-2">
            <span className="text-sm text-gray-600">
              Target: {targetPosition}°
            </span>
            <span className="text-sm text-blue-600">
              Current: {status.position !== null ? `${status.position}°` : '---'}
            </span>
          </div>
        </div>
        
        <input
          type="range"
          min="-180"
          max="180"
          value={targetPosition}
          onChange={(e) => setTargetPosition(parseInt(e.target.value))}
          onMouseUp={(e) => handlePositionChange(parseInt((e.target as HTMLInputElement).value))}
          onTouchEnd={(e) => handlePositionChange(parseInt((e.target as HTMLInputElement).value))}
          disabled={!isConnected || isLoading}
          className="servo-slider"
        />
        
        <div className="flex justify-between text-xs text-gray-500 mt-1">
          <span>-180°</span>
          <span>0°</span>
          <span>180°</span>
        </div>
      </div>

      {/* Control Buttons */}
      <div className="flex space-x-2 mb-3">
        <button
          onClick={handleTorqueToggle}
          disabled={!isConnected || isLoading}
          className={`flex-1 text-sm ${
            status.torque_enabled ? 'btn-danger' : 'btn-success'
          }`}
        >
          {isLoading ? '...' : status.torque_enabled ? 'Disable' : 'Enable'}
        </button>
        
        <button
          onClick={handleTestServo}
          disabled={!isConnected || isLoading}
          className="flex-1 text-sm btn-secondary"
        >
          {isLoading ? '...' : 'Test'}
        </button>
        
        <button
          onClick={() => handlePositionChange(0)}
          disabled={!isConnected || isLoading}
          className="flex-1 text-sm btn-primary"
        >
          Zero
        </button>
      </div>

      {/* Status Display */}
      <div className="flex justify-between items-center text-sm">
        <div className="flex items-center">
          <span className={`status-indicator ${
            status.torque_enabled ? 'status-connected' : 'status-disabled'
          }`}></span>
          <span className="text-gray-600">
            Torque: {status.torque_enabled ? 'ON' : 'OFF'}
          </span>
        </div>
        
        {isLoading && (
          <div className="flex items-center text-blue-600">
            <svg className="animate-spin h-4 w-4 mr-1" fill="none" viewBox="0 0 24 24">
              <circle cx="12" cy="12" r="10" stroke="currentColor" strokeWidth="4" className="opacity-25"></circle>
              <path fill="currentColor" className="opacity-75" d="m4 12a8 8 0 018-8V0C5.373 0 0 5.373 0 12h4zm2 5.291A7.962 7.962 0 014 12H0c0 3.042 1.135 5.824 3 7.938l3-2.647z"></path>
            </svg>
            Working...
          </div>
        )}
      </div>

      {/* Error Display */}
      {lastError && (
        <div className="mt-2 p-2 bg-red-50 border border-red-200 rounded text-sm text-red-800">
          {lastError}
        </div>
      )}
    </div>
  );
}