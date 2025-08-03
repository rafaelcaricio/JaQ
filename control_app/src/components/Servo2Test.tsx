import { useState } from 'react';
import { invoke } from '@tauri-apps/api/core';

interface Servo2TestProps {
  connectionStatus: "disconnected" | "connecting" | "connected";
}

export function Servo2Test({ connectionStatus }: Servo2TestProps) {
  const [targetPosition, setTargetPosition] = useState<number>(0);
  const [isMoving, setIsMoving] = useState<boolean>(false);
  const [lastResult, setLastResult] = useState<string>('');
  const [error, setError] = useState<string>('');

  const moveServo = async (position: number) => {
    if (connectionStatus !== 'connected') return;
    
    setIsMoving(true);
    setError('');
    setTargetPosition(position);
    
    try {
      const result = await invoke<string>('test_servo_2_movement', { 
        targetDegrees: position 
      });
      setLastResult(result);
    } catch (err) {
      setError(`Movement failed: ${err}`);
    } finally {
      setIsMoving(false);
    }
  };

  const isConnected = connectionStatus === 'connected';

  return (
    <div className="space-y-6">
      {/* Header */}
      <div>
        <h2 className="text-lg font-medium text-gray-900">Servo 2 Basic Test</h2>
        <p className="mt-1 text-sm text-gray-600">
          Simple test to get Servo 2 moving (following rustypot example pattern)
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

      {/* Main Control Panel */}
      <div className="servo-card p-6" style={{
        backgroundColor: 'white',
        borderRadius: '8px',
        boxShadow: '0 4px 6px -1px rgba(0, 0, 0, 0.1)',
        border: '1px solid #e5e7eb',
        padding: '24px'
      }}>
        <h3 className="text-base font-medium text-gray-900 mb-4">
          Servo 2 Movement Control
        </h3>

        {/* Position Slider */}
        <div className="mb-6">
          <div className="flex justify-between items-center mb-2">
            <label className="text-sm font-medium text-gray-700">
              Target Position
            </label>
            <span className="text-sm text-blue-600 font-mono">
              {targetPosition}°
            </span>
          </div>
          
          <input
            type="range"
            min="-140"
            max="140"
            value={targetPosition}
            onChange={(e) => setTargetPosition(parseInt(e.target.value))}
            disabled={!isConnected || isMoving}
            className="servo-slider"
            style={{
              width: '100%',
              height: '8px',
              backgroundColor: '#e5e7eb',
              borderRadius: '8px',
              appearance: 'none',
              cursor: isConnected && !isMoving ? 'pointer' : 'not-allowed',
              backgroundImage: `linear-gradient(to right, #3b82f6 0%, #3b82f6 50%, #e5e7eb 50%, #e5e7eb 100%)`
            }}
          />
          
          <div className="flex justify-between text-xs text-gray-500 mt-1">
            <span>-140°</span>
            <span>0°</span>
            <span>140°</span>
          </div>
        </div>

        {/* Movement Buttons */}
        <div className="grid grid-cols-2 gap-3 mb-6">
          <button
            onClick={() => moveServo(targetPosition)}
            disabled={!isConnected || isMoving}
            className="btn-primary py-3 text-sm font-medium"
            style={{
              backgroundColor: '#3b82f6',
              color: 'white',
              border: 'none',
              borderRadius: '6px',
              padding: '12px 16px',
              cursor: isConnected && !isMoving ? 'pointer' : 'not-allowed',
              opacity: isConnected && !isMoving ? 1 : 0.5
            }}
          >
            {isMoving ? 'Moving...' : `Move to ${targetPosition}°`}
          </button>
          
          <button
            onClick={() => moveServo(0)}
            disabled={!isConnected || isMoving}
            className="btn-secondary py-3 text-sm font-medium"
            style={{
              backgroundColor: '#6b7280',
              color: 'white',
              border: 'none',
              borderRadius: '6px',
              padding: '12px 16px',
              cursor: isConnected && !isMoving ? 'pointer' : 'not-allowed',
              opacity: isConnected && !isMoving ? 1 : 0.5
            }}
          >
            Center (0°)
          </button>
        </div>

        {/* Preset Positions */}
        <div className="grid grid-cols-4 gap-2 mb-6">
          {[-100, -50, 50, 100].map(pos => (
            <button
              key={pos}
              onClick={() => moveServo(pos)}
              disabled={!isConnected || isMoving}
              className="btn-secondary py-2 text-xs"
            >
              {pos}°
            </button>
          ))}
        </div>

        {/* Status Display */}
        {isMoving && (
          <div className="mb-4 p-3 bg-blue-50 border border-blue-200 rounded-md">
            <div className="flex items-center">
              <svg className="animate-spin h-5 w-5 text-blue-600 mr-2" fill="none" viewBox="0 0 24 24">
                <circle cx="12" cy="12" r="10" stroke="currentColor" strokeWidth="4" className="opacity-25"></circle>
                <path fill="currentColor" className="opacity-75" d="m4 12a8 8 0 018-8V0C5.373 0 0 5.373 0 12h4zm2 5.291A7.962 7.962 0 014 12H0c0 3.042 1.135 5.824 3 7.938l3-2.647z"></path>
              </svg>
              <div>
                <p className="text-blue-800 font-medium">Servo 2 Moving</p>
                <p className="text-blue-700 text-sm">Following rustypot timing pattern...</p>
              </div>
            </div>
          </div>
        )}

        {/* Last Result */}
        {lastResult && (
          <div className="mb-4 p-3 bg-green-50 border border-green-200 rounded-md">
            <p className="text-green-800 text-sm font-medium">Last Movement:</p>
            <p className="text-green-700 text-sm font-mono">{lastResult}</p>
          </div>
        )}

        {/* Error Display */}
        {error && (
          <div className="p-3 bg-red-50 border border-red-200 rounded-md">
            <p className="text-red-800 text-sm font-medium">Error:</p>
            <p className="text-red-700 text-sm">{error}</p>
          </div>
        )}
      </div>

      {/* Instructions */}
      <div className="bg-gray-50 rounded-lg p-4">
        <h4 className="text-sm font-medium text-gray-900 mb-2">Test Instructions:</h4>
        <ol className="text-sm text-gray-700 space-y-1">
          <li>1. Make sure Servo 2 is connected and powered</li>
          <li>2. Use preset buttons (-100°, -50°, 50°, 100°) for quick tests</li>
          <li>3. Or adjust slider and click "Move to X°"</li>
          <li>4. Movement follows rustypot timing: enable → move → wait → verify</li>
        </ol>
      </div>
    </div>
  );
}