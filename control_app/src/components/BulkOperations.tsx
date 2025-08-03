import { useState } from 'react';
import { invoke } from '@tauri-apps/api/core';
import { BulkOperationsProps, SERVO_CONFIG } from '../types/servo';

export function BulkOperations({
  connectionStatus,
  onEnableAll,
  onDisableAll, 
  onResetAllPositions,
  onTestAll,
  onEmergencyStop
}: BulkOperationsProps) {
  const [isLoading, setIsLoading] = useState<boolean>(false);
  const [lastOperation, setLastOperation] = useState<string>('');
  const [operationResults, setOperationResults] = useState<string[]>([]);
  const [foundServos, setFoundServos] = useState<number[]>([]);

  const addResult = (message: string) => {
    const timestamp = new Date().toLocaleTimeString();
    setOperationResults(prev => [`[${timestamp}] ${message}`, ...prev.slice(0, 4)]);
  };

  const executeForAllServos = async (
    operation: (servoId: number) => Promise<void>,
    operationName: string,
    callback?: () => void
  ) => {
    setIsLoading(true);
    setLastOperation(operationName);
    let successful = 0;
    let failed = 0;

    for (const servoId of SERVO_CONFIG.IDS) {
      try {
        await operation(servoId);
        successful++;
      } catch (error) {
        failed++;
        console.error(`${operationName} failed for servo ${servoId}:`, error);
      }
    }

    addResult(`${operationName}: ${successful} successful, ${failed} failed`);
    setIsLoading(false);
    setLastOperation('');
    
    if (callback) callback();
  };

  const handleScanServos = async () => {
    setIsLoading(true);
    setLastOperation('Scanning for Servos');
    
    try {
      const servos = await invoke<number[]>('scan_for_servos');
      setFoundServos(servos);
      if (servos.length > 0) {
        addResult(`Found ${servos.length} servo(s) at IDs: ${servos.join(', ')}`);
      } else {
        addResult('No servos found - check connections and power');
      }
    } catch (error) {
      addResult(`Scan failed: ${error}`);
      setFoundServos([]);
    } finally {
      setIsLoading(false);
      setLastOperation('');
    }
  };

  const handleEnableAll = async () => {
    await executeForAllServos(
      async (servoId) => {
        await invoke('set_servo_torque', { servoId, enable: true });
      },
      'Enable All Servos',
      onEnableAll
    );
  };

  const handleDisableAll = async () => {
    await executeForAllServos(
      async (servoId) => {
        await invoke('set_servo_torque', { servoId, enable: false });
      },
      'Disable All Servos', 
      onDisableAll
    );
  };

  const handleResetAllPositions = async () => {
    await executeForAllServos(
      async (servoId) => {
        await invoke('set_servo_angle', { servoId, angleDegrees: 0 });
      },
      'Reset All Positions',
      onResetAllPositions
    );
  };

  const handleTestAll = async () => {
    await executeForAllServos(
      async (servoId) => {
        await invoke('test_servo', { servoId });
      },
      'Test All Servos',
      onTestAll
    );
  };

  const handleEmergencyStop = async () => {
    setIsLoading(true);
    setLastOperation('Emergency Stop');
    
    try {
      // Disable all servos as fast as possible
      const promises = SERVO_CONFIG.IDS.map(servoId => 
        invoke('set_servo_torque', { servoId, enable: false })
      );
      
      await Promise.allSettled(promises);
      addResult('Emergency Stop: All servos disabled');
      onEmergencyStop();
    } catch (error) {
      addResult(`Emergency Stop failed: ${error}`);
    } finally {
      setIsLoading(false);
      setLastOperation('');
    }
  };

  const isConnected = connectionStatus === 'connected';

  return (
    <div className="servo-card p-6">
      <div className="flex justify-between items-center mb-4">
        <h2 className="text-lg font-semibold text-gray-900">Bulk Operations</h2>
        <div className="text-sm text-gray-500">
          {SERVO_CONFIG.COUNT} Servos
        </div>
      </div>

      {/* Servo Scanner */}
      <div className="mb-6">
        <button
          onClick={handleScanServos}
          disabled={!isConnected || isLoading}
          className="w-full btn-primary py-3 text-sm font-medium"
        >
          🔍 Scan for Servos (IDs 1-20)
        </button>
        {foundServos.length > 0 && (
          <div className="mt-2 p-3 bg-green-50 border border-green-200 rounded-md">
            <p className="text-green-800 text-sm font-medium">
              Found {foundServos.length} servo(s): {foundServos.join(', ')}
            </p>
          </div>
        )}
      </div>

      {/* Operation Buttons Grid */}
      <div className="grid grid-cols-2 lg:grid-cols-4 gap-3 mb-6">
        <button
          onClick={handleEnableAll}
          disabled={!isConnected || isLoading}
          className="btn-success py-3 text-sm font-medium"
        >
          Enable All
        </button>
        
        <button
          onClick={handleDisableAll}
          disabled={!isConnected || isLoading}
          className="btn-secondary py-3 text-sm font-medium"
        >
          Disable All
        </button>
        
        <button
          onClick={handleResetAllPositions}
          disabled={!isConnected || isLoading}
          className="btn-primary py-3 text-sm font-medium"
        >
          Reset Positions
        </button>
        
        <button
          onClick={handleTestAll}
          disabled={!isConnected || isLoading}
          className="btn-secondary py-3 text-sm font-medium"
        >
          Test All
        </button>
      </div>

      {/* Emergency Stop - Prominent */}
      <div className="mb-6">
        <button
          onClick={handleEmergencyStop}
          disabled={!isConnected}
          className="w-full btn-emergency"
        >
          🚨 EMERGENCY STOP 🚨
        </button>
        <p className="text-xs text-gray-600 text-center mt-1">
          Immediately disables all servo torque
        </p>
      </div>

      {/* Status Display */}
      {isLoading && (
        <div className="mb-4 p-3 bg-blue-50 border border-blue-200 rounded-md">
          <div className="flex items-center">
            <svg className="animate-spin h-5 w-5 text-blue-600 mr-2" fill="none" viewBox="0 0 24 24">
              <circle cx="12" cy="12" r="10" stroke="currentColor" strokeWidth="4" className="opacity-25"></circle>
              <path fill="currentColor" className="opacity-75" d="m4 12a8 8 0 018-8V0C5.373 0 0 5.373 0 12h4zm2 5.291A7.962 7.962 0 014 12H0c0 3.042 1.135 5.824 3 7.938l3-2.647z"></path>
            </svg>
            <div>
              <p className="text-blue-800 font-medium">Operation in Progress</p>
              <p className="text-blue-700 text-sm">{lastOperation}</p>
            </div>
          </div>
        </div>
      )}

      {/* Connection Warning */}
      {!isConnected && (
        <div className="mb-4 p-3 bg-yellow-50 border border-yellow-200 rounded-md">
          <div className="flex items-center">
            <svg className="h-5 w-5 text-yellow-600 mr-2" fill="currentColor" viewBox="0 0 20 20">
              <path fillRule="evenodd" d="M8.257 3.099c.765-1.36 2.722-1.36 3.486 0l5.58 9.92c.75 1.334-.213 2.98-1.742 2.98H4.42c-1.53 0-2.493-1.646-1.743-2.98l5.58-9.92zM11 13a1 1 0 11-2 0 1 1 0 012 0zm-1-8a1 1 0 00-1 1v3a1 1 0 002 0V6a1 1 0 00-1-1z" clipRule="evenodd" />
            </svg>
            <p className="text-yellow-800 text-sm">
              Connect to robot to enable bulk operations
            </p>
          </div>
        </div>
      )}

      {/* Recent Operations Log */}
      {operationResults.length > 0 && (
        <div>
          <h3 className="text-sm font-medium text-gray-700 mb-2">Recent Operations</h3>
          <div className="bg-gray-50 rounded p-3 max-h-32 overflow-y-auto">
            {operationResults.map((result, index) => (
              <div key={index} className="text-sm text-gray-800 font-mono mb-1">
                {result}
              </div>
            ))}
          </div>
        </div>
      )}
    </div>
  );
}