import { useState } from 'react';
import { invoke } from '@tauri-apps/api/core';

const LEGS = [
  { id: 'FL', label: 'Front Left', servos: [10, 6, 2] },
  { id: 'FR', label: 'Front Right', servos: [12, 8, 4] },
  { id: 'BL', label: 'Back Left', servos: [11, 7, 3] },
  { id: 'BR', label: 'Back Right', servos: [9, 5, 1] },
] as const;

interface LegPosition {
  x: number;
  y: number;
  z: number;
}

interface KinematicsControlProps {
  connectionStatus: "disconnected" | "connecting" | "connected";
}

export function KinematicsControl({ connectionStatus }: KinematicsControlProps) {
  const [positions, setPositions] = useState<Record<string, LegPosition>>(() => {
    const init: Record<string, LegPosition> = {};
    LEGS.forEach(leg => { init[leg.id] = { x: 0, y: -157, z: 0 }; });
    return init;
  });
  const [allZ, setAllZ] = useState(-157);
  const [logs, setLogs] = useState<string[]>([]);

  const isConnected = connectionStatus === 'connected';

  const addLog = (msg: string) => {
    const ts = new Date().toLocaleTimeString();
    setLogs(prev => [`[${ts}] ${msg}`, ...prev.slice(0, 9)]);
  };

  const moveLeg = async (legId: string, pos: LegPosition) => {
    const leg = LEGS.find(l => l.id === legId)!;

    try {
      const result = await invoke<{ angles_degrees: { hip: number; knee: number; ankle: number } }>(
        'calculate_ik',
        { leg: legId, x: pos.x, y: pos.y, z: pos.z }
      );

      const { hip, knee, ankle } = result.angles_degrees;
      addLog(`${leg.label}: IK → hip=${hip.toFixed(1)}° knee=${knee.toFixed(1)}° ankle=${ankle.toFixed(1)}°`);

      if (isConnected) {
        const [hipId, kneeId, ankleId] = leg.servos;
        await invoke('set_servo_torque', { servoId: hipId, enable: true });
        await invoke('set_servo_torque', { servoId: kneeId, enable: true });
        await invoke('set_servo_torque', { servoId: ankleId, enable: true });
        await invoke('sync_set_positions', {
          servoIds: [hipId, kneeId, ankleId],
          anglesDegrees: [hip, knee, ankle],
        });
      }
    } catch (error) {
      addLog(`${leg.label}: ${error}`);
    }
  };

  const updatePosition = (legId: string, axis: keyof LegPosition, value: number) => {
    const newPos = { ...positions[legId], [axis]: value };
    setPositions(prev => ({ ...prev, [legId]: newPos }));
  };

  const commitPosition = (legId: string) => {
    moveLeg(legId, positions[legId]);
  };

  const handleAllZ = (z: number) => {
    setAllZ(z);
    const updated = { ...positions };
    LEGS.forEach(leg => {
      updated[leg.id] = { ...updated[leg.id], z };
    });
    setPositions(updated);
  };

  const commitAllZ = () => {
    LEGS.forEach(leg => {
      moveLeg(leg.id, positions[leg.id]);
    });
  };

  return (
    <div className="space-y-6">
      <div>
        <h2 className="text-lg font-medium text-gray-900">Robot Kinematics</h2>
        <p className="mt-1 text-sm text-gray-600">
          Cartesian foot position control with automatic inverse kinematics.
        </p>
      </div>

      {!isConnected && (
        <div className="bg-yellow-50 border border-yellow-200 rounded-md p-4">
          <p className="text-sm text-yellow-800">
            Not connected — IK calculations shown but servos won't move.
          </p>
        </div>
      )}

      {/* Body Height (All Z) */}
      <div className="servo-card p-4">
        <h3 className="text-sm font-semibold text-gray-700 uppercase tracking-wide mb-3">
          Body Height (All Legs Z)
        </h3>
        <div className="flex items-center gap-4">
          <span className="text-sm text-gray-600 w-16">{allZ} mm</span>
          <input
            type="range"
            min="-250"
            max="0"
            value={allZ}
            onChange={(e) => handleAllZ(parseInt(e.target.value))}
            onMouseUp={() => commitAllZ()}
            className="servo-slider flex-1"
          />
          <button
            onClick={() => { handleAllZ(-157); commitAllZ(); }}
            className="btn-primary text-xs"
          >
            Default
          </button>
        </div>
      </div>

      {/* Per-Leg Position Control */}
      <div className="grid grid-cols-1 md:grid-cols-2 gap-6">
        {LEGS.map((leg) => {
          const pos = positions[leg.id];

          return (
            <div key={leg.id} className="servo-card p-4">
              <h3 className="text-sm font-semibold text-gray-700 uppercase tracking-wide mb-3 border-b pb-2">
                {leg.label}
              </h3>
              <div className="space-y-3">
                {(['x', 'y', 'z'] as const).map((axis) => {
                  const min = axis === 'z' ? -250 : -250;
                  const max = axis === 'z' ? 250 : 250;
                  return (
                    <div key={axis} className="flex items-center gap-3">
                      <span className="text-sm font-medium text-gray-700 w-6 uppercase">{axis}</span>
                      <input
                        type="range"
                        min={min}
                        max={max}
                        value={pos[axis]}
                        onChange={(e) => updatePosition(leg.id, axis, parseInt(e.target.value))}
                        onMouseUp={() => commitPosition(leg.id)}
                        className="servo-slider flex-1"
                      />
                      <span className="text-xs text-gray-600 w-16 text-right">{pos[axis]} mm</span>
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
          <h3 className="text-base font-medium text-gray-900 mb-3">IK Log</h3>
          <div className="bg-gray-50 rounded p-3 max-h-32 overflow-y-auto text-xs font-mono">
            {logs.map((log, i) => (
              <div key={i} className="text-gray-800 mb-1">{log}</div>
            ))}
          </div>
        </div>
      )}
    </div>
  );
}
