import { useState, useEffect } from "react";
import { invoke } from "@tauri-apps/api/core";
import "./App.css";

type Tab = "connection" | "servos" | "kinematics" | "data" | "about";

function App() {
  const [activeTab, setActiveTab] = useState<Tab>("connection");
  const [connectionStatus, setConnectionStatus] = useState<"disconnected" | "connecting" | "connected">("disconnected");

  const tabs: { id: Tab; label: string; description: string }[] = [
    { id: "connection", label: "Connection", description: "Serial port connection and communication" },
    { id: "servos", label: "Servo Control", description: "Individual servo control and monitoring" },
    { id: "kinematics", label: "Robot Control", description: "Robot kinematics and leg positioning" },
    { id: "data", label: "Data Analysis", description: "Real-time graphing and data export" },
    { id: "about", label: "About", description: "Application information and status" },
  ];

  const renderTabContent = () => {
    switch (activeTab) {
      case "connection":
        return <ConnectionTab connectionStatus={connectionStatus} setConnectionStatus={setConnectionStatus} />;
      case "servos":
        return <ServoTab connectionStatus={connectionStatus} />;
      case "kinematics":
        return <KinematicsTab />;
      case "data":
        return <DataTab />;
      case "about":
        return <AboutTab />;
      default:
        return <div>Unknown tab</div>;
    }
  };

  return (
    <div className="min-h-screen bg-gray-50 flex flex-col">
      {/* Header */}
      <header className="bg-white shadow-sm border-b">
        <div className="max-w-7xl mx-auto px-4 sm:px-6 lg:px-8">
          <div className="flex justify-between items-center py-4">
            <div className="flex items-center">
              <h1 className="text-2xl font-bold text-gray-900">JaQ Robot Control</h1>
              <div className={`ml-4 px-3 py-1 rounded-full text-sm font-medium ${
                connectionStatus === "connected" ? "bg-green-100 text-green-800" :
                connectionStatus === "connecting" ? "bg-yellow-100 text-yellow-800" :
                "bg-red-100 text-red-800"
              }`}>
                {connectionStatus === "connected" ? "● Connected" :
                 connectionStatus === "connecting" ? "○ Connecting" :
                 "○ Disconnected"}
              </div>
            </div>
            <div className="text-sm text-gray-500">
              Stage 1: Foundation & Core Setup
            </div>
          </div>
        </div>
      </header>

      {/* Navigation Tabs */}
      <nav className="bg-white border-b">
        <div className="max-w-7xl mx-auto px-4 sm:px-6 lg:px-8">
          <div className="flex space-x-8">
            {tabs.map((tab) => (
              <button
                key={tab.id}
                onClick={() => setActiveTab(tab.id)}
                className={`py-4 px-1 border-b-2 font-medium text-sm ${
                  activeTab === tab.id
                    ? "border-blue-500 text-blue-600"
                    : "border-transparent text-gray-500 hover:text-gray-700 hover:border-gray-300"
                }`}
              >
                {tab.label}
              </button>
            ))}
          </div>
        </div>
      </nav>

      {/* Main Content */}
      <main className="flex-1">
        <div className="max-w-7xl mx-auto py-6 px-4 sm:px-6 lg:px-8">
          {renderTabContent()}
        </div>
      </main>
    </div>
  );
}

// Connection Tab Component with full functionality
function ConnectionTab({ 
  connectionStatus, 
  setConnectionStatus 
}: { 
  connectionStatus: "disconnected" | "connecting" | "connected";
  setConnectionStatus: (status: "disconnected" | "connecting" | "connected") => void;
}) {
  const [availablePorts, setAvailablePorts] = useState<string[]>([]);
  const [selectedPort, setSelectedPort] = useState<string>("");
  const [selectedBaudRate, setSelectedBaudRate] = useState<string>("1000000");
  const [isLoadingPorts, setIsLoadingPorts] = useState<boolean>(false);
  const [connectionError, setConnectionError] = useState<string>("");
  const [logs, setLogs] = useState<string[]>(["[Ready] Waiting for connection..."]);

  const addLog = (message: string) => {
    const timestamp = new Date().toLocaleTimeString();
    setLogs(prev => [...prev, `[${timestamp}] ${message}`]);
  };

  const loadPorts = async () => {
    setIsLoadingPorts(true);
    setConnectionError("");
    addLog("Scanning for available serial ports...");
    
    try {
      const ports = await invoke<string[]>("list_serial_ports");
      setAvailablePorts(ports);
      addLog(`Found ${ports.length} serial port(s): ${ports.join(", ")}`);
      
      if (ports.length > 0 && !selectedPort) {
        setSelectedPort(ports[0]);
      }
    } catch (error) {
      const errorMsg = `Failed to list ports: ${error}`;
      setConnectionError(errorMsg);
      addLog(`❌ ${errorMsg}`);
    } finally {
      setIsLoadingPorts(false);
    }
  };

  const handleConnect = async () => {
    if (!selectedPort) {
      setConnectionError("Please select a port");
      return;
    }

    setConnectionStatus("connecting");
    setConnectionError("");
    addLog(`🔌 Connecting to ${selectedPort} at ${selectedBaudRate} baud...`);

    try {
      const result = await invoke<any>("connect_to_port", { port: selectedPort });
      setConnectionStatus("connected");
      addLog(`✅ Connected successfully to ${selectedPort}`);
      addLog(`📊 Connection info: ${JSON.stringify(result)}`);
    } catch (error) {
      setConnectionStatus("disconnected");
      const errorMsg = `Connection failed: ${error}`;
      setConnectionError(errorMsg);
      addLog(`❌ ${errorMsg}`);
    }
  };

  const handleDisconnect = async () => {
    setConnectionError("");
    addLog("🔌 Disconnecting...");

    try {
      await invoke("disconnect_from_port");
      setConnectionStatus("disconnected");
      addLog("✅ Disconnected successfully");
    } catch (error) {
      const errorMsg = `Disconnect failed: ${error}`;
      setConnectionError(errorMsg);
      addLog(`❌ ${errorMsg}`);
    }
  };

  const testConnection = async () => {
    if (connectionStatus !== "connected") {
      addLog("⚠️ Must be connected to test communication");
      return;
    }

    addLog("🧪 Testing servo communication...");
    try {
      const result = await invoke<any>("test_servo", { servoId: 2 });
      addLog(`✅ Servo test result: ${JSON.stringify(result)}`);
    } catch (error) {
      addLog(`❌ Servo test failed: ${error}`);
    }
  };

  // Load ports on component mount
  useEffect(() => {
    loadPorts();
  }, []);

  return (
    <div className="space-y-6">
      <div>
        <h2 className="text-lg font-medium text-gray-900">Serial Port Connection</h2>
        <p className="mt-1 text-sm text-gray-600">
          Configure and establish connection to the robot's serial communication port.
        </p>
      </div>
      
      <div className="bg-white shadow rounded-lg p-6">
        <h3 className="text-base font-medium text-gray-900 mb-4">Connection Settings</h3>
        
        {connectionError && (
          <div className="mb-4 p-3 bg-red-50 border border-red-200 rounded-md">
            <p className="text-red-800 text-sm">{connectionError}</p>
          </div>
        )}
        
        <div className="space-y-4">
          <div>
            <div className="flex justify-between items-center">
              <label className="block text-sm font-medium text-gray-700">Serial Port</label>
              <button
                onClick={loadPorts}
                disabled={isLoadingPorts}
                className="text-sm text-blue-600 hover:text-blue-800 disabled:opacity-50"
              >
                {isLoadingPorts ? "Scanning..." : "Refresh"}
              </button>
            </div>
            <select 
              value={selectedPort}
              onChange={(e) => setSelectedPort(e.target.value)}
              disabled={connectionStatus === "connecting" || connectionStatus === "connected"}
              className="mt-1 block w-full rounded-md border-gray-300 shadow-sm focus:border-blue-500 focus:ring-blue-500 disabled:opacity-50"
            >
              <option value="">Select a port...</option>
              {availablePorts.map((port) => (
                <option key={port} value={port}>{port}</option>
              ))}
            </select>
          </div>
          
          <div>
            <label className="block text-sm font-medium text-gray-700">Baud Rate</label>
            <select 
              value={selectedBaudRate}
              onChange={(e) => setSelectedBaudRate(e.target.value)}
              disabled={connectionStatus === "connecting" || connectionStatus === "connected"}
              className="mt-1 block w-full rounded-md border-gray-300 shadow-sm focus:border-blue-500 focus:ring-blue-500 disabled:opacity-50"
            >
              <option value="1000000">1,000,000</option>
              <option value="115200">115,200</option>
              <option value="57600">57,600</option>
              <option value="9600">9,600</option>
            </select>
          </div>
          
          <div className="flex space-x-3">
            <button
              onClick={handleConnect}
              disabled={connectionStatus === "connecting" || connectionStatus === "connected" || !selectedPort}
              className="px-4 py-2 bg-blue-600 text-white rounded-md hover:bg-blue-700 disabled:opacity-50"
            >
              {connectionStatus === "connecting" ? "Connecting..." : "Connect"}
            </button>
            <button
              onClick={handleDisconnect}
              disabled={connectionStatus === "disconnected" || connectionStatus === "connecting"}
              className="px-4 py-2 bg-red-600 text-white rounded-md hover:bg-red-700 disabled:opacity-50"
            >
              Disconnect
            </button>
            <button
              onClick={testConnection}
              disabled={connectionStatus !== "connected"}
              className="px-4 py-2 bg-green-600 text-white rounded-md hover:bg-green-700 disabled:opacity-50"
            >
              Test Communication
            </button>
          </div>
        </div>
      </div>
      
      <div className="bg-white shadow rounded-lg p-6">
        <h3 className="text-base font-medium text-gray-900 mb-4">Communication Log</h3>
        <div className="bg-gray-50 rounded p-4 h-64 overflow-y-auto font-mono text-sm">
          {logs.map((log, index) => (
            <div key={index} className="text-gray-800 mb-1">{log}</div>
          ))}
        </div>
      </div>
    </div>
  );
}

function ServoTab({ connectionStatus }: { connectionStatus: string }) {
  return (
    <div className="space-y-6">
      <div>
        <h2 className="text-lg font-medium text-gray-900">Servo Control</h2>
        <p className="mt-1 text-sm text-gray-600">
          Individual servo control and real-time monitoring (12 servos total).
        </p>
      </div>
      
      {connectionStatus !== "connected" ? (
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
                Please establish a serial connection first in the Connection tab.
              </p>
            </div>
          </div>
        </div>
      ) : (
        <div className="bg-white shadow rounded-lg p-6">
          <p className="text-gray-600">Servo control interface will be implemented in Stage 3.</p>
        </div>
      )}
    </div>
  );
}

function KinematicsTab() {
  return (
    <div className="space-y-6">
      <div>
        <h2 className="text-lg font-medium text-gray-900">Robot Kinematics</h2>
        <p className="mt-1 text-sm text-gray-600">
          High-level robot control, leg positioning, and coordinated movements.
        </p>
      </div>
      
      <div className="bg-white shadow rounded-lg p-6">
        <p className="text-gray-600">Robot kinematics interface will be implemented in Stage 4.</p>
      </div>
    </div>
  );
}

function DataTab() {
  return (
    <div className="space-y-6">
      <div>
        <h2 className="text-lg font-medium text-gray-900">Data Analysis</h2>
        <p className="mt-1 text-sm text-gray-600">
          Real-time graphing, data recording, and performance monitoring.
        </p>
      </div>
      
      <div className="bg-white shadow rounded-lg p-6">
        <p className="text-gray-600">Data analysis interface will be implemented in Stage 5.</p>
      </div>
    </div>
  );
}

function AboutTab() {
  return (
    <div className="space-y-6">
      <div>
        <h2 className="text-lg font-medium text-gray-900">About JaQ Robot Control</h2>
        <p className="mt-1 text-sm text-gray-600">
          Application information, development status, and system details.
        </p>
      </div>
      
      <div className="bg-white shadow rounded-lg p-6">
        <dl className="grid grid-cols-1 gap-x-4 gap-y-6 sm:grid-cols-2">
          <div>
            <dt className="text-sm font-medium text-gray-500">Version</dt>
            <dd className="mt-1 text-sm text-gray-900">0.1.0</dd>
          </div>
          <div>
            <dt className="text-sm font-medium text-gray-500">Framework</dt>
            <dd className="mt-1 text-sm text-gray-900">Tauri + React + TypeScript</dd>
          </div>
          <div>
            <dt className="text-sm font-medium text-gray-500">Backend</dt>
            <dd className="mt-1 text-sm text-gray-900">Rust with rustypot</dd>
          </div>
          <div>
            <dt className="text-sm font-medium text-gray-500">Current Stage</dt>
            <dd className="mt-1 text-sm text-gray-900">Stage 1: Foundation & Core Setup</dd>
          </div>
          <div className="sm:col-span-2">
            <dt className="text-sm font-medium text-gray-500">Description</dt>
            <dd className="mt-1 text-sm text-gray-900">
              Modern control application for JaQ quadruped robot with 12 Feetech SCS servos.
              Supports real-time servo control, robot kinematics, and data analysis.
            </dd>
          </div>
        </dl>
      </div>
    </div>
  );
}

export default App;
