import React, { useState, useEffect, useRef } from 'react';
import { LineChart, Line, XAxis, YAxis, CartesianGrid, Tooltip, Legend, ResponsiveContainer } from 'recharts';
import io from 'socket.io-client';
import './App.css';
import ThreeDVisualizer from './ThreeDVisualizer';

function App() {
  // State for orientation data
  const [orientation, setOrientation] = useState({ roll: 0, pitch: 0, yaw: 0 });
  // State for raw sensor data
  const [rawData, setRawData] = useState({ type: 0, values: [0, 0, 0] });
  // State for historical data for charts
  const [orientHistory, setOrientHistory] = useState([]);
  // State for Z position (0-50 cm)
  const [zPosition, setZPosition] = useState(0);
  // State for target IP address
  const [targetIp, setTargetIp] = useState('');
  // Socket reference
  const socketRef = useRef(null);
  
  // Effect for Socket.IO connection
  useEffect(() => {
    // Connect to the backend server
    socketRef.current = io(window.location.hostname + ':5000');

    // Listen for orientation updates
    socketRef.current.on('orientation', (data) => {
      setOrientation(data);
      
      // Update orientation history for charts (keeping last 20 points)
      setOrientHistory(prev => {
        const newHistory = [...prev, { ...data, time: Date.now() }];
        if (newHistory.length > 20) {
          return newHistory.slice(-20);
        }
        return newHistory;
      });
    });

    // Listen for raw IMU data
    socketRef.current.on('raw_datagram', (data) => {
      setRawData(data);
    });

    // Clean up socket connection on unmount
    return () => {
      if (socketRef.current) {
        socketRef.current.disconnect();
      }
    };
  }, []);

  // Effect for sending Z position updates
  useEffect(() => {
    const sendZPosition = () => {
      // Create a TCP socket to send Z position (in a real implementation)
      // Since we can't directly create TCP connections from browser,
      // we'll proxy this through our Socket.IO connection
      if (socketRef.current) {
        socketRef.current.emit('z_position', { z: zPosition, ip: targetIp });
      }
    };

    sendZPosition();
  }, [zPosition]);

  // Function to handle Z slider change
    // Function to handle IP address input change
  const handleIpChange = (e) => {
    setTargetIp(e.target.value);
  };

const handleZChange = (e) => {
    setZPosition(parseFloat(e.target.value));
  };

  // Function to format sensor type
  const formatSensorType = (type) => {
    switch(type) {
      case 1: return "Accelerometer";
      case 2: return "Gyroscope";
      case 3: return "Magnetometer";
      default: return "Unknown";
    }
  };

  return (
    <div className="app-container">
      <header className="app-header">
        <h1>IMU + Video Dashboard</h1>
      </header>
      
      <div className="dashboard-layout">
        {/* Left panel - Orientation and Controls */}
        <div className="panel left-panel">
          <div className="orientation-display">
            <h2>Orientation</h2>
            <div className="orientation-values">
              <div className="orientation-value">
                <div className="orientation-label">Roll</div>
                <div className="orientation-number">{orientation.roll.toFixed(2)}°</div>
                <div className="orientation-bar">
                  <div className="orientation-bar-fill" style={{ width: `${(orientation.roll % 360) / 3.6}%` }}></div>
                </div>
              </div>
              <div className="orientation-value">
                <div className="orientation-label">Pitch</div>
                <div className="orientation-number">{orientation.pitch.toFixed(2)}°</div>
                <div className="orientation-bar">
                  <div className="orientation-bar-fill" style={{ width: `${(orientation.pitch % 360) / 3.6}%` }}></div>
                </div>
              </div>
              <div className="orientation-value">
                <div className="orientation-label">Yaw</div>
                <div className="orientation-number">{orientation.yaw.toFixed(2)}°</div>
                <div className="orientation-bar">
                  <div className="orientation-bar-fill" style={{ width: `${(orientation.yaw % 360) / 3.6}%` }}></div>
                </div>
              </div>
            </div>
          </div>
          
          <div className="z-control">
            <h2>Z Position Control</h2>
            <div className="slider-container">
              <input 
                type="range" 
                min="0" 
                max="50" 
                step="0.1" 
                value={zPosition}
                onChange={handleZChange}
                className="z-slider"
              />
              <div className="z-value">{zPosition.toFixed(1)} cm</div>
              <input
                type="text"
                placeholder="Target IP e.g. 192.168.1.10"
                value={targetIp}
                onChange={handleIpChange}
                className="ip-input"
              />
            </div>
          </div>
          
          <div className="sensor-data">
            <h2>Raw Sensor Data</h2>
            <div className="sensor-type">{formatSensorType(rawData.type)}</div>
            <div className="sensor-values">
              <div className="sensor-value">X: {rawData.values[0]?.toFixed(4) || 0}</div>
              <div className="sensor-value">Y: {rawData.values[1]?.toFixed(4) || 0}</div>
              <div className="sensor-value">Z: {rawData.values[2]?.toFixed(4) || 0}</div>
            </div>
          </div>
        </div>
        
        {/* Right panel - Video and Charts */}
        <div className="panel right-panel">
          <div className="video-container">
            <h2>Video Feed</h2>
            <div className="video-frame">
              <img src="/video_feed" alt="Video Stream" />
            </div>
          </div>
          
          <div className="visualizer-section">
            <h2>3D Orientation</h2>
            <div className="visualizer-wrapper">
              <ThreeDVisualizer orientation={orientation} zPosition={zPosition} />
            </div>
          </div>
          
          <div className="chart-container">
            <h2>Orientation History</h2>
            <ResponsiveContainer width="100%" height={200}>
              <LineChart data={orientHistory}>
                <CartesianGrid strokeDasharray="3 3" />
                <XAxis dataKey="time" tick={false} />
                <YAxis domain={[0, 360]} />
                <Tooltip formatter={(value) => value.toFixed(2) + '°'} />
                <Legend />
                <Line type="monotone" dataKey="roll" stroke="#8884d8" dot={false} />
                <Line type="monotone" dataKey="pitch" stroke="#82ca9d" dot={false} />
                <Line type="monotone" dataKey="yaw" stroke="#ffc658" dot={false} />
              </LineChart>
            </ResponsiveContainer>
          </div>
        </div>
      </div>
      
      <footer className="app-footer">
        <div>IMU UDP: 0.0.0.0:5005 | Video UDP: 0.0.0.0:5006 | HTTP/Socket.IO: 0.0.0.0:5000</div>
      </footer>
    </div>
  );
}

export default App;