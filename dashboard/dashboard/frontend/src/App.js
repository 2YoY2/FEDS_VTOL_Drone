// App.js - Professional Drone Management Dashboard
import React, { useState, useEffect, useRef, useCallback } from 'react';
import io from 'socket.io-client';
import { MapContainer, TileLayer, Marker, Popup, Circle } from 'react-leaflet';
import 'leaflet/dist/leaflet.css';
import './App.css';

// Icons and components would normally be separate files
const DroneIcon = () => (
  <svg width="24" height="24" viewBox="0 0 24 24" fill="currentColor">
    <path d="M12 2L13.5 8.5L20 7L18.5 13.5L12 12L5.5 13.5L4 7L10.5 8.5L12 2Z"/>
  </svg>
);

const BatteryIcon = ({ percentage, isCharging }) => (
  <div className={`battery-icon ${percentage < 20 ? 'low' : ''} ${isCharging ? 'charging' : ''}`}>
    <div className="battery-shell">
      <div className="battery-level" style={{width: `${percentage}%`}}></div>
      <div className="battery-tip"></div>
    </div>
    {isCharging && <span className="charging-indicator">⚡</span>}
    <span className="battery-text">{percentage}%</span>
  </div>
);

const ConnectionStatus = ({ isConnected, lastSeen }) => {
  const getStatusText = () => {
    if (!isConnected) {
      if (lastSeen) {
        const diff = Date.now() - new Date(lastSeen).getTime();
        const seconds = Math.floor(diff / 1000);
        return `Offline (${seconds}s ago)`;
      }
      return 'Never connected';
    }
    return 'Online';
  };

  return (
    <div className={`connection-status ${isConnected ? 'online' : 'offline'}`}>
      <div className="status-indicator"></div>
      <span>{getStatusText()}</span>
    </div>
  );
};

const DroneCard = ({ drone, onSelectDrone, onCommand, isSelected }) => {
  const [targetAltitude, setTargetAltitude] = useState(drone.target_altitude || 0);

  const handleAltitudeCommand = () => {
    onCommand(drone.id, 'set_altitude', { altitude: targetAltitude });
  };

  const handleEmergencyStop = () => {
    if (window.confirm(`Emergency stop ${drone.name}? This will set altitude to 0.`)) {
      onCommand(drone.id, 'emergency_stop');
    }
  };

  return (
    <div className={`drone-card ${isSelected ? 'selected' : ''} ${drone.fire_detected ? 'fire-alert' : ''}`}>
      <div className="drone-header">
        <div className="drone-title">
          <DroneIcon />
          <h3>{drone.name}</h3>
          <span className="drone-id">({drone.id})</span>
        </div>
        <ConnectionStatus 
          isConnected={drone.is_connected} 
          lastSeen={drone.last_seen}
        />
      </div>

      {drone.fire_detected && (
        <div className="fire-alert-banner">
          🔥 FIRE DETECTED! 🔥
        </div>
      )}

      <div className="drone-stats">
        <div className="stat-row">
          <BatteryIcon 
            percentage={drone.battery?.percentage || 0}
            isCharging={drone.battery?.is_charging || false}
          />
          <div className="battery-details">
            <div>{drone.battery?.voltage?.toFixed(1) || 0}V</div>
            <div>{drone.battery?.remaining_time || 0}min</div>
          </div>
        </div>

        <div className="stat-grid">
          <div className="stat">
            <label>Altitude</label>
            <span>{drone.altitude?.toFixed(1) || 0} cm</span>
          </div>
          <div className="stat">
            <label>Target Alt</label>
            <span>{drone.target_altitude?.toFixed(1) || 0} cm</span>
          </div>
          <div className="stat">
            <label>Roll</label>
            <span>{drone.orientation?.roll?.toFixed(1) || 0}°</span>
          </div>
          <div className="stat">
            <label>Pitch</label>
            <span>{drone.orientation?.pitch?.toFixed(1) || 0}°</span>
          </div>
          <div className="stat">
            <label>Yaw</label>
            <span>{drone.orientation?.yaw?.toFixed(1) || 0}°</span>
          </div>
        </div>

        <div className="gps-info">
          <div className="stat">
            <label>GPS</label>
            <span>
              {drone.gps?.latitude?.toFixed(6) || 0}, {drone.gps?.longitude?.toFixed(6) || 0}
            </span>
          </div>
          <div className="stat">
            <label>GPS Alt</label>
            <span>{drone.gps?.altitude?.toFixed(1) || 0} m</span>
          </div>
        </div>

        <div className="motor-rpm">
          <label>Motor RPM</label>
          <div className="rpm-grid">
            {(drone.motor_rpm || [0, 0, 0]).map((rpm, index) => (
              <div key={index} className="rpm-value">
                M{index + 1}: {rpm}
              </div>
            ))}
          </div>
        </div>
      </div>

      <div className="drone-controls">
        <div className="altitude-control">
          <label>Set Altitude (cm):</label>
          <div className="input-group">
            <input
              type="number"
              value={targetAltitude}
              onChange={(e) => setTargetAltitude(Number(e.target.value))}
              min="0"
              max="1000"
              step="10"
            />
            <button 
              onClick={handleAltitudeCommand}
              disabled={!drone.is_connected}
              className="btn-primary"
            >
              Set
            </button>
          </div>
        </div>

        <div className="emergency-controls">
          <button 
            onClick={handleEmergencyStop}
            disabled={!drone.is_connected}
            className="btn-emergency"
          >
            Emergency Stop
          </button>
        </div>
      </div>

      <div className="drone-actions">
        <button 
          onClick={() => onSelectDrone(drone.id)}
          className="btn-secondary"
        >
          {isSelected ? 'Hide Details' : 'View Details'}
        </button>
      </div>
    </div>
  );
};

const DroneDetailsModal = ({ drone, onClose }) => {
  if (!drone) return null;

  return (
    <div className="modal-overlay" onClick={onClose}>
      <div className="modal-content" onClick={(e) => e.stopPropagation()}>
        <div className="modal-header">
          <h2>{drone.name} - Detailed View</h2>
          <button onClick={onClose} className="close-btn">×</button>
        </div>
        
        <div className="modal-body">
          <div className="details-grid">
            <div className="detail-section">
              <h3>Status</h3>
              <div className="detail-item">
                <label>IP Address:</label>
                <span>{drone.ip}</span>
              </div>
              <div className="detail-item">
                <label>Connection:</label>
                <ConnectionStatus 
                  isConnected={drone.is_connected} 
                  lastSeen={drone.last_seen}
                />
              </div>
              <div className="detail-item">
                <label>Fire Detection:</label>
                <span className={drone.fire_detected ? 'alert' : 'normal'}>
                  {drone.fire_detected ? '🔥 FIRE DETECTED' : '✅ Clear'}
                </span>
              </div>
            </div>

            <div className="detail-section">
              <h3>Battery</h3>
              <BatteryIcon 
                percentage={drone.battery?.percentage || 0}
                isCharging={drone.battery?.is_charging || false}
              />
              <div className="detail-item">
                <label>Voltage:</label>
                <span>{drone.battery?.voltage?.toFixed(2) || 0} V</span>
              </div>
              <div className="detail-item">
                <label>Current:</label>
                <span>{drone.battery?.current?.toFixed(2) || 0} A</span>
              </div>
              <div className="detail-item">
                <label>Remaining:</label>
                <span>{drone.battery?.remaining_time || 0} minutes</span>
              </div>
            </div>

            <div className="detail-section">
              <h3>Orientation</h3>
              <div className="orientation-display">
                <div className="attitude-indicator">
                  <div 
                    className="horizon-line"
                    style={{
                      transform: `rotate(${-drone.orientation?.roll || 0}deg) translateY(${(drone.orientation?.pitch || 0) * 2}px)`
                    }}
                  ></div>
                  <div className="aircraft-symbol">✈</div>
                </div>
                <div className="orientation-values">
                  <div>Roll: {drone.orientation?.roll?.toFixed(1) || 0}°</div>
                  <div>Pitch: {drone.orientation?.pitch?.toFixed(1) || 0}°</div>
                  <div>Yaw: {drone.orientation?.yaw?.toFixed(1) || 0}°</div>
                </div>
              </div>
            </div>

            <div className="detail-section">
              <h3>Position</h3>
              <div className="detail-item">
                <label>Altitude (Ultrasonic):</label>
                <span>{drone.altitude?.toFixed(1) || 0} cm</span>
              </div>
              <div className="detail-item">
                <label>GPS Coordinates:</label>
                <span>
                  {drone.gps?.latitude?.toFixed(6) || 0}, {drone.gps?.longitude?.toFixed(6) || 0}
                </span>
              </div>
              <div className="detail-item">
                <label>GPS Altitude:</label>
                <span>{drone.gps?.altitude?.toFixed(1) || 0} m</span>
              </div>
              <div className="detail-item">
                <label>GPS Accuracy:</label>
                <span>{drone.gps?.accuracy?.toFixed(1) || 0} m</span>
              </div>
            </div>
          </div>

          <div className="video-section">
            <h3>Live Video Feed</h3>
            <div className="video-container">
              <img 
                src={`/api/drones/${drone.id}/video`}
                alt={`${drone.name} live feed`}
                className="live-video"
                onError={(e) => {
                  e.target.src = 'data:image/svg+xml;base64,PHN2ZyB3aWR0aD0iNjQwIiBoZWlnaHQ9IjQ4MCIgeG1sbnM9Imh0dHA6Ly93d3cudzMub3JnLzIwMDAvc3ZnIj48cmVjdCB3aWR0aD0iMTAwJSIgaGVpZ2h0PSIxMDAlIiBmaWxsPSIjY2NjIi8+PHRleHQgeD0iNTAlIiB5PSI1MCUiIGZvbnQtZmFtaWx5PSJBcmlhbCwgc2Fucy1zZXJpZiIgZm9udC1zaXplPSIxOCIgZmlsbD0iIzk5OSIgdGV4dC1hbmNob3I9Im1pZGRsZSIgZHk9Ii4zZW0iPk5vIFZpZGVvIEF2YWlsYWJsZTwvdGV4dD48L3N2Zz4=';
                }}
              />
            </div>
          </div>
        </div>
      </div>
    </div>
  );
};

const AddDroneModal = ({ isOpen, onClose, onAdd }) => {
  const [formData, setFormData] = useState({
    id: '',
    name: '',
    ip: ''
  });

  const handleSubmit = (e) => {
    e.preventDefault();
    onAdd(formData);
    setFormData({ id: '', name: '', ip: '' });
    onClose();
  };

  if (!isOpen) return null;

  return (
    <div className="modal-overlay" onClick={onClose}>
      <div className="modal-content" onClick={(e) => e.stopPropagation()}>
        <div className="modal-header">
          <h2>Add New Drone</h2>
          <button onClick={onClose} className="close-btn">×</button>
        </div>
        
        <form onSubmit={handleSubmit} className="modal-body">
          <div className="form-group">
            <label>Drone ID:</label>
            <input
              type="text"
              value={formData.id}
              onChange={(e) => setFormData({...formData, id: e.target.value})}
              placeholder="e.g., drone_001"
              required
            />
          </div>
          
          <div className="form-group">
            <label>Drone Name:</label>
            <input
              type="text"
              value={formData.name}
              onChange={(e) => setFormData({...formData, name: e.target.value})}
              placeholder="e.g., Alpha Squadron"
              required
            />
          </div>
          
          <div className="form-group">
            <label>IP Address:</label>
            <input
              type="text"
              value={formData.ip}
              onChange={(e) => setFormData({...formData, ip: e.target.value})}
              placeholder="e.g., 192.168.137.100"
              pattern="^(?:[0-9]{1,3}\.){3}[0-9]{1,3}$"
              required
            />
          </div>
          
          <div className="form-actions">
            <button type="button" onClick={onClose} className="btn-secondary">
              Cancel
            </button>
            <button type="submit" className="btn-primary">
              Add Drone
            </button>
          </div>
        </form>
      </div>
    </div>
  );
};

const MapView = ({ drones, selectedDroneId }) => {
  const defaultCenter = [34.0522, -6.8350]; // Rabat, Morocco

  return (
    <div className="map-container">
      <MapContainer center={defaultCenter} zoom={13} className="map">
        <TileLayer
          url="https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png"
          attribution='&copy; <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a> contributors'
        />
        
        {drones.map(drone => {
          if (!drone.gps || (drone.gps.latitude === 0 && drone.gps.longitude === 0)) {
            return null;
          }
          
          const position = [drone.gps.latitude, drone.gps.longitude];
          const isSelected = drone.id === selectedDroneId;
          
          return (
            <React.Fragment key={drone.id}>
              <Marker position={position}>
                <Popup>
                  <div className="map-popup">
                    <h4>{drone.name}</h4>
                    <p>ID: {drone.id}</p>
                    <p>Altitude: {drone.altitude?.toFixed(1) || 0} cm</p>
                    <p>Battery: {drone.battery?.percentage || 0}%</p>
                    <p>Status: {drone.is_connected ? 'Online' : 'Offline'}</p>
                    {drone.fire_detected && (
                      <p className="fire-warning">🔥 FIRE DETECTED</p>
                    )}
                  </div>
                </Popup>
              </Marker>
              
              {isSelected && (
                <Circle
                  center={position}
                  radius={50}
                  pathOptions={{ color: 'blue', fillColor: 'blue', fillOpacity: 0.1 }}
                />
              )}
              
              {drone.fire_detected && (
                <Circle
                  center={position}
                  radius={100}
                  pathOptions={{ color: 'red', fillColor: 'red', fillOpacity: 0.3 }}
                />
              )}
            </React.Fragment>
          );
        })}
      </MapContainer>
    </div>
  );
};

const AlertPanel = ({ alerts }) => {
  if (!alerts.length) return null;

  return (
    <div className="alert-panel">
      <h3>🚨 Active Alerts</h3>
      <div className="alerts-list">
        {alerts.map((alert, index) => (
          <div key={index} className={`alert alert-${alert.type}`}>
            <div className="alert-icon">
              {alert.type === 'fire' && '🔥'}
              {alert.type === 'battery' && '🔋'}
              {alert.type === 'connection' && '📡'}
            </div>
            <div className="alert-content">
              <div className="alert-title">{alert.title}</div>
              <div className="alert-message">{alert.message}</div>
              <div className="alert-time">{new Date(alert.timestamp).toLocaleTimeString()}</div>
            </div>
          </div>
        ))}
      </div>
    </div>
  );
};

// Main App Component
const App = () => {
  const [drones, setDrones] = useState([]);
  const [selectedDroneId, setSelectedDroneId] = useState(null);
  const [showAddDrone, setShowAddDrone] = useState(false);
  const [alerts, setAlerts] = useState([]);
  const [socket, setSocket] = useState(null);
  const [connectionStatus, setConnectionStatus] = useState('disconnected');

  // Initialize socket connection
  useEffect(() => {
    const newSocket = io(`http://${window.location.hostname}:5000`);
    
    newSocket.on('connect', () => {
      console.log('Connected to server');
      setConnectionStatus('connected');
    });

    newSocket.on('disconnect', () => {
      console.log('Disconnected from server');
      setConnectionStatus('disconnected');
    });

    newSocket.on('drone_list_update', (data) => {
      setDrones(data.drones);
    });

    newSocket.on('drone_telemetry', (data) => {
      // Real-time telemetry updates would be handled here
      console.log('Telemetry:', data);
    });

    newSocket.on('fire_alert', (data) => {
      const alert = {
        type: 'fire',
        title: 'Fire Detected!',
        message: `Fire detected on ${data.drone_name} (${data.fire_count} fire(s))`,
        timestamp: Date.now(),
        droneId: data.drone_id
      };
      
      setAlerts(prev => [alert, ...prev.slice(0, 9)]); // Keep last 10 alerts
      
      // Browser notification if permission granted
      if (Notification.permission === 'granted') {
        new Notification('🔥 Fire Detected!', {
          body: alert.message,
          icon: '/fire-icon.png'
        });
      }
    });

    newSocket.on('command_success', (data) => {
      console.log('Command successful:', data);
    });

    newSocket.on('command_error', (data) => {
      console.error('Command error:', data);
      alert(`Command failed: ${data.error}`);
    });

    setSocket(newSocket);

    return () => newSocket.close();
  }, []);

  // Request notification permission
  useEffect(() => {
    if (Notification.permission === 'default') {
      Notification.requestPermission();
    }
  }, []);

  // Monitor battery levels and connection status
  useEffect(() => {
    const newAlerts = [];
    
    drones.forEach(drone => {
      // Battery alerts
      if (drone.battery?.percentage < 20 && drone.is_connected) {
        newAlerts.push({
          type: 'battery',
          title: 'Low Battery',
          message: `${drone.name} battery at ${drone.battery.percentage}%`,
          timestamp: Date.now(),
          droneId: drone.id
        });
      }
      
      // Connection alerts
      if (!drone.is_connected) {
        newAlerts.push({
          type: 'connection',
          title: 'Connection Lost',
          message: `Lost connection to ${drone.name}`,
          timestamp: Date.now(),
          droneId: drone.id
        });
      }
    });
    
    if (newAlerts.length > 0) {
      setAlerts(prev => [...newAlerts, ...prev].slice(0, 10));
    }
  }, [drones]);

  const handleAddDrone = async (droneData) => {
    try {
      const response = await fetch('/api/drones', {
        method: 'POST',
        headers: {
          'Content-Type': 'application/json',
        },
        body: JSON.stringify(droneData),
      });
      
      const result = await response.json();
      
      if (result.success) {
        console.log('Drone added successfully');
      } else {
        alert(`Failed to add drone: ${result.error}`);
      }
    } catch (error) {
      console.error('Error adding drone:', error);
      alert('Failed to add drone');
    }
  };

  const handleRemoveDrone = async (droneId) => {
    if (!window.confirm('Are you sure you want to remove this drone?')) {
      return;
    }
    
    try {
      const response = await fetch(`/api/drones/${droneId}`, {
        method: 'DELETE',
      });
      
      const result = await response.json();
      
      if (result.success) {
        console.log('Drone removed successfully');
        if (selectedDroneId === droneId) {
          setSelectedDroneId(null);
        }
      } else {
        alert(`Failed to remove drone: ${result.error}`);
      }
    } catch (error) {
      console.error('Error removing drone:', error);
      alert('Failed to remove drone');
    }
  };

  const handleCommand = (droneId, command, params = {}) => {
    if (socket) {
      socket.emit('send_command', {
        drone_id: droneId,
        command,
        params
      });
    }
  };

  const selectedDrone = drones.find(d => d.id === selectedDroneId);
  const connectedDrones = drones.filter(d => d.is_connected).length;
  const fireAlerts = drones.filter(d => d.fire_detected).length;

  return (
    <div className="app">
      <header className="app-header">
        <div className="header-content">
          <h1>🚁 Professional Drone Management System</h1>
          <div className="header-stats">
            <div className="stat">
              <label>Connection:</label>
              <span className={`status ${connectionStatus}`}>
                {connectionStatus === 'connected' ? '🟢 Online' : '🔴 Offline'}
              </span>
            </div>
            <div className="stat">
              <label>Drones:</label>
              <span>{connectedDrones}/{drones.length} Online</span>
            </div>
            {fireAlerts > 0 && (
              <div className="stat fire-alert">
                <label>🔥 Fire Alerts:</label>
                <span>{fireAlerts}</span>
              </div>
            )}
          </div>
        </div>
      </header>

      <div className="app-content">
        <div className="sidebar">
          <div className="sidebar-header">
            <h2>Drone Fleet</h2>
            <button 
              onClick={() => setShowAddDrone(true)}
              className="btn-primary"
            >
              + Add Drone
            </button>
          </div>
          
          <AlertPanel alerts={alerts} />
          
          <div className="drone-list">
            {drones.map(drone => (
              <DroneCard
                key={drone.id}
                drone={drone}
                isSelected={selectedDroneId === drone.id}
                onSelectDrone={(id) => setSelectedDroneId(id === selectedDroneId ? null : id)}
                onCommand={handleCommand}
              />
            ))}
            
            {drones.length === 0 && (
              <div className="empty-state">
                <p>No drones registered</p>
                <button 
                  onClick={() => setShowAddDrone(true)}
                  className="btn-primary"
                >
                  Add Your First Drone
                </button>
              </div>
            )}
          </div>
        </div>

        <div className="main-content">
          <MapView 
            drones={drones} 
            selectedDroneId={selectedDroneId}
          />
        </div>
      </div>

      <AddDroneModal
        isOpen={showAddDrone}
        onClose={() => setShowAddDrone(false)}
        onAdd={handleAddDrone}
      />

      <DroneDetailsModal
        drone={selectedDrone}
        onClose={() => setSelectedDroneId(null)}
      />
    </div>
  );
};

export default App;