import { useEffect, useRef, useState } from 'react'
import { io } from 'socket.io-client'
import { Canvas, useFrame } from '@react-three/fiber'
import * as THREE from 'three'

const socket = io(window.location.origin, { transports:['websocket'] })

function OrientationAxes({ orientation }) {
  const groupRef = useRef()

  useFrame(() => {
    if (!groupRef.current) return
    groupRef.current.rotation.set(
      THREE.MathUtils.degToRad(orientation.roll),
      THREE.MathUtils.degToRad(orientation.pitch),
      THREE.MathUtils.degToRad(orientation.yaw)
    )
  })

  const axes = new THREE.AxesHelper(2)
  return (
    <group ref={groupRef}>
      <primitive object={axes} />
    </group>
  )
}

export default function App() {
  // include z in initial state
  const [orientation, setOrientation] = useState({
    roll: 0,
    pitch: 0,
    yaw: 0,
    z: 0
  })
  const [logLines, setLogLines] = useState([])

  useEffect(() => {
    socket.on('orientation', setOrientation)
    socket.on('raw_datagram', data => {
      const ts = new Date().toLocaleTimeString()
      const line = `${ts} | type=${data.type} | values=${JSON.stringify(data.values)} | altitude=${data.altitude.toFixed(1)} | raw=${data.raw}`
      setLogLines(l => [line, ...l].slice(0, 200))
    })
    return () => {
      socket.off('orientation')
      socket.off('raw_datagram')
    }
  }, [])

  return (
    <div style={{ display: 'flex', height: '100vh', gap: 8, padding: 8, boxSizing: 'border-box' }}>
      {/* Video */}
      <div style={{ flex: 1, minWidth: 0 }}>
        <h3>Live Video</h3>
        <img
          src="/video_feed"
          style={{ width: '100%', aspectRatio: '4/3', borderRadius: 8, background: '#000' }}
        />
      </div>

      {/* Orientation */}
      <div style={{ flex: 1, minWidth: 0 }}>
        <h3>Orientation</h3>
        <Canvas style={{ background: '#222', height: '60%', borderRadius: 8 }}>
          <ambientLight />
          <OrientationAxes orientation={orientation} />
        </Canvas>
        {/* Altitude display */}
        <h4>Altitude: {orientation.z.toFixed(1)} cm</h4>
        <pre style={{ fontSize: 14 }}>
          {JSON.stringify(orientation, null, 2)}
        </pre>
      </div>

      {/* Log */}
      <div style={{ flex: 1, minWidth: 0 }}>
        <h3>Raw Datagram Log</h3>
        <textarea
          readOnly
          value={logLines.join('\n')}
          style={{
            width: '100%',
            height: 'calc(100% - 26px)',
            background: '#000',
            color: '#0f0',
            fontSize: 12,
            resize: 'none',
            borderRadius: 4,
            padding: 4
          }}
        />
      </div>
    </div>
  )
}
