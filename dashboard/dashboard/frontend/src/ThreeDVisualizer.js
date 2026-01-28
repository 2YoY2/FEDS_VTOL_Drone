import React from 'react';
import { useEffect, useState, useRef } from 'react';
import './ThreeDVisualizer.css';

function ThreeDVisualizer({ orientation, zPosition }) {
  const canvasRef = useRef(null);
  const [isInitialized, setIsInitialized] = useState(false);
  
  // Initialize 3D scene once on mount
  useEffect(() => {
    if (!canvasRef.current || isInitialized) return;
    
    const canvas = canvasRef.current;
    const ctx = canvas.getContext('2d');
    setIsInitialized(true);
    
    // Set canvas size
    canvas.width = canvas.clientWidth;
    canvas.height = canvas.clientHeight;
    
    // Handle window resize
    const handleResize = () => {
      canvas.width = canvas.clientWidth;
      canvas.height = canvas.clientHeight;
      drawScene(orientation, zPosition);
    };
    
    window.addEventListener('resize', handleResize);
    
    return () => {
      window.removeEventListener('resize', handleResize);
    };
  }, [isInitialized]);
  
  // Update scene when orientation or Z position changes
  useEffect(() => {
    if (!canvasRef.current || !isInitialized) return;
    drawScene(orientation, zPosition);
  }, [orientation, zPosition, isInitialized]);
  
  // Draw the 3D visualization
  const drawScene = (orient, z) => {
    const canvas = canvasRef.current;
    const ctx = canvas.getContext('2d');
    const { width, height } = canvas;
    
    // Clear canvas
    ctx.clearRect(0, 0, width, height);
    
    // Set center point
    const centerX = width / 2;
    const centerY = height / 2;
    
    // Convert degrees to radians
    const rollRad = (orient.roll || 0) * Math.PI / 180;
    const pitchRad = (orient.pitch || 0) * Math.PI / 180;
    const yawRad = (orient.yaw || 0) * Math.PI / 180;
    
    // Calculate size based on Z position (perspective effect)
    const baseSize = Math.min(width, height) * 0.3;
    const zFactor = 1 - (z / 100); // Scale factor based on Z (0-50cm)
    const size = baseSize * Math.max(0.2, zFactor);
    
    // Draw IMU representation (cuboid)
    drawCuboid(ctx, centerX, centerY, size, rollRad, pitchRad, yawRad);
    
    // Draw Z position indicator
    drawZPositionIndicator(ctx, z, width, height);
  };
  
  // Draw a 3D cuboid with rotation
  const drawCuboid = (ctx, centerX, centerY, size, roll, pitch, yaw) => {
    // Define cuboid vertices (normalized)
    const vertices = [
      { x: -1, y: -1, z: -0.5 }, // 0: bottom-left-back
      { x:  1, y: -1, z: -0.5 }, // 1: bottom-right-back
      { x:  1, y:  1, z: -0.5 }, // 2: top-right-back
      { x: -1, y:  1, z: -0.5 }, // 3: top-left-back
      { x: -1, y: -1, z:  0.5 }, // 4: bottom-left-front
      { x:  1, y: -1, z:  0.5 }, // 5: bottom-right-front
      { x:  1, y:  1, z:  0.5 }, // 6: top-right-front
      { x: -1, y:  1, z:  0.5 }  // 7: top-left-front
    ];
    
    // Define edges by connecting vertices
    const edges = [
      [0, 1], [1, 2], [2, 3], [3, 0], // back face
      [4, 5], [5, 6], [6, 7], [7, 4], // front face
      [0, 4], [1, 5], [2, 6], [3, 7]  // connecting edges
    ];
    
    // Define faces for solid rendering
    const faces = [
      { vertices: [0, 1, 2, 3], color: '#3498db', label: 'BACK' },   // Back face
      { vertices: [4, 5, 6, 7], color: '#2ecc71', label: 'FRONT' },  // Front face
      { vertices: [0, 1, 5, 4], color: '#e74c3c', label: 'BOTTOM' }, // Bottom face
      { vertices: [2, 3, 7, 6], color: '#f39c12', label: 'TOP' },    // Top face
      { vertices: [0, 3, 7, 4], color: '#9b59b6', label: 'LEFT' },   // Left face
      { vertices: [1, 2, 6, 5], color: '#1abc9c', label: 'RIGHT' }   // Right face
    ];
    
    // Apply rotations to all vertices
    const transformedVertices = vertices.map(v => {
      // Apply roll (X-axis rotation)
      let y1 = v.y * Math.cos(roll) - v.z * Math.sin(roll);
      let z1 = v.y * Math.sin(roll) + v.z * Math.cos(roll);
      
      // Apply pitch (Y-axis rotation)
      let x2 = v.x * Math.cos(pitch) + z1 * Math.sin(pitch);
      let z2 = -v.x * Math.sin(pitch) + z1 * Math.cos(pitch);
      
      // Apply yaw (Z-axis rotation)
      let x3 = x2 * Math.cos(yaw) - y1 * Math.sin(yaw);
      let y3 = x2 * Math.sin(yaw) + y1 * Math.cos(yaw);
      
      // Scale and project to 2D
      return {
        x: centerX + x3 * size,
        y: centerY + y3 * size,
        z: z2
      };
    });
    
    // Sort faces by depth (simple painter's algorithm)
    const sortedFaces = [...faces].sort((a, b) => {
      const aDepth = a.vertices.reduce((sum, vIdx) => sum + transformedVertices[vIdx].z, 0) / a.vertices.length;
      const bDepth = b.vertices.reduce((sum, vIdx) => sum + transformedVertices[vIdx].z, 0) / b.vertices.length;
      return aDepth - bDepth; // Draw from back to front
    });
    
    // Draw faces
    sortedFaces.forEach(face => {
      ctx.beginPath();
      ctx.moveTo(transformedVertices[face.vertices[0]].x, transformedVertices[face.vertices[0]].y);
      
      for (let i = 1; i < face.vertices.length; i++) {
        ctx.lineTo(transformedVertices[face.vertices[i]].x, transformedVertices[face.vertices[i]].y);
      }
      
      ctx.closePath();
      ctx.fillStyle = face.color + '80'; // Add transparency
      ctx.strokeStyle = face.color;
      ctx.lineWidth = 2;
      ctx.fill();
      ctx.stroke();
      
      // Add face label
      const avgX = face.vertices.reduce((sum, vIdx) => sum + transformedVertices[vIdx].x, 0) / face.vertices.length;
      const avgY = face.vertices.reduce((sum, vIdx) => sum + transformedVertices[vIdx].y, 0) / face.vertices.length;
      
      ctx.fillStyle = '#ffffff';
      ctx.font = '10px Arial';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(face.label, avgX, avgY);
    });
    
    // Draw coordinate axes
    const axisLength = size * 1.5;
    
    // X-axis (Red)
    ctx.beginPath();
    ctx.moveTo(centerX, centerY);
    ctx.lineTo(centerX + axisLength, centerY);
    ctx.strokeStyle = '#e74c3c';
    ctx.lineWidth = 2;
    ctx.stroke();
    ctx.fillText('X', centerX + axisLength + 10, centerY);
    
    // Y-axis (Green)
    ctx.beginPath();
    ctx.moveTo(centerX, centerY);
    ctx.lineTo(centerX, centerY - axisLength);
    ctx.strokeStyle = '#2ecc71';
    ctx.lineWidth = 2;
    ctx.stroke();
    ctx.fillText('Y', centerX, centerY - axisLength - 10);
    
    // Z-axis (Blue)
    ctx.beginPath();
    ctx.moveTo(centerX, centerY);
    ctx.lineTo(centerX - axisLength * 0.5, centerY + axisLength * 0.5);
    ctx.strokeStyle = '#3498db';
    ctx.lineWidth = 2;
    ctx.stroke();
    ctx.fillText('Z', centerX - axisLength * 0.5 - 10, centerY + axisLength * 0.5 + 10);
  };
  
  // Draw Z position indicator
  const drawZPositionIndicator = (ctx, z, width, height) => {
    const zPercentage = z / 50; // 0 to 1 scale
    
    ctx.fillStyle = 'rgba(255, 255, 255, 0.3)';
    ctx.fillRect(10, height - 30, width - 20, 20);
    
    const indicatorWidth = (width - 20) * zPercentage;
    ctx.fillStyle = 'rgba(46, 204, 113, 0.7)';
    ctx.fillRect(10, height - 30, indicatorWidth, 20);
    
    ctx.fillStyle = '#ffffff';
    ctx.font = '12px Arial';
    ctx.textAlign = 'left';
    ctx.fillText(`Z: ${z.toFixed(1)} cm`, 15, height - 16);
  };
  
  return (
    <div className="visualizer-container">
      <canvas ref={canvasRef} className="visualizer-canvas"></canvas>
    </div>
  );
}

export default ThreeDVisualizer;