import { useEffect, useMemo, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import * as THREE from 'three';
import type { EngineeringOverlays, TrajectoryPoint } from '../types';
import { simulationBuffers } from '../store/simulationStore';

const MAX_RENDER_POINTS = 600;

interface PreallocatedTrack {
  geometry: THREE.BufferGeometry;
  material: THREE.LineBasicMaterial;
  array: Float32Array;
  lineObject: THREE.Line;
}

function createTrack(color: string): PreallocatedTrack {
  const geometry = new THREE.BufferGeometry();
  const array = new Float32Array(MAX_RENDER_POINTS * 3);
  const attr = new THREE.BufferAttribute(array, 3);
  attr.setUsage(THREE.DynamicDrawUsage);
  geometry.setAttribute('position', attr);
  geometry.setDrawRange(0, 0);
  const material = new THREE.LineBasicMaterial({ color });
  const lineObject = new THREE.Line(geometry, material);
  lineObject.frustumCulled = false;
  return { geometry, material, array, lineObject };
}

function syncTrackBuffer(track: PreallocatedTrack, pts: TrajectoryPoint[], yLift: number): void {
  const n = Math.min(MAX_RENDER_POINTS, pts.length);
  const arr = track.array;
  for (let i = 0; i < n; i++) {
    const p = pts[i];
    const o = i * 3;
    arr[o] = p.x;
    arr[o + 1] = p.y + yLift;
    arr[o + 2] = p.z;
  }
  const attr = track.geometry.getAttribute('position') as THREE.BufferAttribute;
  attr.needsUpdate = true;
  track.geometry.setDrawRange(0, n);
}

interface TrajectoryLinesProps {
  overlays: EngineeringOverlays;
}

/**
 * Zero-allocation preallocated BufferGeometry trajectory renderer.
 * Updates drawRange in-place inside useFrame only when trajectoryVersion advances.
 */
export function TrajectoryLines({ overlays }: TrajectoryLinesProps) {
  const lastVersionRef = useRef(-1);

  const tracks = useMemo(() => {
    return {
      truth: createTrack('#f8fafc'), // White
      fused: createTrack('#14b8a6'), // Teal
      imuOnly: createTrack('#f59e0b'), // Amber
      wheelOnly: createTrack('#a855f7'), // Purple
    };
  }, []);

  useEffect(() => {
    return () => {
      Object.values(tracks).forEach((t) => {
        t.geometry.dispose();
        t.material.dispose();
      });
    };
  }, [tracks]);

  useFrame(() => {
    tracks.truth.lineObject.visible = overlays.truthTrajectory;
    tracks.fused.lineObject.visible = overlays.ekfTrajectory;
    tracks.imuOnly.lineObject.visible = overlays.imuTrajectory;
    tracks.wheelOnly.lineObject.visible = overlays.encoderTrajectory;

    if (lastVersionRef.current !== simulationBuffers.trajectoryVersion) {
      lastVersionRef.current = simulationBuffers.trajectoryVersion;
      syncTrackBuffer(tracks.truth, simulationBuffers.trajectories.truth, 0.015);
      syncTrackBuffer(tracks.fused, simulationBuffers.trajectories.fused, 0.022);
      syncTrackBuffer(tracks.imuOnly, simulationBuffers.trajectories.imuOnly, 0.01);
      syncTrackBuffer(tracks.wheelOnly, simulationBuffers.trajectories.wheelOnly, 0.01);
    }
  });

  return (
    <group>
      <primitive object={tracks.truth.lineObject} />
      <primitive object={tracks.fused.lineObject} />
      <primitive object={tracks.imuOnly.lineObject} />
      <primitive object={tracks.wheelOnly.lineObject} />
    </group>
  );
}
