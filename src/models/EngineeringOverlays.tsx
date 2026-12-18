import { useEffect, useMemo, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import { Text } from '@react-three/drei';
import * as THREE from 'three';
import type { EngineeringOverlays, Quat, SensorPacket, Vec3 } from '../types';
import type { PhysicsRenderState } from '../simulation/physicsEngine';

interface EngineeringOverlays3DProps {
  overlays: EngineeringOverlays;
  renderStateRef: React.MutableRefObject<PhysicsRenderState>;
  interpAlphaRef: React.MutableRefObject<number>;
  telemetryOverlayRef: React.MutableRefObject<{
    hasEstimate: boolean;
    estPos: Vec3;
    estQuat: Quat;
    estVel: Vec3;
    uncertaintyStd: Vec3;
    packet: SensorPacket | null;
  }>;
}

function updateArrow(
  arrow: THREE.ArrowHelper,
  origin: THREE.Vector3,
  vec: THREE.Vector3,
  dirOut: THREE.Vector3,
  scale: number,
  minLen = 0.04,
): void {
  const mag = vec.length();
  const len = mag * scale;
  if (!Number.isFinite(len) || len < minLen) {
    arrow.visible = false;
    return;
  }
  arrow.visible = true;
  arrow.position.copy(origin);
  dirOut.copy(vec).divideScalar(mag);
  arrow.setDirection(dirOut);
  arrow.setLength(Math.min(2.4, len), Math.min(0.14, len * 0.28), 0.045);
}

export function EngineeringOverlays3D({
  overlays,
  renderStateRef,
  interpAlphaRef,
  telemetryOverlayRef,
}: EngineeringOverlays3DProps) {
  const bodyAxesRef = useRef<THREE.Group>(null);
  const estGhostRef = useRef<THREE.Group>(null);
  const ellipsoidRef = useRef<THREE.Mesh>(null);
  const vectorsGroupRef = useRef<THREE.Group>(null);

  const tmpPosA = useMemo(() => new THREE.Vector3(), []);
  const tmpPosB = useMemo(() => new THREE.Vector3(), []);
  const tmpInterpPos = useMemo(() => new THREE.Vector3(), []);
  const tmpQuatA = useMemo(() => new THREE.Quaternion(), []);
  const tmpQuatB = useMemo(() => new THREE.Quaternion(), []);
  const tmpQuat = useMemo(() => new THREE.Quaternion(), []);
  const tmpEstQuat = useMemo(() => new THREE.Quaternion(), []);
  const tmpVec = useMemo(() => new THREE.Vector3(), []);
  const tmpDir = useMemo(() => new THREE.Vector3(), []);
  const tmpEstOrigin = useMemo(() => new THREE.Vector3(), []);

  const arrows = useMemo(() => {
    const zeroDir = new THREE.Vector3(0, 1, 0);
    const origin = new THREE.Vector3();
    return {
      accel: new THREE.ArrowHelper(zeroDir, origin, 0.3, 0xf97316, 0.08, 0.035),
      gyro: new THREE.ArrowHelper(zeroDir, origin, 0.3, 0xec4899, 0.08, 0.035),
      mag: new THREE.ArrowHelper(zeroDir, origin, 0.3, 0xa855f7, 0.08, 0.035),
      vel: new THREE.ArrowHelper(zeroDir, origin, 0.3, 0x38bdf8, 0.08, 0.035),
      heading: new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), origin, 0.55, 0x14b8a6, 0.1, 0.045),
    };
  }, []);

  useEffect(() => {
    const grp = vectorsGroupRef.current;
    if (!grp) return;
    grp.add(arrows.accel, arrows.gyro, arrows.mag, arrows.vel, arrows.heading);
    return () => {
      grp.remove(arrows.accel, arrows.gyro, arrows.mag, arrows.vel, arrows.heading);
      Object.values(arrows).forEach((a) => a.dispose());
    };
  }, [arrows]);

  useFrame(() => {
    const rs = renderStateRef.current;
    const alpha = interpAlphaRef.current;

    tmpPosA.set(rs.prevPosition.x, rs.prevPosition.y, rs.prevPosition.z);
    tmpPosB.set(rs.position.x, rs.position.y, rs.position.z);
    tmpInterpPos.lerpVectors(tmpPosA, tmpPosB, alpha);

    tmpQuatA.set(rs.prevOrientation.x, rs.prevOrientation.y, rs.prevOrientation.z, rs.prevOrientation.w);
    tmpQuatB.set(rs.orientation.x, rs.orientation.y, rs.orientation.z, rs.orientation.w);
    tmpQuat.slerpQuaternions(tmpQuatA, tmpQuatB, alpha);

    if (bodyAxesRef.current) {
      bodyAxesRef.current.visible = overlays.robotBodyAxes;
      if (overlays.robotBodyAxes) {
        bodyAxesRef.current.position.copy(tmpInterpPos);
        bodyAxesRef.current.quaternion.copy(tmpQuat);
      }
    }

    const est = telemetryOverlayRef.current;
    if (estGhostRef.current && ellipsoidRef.current) {
      estGhostRef.current.visible = overlays.uncertaintyEllipsoid && est.hasEstimate;
      if (estGhostRef.current.visible) {
        estGhostRef.current.position.set(est.estPos.x, est.estPos.y, est.estPos.z);
        estGhostRef.current.quaternion.set(
          est.estQuat.x,
          est.estQuat.y,
          est.estQuat.z,
          est.estQuat.w,
        );
        ellipsoidRef.current.scale.set(
          Math.max(0.04, Math.min(3.0, est.uncertaintyStd.x * 2)),
          Math.max(0.04, Math.min(3.0, est.uncertaintyStd.y * 2)),
          Math.max(0.04, Math.min(3.0, est.uncertaintyStd.z * 2)),
        );
      }
    }

    const pkt = est.packet;
    if (overlays.accelVector && pkt) {
      tmpVec.set(pkt.accelerometer.x, pkt.accelerometer.y, pkt.accelerometer.z).applyQuaternion(tmpQuat);
      updateArrow(arrows.accel, tmpInterpPos, tmpVec, tmpDir, 0.045, 0.04);
    } else {
      arrows.accel.visible = false;
    }

    if (overlays.angularVelVector && pkt) {
      tmpVec.set(pkt.gyroscope.x, pkt.gyroscope.y, pkt.gyroscope.z).applyQuaternion(tmpQuat);
      updateArrow(arrows.gyro, tmpInterpPos, tmpVec, tmpDir, 0.55, 0.03);
    } else {
      arrows.gyro.visible = false;
    }

    if (overlays.magFieldVector && pkt) {
      tmpVec.set(pkt.magnetometer.x, pkt.magnetometer.y, pkt.magnetometer.z).applyQuaternion(tmpQuat);
      updateArrow(arrows.mag, tmpInterpPos, tmpVec, tmpDir, 0.012, 0.04);
    } else {
      arrows.mag.visible = false;
    }

    if (overlays.velocityVector && est.hasEstimate) {
      tmpVec.set(est.estVel.x, est.estVel.y, est.estVel.z);
      updateArrow(arrows.vel, tmpInterpPos, tmpVec, tmpDir, 1.15, 0.03);
    } else {
      arrows.vel.visible = false;
    }

    if (overlays.estimatedHeading && est.hasEstimate) {
      tmpEstQuat.set(est.estQuat.x, est.estQuat.y, est.estQuat.z, est.estQuat.w);
      tmpVec.set(0, 0, 1).applyQuaternion(tmpEstQuat);
      tmpEstOrigin.set(est.estPos.x, est.estPos.y + 0.14, est.estPos.z);
      updateArrow(arrows.heading, tmpEstOrigin, tmpVec, tmpDir, 0.55, 0.1);
    } else {
      arrows.heading.visible = false;
    }
  });

  return (
    <group>
      {overlays.worldAxes && (
        <group position={[0, 0.02, -0.4]}>
          <mesh position={[0.3, 0, 0]} rotation={[0, 0, -Math.PI / 2]}>
            <cylinderGeometry args={[0.007, 0.007, 0.6, 8]} />
            <meshBasicMaterial color="#ef4444" />
          </mesh>
          <Text position={[0.68, 0.02, 0]} fontSize={0.1} color="#ef4444">
            +X (Left)
          </Text>
          <mesh position={[0, 0.3, 0]}>
            <cylinderGeometry args={[0.007, 0.007, 0.6, 8]} />
            <meshBasicMaterial color="#22c55e" />
          </mesh>
          <Text position={[0, 0.66, 0]} fontSize={0.1} color="#22c55e">
            +Y (Up)
          </Text>
          <mesh position={[0, 0, 0.3]} rotation={[Math.PI / 2, 0, 0]}>
            <cylinderGeometry args={[0.007, 0.007, 0.6, 8]} />
            <meshBasicMaterial color="#38bdf8" />
          </mesh>
          <Text position={[0, 0.02, 0.68]} fontSize={0.1} color="#38bdf8">
            +Z (Fwd)
          </Text>
        </group>
      )}

      <group ref={bodyAxesRef} visible={overlays.robotBodyAxes}>
        <mesh position={[0.19, 0, 0]} rotation={[0, 0, -Math.PI / 2]}>
          <cylinderGeometry args={[0.004, 0.004, 0.38, 6]} />
          <meshBasicMaterial color="#ef4444" />
        </mesh>
        <mesh position={[0, 0.19, 0]}>
          <cylinderGeometry args={[0.004, 0.004, 0.38, 6]} />
          <meshBasicMaterial color="#22c55e" />
        </mesh>
        <mesh position={[0, 0, 0.24]} rotation={[Math.PI / 2, 0, 0]}>
          <cylinderGeometry args={[0.004, 0.004, 0.48, 6]} />
          <meshBasicMaterial color="#38bdf8" />
        </mesh>
      </group>

      <group ref={estGhostRef} visible={false}>
        <mesh>
          <boxGeometry args={[0.26, 0.12, 0.43]} />
          <meshBasicMaterial color="#14b8a6" wireframe transparent opacity={0.45} />
        </mesh>
        <mesh ref={ellipsoidRef}>
          <sphereGeometry args={[1, 14, 10]} />
          <meshBasicMaterial color="#14b8a6" wireframe transparent opacity={0.22} />
        </mesh>
      </group>

      <group ref={vectorsGroupRef} />
    </group>
  );
}
