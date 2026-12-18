import { useEffect, useMemo, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import { Text } from '@react-three/drei';
import * as THREE from 'three';
import type { EffectiveGraphicsTier, PointingState, Vec3 } from '../types';
import { anglesToDirection } from '../wireless/pointing';
import { getSharedIndustrialMaterials } from './proceduralMaterials';

interface BaseStationProps {
  stationPosition: Vec3;
  pointingRef: React.MutableRefObject<PointingState>;
  showWirelessBearing: boolean;
  showTrueBearing: boolean;
  effectiveTier: EffectiveGraphicsTier;
}

export function BaseStation({
  stationPosition,
  pointingRef,
  showWirelessBearing,
  showTrueBearing,
  effectiveTier,
}: BaseStationProps) {
  const mats = useMemo(() => getSharedIndustrialMaterials(), []);
  const azGroupRef = useRef<THREE.Group>(null);
  const elGroupRef = useRef<THREE.Group>(null);

  const { estLine, trueLine, estArr, trueArr, estGeo, trueGeo, estMat, trueMat } = useMemo(() => {
    const eArr = new Float32Array(6);
    const tArr = new Float32Array(6);
    const eGeo = new THREE.BufferGeometry();
    const tGeo = new THREE.BufferGeometry();
    eGeo.setAttribute('position', new THREE.BufferAttribute(eArr, 3));
    tGeo.setAttribute('position', new THREE.BufferAttribute(tArr, 3));
    const eMat = new THREE.LineDashedMaterial({
      color: '#38bdf8',
      dashSize: 0.28,
      gapSize: 0.14,
    });
    const tMat = new THREE.LineBasicMaterial({
      color: '#f8fafc',
      transparent: true,
      opacity: 0.45,
    });
    const eLine = new THREE.Line(eGeo, eMat);
    const tLine = new THREE.Line(tGeo, tMat);
    eLine.frustumCulled = false;
    tLine.frustumCulled = false;
    return {
      estLine: eLine,
      trueLine: tLine,
      estArr: eArr,
      trueArr: tArr,
      estGeo: eGeo,
      trueGeo: tGeo,
      estMat: eMat,
      trueMat: tMat,
    };
  }, []);

  useEffect(() => {
    return () => {
      estGeo.dispose();
      trueGeo.dispose();
      estMat.dispose();
      trueMat.dispose();
    };
  }, [estGeo, trueGeo, estMat, trueMat]);

  useFrame(() => {
    const pt = pointingRef.current;
    if (azGroupRef.current) {
      azGroupRef.current.rotation.y = pt.actualAntennaAzimuthRad;
    }
    if (elGroupRef.current) {
      elGroupRef.current.rotation.x = -pt.actualAntennaElevationRad;
    }

    const fx = pt.stationPosition.x;
    const fy = pt.stationPosition.y + 0.3;
    const fz = pt.stationPosition.z;

    estLine.visible = showWirelessBearing;
    if (showWirelessBearing) {
      const dir = anglesToDirection(pt.actualAntennaAzimuthRad, pt.actualAntennaElevationRad);
      const len = Math.max(1.2, pt.rangeMeters);
      estArr[0] = fx;
      estArr[1] = fy;
      estArr[2] = fz;
      estArr[3] = fx + dir.x * len;
      estArr[4] = fy + dir.y * len;
      estArr[5] = fz + dir.z * len;
      (estGeo.getAttribute('position') as THREE.BufferAttribute).needsUpdate = true;
      estLine.computeLineDistances();
    }

    trueLine.visible = showTrueBearing;
    if (showTrueBearing) {
      trueArr[0] = fx;
      trueArr[1] = fy;
      trueArr[2] = fz;
      trueArr[3] = pt.trueTargetPosition.x;
      trueArr[4] = pt.trueTargetPosition.y;
      trueArr[5] = pt.trueTargetPosition.z;
      (trueGeo.getAttribute('position') as THREE.BufferAttribute).needsUpdate = true;
    }
  });

  const castShadows = effectiveTier !== 'performance';

  return (
    <group>
      <group position={[stationPosition.x, 0, stationPosition.z]}>
        {/* Baked soft radial base shadow decal */}
        <mesh position={[0, 0.004, 0]} rotation={[-Math.PI / 2, 0, 0]}>
          <planeGeometry args={[0.75, 0.75]} />
          <meshBasicMaterial map={mats.contactShadowTexture} transparent depthWrite={false} />
        </mesh>

        {/* Steel mounting baseplate */}
        <mesh position={[0, 0.015, 0]} receiveShadow={castShadows} material={mats.darkAnodized}>
          <cylinderGeometry args={[0.26, 0.28, 0.03, 16]} />
        </mesh>

        {/* Central stainless mast column */}
        <mesh
          position={[0, stationPosition.y * 0.5 + 0.05, 0]}
          castShadow={castShadows}
          material={mats.stainlessSteel}
        >
          <cylinderGeometry args={[0.028, 0.038, stationPosition.y + 0.1, 12]} />
        </mesh>

        {/* 3 Braced tripod struts */}
        {[0, (2 * Math.PI) / 3, (4 * Math.PI) / 3].map((ang, idx) => (
          <group key={idx}>
            <mesh
              position={[Math.sin(ang) * 0.13, 0.16, Math.cos(ang) * 0.13]}
              rotation={[Math.cos(ang) * 0.44, 0, -Math.sin(ang) * 0.44]}
              material={mats.brushedAluminum}
            >
              <cylinderGeometry args={[0.012, 0.015, 0.36, 8]} />
            </mesh>
            <mesh
              position={[Math.sin(ang) * 0.21, 0.032, Math.cos(ang) * 0.21]}
              material={mats.rubberTire}
            >
              <cylinderGeometry args={[0.028, 0.032, 0.015, 8]} />
            </mesh>
          </group>
        ))}

        {/* Field RF Telemetry Box */}
        <group position={[0, stationPosition.y + 0.1, 0]}>
          <mesh castShadow={castShadows} material={mats.esp32Enclosure}>
            <boxGeometry args={[0.18, 0.11, 0.14]} />
          </mesh>
          <mesh position={[0.06, 0.03, 0.072]}>
            <sphereGeometry args={[0.008, 8, 8]} />
            <meshStandardMaterial color="#38bdf8" emissive="#38bdf8" emissiveIntensity={1.6} toneMapped={false} />
          </mesh>
        </group>

        {/* Azimuth Rotation Turntable Ring */}
        <group ref={azGroupRef} position={[0, stationPosition.y + 0.19, 0]}>
          <mesh material={mats.brassConnector}>
            <cylinderGeometry args={[0.055, 0.06, 0.032, 16]} />
          </mesh>
          <mesh position={[0.052, 0.05, 0]} material={mats.brushedAluminum}>
            <boxGeometry args={[0.014, 0.095, 0.034]} />
          </mesh>
          <mesh position={[-0.052, 0.05, 0]} material={mats.brushedAluminum}>
            <boxGeometry args={[0.014, 0.095, 0.034]} />
          </mesh>

          {/* Elevation Tilt Mechanism */}
          <group ref={elGroupRef} position={[0, 0.09, 0]}>
            <mesh rotation={[0, 0, Math.PI / 2]} material={mats.stainlessSteel}>
              <cylinderGeometry args={[0.012, 0.012, 0.125, 10]} />
            </mesh>
            <mesh position={[0, 0, 0.035]} material={mats.darkAnodized}>
              <boxGeometry args={[0.17, 0.12, 0.016]} />
            </mesh>
            <mesh position={[0, 0, 0.052]}>
              <meshStandardMaterial color="#e2e8f0" roughness={0.32} metalness={0.18} />
              <boxGeometry args={[0.155, 0.105, 0.022]} />
            </mesh>
            <mesh position={[0, 0, 0.14]} rotation={[Math.PI / 2, 0, 0]} material={mats.brushedAluminum}>
              <cylinderGeometry args={[0.007, 0.009, 0.18, 8]} />
            </mesh>
            <mesh position={[0, 0, 0.235]} rotation={[Math.PI / 2, 0, 0]}>
              <coneGeometry args={[0.016, 0.035, 10]} />
              <meshStandardMaterial color="#38bdf8" emissive="#38bdf8" emissiveIntensity={1.8} toneMapped={false} />
            </mesh>
          </group>
        </group>

        {effectiveTier !== 'performance' && (
          <Text position={[0, stationPosition.y + 0.44, 0]} fontSize={0.1} color="#38bdf8" anchorX="center">
            BASE STATION
          </Text>
        )}
      </group>

      <primitive object={estLine} />
      <primitive object={trueLine} />
    </group>
  );
}
