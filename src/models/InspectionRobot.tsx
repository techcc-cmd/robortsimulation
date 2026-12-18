import { useEffect, useMemo, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import { Text } from '@react-three/drei';
import * as THREE from 'three';
import type { EffectiveGraphicsTier, PipelineVizMode, RobotDimensions } from '../types';
import type { PhysicsRenderState } from '../simulation/physicsEngine';
import { getSharedIndustrialMaterials } from './proceduralMaterials';

interface InspectionRobotProps {
  dimensions: RobotDimensions;
  renderStateRef: React.MutableRefObject<PhysicsRenderState>;
  interpAlphaRef: React.MutableRefObject<number>;
  effectiveTier: EffectiveGraphicsTier;
  vizMode: PipelineVizMode;
}

export function InspectionRobot({
  dimensions,
  renderStateRef,
  interpAlphaRef,
  effectiveTier,
  vizMode,
}: InspectionRobotProps) {
  const mats = useMemo(() => getSharedIndustrialMaterials(), []);

  const rootRef = useRef<THREE.Group>(null);
  const wheelFLRef = useRef<THREE.Group>(null);
  const wheelFRRef = useRef<THREE.Group>(null);
  const wheelRLRef = useRef<THREE.Group>(null);
  const wheelRRRef = useRef<THREE.Group>(null);
  const boltsRef = useRef<THREE.InstancedMesh>(null);
  const ventsRef = useRef<THREE.InstancedMesh>(null);
  const spotTargetRef = useRef<THREE.Object3D>(new THREE.Object3D());
  const spotLightRef = useRef<THREE.SpotLight>(null);

  const tmpPosA = useMemo(() => new THREE.Vector3(), []);
  const tmpPosB = useMemo(() => new THREE.Vector3(), []);
  const tmpQuatA = useMemo(() => new THREE.Quaternion(), []);
  const tmpQuatB = useMemo(() => new THREE.Quaternion(), []);

  const L = dimensions.length; // 0.45
  const W = dimensions.width; // 0.28
  const r = dimensions.wheelRadius; // 0.065
  const halfTrack = dimensions.wheelTrack * 0.5; // 0.125
  const halfBase = dimensions.wheelBase * 0.5; // 0.15
  const bodyW = W * 0.68;

  const { chassisGeo, shroudGeo, cableGeoA, cableGeoB } = useMemo(() => {
    const chLen = L * 0.92;
    const chShape = new THREE.Shape();
    chShape.moveTo(-chLen * 0.48, -0.036);
    chShape.lineTo(chLen * 0.48, -0.036);
    chShape.lineTo(chLen * 0.5, -0.014);
    chShape.lineTo(chLen * 0.5, 0.022);
    chShape.lineTo(chLen * 0.44, 0.034);
    chShape.lineTo(-chLen * 0.44, 0.034);
    chShape.lineTo(-chLen * 0.5, 0.02);
    chShape.lineTo(-chLen * 0.5, -0.016);
    chShape.closePath();

    const cGeo = new THREE.ExtrudeGeometry(chShape, {
      depth: bodyW,
      bevelEnabled: true,
      bevelThickness: 0.008,
      bevelSize: 0.006,
      bevelSegments: 2,
    });
    cGeo.center();
    cGeo.rotateY(Math.PI / 2);

    const shShape = new THREE.Shape();
    shShape.moveTo(-chLen * 0.42, 0);
    shShape.lineTo(chLen * 0.42, 0);
    shShape.lineTo(chLen * 0.37, 0.036);
    shShape.lineTo(-chLen * 0.37, 0.036);
    shShape.closePath();

    const sGeo = new THREE.ExtrudeGeometry(shShape, {
      depth: bodyW * 0.86,
      bevelEnabled: true,
      bevelThickness: 0.008,
      bevelSize: 0.006,
      bevelSegments: 2,
    });
    sGeo.center();
    sGeo.rotateY(Math.PI / 2);

    const curveA = new THREE.CatmullRomCurve3([
      new THREE.Vector3(0.028, 0.036, L * 0.42),
      new THREE.Vector3(0.042, 0.062, L * 0.24),
      new THREE.Vector3(0.035, 0.074, 0.04),
      new THREE.Vector3(0.026, 0.076, -0.07),
    ]);
    const curveB = new THREE.CatmullRomCurve3([
      new THREE.Vector3(-0.028, 0.036, L * 0.42),
      new THREE.Vector3(-0.048, 0.062, L * 0.22),
      new THREE.Vector3(-0.045, 0.072, -0.08),
      new THREE.Vector3(-0.064, 0.076, -0.155),
    ]);

    return {
      chassisGeo: cGeo,
      shroudGeo: sGeo,
      cableGeoA: new THREE.TubeGeometry(curveA, 14, 0.0045, 5, false),
      cableGeoB: new THREE.TubeGeometry(curveB, 14, 0.0045, 5, false),
    };
  }, [L, bodyW]);

  useEffect(() => {
    return () => {
      chassisGeo.dispose();
      shroudGeo.dispose();
      cableGeoA.dispose();
      cableGeoB.dispose();
    };
  }, [chassisGeo, shroudGeo, cableGeoA, cableGeoB]);

  // Populate instanced hex fasteners & side vent slots
  useEffect(() => {
    const dummy = new THREE.Object3D();
    if (boltsRef.current) {
      const boltPositions: Array<[number, number, number]> = [
        [0.068, 0.069, 0.14],
        [-0.068, 0.069, 0.14],
        [0.068, 0.069, -0.14],
        [-0.068, 0.069, -0.14],
        [0.068, 0.069, 0.0],
        [-0.068, 0.069, 0.0],
        [0.07, 0.002, L * 0.495],
        [-0.07, 0.002, L * 0.495],
        [0.07, 0.002, -L * 0.495],
        [-0.07, 0.002, -L * 0.495],
        [0.032, 0.089, 0.052],
        [-0.032, 0.089, 0.052],
        [0.042, 0.09, -0.055],
        [-0.042, 0.09, -0.055],
        [0.042, 0.09, -0.125],
        [-0.042, 0.09, -0.125],
      ];
      boltPositions.forEach(([x, y, z], idx) => {
        dummy.position.set(x, y, z);
        dummy.rotation.set(Math.abs(z) > L * 0.45 ? Math.PI / 2 : 0, 0, 0);
        dummy.updateMatrix();
        boltsRef.current!.setMatrixAt(idx, dummy.matrix);
      });
      boltsRef.current.instanceMatrix.needsUpdate = true;
    }

    if (ventsRef.current) {
      const zSlots = [-0.08, -0.04, 0.0, 0.04, 0.08];
      let idx = 0;
      for (const zOff of zSlots) {
        dummy.position.set(bodyW * 0.45, 0.052, zOff);
        dummy.rotation.set(0, 0, 0);
        dummy.updateMatrix();
        ventsRef.current.setMatrixAt(idx++, dummy.matrix);

        dummy.position.set(-bodyW * 0.45, 0.052, zOff);
        dummy.updateMatrix();
        ventsRef.current.setMatrixAt(idx++, dummy.matrix);
      }
      ventsRef.current.instanceMatrix.needsUpdate = true;
    }
  }, [L, bodyW, effectiveTier]);

  useEffect(() => {
    if (rootRef.current && spotLightRef.current) {
      spotTargetRef.current.position.set(0, -0.08, 3.8);
      rootRef.current.add(spotTargetRef.current);
      spotLightRef.current.target = spotTargetRef.current;
    }
  }, [effectiveTier, vizMode]);

  useFrame(() => {
    const rs = renderStateRef.current;
    const alpha = interpAlphaRef.current;

    if (rootRef.current) {
      tmpPosA.set(rs.prevPosition.x, rs.prevPosition.y, rs.prevPosition.z);
      tmpPosB.set(rs.position.x, rs.position.y, rs.position.z);
      rootRef.current.position.lerpVectors(tmpPosA, tmpPosB, alpha);

      tmpQuatA.set(
        rs.prevOrientation.x,
        rs.prevOrientation.y,
        rs.prevOrientation.z,
        rs.prevOrientation.w,
      );
      tmpQuatB.set(
        rs.orientation.x,
        rs.orientation.y,
        rs.orientation.z,
        rs.orientation.w,
      );
      rootRef.current.quaternion.slerpQuaternions(tmpQuatA, tmpQuatB, alpha);
    }

    if (wheelFLRef.current) wheelFLRef.current.rotation.x = rs.wheelLeftRad;
    if (wheelRLRef.current) wheelRLRef.current.rotation.x = rs.wheelLeftRad;
    if (wheelFRRef.current) wheelFRRef.current.rotation.x = rs.wheelRightRad;
    if (wheelRRRef.current) wheelRRRef.current.rotation.x = rs.wheelRightRad;
  });

  const wheelWidth = 0.048;
  const castShadows = effectiveTier !== 'performance';
  const showDecor = effectiveTier !== 'performance';

  const renderWheelAssembly = (
    ref: React.RefObject<THREE.Group>,
    x: number,
    z: number,
    isLeft: boolean,
    key: string,
  ) => {
    const dir = isLeft ? 1 : -1;
    return (
      <group key={key}>
        <mesh position={[dir * (bodyW * 0.52), -0.015, z]} material={mats.darkAnodized}>
          <boxGeometry args={[0.028, 0.032, 0.05]} />
        </mesh>
        <mesh
          position={[dir * (halfTrack - 0.016), -0.03, z]}
          rotation={[0, 0, Math.PI / 2]}
          material={mats.stainlessSteel}
        >
          <cylinderGeometry args={[0.011, 0.011, 0.055, 10]} />
        </mesh>

        <group ref={ref} position={[x, -0.03, z]}>
          <mesh rotation={[0, 0, Math.PI / 2]} castShadow={castShadows} material={mats.rubberTire}>
            <cylinderGeometry args={[r, r, wheelWidth, 20]} />
          </mesh>
          <mesh rotation={[0, 0, Math.PI / 2]} material={mats.brushedAluminum}>
            <cylinderGeometry args={[r * 0.62, r * 0.62, wheelWidth + 0.004, 14]} />
          </mesh>
          <mesh rotation={[0, 0, Math.PI / 2]} material={mats.stainlessSteel}>
            <cylinderGeometry args={[0.016, 0.016, wheelWidth + 0.01, 6]} />
          </mesh>
          <mesh material={mats.darkAnodized}>
            <boxGeometry args={[wheelWidth + 0.007, r * 1.15, 0.011]} />
          </mesh>
          <mesh material={mats.darkAnodized}>
            <boxGeometry args={[wheelWidth + 0.007, 0.011, r * 1.15]} />
          </mesh>
        </group>
      </group>
    );
  };

  const spotIntensity = vizMode === 'inspection' ? 6.5 : 2.8;

  return (
    <group ref={rootRef}>
      {/* Lightweight grounded contact AO shadow decal under robot (0.001ms GPU cost) */}
      <mesh position={[0, -0.091, 0]} rotation={[-Math.PI / 2, 0, 0]}>
        <planeGeometry args={[W * 1.55, L * 1.4]} />
        <meshBasicMaterial map={mats.contactShadowTexture} transparent depthWrite={false} />
      </mesh>

      <mesh
        geometry={chassisGeo}
        castShadow={castShadows}
        receiveShadow={castShadows}
        material={mats.brushedAluminum}
      />

      <mesh
        geometry={shroudGeo}
        position={[0, 0.048, -0.01]}
        castShadow={castShadows}
        material={mats.industrialOrangePaint}
      />

      {/* Instanced ventilation louvres */}
      {showDecor && (
        <instancedMesh ref={ventsRef} args={[undefined, undefined, 10]} material={mats.darkAnodized}>
          <boxGeometry args={[0.008, 0.018, 0.018]} />
        </instancedMesh>
      )}

      {/* Front & Rear Bumpers */}
      <group position={[0, -0.004, L * 0.485]}>
        <mesh material={mats.darkAnodized} castShadow={castShadows}>
          <boxGeometry args={[W * 0.88, 0.036, 0.024]} />
        </mesh>
        <mesh position={[0, 0, 0.014]} material={mats.rubberTire}>
          <boxGeometry args={[W * 0.82, 0.022, 0.008]} />
        </mesh>
      </group>
      <group position={[0, -0.004, -L * 0.485]}>
        <mesh material={mats.darkAnodized} castShadow={castShadows}>
          <boxGeometry args={[W * 0.88, 0.036, 0.024]} />
        </mesh>
        <mesh position={[0, 0, -0.014]} material={mats.rubberTire}>
          <boxGeometry args={[W * 0.82, 0.022, 0.008]} />
        </mesh>
      </group>

      {/* Camera Pod */}
      <group position={[0, 0.034, L * 0.445]}>
        <mesh position={[0, 0.026, 0.01]} material={mats.darkAnodized}>
          <boxGeometry args={[0.105, 0.014, 0.075]} />
        </mesh>
        <mesh rotation={[Math.PI / 2, 0, 0]} material={mats.darkAnodized}>
          <cylinderGeometry args={[0.032, 0.036, 0.056, 16]} />
        </mesh>
        <mesh position={[0, 0, 0.028]} rotation={[Math.PI / 2, 0, 0]} material={mats.stainlessSteel}>
          <cylinderGeometry args={[0.028, 0.028, 0.008, 16]} />
        </mesh>
        <mesh position={[0, 0, 0.031]} rotation={[Math.PI / 2, 0, 0]} material={mats.cameraGlass}>
          <cylinderGeometry args={[0.022, 0.022, 0.006, 16]} />
        </mesh>
      </group>

      {/* Dual LED Inspection Headlights (non-shadow-casting SpotLight keeps 1 main shadow map) */}
      {[0.068, -0.068].map((xOff, idx) => (
        <group key={idx} position={[xOff, 0.028, L * 0.46]}>
          <mesh rotation={[Math.PI / 2, 0, 0]} material={mats.stainlessSteel}>
            <cylinderGeometry args={[0.019, 0.022, 0.03, 12]} />
          </mesh>
          <mesh position={[0, 0, 0.016]} rotation={[Math.PI / 2, 0, 0]} material={mats.ledEmitter}>
            <cylinderGeometry args={[0.015, 0.015, 0.004, 12]} />
          </mesh>
          {showDecor && (
            <>
              <sprite position={[0, 0, 0.026]} scale={[0.09, 0.09, 1]}>
                <spriteMaterial
                  map={mats.glowSpriteTexture}
                  transparent
                  opacity={0.75}
                  blending={THREE.AdditiveBlending}
                  depthWrite={false}
                />
              </sprite>
              <mesh position={[0, -0.03, 0.42]} rotation={[-Math.PI / 2 - 0.06, 0, 0]}>
                <coneGeometry args={[0.24, 0.82, 12, 1, true]} />
                <meshBasicMaterial
                  color="#bae6fd"
                  transparent
                  opacity={vizMode === 'inspection' ? 0.14 : 0.05}
                  side={THREE.DoubleSide}
                  depthWrite={false}
                  blending={THREE.AdditiveBlending}
                />
              </mesh>
            </>
          )}
        </group>
      ))}

      {(effectiveTier !== 'performance' || vizMode === 'inspection') && (
        <spotLight
          ref={spotLightRef}
          position={[0, 0.04, L * 0.5]}
          angle={0.55}
          penumbra={0.5}
          intensity={spotIntensity}
          distance={9}
          decay={1.4}
          color="#f0f9ff"
        />
      )}

      {/* IMU Enclosure */}
      <group position={[0, 0.08, 0.03]}>
        <mesh material={mats.imuHousing}>
          <boxGeometry args={[0.072, 0.016, 0.064]} />
        </mesh>
        <mesh position={[0, 0.011, 0.058]} rotation={[Math.PI / 2, 0, 0]}>
          <coneGeometry args={[0.018, 0.038, 3]} />
          <meshStandardMaterial color="#38bdf8" emissive="#0284c7" emissiveIntensity={0.9} />
        </mesh>
      </group>

      {/* ESP32 Enclosure */}
      <group position={[0, 0.082, -0.09]}>
        <mesh material={mats.esp32Enclosure}>
          <boxGeometry args={[0.098, 0.022, 0.082]} />
        </mesh>
        <mesh position={[0.036, 0.012, 0.028]}>
          <sphereGeometry args={[0.0045, 8, 8]} />
          <meshStandardMaterial color="#10b981" emissive="#10b981" emissiveIntensity={2.0} toneMapped={false} />
        </mesh>
      </group>

      {showDecor && (
        <>
          <mesh geometry={cableGeoA} material={mats.darkAnodized} />
          <mesh geometry={cableGeoB} material={mats.darkAnodized} />
          <instancedMesh ref={boltsRef} args={[undefined, undefined, 16]} material={mats.stainlessSteel}>
            <cylinderGeometry args={[0.004, 0.004, 0.006, 6]} />
          </instancedMesh>
          <Text
            position={[bodyW * 0.515, 0.004, 0]}
            rotation={[0, Math.PI / 2, 0]}
            fontSize={0.024}
            color="#f8fafc"
            anchorX="center"
            anchorY="middle"
          >
            SOLINAS // INSP-01
          </Text>
          <Text
            position={[-bodyW * 0.515, 0.004, 0]}
            rotation={[0, -Math.PI / 2, 0]}
            fontSize={0.024}
            color="#f8fafc"
            anchorX="center"
            anchorY="middle"
          >
            SOLINAS // INSP-01
          </Text>
        </>
      )}

      {/* Wireless Antenna */}
      <group position={[-0.065, 0.072, -0.16]}>
        <mesh position={[0, 0.012, 0]} material={mats.brassConnector}>
          <cylinderGeometry args={[0.009, 0.011, 0.024, 10]} />
        </mesh>
        <mesh position={[0, 0.088, 0]} material={mats.darkAnodized}>
          <cylinderGeometry args={[0.0035, 0.0055, 0.14, 8]} />
        </mesh>
      </group>

      {renderWheelAssembly(wheelFLRef, halfTrack, halfBase, true, 'wheel-fl')}
      {renderWheelAssembly(wheelFRRef, -halfTrack, halfBase, false, 'wheel-fr')}
      {renderWheelAssembly(wheelRLRef, halfTrack, -halfBase, true, 'wheel-rl')}
      {renderWheelAssembly(wheelRRRef, -halfTrack, -halfBase, false, 'wheel-rr')}
    </group>
  );
}
