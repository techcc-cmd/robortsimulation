import { useEffect, useMemo, useRef } from 'react';
import { Text } from '@react-three/drei';
import * as THREE from 'three';
import type { EffectiveGraphicsTier, PipelineVizMode } from '../types';
import { evaluateSpineAtS, type PipelineEnvironmentDef } from '../simulation/environments';
import { getSharedIndustrialMaterials } from './proceduralMaterials';

interface PipelineProps {
  env: PipelineEnvironmentDef;
  effectiveTier: EffectiveGraphicsTier;
  vizMode: PipelineVizMode;
}

function buildTexturedPipeShell(
  env: PipelineEnvironmentDef,
  startAngle: number,
  endAngle: number,
  radialSegments: number,
  radiusOffset = 0,
  outwardNormals = false,
): THREE.BufferGeometry {
  const spine = env.spine;
  const radius = env.diameter * 0.5 + radiusOffset;
  const positions: number[] = [];
  const normals: number[] = [];
  const uvs: number[] = [];
  const indices: number[] = [];

  for (let i = 0; i < spine.length; i++) {
    const sp = spine[i];
    const u = sp.s / 2.2;
    for (let j = 0; j <= radialSegments; j++) {
      const t = j / radialSegments;
      const theta = startAngle + (endAngle - startAngle) * t;
      const c = Math.cos(theta);
      const s = Math.sin(theta);

      const nx = sp.left.x * s - sp.up.x * c;
      const ny = sp.left.y * s - sp.up.y * c;
      const nz = sp.left.z * s - sp.up.z * c;

      positions.push(
        sp.pipeCenter.x + nx * radius,
        sp.pipeCenter.y + ny * radius,
        sp.pipeCenter.z + nz * radius,
      );
      if (outwardNormals) {
        normals.push(nx, ny, nz);
      } else {
        normals.push(-nx, -ny, -nz);
      }
      uvs.push(u, t);
    }
  }

  const rowLen = radialSegments + 1;
  for (let i = 0; i < spine.length - 1; i++) {
    for (let j = 0; j < radialSegments; j++) {
      const a = i * rowLen + j;
      const b = (i + 1) * rowLen + j;
      const c = (i + 1) * rowLen + (j + 1);
      const d = i * rowLen + (j + 1);
      indices.push(a, b, d, b, c, d);
    }
  }

  const geom = new THREE.BufferGeometry();
  geom.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geom.setAttribute('normal', new THREE.Float32BufferAttribute(normals, 3));
  geom.setAttribute('uv', new THREE.Float32BufferAttribute(uvs, 2));
  geom.setIndex(indices);
  return geom;
}

export function Pipeline({ env, effectiveTier, vizMode }: PipelineProps) {
  const mats = useMemo(() => getSharedIndustrialMaterials(), []);
  const segCount = effectiveTier === 'high' ? 24 : effectiveTier === 'balanced' ? 16 : 12;
  const radius = env.diameter * 0.5;

  const collarInstRef = useRef<THREE.InstancedMesh>(null);
  const plaquePostInstRef = useRef<THREE.InstancedMesh>(null);

  // Build ONLY the geometries needed for the active visualization mode
  const activeGeos = useMemo(() => {
    if (vizMode === 'inspection') {
      return {
        primary: buildTexturedPipeShell(env, -Math.PI, Math.PI, segCount, 0, false),
        secondary: buildTexturedPipeShell(env, -Math.PI, Math.PI, segCount, 0.045, true),
      };
    }
    if (vizMode === 'cutaway') {
      return {
        primary: buildTexturedPipeShell(
          env,
          (-102 * Math.PI) / 180,
          (102 * Math.PI) / 180,
          Math.max(8, Math.floor(segCount * 0.65)),
          0,
          false,
        ),
        secondary: buildTexturedPipeShell(
          env,
          (102 * Math.PI) / 180,
          (258 * Math.PI) / 180,
          Math.max(6, Math.floor(segCount * 0.4)),
          0.004,
          false,
        ),
      };
    }
    return {
      primary: buildTexturedPipeShell(
        env,
        (-102 * Math.PI) / 180,
        (102 * Math.PI) / 180,
        Math.max(8, Math.floor(segCount * 0.6)),
        0,
        false,
      ),
      secondary: buildTexturedPipeShell(env, -Math.PI, Math.PI, segCount, 0, false),
    };
  }, [env, segCount, vizMode]);

  useEffect(() => {
    return () => {
      activeGeos.primary.dispose();
      activeGeos.secondary.dispose();
    };
  }, [activeGeos]);

  // Populate instanced pipe joint flange collars and plaque posts (1 draw call each!)
  const markerCount = env.distanceMarkers.length;
  useEffect(() => {
    const dummy = new THREE.Object3D();
    const rotQ = new THREE.Quaternion();
    const rollQ = new THREE.Quaternion();
    rollQ.setFromAxisAngle(
      new THREE.Vector3(0, 0, 1),
      vizMode === 'cutaway' ? (-192 * Math.PI) / 180 : 0,
    );

    if (collarInstRef.current) {
      env.distanceMarkers.forEach((dm, idx) => {
        const sp = evaluateSpineAtS(env.spine, dm.s);
        dummy.position.set(sp.pipeCenter.x, sp.pipeCenter.y, sp.pipeCenter.z);
        rotQ.set(sp.orientation.x, sp.orientation.y, sp.orientation.z, sp.orientation.w);
        dummy.quaternion.copy(rotQ).multiply(rollQ);
        dummy.updateMatrix();
        collarInstRef.current!.setMatrixAt(idx, dummy.matrix);
      });
      collarInstRef.current.instanceMatrix.needsUpdate = true;
    }

    if (plaquePostInstRef.current) {
      env.distanceMarkers.forEach((dm, idx) => {
        const sp = evaluateSpineAtS(env.spine, dm.s);
        dummy.position.set(dm.position.x, dm.position.y + 0.05, dm.position.z);
        dummy.quaternion.set(sp.orientation.x, sp.orientation.y, sp.orientation.z, sp.orientation.w);
        dummy.updateMatrix();
        plaquePostInstRef.current!.setMatrixAt(idx, dummy.matrix);
      });
      plaquePostInstRef.current.instanceMatrix.needsUpdate = true;
    }
  }, [env, vizMode]);

  const castShadows = effectiveTier !== 'performance';
  const collarArc = vizMode === 'cutaway' ? (204 * Math.PI) / 180 : Math.PI * 2;

  return (
    <group>
      {vizMode === 'inspection' && (
        <>
          <mesh geometry={activeGeos.primary} receiveShadow={castShadows} material={mats.concretePipe} />
          <mesh geometry={activeGeos.secondary} material={mats.steelCollar} />
        </>
      )}

      {vizMode === 'cutaway' && (
        <>
          <mesh geometry={activeGeos.primary} receiveShadow={castShadows} material={mats.concretePipe} />
          <mesh geometry={activeGeos.secondary}>
            <meshStandardMaterial
              color="#38bdf8"
              transparent
              opacity={0.07}
              roughness={0.25}
              metalness={0.1}
              depthWrite={false}
              side={THREE.DoubleSide}
            />
          </mesh>
        </>
      )}

      {vizMode === 'digital_twin' && (
        <>
          <mesh geometry={activeGeos.primary}>
            <meshStandardMaterial
              color="#0f172a"
              transparent
              opacity={0.55}
              roughness={0.4}
              metalness={0.4}
              side={THREE.DoubleSide}
            />
          </mesh>
          <mesh geometry={activeGeos.secondary}>
            <meshStandardMaterial
              color="#38bdf8"
              transparent
              opacity={0.12}
              wireframe={effectiveTier !== 'performance'}
              depthWrite={false}
            />
          </mesh>
        </>
      )}

      {/* Instanced bolted pipe flange collars */}
      <instancedMesh
        ref={collarInstRef}
        args={[undefined, undefined, markerCount]}
        material={mats.steelCollar}
      >
        <torusGeometry args={[radius + 0.022, 0.018, 6, 22, collarArc]} />
      </instancedMesh>

      {/* Instanced distance plaque housings */}
      <instancedMesh
        ref={plaquePostInstRef}
        args={[undefined, undefined, markerCount]}
        material={mats.darkAnodized}
      >
        <boxGeometry args={[0.025, 0.16, 0.22]} />
      </instancedMesh>

      {/* Distance plaque labels (keep 4m step in performance mode to lower text draw calls) */}
      {env.distanceMarkers.map((dm, idx) => {
        if (effectiveTier === 'performance' && idx % 2 === 1) return null;
        return (
          <Text
            key={dm.label}
            position={[dm.position.x + 0.018, dm.position.y + 0.05, dm.position.z]}
            rotation={[0, Math.PI / 2, 0]}
            fontSize={0.085}
            color="#f8fafc"
            anchorX="center"
            anchorY="middle"
          >
            {dm.label}
          </Text>
        );
      })}

      {/* Physical obstacles & weld ridges */}
      {env.obstacles.map((obs) => {
        const sp = evaluateSpineAtS(env.spine, obs.s);
        const posX =
          sp.floorCenter.x + sp.left.x * obs.lateralOffset + sp.up.x * (obs.size.y * 0.5);
        const posY =
          sp.floorCenter.y + sp.left.y * obs.lateralOffset + sp.up.y * (obs.size.y * 0.5);
        const posZ =
          sp.floorCenter.z + sp.left.z * obs.lateralOffset + sp.up.z * (obs.size.y * 0.5);

        return (
          <mesh
            key={obs.id}
            position={[posX, posY, posZ]}
            quaternion={[sp.orientation.x, sp.orientation.y, sp.orientation.z, sp.orientation.w]}
            castShadow={castShadows}
            receiveShadow={castShadows}
          >
            {obs.shape === 'cylinder' ? (
              <cylinderGeometry args={[obs.size.x * 0.5, obs.size.x * 0.5, obs.size.y, 12]} />
            ) : (
              <boxGeometry args={[obs.size.x, obs.size.y, obs.size.z]} />
            )}
            <meshStandardMaterial color={obs.color} roughness={0.85} metalness={0.22} />
          </mesh>
        );
      })}

      {/* Visible pipe defects */}
      {env.defects.map((def) => {
        const sp = evaluateSpineAtS(env.spine, def.s);
        const isCrack = def.category === 'Crack';
        const isCorrosion = def.category === 'Corrosion';
        const isLeak = def.category === 'Leakage Indicator';

        return (
          <group
            key={def.id}
            position={[def.worldPosition.x, def.worldPosition.y, def.worldPosition.z]}
            quaternion={[sp.orientation.x, sp.orientation.y, sp.orientation.z, sp.orientation.w]}
            rotation={[0, 0, -def.angleRad]}
          >
            {isCrack ? (
              <mesh position={[0, 0.005, 0]} rotation={[0, 0.35, 0]}>
                <boxGeometry args={[0.16, 0.006, 0.014]} />
                <meshStandardMaterial color="#0b0f14" roughness={0.95} />
              </mesh>
            ) : isCorrosion ? (
              <mesh position={[0, 0.004, 0]} rotation={[-Math.PI / 2, 0, 0]}>
                <circleGeometry args={[0.11, 12]} />
                <meshStandardMaterial color="#7c2d12" roughness={0.92} metalness={0.15} />
              </mesh>
            ) : isLeak ? (
              <mesh position={[0, 0.004, 0]} rotation={[-Math.PI / 2, 0, 0]}>
                <planeGeometry args={[0.16, 0.24]} />
                <meshStandardMaterial
                  color="#0f2942"
                  roughness={0.15}
                  metalness={0.2}
                  transparent
                  opacity={0.75}
                />
              </mesh>
            ) : (
              <mesh position={[0, 0.006, 0]}>
                <boxGeometry args={[0.24, 0.014, 0.04]} />
                <meshStandardMaterial color="#9a3412" roughness={0.8} metalness={0.35} />
              </mesh>
            )}
          </group>
        );
      })}

      {/* Ferromagnetic steel collar */}
      {env.magneticZones.map((mz) => {
        const sp = evaluateSpineAtS(env.spine, mz.s);
        return (
          <mesh
            key={mz.label}
            position={[sp.pipeCenter.x, sp.pipeCenter.y, sp.pipeCenter.z]}
            quaternion={[sp.orientation.x, sp.orientation.y, sp.orientation.z, sp.orientation.w]}
          >
            <torusGeometry args={[radius + 0.036, 0.026, 8, 22]} />
            <meshStandardMaterial color="#b45309" roughness={0.38} metalness={0.82} />
          </mesh>
        );
      })}
    </group>
  );
}
