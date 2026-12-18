import { Line, Text } from '@react-three/drei';
import type { DefectObservation } from '../types';

interface DefectMarkerProps {
  defects: DefectObservation[];
  visible: boolean;
  selectedDefectId: string | null;
  onSelectDefect: (id: string) => void;
}

export function DefectMarkers({
  defects,
  visible,
  selectedDefectId,
  onSelectDefect,
}: DefectMarkerProps) {
  if (!visible) return null;

  return (
    <group>
      {defects.map((obs, idx) => {
        const est = obs.estimatedDefectPosition;
        const truth = obs.trueDefectPosition;
        const selected = obs.id === selectedDefectId;
        const pinColor = selected ? '#38bdf8' : '#f59e0b';

        return (
          <group key={obs.id}>
            {/* Clickable numbered 3D beacon pin at estimated observation location */}
            <group
              position={[est.x, est.y + 0.16, est.z]}
              onClick={(e) => {
                e.stopPropagation();
                onSelectDefect(obs.id);
              }}
            >
              {/* Beacon pin stem */}
              <mesh position={[0, -0.08, 0]}>
                <cylinderGeometry args={[0.006, 0.006, 0.16, 8]} />
                <meshStandardMaterial color={pinColor} />
              </mesh>
              {/* Octahedral marker head */}
              <mesh scale={selected ? 1.35 : 1}>
                <octahedronGeometry args={[0.06, 0]} />
                <meshStandardMaterial
                  color={pinColor}
                  emissive={pinColor}
                  emissiveIntensity={selected ? 1.8 : 0.9}
                  toneMapped={false}
                />
              </mesh>
              <Text
                position={[0, 0.13, 0]}
                fontSize={0.095}
                color={selected ? '#38bdf8' : '#fbbf24'}
                anchorX="center"
              >
                {`#${idx + 1} ${obs.category}`}
              </Text>
            </group>

            {/* True observation location reference ring */}
            <mesh position={[truth.x, truth.y + 0.03, truth.z]} rotation={[-Math.PI / 2, 0, 0]}>
              <ringGeometry args={[0.045, 0.068, 18]} />
              <meshBasicMaterial color="#f8fafc" transparent opacity={0.75} side={2} />
            </mesh>

            {/* Discrepancy tether */}
            <Line
              points={[
                [est.x, est.y + 0.16, est.z],
                [truth.x, truth.y + 0.03, truth.z],
              ]}
              color="#f59e0b"
              lineWidth={1}
              transparent
              opacity={0.65}
            />
          </group>
        );
      })}
    </group>
  );
}
