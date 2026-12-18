import type {
  DefectCategory,
  DefectObservation,
  PhysicsSample,
  TrackState,
  Vec3,
} from '../types';
import { quatRotateVec } from '../algorithms/quaternion';

const CAMERA_INSPECTION_RANGE_M = 0.45; // Simulated front camera observation focal distance ahead of chassis

/**
 * Computes estimated defect world location strictly from the estimated robot pose
 * plus the documented simulated forward camera observation offset.
 * Separately records the true observation point for evaluation comparison only.
 */
export function buildDefectObservation(
  index: number,
  category: DefectCategory,
  fusedTrack: TrackState,
  positionUncertainty: number,
  truthSample: PhysicsSample,
): DefectObservation {
  const cameraOffsetBody: Vec3 = { x: 0, y: 0, z: CAMERA_INSPECTION_RANGE_M };

  const estOffsetWorld = quatRotateVec(fusedTrack.orientation, cameraOffsetBody);
  const estimatedDefectPosition: Vec3 = {
    x: fusedTrack.position.x + estOffsetWorld.x,
    y: fusedTrack.position.y + estOffsetWorld.y,
    z: fusedTrack.position.z + estOffsetWorld.z,
  };

  const trueOffsetWorld = quatRotateVec(truthSample.orientation, cameraOffsetBody);
  const trueDefectPosition: Vec3 = {
    x: truthSample.position.x + trueOffsetWorld.x,
    y: truthSample.position.y + trueOffsetWorld.y,
    z: truthSample.position.z + trueOffsetWorld.z,
  };

  const localizationErrorAtMark = Math.hypot(
    fusedTrack.position.x - truthSample.position.x,
    fusedTrack.position.y - truthSample.position.y,
    fusedTrack.position.z - truthSample.position.z,
  );

  return {
    id: `DEF-${String(index).padStart(3, '0')}`,
    timestamp: truthSample.timestamp,
    category,
    estimatedRobotPosition: { ...fusedTrack.position },
    estimatedOrientation: { ...fusedTrack.euler },
    estimatedDefectPosition,
    trueRobotPositionAtMark: { ...truthSample.position },
    trueDefectPosition,
    travelledDistance: fusedTrack.travelledDistance,
    positionUncertainty,
    localizationErrorAtMark,
  };
}
