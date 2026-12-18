import type { DefectCategory, EnvironmentId, Quat, Vec3 } from '../types';
import { quatFromEuler } from '../algorithms/quaternion';

export interface SpineSample {
  s: number; // arc length along centerline floor (m)
  floorCenter: Vec3; // world position of bottom floor centerline
  pipeCenter: Vec3; // world position of circular pipe centerline
  tangent: Vec3; // unit forward tangent along pipe
  up: Vec3; // unit up normal perpendicular to tangent
  left: Vec3; // unit left vector (up x tangent)
  pitchRad: number; // nose-up pitch
  yawRad: number; // heading CCW around +Y
  orientation: Quat;
}

export interface PipeObstacle {
  id: string;
  s: number; // arc length along pipe
  lateralOffset: number; // +left / -right from floor centerline (m)
  size: Vec3; // full width (x), height (y), length (z)
  shape: 'box' | 'ridge' | 'cylinder';
  color: string;
  label: string;
}

export interface PipeDefectSite {
  id: string;
  s: number;
  angleRad: number; // angle around inner pipe circumference (0 = bottom floor, +/- PI/2 = walls)
  category: DefectCategory;
  worldPosition: Vec3;
  size: number;
  description: string;
}

export interface MagneticDisturbanceZone {
  s: number;
  radius: number;
  peakFieldWorld: Vec3; // uT
  label: string;
}

export interface PipelineEnvironmentDef {
  id: EnvironmentId;
  name: string;
  subtitle: string;
  length: number;
  diameter: number;
  surfaceFriction: number;
  spine: SpineSample[];
  obstacles: PipeObstacle[];
  defects: PipeDefectSite[];
  magneticZones: MagneticDisturbanceZone[];
  distanceMarkers: Array<{ s: number; position: Vec3; orientation: Quat; label: string }>;
  waypoints: Vec3[]; // centerline guidance waypoints for autonomous demo
}

function normalize(v: Vec3): Vec3 {
  const n = Math.hypot(v.x, v.y, v.z);
  return n > 1e-9 ? { x: v.x / n, y: v.y / n, z: v.z / n } : { x: 0, y: 0, z: 1 };
}

function cross(a: Vec3, b: Vec3): Vec3 {
  return {
    x: a.y * b.z - a.z * b.y,
    y: a.z * b.x - a.x * b.z,
    z: a.x * b.y - a.y * b.x,
  };
}

function buildSpineFromCurvature(
  length: number,
  pipeRadius: number,
  steps: number,
  getAngles: (s: number, totalLength: number) => { yaw: number; pitch: number },
): SpineSample[] {
  const samples: SpineSample[] = [];
  const ds = length / steps;
  let pos: Vec3 = { x: 0, y: 0, z: 0 };

  for (let i = 0; i <= steps; i++) {
    const s = i * ds;
    const { yaw, pitch } = getAngles(s, length);
    const cp = Math.cos(pitch);
    const sp = Math.sin(pitch);
    const cy = Math.cos(yaw);
    const sy = Math.sin(yaw);

    // Forward tangent in Y-up frame
    const tangent = normalize({
      x: sy * cp,
      y: sp,
      z: cy * cp,
    });

    // Left is horizontal perpendicular to forward in XZ plane
    const worldUp: Vec3 = { x: 0, y: 1, z: 0 };
    const left = normalize(cross(worldUp, tangent));
    const up = normalize(cross(tangent, left));
    const orientation = quatFromEuler(0, pitch, yaw);

    const pipeCenter: Vec3 = {
      x: pos.x + up.x * pipeRadius,
      y: pos.y + up.y * pipeRadius,
      z: pos.z + up.z * pipeRadius,
    };

    samples.push({
      s,
      floorCenter: { ...pos },
      pipeCenter,
      tangent,
      up,
      left,
      pitchRad: pitch,
      yawRad: yaw,
      orientation,
    });

    if (i < steps) {
      const nextAngles = getAngles(s + 0.5 * ds, length);
      const cpMid = Math.cos(nextAngles.pitch);
      const spMid = Math.sin(nextAngles.pitch);
      const cyMid = Math.cos(nextAngles.yaw);
      const syMid = Math.sin(nextAngles.yaw);
      pos = {
        x: pos.x + syMid * cpMid * ds,
        y: pos.y + spMid * ds,
        z: pos.z + cyMid * cpMid * ds,
      };
    }
  }

  return samples;
}

export function evaluateSpineAtS(spine: SpineSample[], s: number): SpineSample {
  if (spine.length === 0) {
    throw new Error('Empty pipeline spine');
  }
  if (s <= spine[0].s) return spine[0];
  const last = spine[spine.length - 1];
  if (s >= last.s) return last;

  for (let i = 0; i < spine.length - 1; i++) {
    const a = spine[i];
    const b = spine[i + 1];
    if (s >= a.s && s <= b.s) {
      const t = (s - a.s) / Math.max(1e-9, b.s - a.s);
      const lerpVec = (u: Vec3, v: Vec3): Vec3 => ({
        x: u.x + (v.x - u.x) * t,
        y: u.y + (v.y - u.y) * t,
        z: u.z + (v.z - u.z) * t,
      });
      const pitchRad = a.pitchRad + (b.pitchRad - a.pitchRad) * t;
      const yawRad = a.yawRad + (b.yawRad - a.yawRad) * t;
      return {
        s,
        floorCenter: lerpVec(a.floorCenter, b.floorCenter),
        pipeCenter: lerpVec(a.pipeCenter, b.pipeCenter),
        tangent: normalize(lerpVec(a.tangent, b.tangent)),
        up: normalize(lerpVec(a.up, b.up)),
        left: normalize(lerpVec(a.left, b.left)),
        pitchRad,
        yawRad,
        orientation: quatFromEuler(0, pitchRad, yawRad),
      };
    }
  }
  return last;
}

function smoothStep(edge0: number, edge1: number, x: number): number {
  const t = Math.max(0, Math.min(1, (x - edge0) / Math.max(1e-6, edge1 - edge0)));
  return t * t * (3 - 2 * t);
}

export function buildPipelineEnvironment(
  envId: EnvironmentId,
  length = 20,
  diameter = 1.2,
): PipelineEnvironmentDef {
  const radius = diameter * 0.5;
  const steps = envId === 'straight' ? Math.max(14, Math.round(length * 0.7)) : Math.max(32, Math.round(length * 1.8));

  let name = 'Straight Inspection Pipeline';
  let subtitle = '20m nominal straight sewer/water main with weld seams and mild joint interference';
  let surfaceFriction = 0.85;
  let getAngles: (s: number, L: number) => { yaw: number; pitch: number } = () => ({
    yaw: 0,
    pitch: 0,
  });

  if (envId === 'curved') {
    name = 'Curved Pipeline Section';
    subtitle = 'Smooth 55-degree left bend followed by straight recovery section';
    surfaceFriction = 0.82;
    const maxYaw = (55 * Math.PI) / 180;
    getAngles = (s, L) => ({
      yaw: maxYaw * smoothStep(0.18 * L, 0.72 * L, s),
      pitch: 0,
    });
  } else if (envId === 'inclined') {
    name = 'Inclined Pipeline Section';
    subtitle = 'Flat portal transitioning to 10-degree uphill climb and upper landing';
    surfaceFriction = 0.88;
    const maxPitch = (10 * Math.PI) / 180;
    getAngles = (s, L) => {
      const rampUp = smoothStep(0.16 * L, 0.28 * L, s);
      const rampDown = 1 - smoothStep(0.68 * L, 0.82 * L, s);
      return {
        yaw: 0,
        pitch: maxPitch * rampUp * rampDown,
      };
    };
  } else if (envId === 'obstacles') {
    name = 'Obstacle Inspection Course';
    subtitle = 'Combined 30-degree curve, mild 6-degree ramp, weld ridges and traversable debris';
    surfaceFriction = 0.78;
    const maxYaw = (30 * Math.PI) / 180;
    const maxPitch = (6 * Math.PI) / 180;
    getAngles = (s, L) => {
      const yaw = maxYaw * smoothStep(0.16 * L, 0.50 * L, s);
      const rampUp = smoothStep(0.52 * L, 0.62 * L, s);
      const rampDown = 1 - smoothStep(0.76 * L, 0.88 * L, s);
      return {
        yaw,
        pitch: maxPitch * rampUp * rampDown,
      };
    };
  }

  const spine = buildSpineFromCurvature(length, radius, steps, getAngles);

  const obstacles: PipeObstacle[] = [];
  if (envId === 'straight') {
    obstacles.push(
      { id: 'ridge-1', s: 6.5, lateralOffset: 0, size: { x: 0.42, y: 0.014, z: 0.12 }, shape: 'ridge', color: '#475569', label: 'Weld Seam 1' },
      { id: 'ridge-2', s: 13.5, lateralOffset: 0, size: { x: 0.42, y: 0.016, z: 0.12 }, shape: 'ridge', color: '#475569', label: 'Weld Seam 2' },
    );
  } else if (envId === 'curved') {
    obstacles.push(
      { id: 'ridge-c1', s: 7.0, lateralOffset: 0, size: { x: 0.42, y: 0.014, z: 0.10 }, shape: 'ridge', color: '#475569', label: 'Curved Joint Seam' },
      { id: 'ridge-c2', s: 15.0, lateralOffset: 0, size: { x: 0.42, y: 0.015, z: 0.10 }, shape: 'ridge', color: '#475569', label: 'Recovery Joint Seam' },
    );
  } else if (envId === 'inclined') {
    obstacles.push(
      { id: 'ridge-i1', s: 7.5, lateralOffset: 0, size: { x: 0.42, y: 0.014, z: 0.12 }, shape: 'ridge', color: '#475569', label: 'Slope Flange Seam' },
      { id: 'ridge-i2', s: 15.5, lateralOffset: 0, size: { x: 0.42, y: 0.014, z: 0.12 }, shape: 'ridge', color: '#475569', label: 'Plateau Joint Seam' },
    );
  } else if (envId === 'obstacles') {
    obstacles.push(
      { id: 'obs-1', s: 4.5, lateralOffset: 0, size: { x: 0.42, y: 0.024, z: 0.16 }, shape: 'ridge', color: '#64748b', label: 'Raised Weld Ridge' },
      { id: 'obs-2', s: 8.2, lateralOffset: -0.14, size: { x: 0.15, y: 0.028, z: 0.22 }, shape: 'box', color: '#b45309', label: 'Sediment Deposit' },
      { id: 'obs-3', s: 11.4, lateralOffset: 0.14, size: { x: 0.14, y: 0.028, z: 0.20 }, shape: 'box', color: '#92400e', label: 'Scale Debris' },
      { id: 'obs-4', s: 14.5, lateralOffset: 0, size: { x: 0.40, y: 0.025, z: 0.18 }, shape: 'ridge', color: '#475569', label: 'Joint Lip' },
      { id: 'obs-5', s: 17.0, lateralOffset: -0.12, size: { x: 0.15, y: 0.026, z: 0.20 }, shape: 'cylinder', color: '#78350f', label: 'Pipe Scale Block' },
    );
  }

  const defectSpecs: Array<{ s: number; angleRad: number; category: DefectCategory; description: string }> = [
    { s: length * 0.22, angleRad: 0.45, category: 'Corrosion', description: 'Internal wall pitting corrosion band' },
    { s: length * 0.48, angleRad: -0.65, category: 'Crack', description: 'Circumferential hairline stress crack' },
    { s: length * 0.68, angleRad: 0.0, category: 'Joint Damage', description: 'Gasket misalignment and joint lip wear' },
    { s: length * 0.84, angleRad: 0.55, category: 'Leakage Indicator', description: 'Moisture seepage streak near crown joint' },
  ];

  const defects: PipeDefectSite[] = defectSpecs.map((spec, idx) => {
    const sample = evaluateSpineAtS(spine, spec.s);
    // Position defect near inner pipe wall at angleRad from bottom center
    const rWall = radius - 0.015;
    const radialDownOffset = -Math.cos(spec.angleRad) * rWall;
    const radialLeftOffset = Math.sin(spec.angleRad) * rWall;
    const worldPosition: Vec3 = {
      x: sample.pipeCenter.x + sample.up.x * radialDownOffset + sample.left.x * radialLeftOffset,
      y: sample.pipeCenter.y + sample.up.y * radialDownOffset + sample.left.y * radialLeftOffset,
      z: sample.pipeCenter.z + sample.up.z * radialDownOffset + sample.left.z * radialLeftOffset,
    };
    return {
      id: `DEF-ENV-${idx + 1}`,
      s: spec.s,
      angleRad: spec.angleRad,
      category: spec.category,
      worldPosition,
      size: 0.22,
      description: spec.description,
    };
  });

  const magneticZones: MagneticDisturbanceZone[] = [
    {
      s: length * 0.58,
      radius: 1.6,
      peakFieldWorld: { x: 28, y: -18, z: -22 },
      label: 'Ferromagnetic Pipe Collar',
    },
  ];

  const distanceMarkers: Array<{ s: number; position: Vec3; orientation: Quat; label: string }> = [];
  for (let s = 0; s <= length + 1e-6; s += 2) {
    const clampedS = Math.min(length, s);
    const sample = evaluateSpineAtS(spine, clampedS);
    distanceMarkers.push({
      s: clampedS,
      position: {
        x: sample.floorCenter.x + sample.left.x * (radius + 0.12),
        y: sample.floorCenter.y + 0.04,
        z: sample.floorCenter.z + sample.left.z * (radius + 0.12),
      },
      orientation: sample.orientation,
      label: `${clampedS.toFixed(0)}m`,
    });
  }

  const waypoints: Vec3[] = [];
  for (let s = 1.0; s <= length - 1.2; s += 1.0) {
    const sample = evaluateSpineAtS(spine, s);
    waypoints.push({ ...sample.floorCenter });
  }

  return {
    id: envId,
    name,
    subtitle,
    length,
    diameter,
    surfaceFriction,
    spine,
    obstacles,
    defects,
    magneticZones,
    distanceMarkers,
    waypoints,
  };
}
