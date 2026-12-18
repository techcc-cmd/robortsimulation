import type {
  ChartSample,
  ClockMetrics,
  DefectObservation,
  EvaluationMetrics,
  FaultConfig,
  PointingState,
  SensorPacket,
  SimulationConfig,
} from '../types';

export interface SimulationLogEntry {
  packet: SensorPacket;
  truthPos: { x: number; y: number; z: number };
  truthDist: number;
  truthEulerDeg: { roll: number; pitch: number; yaw: number };
  fusedPos: { x: number; y: number; z: number };
  fusedVel: { x: number; y: number; z: number };
  fusedEulerDeg: { roll: number; pitch: number; yaw: number };
  fusedDist: number;
  imuOnlyPos: { x: number; y: number; z: number };
  wheelOnlyPos: { x: number; y: number; z: number };
  fusedError: number;
  imuError: number;
  encError: number;
  ekfUncertainty: number;
  pointingErrorDeg: number;
}

function escapeCsv(val: string | number): string {
  const s = String(val);
  if (s.includes(',') || s.includes('"') || s.includes('\n')) {
    return `"${s.replace(/"/g, '""')}"`;
  }
  return s;
}

function toCsv(headers: string[], rows: (string | number)[][]): string {
  const lines = [headers.map(escapeCsv).join(',')];
  for (const row of rows) {
    lines.push(row.map(escapeCsv).join(','));
  }
  return lines.join('\n');
}

export function buildRawSensorCsv(logs: SimulationLogEntry[]): string {
  const headers = [
    'timestamp_s',
    'sequence',
    'dt_s',
    'accel_x_mps2',
    'accel_y_mps2',
    'accel_z_mps2',
    'gyro_x_rads',
    'gyro_y_rads',
    'gyro_z_rads',
    'mag_x_uT',
    'mag_y_uT',
    'mag_z_uT',
    'enc_left_ticks',
    'enc_right_ticks',
    'enc_left_delta',
    'enc_right_delta',
  ];
  const rows = logs.map((e) => [
    e.packet.timestamp.toFixed(4),
    e.packet.sequence,
    e.packet.dt.toFixed(4),
    e.packet.accelerometer.x.toFixed(6),
    e.packet.accelerometer.y.toFixed(6),
    e.packet.accelerometer.z.toFixed(6),
    e.packet.gyroscope.x.toFixed(6),
    e.packet.gyroscope.y.toFixed(6),
    e.packet.gyroscope.z.toFixed(6),
    e.packet.magnetometer.x.toFixed(4),
    e.packet.magnetometer.y.toFixed(4),
    e.packet.magnetometer.z.toFixed(4),
    e.packet.encoder.leftTicks,
    e.packet.encoder.rightTicks,
    e.packet.encoder.leftDelta,
    e.packet.encoder.rightDelta,
  ]);
  return toCsv(headers, rows);
}

export function buildEstimatedNavigationCsv(logs: SimulationLogEntry[]): string {
  const headers = [
    'timestamp_s',
    'sequence',
    'est_px_m',
    'est_py_m',
    'est_pz_m',
    'est_vx_mps',
    'est_vy_mps',
    'est_vz_mps',
    'est_roll_deg',
    'est_pitch_deg',
    'est_yaw_deg',
    'est_distance_m',
    'ekf_uncertainty_m',
    'imu_only_px_m',
    'imu_only_pz_m',
    'wheel_only_px_m',
    'wheel_only_pz_m',
  ];
  const rows = logs.map((e) => [
    e.packet.timestamp.toFixed(4),
    e.packet.sequence,
    e.fusedPos.x.toFixed(5),
    e.fusedPos.y.toFixed(5),
    e.fusedPos.z.toFixed(5),
    e.fusedVel.x.toFixed(5),
    e.fusedVel.y.toFixed(5),
    e.fusedVel.z.toFixed(5),
    e.fusedEulerDeg.roll.toFixed(3),
    e.fusedEulerDeg.pitch.toFixed(3),
    e.fusedEulerDeg.yaw.toFixed(3),
    e.fusedDist.toFixed(5),
    e.ekfUncertainty.toFixed(5),
    e.imuOnlyPos.x.toFixed(5),
    e.imuOnlyPos.z.toFixed(5),
    e.wheelOnlyPos.x.toFixed(5),
    e.wheelOnlyPos.z.toFixed(5),
  ]);
  return toCsv(headers, rows);
}

export function buildGroundTruthComparisonCsv(logs: SimulationLogEntry[]): string {
  const headers = [
    'timestamp_s',
    'sequence',
    'true_px_m',
    'true_py_m',
    'true_pz_m',
    'true_roll_deg',
    'true_pitch_deg',
    'true_yaw_deg',
    'true_distance_m',
    'est_px_m',
    'est_py_m',
    'est_pz_m',
    'fused_error_m',
    'imu_only_error_m',
    'encoder_only_error_m',
    'pointing_error_deg',
  ];
  const rows = logs.map((e) => [
    e.packet.timestamp.toFixed(4),
    e.packet.sequence,
    e.truthPos.x.toFixed(5),
    e.truthPos.y.toFixed(5),
    e.truthPos.z.toFixed(5),
    e.truthEulerDeg.roll.toFixed(3),
    e.truthEulerDeg.pitch.toFixed(3),
    e.truthEulerDeg.yaw.toFixed(3),
    e.truthDist.toFixed(5),
    e.fusedPos.x.toFixed(5),
    e.fusedPos.y.toFixed(5),
    e.fusedPos.z.toFixed(5),
    e.fusedError.toFixed(5),
    e.imuError.toFixed(5),
    e.encError.toFixed(5),
    e.pointingErrorDeg.toFixed(3),
  ]);
  return toCsv(headers, rows);
}

export function buildDefectObservationsCsv(defects: DefectObservation[]): string {
  const headers = [
    'defect_id',
    'timestamp_s',
    'category',
    'est_robot_x_m',
    'est_robot_y_m',
    'est_robot_z_m',
    'est_roll_deg',
    'est_pitch_deg',
    'est_yaw_deg',
    'est_defect_x_m',
    'est_defect_y_m',
    'est_defect_z_m',
    'true_defect_x_m',
    'true_defect_y_m',
    'true_defect_z_m',
    'travelled_distance_m',
    'position_uncertainty_m',
    'localization_error_at_mark_m',
  ];
  const radToDeg = 180 / Math.PI;
  const rows = defects.map((d) => [
    d.id,
    d.timestamp.toFixed(3),
    d.category,
    d.estimatedRobotPosition.x.toFixed(4),
    d.estimatedRobotPosition.y.toFixed(4),
    d.estimatedRobotPosition.z.toFixed(4),
    (d.estimatedOrientation.roll * radToDeg).toFixed(2),
    (d.estimatedOrientation.pitch * radToDeg).toFixed(2),
    (d.estimatedOrientation.yaw * radToDeg).toFixed(2),
    d.estimatedDefectPosition.x.toFixed(4),
    d.estimatedDefectPosition.y.toFixed(4),
    d.estimatedDefectPosition.z.toFixed(4),
    d.trueDefectPosition.x.toFixed(4),
    d.trueDefectPosition.y.toFixed(4),
    d.trueDefectPosition.z.toFixed(4),
    d.travelledDistance.toFixed(4),
    d.positionUncertainty.toFixed(4),
    d.localizationErrorAtMark.toFixed(4),
  ]);
  return toCsv(headers, rows);
}

export function buildPerformanceSummaryJson(params: {
  environmentId: string;
  clock: ClockMetrics;
  metrics: EvaluationMetrics;
  pointing: PointingState;
  processedPackets: number;
  achievedFusionHz: number;
  totalDistanceTruth: number;
  totalDistanceEst: number;
  defectsCount: number;
  simConfig: SimulationConfig;
  faults: FaultConfig;
  recentCharts: ChartSample[];
}): string {
  return JSON.stringify(
    {
      generatedAtIso: new Date().toISOString(),
      dataSource: 'Physics-Based Simulation (Rapier3D + Virtual Sensor Engine)',
      environmentId: params.environmentId,
      simulationDurationSec: Number(params.clock.simTime.toFixed(3)),
      totalDistanceTravelledTruthM: Number(params.totalDistanceTruth.toFixed(4)),
      totalDistanceTravelledEstM: Number(params.totalDistanceEst.toFixed(4)),
      processedSensorPackets: params.processedPackets,
      achievedPhysicsHz: params.clock.achievedPhysicsHz,
      achievedFusionHz: params.achievedFusionHz,
      slowdownRatio: Number(params.clock.slowdownRatio.toFixed(3)),
      imuOnlyRmseM: Number(params.metrics.imuOnlyRmse.toFixed(5)),
      encoderOnlyRmseM: Number(params.metrics.encoderOnlyRmse.toFixed(5)),
      fusedPositionRmseM: Number(params.metrics.rmse.toFixed(5)),
      maxFusedPositionErrorM: Number(params.metrics.maxError.toFixed(5)),
      finalPositionDriftM: Number(params.metrics.finalDisplacementError.toFixed(5)),
      orientationErrorDeg: Number(params.metrics.orientationErrorDeg.toFixed(3)),
      headingErrorDeg: Number(params.metrics.headingErrorDeg.toFixed(3)),
      wirelessPointingErrorDeg: Number(params.pointing.pointingErrorDeg.toFixed(3)),
      markedDefectsCount: params.defectsCount,
      noteOnEvaluation:
        'RMSE and error values are computed directly from recorded simulation samples without artificial suppression.',
      faultConfiguration: params.faults,
      simulationConfiguration: params.simConfig,
      retainedRecentChartSamples: params.recentCharts.length,
    },
    null,
    2,
  );
}

export function triggerFileDownload(filename: string, content: string, mimeType: string): void {
  const blob = new Blob([content], { type: mimeType });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  URL.revokeObjectURL(url);
}
