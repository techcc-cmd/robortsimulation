import { useState } from 'react';
import { CheckCircle2, Cpu, Eye, Radio } from 'lucide-react';
import type { EngineeringOverlays } from '../../types';
import { RAD_TO_DEG } from '../../algorithms/quaternion';
import { useSimulationStore } from '../../store/simulationStore';
import { RadarBearingWidget } from './RadarBearingWidget';

function n(val: number | undefined, d = 3): string {
  if (val === undefined || !Number.isFinite(val)) return '0.000';
  return val.toFixed(d);
}

const OVERLAY_ITEMS: Array<{ key: keyof EngineeringOverlays; label: string; color?: string }> = [
  { key: 'robotBodyAxes', label: 'Robot Body Axes' },
  { key: 'worldAxes', label: 'World Origin Axes' },
  { key: 'accelVector', label: 'Accel Vector', color: '#f97316' },
  { key: 'angularVelVector', label: 'Angular Vel Vector', color: '#ec4899' },
  { key: 'magFieldVector', label: 'Mag Field Vector', color: '#a855f7' },
  { key: 'velocityVector', label: 'Velocity Vector', color: '#38BDF8' },
  { key: 'estimatedHeading', label: 'Est Heading Arrow', color: '#14B8A6' },
  { key: 'uncertaintyEllipsoid', label: 'Uncertainty Ellipsoid', color: '#14B8A6' },
  { key: 'truthTrajectory', label: 'Truth Trajectory', color: '#F1F5F9' },
  { key: 'ekfTrajectory', label: 'EKF Trajectory', color: '#14B8A6' },
  { key: 'imuTrajectory', label: 'IMU-Only Trajectory', color: '#F59E0B' },
  { key: 'encoderTrajectory', label: 'Encoder Trajectory', color: '#a855f7' },
  { key: 'wirelessBearing', label: 'Wireless Beam', color: '#38BDF8' },
  { key: 'trueBearing', label: 'True RF Bearing', color: '#F1F5F9' },
  { key: 'defectMarkers', label: 'Defect Markers', color: '#F59E0B' },
];

export function TelemetryPanel() {
  const [gyroDegMode, setGyroDegMode] = useState(false);
  const [showOverlaysDrawer, setShowOverlaysDrawer] = useState(false);

  const latestNav = useSimulationStore((s) => s.latestNav);
  const latestTruth = useSimulationStore((s) => s.latestTruth);
  const latestTruthEuler = useSimulationStore((s) => s.latestTruthEuler);
  const pointing = useSimulationStore((s) => s.pointing);
  const metrics = useSimulationStore((s) => s.metrics);
  const overlays = useSimulationStore((s) => s.overlays);
  const toggleOverlay = useSimulationStore((s) => s.toggleOverlay);

  const pkt = latestNav?.latestPacket;
  const madgwick = latestNav?.madgwick;
  const ekf = latestNav?.ekf;
  const fused = latestNav?.fusedTrack;

  const estSpeed = fused
    ? Math.hypot(fused.velocity.x, fused.velocity.y, fused.velocity.z)
    : 0;

  return (
    <aside className="flex h-full w-full flex-col overflow-y-auto border-l border-[#243244] bg-[#0D141E] p-2.5 text-xs space-y-2.5 lg:w-[310px]">
      {/* Compact Sensor Matrix */}
      <section className="rounded border border-[#243244] bg-[#111C29] p-2 space-y-1.5">
        <div className="flex items-center justify-between border-b border-[#243244] pb-1">
          <span className="text-[10px] font-semibold uppercase tracking-wider text-[#38BDF8]">
            Sensor Telemetry
          </span>
          <span className="font-mono text-[10px] text-[#94A3B8] tabular-nums">
            PKT #{pkt?.sequence ?? 0}
          </span>
        </div>

        <table className="w-full font-mono text-[10.5px] tabular-nums">
          <thead>
            <tr className="text-[9px] text-[#94A3B8]">
              <th className="text-left font-normal">SENSOR</th>
              <th className="text-right font-normal">X</th>
              <th className="text-right font-normal">Y</th>
              <th className="text-right font-normal">Z</th>
            </tr>
          </thead>
          <tbody className="divide-y divide-[#243244]/50 text-[#F1F5F9]">
            <tr>
              <td className="py-1 text-[#94A3B8]">ACC (m/s²)</td>
              <td className="py-1 text-right">{n(pkt?.accelerometer.x, 2)}</td>
              <td className="py-1 text-right">{n(pkt?.accelerometer.y, 2)}</td>
              <td className="py-1 text-right">{n(pkt?.accelerometer.z, 2)}</td>
            </tr>
            <tr>
              <td className="py-1 text-[#94A3B8]">
                <button
                  onClick={() => setGyroDegMode((v) => !v)}
                  className="hover:text-[#38BDF8]"
                  title="Toggle rad/s vs deg/s"
                >
                  GYR ({gyroDegMode ? '°/s' : 'r/s'})
                </button>
              </td>
              <td className="py-1 text-right">
                {n(pkt ? pkt.gyroscope.x * (gyroDegMode ? RAD_TO_DEG : 1) : 0, gyroDegMode ? 1 : 3)}
              </td>
              <td className="py-1 text-right">
                {n(pkt ? pkt.gyroscope.y * (gyroDegMode ? RAD_TO_DEG : 1) : 0, gyroDegMode ? 1 : 3)}
              </td>
              <td className="py-1 text-right">
                {n(pkt ? pkt.gyroscope.z * (gyroDegMode ? RAD_TO_DEG : 1) : 0, gyroDegMode ? 1 : 3)}
              </td>
            </tr>
            <tr>
              <td className="py-1 text-[#94A3B8]">
                MAG (µT){' '}
                {madgwick && !madgwick.magReliable && (
                  <span className="rounded bg-[#F59E0B]/20 px-1 text-[8px] text-[#F59E0B]">6DOF</span>
                )}
              </td>
              <td className="py-1 text-right">{n(pkt?.magnetometer.x, 1)}</td>
              <td className="py-1 text-right">{n(pkt?.magnetometer.y, 1)}</td>
              <td className="py-1 text-right">{n(pkt?.magnetometer.z, 1)}</td>
            </tr>
          </tbody>
        </table>

        <div className="flex items-center justify-between border-t border-[#243244] pt-1 font-mono text-[10px] tabular-nums text-[#94A3B8]">
          <span>
            ENC L: <span className="text-[#F1F5F9]">{pkt?.encoder.leftTicks ?? 0}</span> (
            {n(latestNav?.encoderLeftVelocity, 2)}m/s)
          </span>
          <span>
            R: <span className="text-[#F1F5F9]">{pkt?.encoder.rightTicks ?? 0}</span> (
            {n(latestNav?.encoderRightVelocity, 2)}m/s)
          </span>
        </div>
      </section>

      {/* Navigation State & Uncertainty */}
      <section className="rounded border border-[#243244] bg-[#111C29] p-2 space-y-1.5">
        <div className="flex items-center justify-between border-b border-[#243244] pb-1">
          <span className="text-[10px] font-semibold uppercase tracking-wider text-[#14B8A6]">
            Navigation State (EKF + Madgwick)
          </span>
          <div className="flex items-center gap-1">
            {ekf?.zuptActive && (
              <span className="rounded bg-[#38BDF8]/20 px-1 py-0.5 font-mono text-[9px] text-[#38BDF8]">
                ZUPT
              </span>
            )}
            {ekf?.slipDetected && (
              <span className="rounded bg-[#F59E0B]/20 px-1 py-0.5 font-mono text-[9px] text-[#F59E0B]">
                SLIP
              </span>
            )}
          </div>
        </div>

        <div className="grid grid-cols-[100px_1fr] gap-y-0.5 font-mono text-[10.5px] tabular-nums">
          <span className="text-[#94A3B8]">Est XYZ (m)</span>
          <span className="text-right text-[#14B8A6]">
            {n(fused?.position.x, 2)}, {n(fused?.position.y, 2)}, {n(fused?.position.z, 2)}
          </span>
          <span className="text-[#94A3B8]">True XYZ (m)</span>
          <span className="text-right text-[#F1F5F9]">
            {n(latestTruth?.position.x, 2)}, {n(latestTruth?.position.y, 2)},{' '}
            {n(latestTruth?.position.z, 2)}
          </span>
          <span className="text-[#94A3B8]">R / P / Y (°)</span>
          <span className="text-right text-[#F1F5F9]">
            {n((madgwick?.euler.roll ?? 0) * RAD_TO_DEG, 1)} /{' '}
            {n((madgwick?.euler.pitch ?? 0) * RAD_TO_DEG, 1)} /{' '}
            {n((madgwick?.euler.yaw ?? 0) * RAD_TO_DEG, 1)}
          </span>
          <span className="text-[#94A3B8]">True / Raw Yaw</span>
          <span className="text-right text-[#94A3B8]">
            {n(latestTruthEuler.yaw * RAD_TO_DEG, 1)}° /{' '}
            {n((madgwick?.rawGyroEuler.yaw ?? 0) * RAD_TO_DEG, 1)}°
          </span>
          <span className="text-[#94A3B8]">Vel / Dist</span>
          <span className="text-right text-[#F1F5F9]">
            {n(estSpeed, 2)} m/s · {n(fused?.travelledDistance, 2)} m
          </span>
          <span className="text-[#94A3B8]">Uncert / RMSE</span>
          <span className="text-right text-[#F59E0B]">
            ±{n(ekf?.positionUncertaintyNorm, 3)}m · {n(metrics.rmse, 3)}m
          </span>
        </div>

        <div className="flex items-center justify-between border-t border-[#243244] pt-1 font-mono text-[9.5px]">
          <span className="text-[#94A3B8]">EKF Health</span>
          <span className="inline-flex items-center gap-1 text-[#14B8A6]">
            <CheckCircle2 className="h-3 w-3" />
            {(ekf?.numericalHealth ?? 'nominal').toUpperCase()}
          </span>
        </div>
      </section>

      {/* Radar Wireless Pointing */}
      <section className="rounded border border-[#243244] bg-[#111C29] p-2 space-y-1.5">
        <div className="flex items-center justify-between">
          <span className="inline-flex items-center gap-1 text-[10px] font-semibold uppercase tracking-wider text-[#38BDF8]">
            <Radio className="h-3 w-3" />
            Wireless Pointing Radar
          </span>
          <span className="font-mono text-[9.5px] text-[#94A3B8] tabular-nums">
            {n(pointing.commStats.signalStrengthDbm, 0)} dBm ·{' '}
            {(pointing.commStats.packetLossRate * 100).toFixed(1)}% loss
          </span>
        </div>
        <RadarBearingWidget pointing={pointing} />
      </section>

      {/* Engineering Visual Overlays Toggle Drawer */}
      <section className="rounded border border-[#243244] bg-[#111C29] p-2">
        <button
          onClick={() => setShowOverlaysDrawer((v) => !v)}
          className="flex w-full items-center justify-between text-[10px] font-semibold uppercase tracking-wider text-[#F1F5F9]"
        >
          <span className="inline-flex items-center gap-1.5">
            <Eye className="h-3.5 w-3.5 text-[#38BDF8]" />
            3D Engineering Overlays
          </span>
          <span className="font-mono text-[10px] text-[#94A3B8]">
            {showOverlaysDrawer ? 'HIDE' : 'SHOW'}
          </span>
        </button>

        {showOverlaysDrawer && (
          <div className="mt-2 grid grid-cols-1 gap-1 border-t border-[#243244] pt-2 text-[10.5px]">
            {OVERLAY_ITEMS.map((item) => (
              <label
                key={item.key}
                className="flex cursor-pointer items-center justify-between rounded px-1 py-0.5 hover:bg-[#080D14]"
              >
                <span className="flex items-center gap-1.5 text-[#94A3B8]">
                  {item.color && (
                    <span
                      className="h-2 w-2 rounded-full"
                      style={{ backgroundColor: item.color }}
                    />
                  )}
                  {item.label}
                </span>
                <input
                  type="checkbox"
                  checked={overlays[item.key]}
                  onChange={() => toggleOverlay(item.key)}
                  className="accent-[#38BDF8]"
                />
              </label>
            ))}
          </div>
        )}
      </section>

      {/* Compact Worker Stats */}
      <div className="flex items-center justify-between rounded border border-[#243244] bg-[#111C29] px-2 py-1.5 font-mono text-[9.5px] tabular-nums text-[#94A3B8]">
        <span className="inline-flex items-center gap-1">
          <Cpu className="h-3 w-3 text-[#14B8A6]" /> Worker{' '}
          {n(latestNav?.workerMetrics.processingLatencyMs, 2)}ms
        </span>
        <span>Q:{latestNav?.workerMetrics.queueBacklog ?? 0}</span>
        <span>Drop:{latestNav?.workerMetrics.droppedSamples ?? 0}</span>
      </div>
    </aside>
  );
}
