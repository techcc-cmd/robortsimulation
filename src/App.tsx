import React, { Suspense, lazy } from 'react';
import { ControlPanel } from './components/controls/ControlPanel';
import { HeaderBar } from './components/layout/HeaderBar';
import { DefectInspectorModal } from './components/telemetry/DefectInspectorModal';
import { PerformanceMonitor } from './components/telemetry/PerformanceMonitor';
import { RadarBearingWidget } from './components/telemetry/RadarBearingWidget';
import { TelemetryPanel } from './components/telemetry/TelemetryPanel';
import { Viewport3D } from './components/Viewport3D';
import { RAD_TO_DEG } from './algorithms/quaternion';
import { useSimulationStore } from './store/simulationStore';

const LazyBottomAnalyticsPanel = lazy(
  () => import('./components/charts/LiveChartsPanel'),
);

const PresentationHud = React.memo(function PresentationHud() {
  const latestNav = useSimulationStore((s) => s.latestNav);
  const latestTruth = useSimulationStore((s) => s.latestTruth);
  const metrics = useSimulationStore((s) => s.metrics);
  const pointing = useSimulationStore((s) => s.pointing);
  const defects = useSimulationStore((s) => s.defects);
  const demoInfo = useSimulationStore((s) => s.demoInfo);
  const controlMode = useSimulationStore((s) => s.controlMode);

  const pkt = latestNav?.latestPacket;
  const fused = latestNav?.fusedTrack;

  return (
    <div className="pointer-events-none absolute right-5 top-14 z-20 flex w-72 flex-col gap-2">
      {controlMode === 'demo' && (
        <div className="rounded border border-[#14B8A6]/50 bg-[#0D141E]/92 p-2.5 text-xs">
          <div className="font-mono text-[10px] text-[#14B8A6]">
            AUTONOMOUS DEMO STEP {demoInfo.stepIndex}/{demoInfo.totalSteps}
          </div>
          <div className="mt-0.5 font-semibold text-[#F1F5F9]">{demoInfo.title}</div>
          <div className="text-[10px] text-[#94A3B8]">{demoInfo.description}</div>
        </div>
      )}

      <div className="rounded border border-[#243244] bg-[#0D141E]/92 p-2.5 font-mono text-[10.5px] tabular-nums space-y-1">
        <div className="text-[10px] font-sans font-semibold uppercase tracking-wider text-[#38BDF8]">
          Live Sensor &amp; Fusion HUD
        </div>
        <div className="flex justify-between">
          <span className="text-[#94A3B8]">ACC (m/s²)</span>
          <span>
            {pkt
              ? `${pkt.accelerometer.x.toFixed(2)}, ${pkt.accelerometer.y.toFixed(2)}, ${pkt.accelerometer.z.toFixed(2)}`
              : '0.00, 9.81, 0.00'}
          </span>
        </div>
        <div className="flex justify-between">
          <span className="text-[#94A3B8]">GYR (rad/s)</span>
          <span>
            {pkt
              ? `${pkt.gyroscope.x.toFixed(3)}, ${pkt.gyroscope.y.toFixed(3)}, ${pkt.gyroscope.z.toFixed(3)}`
              : '0.000, 0.000, 0.000'}
          </span>
        </div>
        <div className="flex justify-between border-t border-[#243244] pt-1">
          <span className="text-[#94A3B8]">EKF Pos (m)</span>
          <span className="text-[#14B8A6]">
            {fused
              ? `${fused.position.x.toFixed(2)}, ${fused.position.y.toFixed(2)}, ${fused.position.z.toFixed(2)}`
              : '0.00, 0.10, 0.35'}
          </span>
        </div>
        <div className="flex justify-between">
          <span className="text-[#94A3B8]">True Pos (m)</span>
          <span>
            {latestTruth
              ? `${latestTruth.position.x.toFixed(2)}, ${latestTruth.position.y.toFixed(2)}, ${latestTruth.position.z.toFixed(2)}`
              : '0.00, 0.10, 0.35'}
          </span>
        </div>
        <div className="flex justify-between">
          <span className="text-[#94A3B8]">R/P/Y (°)</span>
          <span>
            {latestNav
              ? `${(latestNav.madgwick.euler.roll * RAD_TO_DEG).toFixed(1)} / ${(latestNav.madgwick.euler.pitch * RAD_TO_DEG).toFixed(1)} / ${(latestNav.madgwick.euler.yaw * RAD_TO_DEG).toFixed(1)}`
              : '0.0 / 0.0 / 0.0'}
          </span>
        </div>
        <div className="flex justify-between border-t border-[#243244] pt-1">
          <span className="text-[#94A3B8]">EKF vs IMU RMSE</span>
          <span>
            <span className="text-[#14B8A6]">{metrics.rmse.toFixed(3)}m</span> /{' '}
            <span className="text-[#F59E0B]">{metrics.imuOnlyRmse.toFixed(3)}m</span>
          </span>
        </div>
        <div className="flex justify-between">
          <span className="text-[#94A3B8]">Defects Marked</span>
          <span className="text-[#F59E0B]">{defects.length}</span>
        </div>
      </div>

      <div className="rounded border border-[#243244] bg-[#0D141E]/92 p-1.5">
        <RadarBearingWidget pointing={pointing} />
      </div>
    </div>
  );
});

export function App() {
  const presentationMode = useSimulationStore((s) => s.presentationMode);

  return (
    <div className="flex h-screen flex-col overflow-hidden bg-[#080D14] text-[#F1F5F9]">
      <HeaderBar />
      <PerformanceMonitor />

      <div className="relative flex min-h-0 flex-1 overflow-hidden">
        {!presentationMode && <ControlPanel />}

        <main className="relative min-w-0 flex-1 p-2">
          <Viewport3D />
          <DefectInspectorModal />
          {presentationMode && <PresentationHud />}
        </main>

        {!presentationMode && <TelemetryPanel />}
      </div>

      {!presentationMode && (
        <Suspense
          fallback={
            <div className="flex h-48 items-center justify-center border-t border-[#243244] bg-[#0D141E] font-mono text-xs text-[#94A3B8]">
              Loading uPlot Telemetry Analysis Panel...
            </div>
          }
        >
          <LazyBottomAnalyticsPanel />
        </Suspense>
      )}
    </div>
  );
}

export default App;
