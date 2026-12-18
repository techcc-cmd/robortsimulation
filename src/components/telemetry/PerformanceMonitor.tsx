import { Activity, X } from 'lucide-react';
import { useSimulationStore } from '../../store/simulationStore';

export function PerformanceMonitor() {
  const open = useSimulationStore((s) => s.perfMonitorOpen);
  const setOpen = useSimulationStore((s) => s.setPerfMonitorOpen);
  const clock = useSimulationStore((s) => s.clock);
  const perfStats = useSimulationStore((s) => s.perfStats);
  const simConfig = useSimulationStore((s) => s.simConfig);
  const latestNav = useSimulationStore((s) => s.latestNav);

  if (!open) return null;

  const wm = latestNav?.workerMetrics;

  return (
    <div className="fixed right-4 top-14 z-40 w-80 rounded border border-[#38BDF8]/50 bg-[#0D141E]/95 p-3 text-xs shadow-2xl">
      <div className="flex items-center justify-between border-b border-[#243244] pb-1.5">
        <span className="inline-flex items-center gap-1.5 font-semibold text-[#38BDF8]">
          <Activity className="h-3.5 w-3.5" />
          Engineering Performance Monitor
        </span>
        <button
          onClick={() => setOpen(false)}
          className="rounded p-0.5 text-[#94A3B8] hover:bg-[#111C29] hover:text-[#F1F5F9]"
        >
          <X className="h-3.5 w-3.5" />
        </button>
      </div>

      <div className="mt-2 grid grid-cols-[145px_1fr] gap-y-1 font-mono text-[10.5px] tabular-nums">
        <span className="text-[#94A3B8]">Render FPS (Measured)</span>
        <span className="text-right text-[#14B8A6]">{clock.achievedRenderFps} FPS</span>

        <span className="text-[#94A3B8]">Avg Frame Time</span>
        <span className="text-right text-[#F1F5F9]">{clock.avgFrameTimeMs.toFixed(2)} ms</span>

        <span className="text-[#94A3B8]">Physics Step (Avg)</span>
        <span className="text-right text-[#F1F5F9]">{clock.avgPhysicsStepMs.toFixed(3)} ms</span>

        <span className="text-[#94A3B8]">Physics / Target Hz</span>
        <span className="text-right text-[#F1F5F9]">
          {clock.achievedPhysicsHz} / {simConfig.physicsHz} Hz
        </span>

        <span className="text-[#94A3B8]">Sensor &amp; Fusion Hz</span>
        <span className="text-right text-[#14B8A6]">
          {wm?.achievedFusionHz ?? 0} / {simConfig.fusionHz} Hz
        </span>

        <span className="text-[#94A3B8]">Worker Latency</span>
        <span className="text-right text-[#F1F5F9]">
          {(wm?.processingLatencyMs ?? 0).toFixed(2)} ms
        </span>

        <span className="text-[#94A3B8]">Worker Queue / Drop</span>
        <span className="text-right text-[#F1F5F9]">
          {wm?.queueBacklog ?? 0} / {wm?.droppedSamples ?? 0}
        </span>

        <span className="text-[#94A3B8]">Dashboard / Chart Hz</span>
        <span className="text-right text-[#F1F5F9]">
          {perfStats.dashboardHz} ({simConfig.dashboardHz}) / {perfStats.chartHz} ({simConfig.chartHz}) Hz
        </span>

        <span className="text-[#94A3B8]">Three.js Draw Calls</span>
        <span className="text-right text-[#38BDF8]">{perfStats.drawCalls}</span>

        <span className="text-[#94A3B8]">Three.js Triangles</span>
        <span className="text-right text-[#38BDF8]">{perfStats.triangles.toLocaleString()}</span>

        <span className="text-[#94A3B8]">GPU Geo / Textures</span>
        <span className="text-right text-[#94A3B8]">
          {perfStats.geometries} / {perfStats.textures}
        </span>

        <span className="text-[#94A3B8]">Quality Tier / DPR</span>
        <span className="text-right text-[#F59E0B]">
          {perfStats.effectiveTier.toUpperCase()} ({perfStats.activeDpr.toFixed(2)}x)
        </span>

        <span className="text-[#94A3B8]">JS Heap Memory</span>
        <span className="text-right text-[#94A3B8]">
          {perfStats.jsHeapUsedMb !== null && perfStats.jsHeapLimitMb !== null
            ? `${perfStats.jsHeapUsedMb.toFixed(1)} / ${perfStats.jsHeapLimitMb.toFixed(0)} MB`
            : 'Unavailable in browser'}
        </span>
      </div>
    </div>
  );
}
