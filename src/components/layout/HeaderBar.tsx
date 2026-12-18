import { Play, Pause, RotateCcw, Radio, MonitorPlay, X, Gauge } from 'lucide-react';
import { useSimulationStore } from '../../store/simulationStore';

export function HeaderBar() {
  const status = useSimulationStore((s) => s.status);
  const clock = useSimulationStore((s) => s.clock);
  const simConfig = useSimulationStore((s) => s.simConfig);
  const latestNav = useSimulationStore((s) => s.latestNav);
  const controlMode = useSimulationStore((s) => s.controlMode);
  const presentationMode = useSimulationStore((s) => s.presentationMode);
  const perfMonitorOpen = useSimulationStore((s) => s.perfMonitorOpen);

  const setStatus = useSimulationStore((s) => s.setStatus);
  const triggerReset = useSimulationStore((s) => s.triggerReset);
  const setControlMode = useSimulationStore((s) => s.setControlMode);
  const setPresentationMode = useSimulationStore((s) => s.setPresentationMode);
  const setPerfMonitorOpen = useSimulationStore((s) => s.setPerfMonitorOpen);

  const targetHz = simConfig.physicsHz;
  const actualHz = clock.achievedPhysicsHz;
  const isSlowdown = status === 'running' && clock.simTime > 1.2 && actualHz < targetHz * 0.85;

  return (
    <header className="flex flex-wrap items-center justify-between gap-2 border-b border-[#243244] bg-[#0D141E] px-3.5 py-2">
      {/* Brand Logo & Title */}
      <div className="flex items-center gap-2.5">
        <div className="flex h-8 w-8 items-center justify-center rounded border border-[#243244] bg-[#111C29]">
          <svg viewBox="0 0 28 28" className="h-5 w-5" aria-hidden="true">
            <circle cx="14" cy="14" r="10.5" fill="none" stroke="#38BDF8" strokeWidth="1.8" strokeDasharray="48 18" />
            <path d="M14 6 L19 17 L14 14.5 L9 17 Z" fill="#14B8A6" />
            <circle cx="14" cy="14" r="2" fill="#F1F5F9" />
          </svg>
        </div>
        <div>
          <div className="flex items-center gap-2">
            <h1 className="text-xs font-bold tracking-widest text-[#F1F5F9]">INSPECT-NAV</h1>
            <span className="rounded border border-[#243244] bg-[#111C29] px-1.5 py-0.5 text-[10px] font-medium text-[#14B8A6]">
              SOLINAS PROTOQUEST
            </span>
          </div>
          <p className="text-[10px] text-[#94A3B8]">
            GPS-Denied Pipeline Digital Twin &amp; Sensor Fusion Telemetry
          </p>
        </div>
      </div>

      {/* Live Engineering Telemetry Strip */}
      <div className="flex flex-wrap items-center gap-2 text-[11px]">
        <div className="flex items-center gap-1.5 rounded border border-[#243244] bg-[#111C29] px-2 py-1">
          <Radio className="h-3 w-3 text-[#38BDF8]" />
          <span className="text-[#94A3B8]">Source:</span>
          <span className="font-medium text-[#38BDF8]">Physics-Based Simulation</span>
        </div>

        <div className="flex items-center gap-1.5 rounded border border-[#243244] bg-[#111C29] px-2 py-1 font-mono tabular-nums">
          <span className="text-[10px] text-[#94A3B8]">STATE</span>
          <span
            className={`inline-flex items-center gap-1 font-semibold uppercase ${
              status === 'running'
                ? 'text-[#14B8A6]'
                : status === 'paused'
                  ? 'text-[#F59E0B]'
                  : 'text-[#94A3B8]'
            }`}
          >
            <span
              className={`h-1.5 w-1.5 rounded-full ${
                status === 'running'
                  ? 'bg-[#14B8A6]'
                  : status === 'paused'
                    ? 'bg-[#F59E0B]'
                    : 'bg-[#94A3B8]'
              }`}
            />
            {status}
          </span>
        </div>

        <div className="flex items-center gap-1.5 rounded border border-[#243244] bg-[#111C29] px-2 py-1 font-mono tabular-nums">
          <span className="text-[10px] text-[#94A3B8]">T+</span>
          <span className="text-[#F1F5F9]">{clock.simTime.toFixed(2)}s</span>
        </div>

        <div
          className={`flex items-center gap-1.5 rounded border px-2 py-1 font-mono tabular-nums ${
            isSlowdown
              ? 'border-[#F59E0B]/50 bg-[#F59E0B]/10 text-[#F59E0B]'
              : 'border-[#243244] bg-[#111C29] text-[#F1F5F9]'
          }`}
          title="Actual measured physics & sensor fusion rate vs target"
        >
          <span className="text-[10px] text-[#94A3B8]">IMU</span>
          <span>
            {actualHz}/{targetHz} Hz
          </span>
          {latestNav && (
            <span className="text-[10px] text-[#14B8A6]">
              (EKF {latestNav.workerMetrics.achievedFusionHz} Hz)
            </span>
          )}
          <span className="text-[#243244]">|</span>
          <span className="text-[10px] text-[#94A3B8]">FPS</span>
          <span>{clock.achievedRenderFps}</span>
        </div>
      </div>

      {/* Transport & Mode Controls */}
      <div className="flex items-center gap-1.5">
        {status !== 'running' ? (
          <button
            onClick={() => setStatus('running')}
            className="inline-flex items-center gap-1 rounded border border-[#38BDF8]/50 bg-[#38BDF8]/15 px-2.5 py-1 text-xs font-semibold text-[#38BDF8] hover:bg-[#38BDF8]/25"
          >
            <Play className="h-3.5 w-3.5" />
            {status === 'paused' ? 'Resume' : 'Start'}
          </button>
        ) : (
          <button
            onClick={() => setStatus('paused')}
            className="inline-flex items-center gap-1 rounded border border-[#F59E0B]/50 bg-[#F59E0B]/15 px-2.5 py-1 text-xs font-semibold text-[#F59E0B] hover:bg-[#F59E0B]/25"
          >
            <Pause className="h-3.5 w-3.5" />
            Pause
          </button>
        )}

        <button
          onClick={triggerReset}
          className="inline-flex items-center gap-1 rounded border border-[#243244] bg-[#111C29] px-2.5 py-1 text-xs font-medium text-[#F1F5F9] hover:border-[#38BDF8]/40"
        >
          <RotateCcw className="h-3.5 w-3.5" />
          Reset
        </button>

        <button
          onClick={() => setControlMode(controlMode === 'demo' ? 'manual' : 'demo')}
          className={`rounded border px-2.5 py-1 text-xs font-semibold transition ${
            controlMode === 'demo'
              ? 'border-[#14B8A6] bg-[#14B8A6]/20 text-[#14B8A6]'
              : 'border-[#243244] bg-[#111C29] text-[#94A3B8] hover:border-[#14B8A6]/50 hover:text-[#F1F5F9]'
          }`}
        >
          {controlMode === 'demo' ? 'Stop Demo' : 'Auto Demo'}
        </button>

        <button
          onClick={() => setPerfMonitorOpen(!perfMonitorOpen)}
          className={`inline-flex items-center gap-1 rounded border px-2 py-1 text-xs font-medium transition ${
            perfMonitorOpen
              ? 'border-[#38BDF8] bg-[#38BDF8]/20 text-[#38BDF8]'
              : 'border-[#243244] bg-[#111C29] text-[#94A3B8] hover:border-[#38BDF8]/40 hover:text-[#F1F5F9]'
          }`}
          title="Toggle Performance Monitor"
        >
          <Gauge className="h-3.5 w-3.5" />
          Perf
        </button>

        <button
          onClick={() => setPresentationMode(!presentationMode)}
          className={`inline-flex items-center gap-1 rounded border px-2.5 py-1 text-xs font-semibold transition ${
            presentationMode
              ? 'border-[#38BDF8] bg-[#38BDF8]/20 text-[#38BDF8]'
              : 'border-[#243244] bg-[#111C29] text-[#94A3B8] hover:border-[#38BDF8]/50 hover:text-[#F1F5F9]'
          }`}
          title="Clean fullscreen Solinas demonstration view"
        >
          {presentationMode ? <X className="h-3.5 w-3.5" /> : <MonitorPlay className="h-3.5 w-3.5" />}
          {presentationMode ? 'Exit Present' : 'Present'}
        </button>
      </div>
    </header>
  );
}
