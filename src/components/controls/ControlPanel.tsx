import { useEffect, useState } from 'react';
import {
  ArrowDown,
  ArrowLeft,
  ArrowRight,
  ArrowUp,
  ChevronLeft,
  ChevronRight,
  Compass,
  Flag,
  OctagonAlert,
  Sliders,
  Wrench,
} from 'lucide-react';
import type {
  DefectCategory,
  EnvironmentId,
  FaultPresetId,
  GraphicsQuality,
} from '../../types';
import { useSimulationStore } from '../../store/simulationStore';

const ENV_OPTIONS: Array<{ id: EnvironmentId; label: string; desc: string }> = [
  { id: 'straight', label: 'Straight Pipe (20 m)', desc: 'Nominal main with mild weld seams' },
  { id: 'curved', label: 'Curved Pipe (55° Bend)', desc: 'Horizontal bend & recovery' },
  { id: 'inclined', label: 'Inclined Pipe (+10° Ramp)', desc: 'Pitch & gravity projection' },
  { id: 'obstacles', label: 'Obstacle Course', desc: 'Curve, 6° ramp, ridges & debris' },
];

const DEFECT_CATEGORIES: DefectCategory[] = [
  'Crack',
  'Corrosion',
  'Joint Damage',
  'Leakage Indicator',
  'Obstruction',
];

export function ControlPanel() {
  const [activeSection, setActiveSection] = useState<'drive' | 'cal_gfx' | 'faults'>('drive');
  const [calDuration, setCalDuration] = useState(3.0);

  const status = useSimulationStore((s) => s.status);
  const environmentId = useSimulationStore((s) => s.environmentId);
  const controlMode = useSimulationStore((s) => s.controlMode);
  const driveCommand = useSimulationStore((s) => s.driveCommand);
  const simConfig = useSimulationStore((s) => s.simConfig);
  const faults = useSimulationStore((s) => s.faults);
  const madgwickConfig = useSimulationStore((s) => s.madgwickConfig);
  const latestNav = useSimulationStore((s) => s.latestNav);
  const selectedDefectCategory = useSimulationStore((s) => s.selectedDefectCategory);
  const demoInfo = useSimulationStore((s) => s.demoInfo);
  const leftSidebarCollapsed = useSimulationStore((s) => s.leftSidebarCollapsed);

  const setStatus = useSimulationStore((s) => s.setStatus);
  const setEnvironmentId = useSimulationStore((s) => s.setEnvironmentId);
  const setControlMode = useSimulationStore((s) => s.setControlMode);
  const setDriveCommand = useSimulationStore((s) => s.setDriveCommand);
  const triggerEmergencyStop = useSimulationStore((s) => s.triggerEmergencyStop);
  const updateSimConfig = useSimulationStore((s) => s.updateSimConfig);
  const setGraphicsQuality = useSimulationStore((s) => s.setGraphicsQuality);
  const updateFaults = useSimulationStore((s) => s.updateFaults);
  const applyFaultPreset = useSimulationStore((s) => s.applyFaultPreset);
  const updateMadgwickConfig = useSimulationStore((s) => s.updateMadgwickConfig);
  const requestCalibration = useSimulationStore((s) => s.requestCalibration);
  const setSelectedDefectCategory = useSimulationStore((s) => s.setSelectedDefectCategory);
  const requestMarkDefect = useSimulationStore((s) => s.requestMarkDefect);
  const setLeftSidebarCollapsed = useSimulationStore((s) => s.setLeftSidebarCollapsed);

  useEffect(() => {
    const pressed = new Set<string>();

    const syncKeys = () => {
      const store = useSimulationStore.getState();
      if (store.controlMode !== 'manual') return;
      const forward = pressed.has('KeyW') || pressed.has('ArrowUp');
      const backward = pressed.has('KeyS') || pressed.has('ArrowDown');
      const left = pressed.has('KeyA') || pressed.has('ArrowLeft');
      const right = pressed.has('KeyD') || pressed.has('ArrowRight');
      const throttle = (forward ? 1 : 0) - (backward ? 1 : 0);
      const steer = (left ? 1 : 0) - (right ? 1 : 0);
      store.setDriveCommand({
        throttle,
        steer,
        emergencyStop: throttle !== 0 || steer !== 0 ? false : store.driveCommand.emergencyStop,
      });
    };

    const onKeyDown = (e: KeyboardEvent) => {
      const tag = (e.target as HTMLElement | null)?.tagName;
      if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') return;

      if (['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight', 'Space'].includes(e.code)) {
        e.preventDefault();
      }
      if (e.code === 'Space') {
        useSimulationStore.getState().triggerEmergencyStop();
        return;
      }
      if (e.code === 'KeyM' && !e.repeat) {
        useSimulationStore.getState().requestMarkDefect();
        return;
      }
      if (
        ['KeyW', 'KeyA', 'KeyS', 'KeyD', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'].includes(
          e.code,
        )
      ) {
        if (useSimulationStore.getState().status === 'idle') {
          useSimulationStore.getState().setStatus('running');
        }
        pressed.add(e.code);
        syncKeys();
      }
    };

    const onKeyUp = (e: KeyboardEvent) => {
      if (pressed.has(e.code)) {
        pressed.delete(e.code);
        syncKeys();
      }
    };

    const onBlur = () => {
      if (pressed.size > 0) {
        pressed.clear();
        syncKeys();
      }
    };

    window.addEventListener('keydown', onKeyDown);
    window.addEventListener('keyup', onKeyUp);
    window.addEventListener('blur', onBlur);
    return () => {
      window.removeEventListener('keydown', onKeyDown);
      window.removeEventListener('keyup', onKeyUp);
      window.removeEventListener('blur', onBlur);
    };
  }, []);

  if (leftSidebarCollapsed) {
    return (
      <aside className="flex h-full w-10 flex-col items-center border-r border-[#243244] bg-[#0D141E] py-2">
        <button
          onClick={() => setLeftSidebarCollapsed(false)}
          className="rounded border border-[#243244] bg-[#111C29] p-1.5 text-[#94A3B8] hover:border-[#38BDF8]/50 hover:text-[#F1F5F9]"
          title="Expand Controls"
        >
          <ChevronRight className="h-4 w-4" />
        </button>
      </aside>
    );
  }

  const holdDrive = (throttle: number, steer: number) => {
    if (status === 'idle') setStatus('running');
    setDriveCommand({ throttle, steer, emergencyStop: false });
  };

  const releaseDrive = () => {
    setDriveCommand({ throttle: 0, steer: 0 });
  };

  const cal = latestNav?.calibration;

  return (
    <aside className="flex h-full w-full flex-col overflow-y-auto border-r border-[#243244] bg-[#0D141E] text-xs lg:w-[275px]">
      {/* Compact Header & Tab Switcher */}
      <div className="flex items-center justify-between border-b border-[#243244] px-2.5 py-1.5">
        <div className="grid flex-1 grid-cols-3 gap-1">
          <button
            onClick={() => setActiveSection('drive')}
            className={`flex items-center justify-center gap-1 rounded py-1 text-[11px] font-medium ${
              activeSection === 'drive'
                ? 'bg-[#38BDF8]/15 text-[#38BDF8]'
                : 'text-[#94A3B8] hover:text-[#F1F5F9]'
            }`}
          >
            <Compass className="h-3 w-3" />
            Drive
          </button>
          <button
            onClick={() => setActiveSection('cal_gfx')}
            className={`flex items-center justify-center gap-1 rounded py-1 text-[11px] font-medium ${
              activeSection === 'cal_gfx'
                ? 'bg-[#38BDF8]/15 text-[#38BDF8]'
                : 'text-[#94A3B8] hover:text-[#F1F5F9]'
            }`}
          >
            <Sliders className="h-3 w-3" />
            Cal/Gfx
          </button>
          <button
            onClick={() => setActiveSection('faults')}
            className={`flex items-center justify-center gap-1 rounded py-1 text-[11px] font-medium ${
              activeSection === 'faults'
                ? 'bg-[#38BDF8]/15 text-[#38BDF8]'
                : 'text-[#94A3B8] hover:text-[#F1F5F9]'
            }`}
          >
            <Wrench className="h-3 w-3" />
            Faults
          </button>
        </div>
        <button
          onClick={() => setLeftSidebarCollapsed(true)}
          className="ml-1.5 rounded p-1 text-[#94A3B8] hover:bg-[#111C29] hover:text-[#F1F5F9]"
          title="Collapse Sidebar"
        >
          <ChevronLeft className="h-3.5 w-3.5" />
        </button>
      </div>

      <div className="flex-1 space-y-3.5 p-3">
        {controlMode === 'demo' && (
          <div className="rounded border border-[#14B8A6]/40 bg-[#14B8A6]/10 p-2">
            <div className="flex items-center justify-between font-mono text-[10px] text-[#14B8A6] tabular-nums">
              <span>
                DEMO {demoInfo.stepIndex}/{demoInfo.totalSteps}
              </span>
              <span>
                {demoInfo.elapsedSec.toFixed(1)}s / {demoInfo.estimatedTotalSec}s
              </span>
            </div>
            <div className="mt-0.5 font-semibold text-[#F1F5F9]">{demoInfo.title}</div>
            <div className="mt-0.5 text-[10px] text-[#94A3B8]">{demoInfo.description}</div>
            <div className="mt-1.5 h-1 w-full overflow-hidden rounded bg-[#243244]">
              <div
                className="h-full bg-[#14B8A6] transition-all"
                style={{
                  width: `${Math.min(100, (demoInfo.elapsedSec / demoInfo.estimatedTotalSec) * 100)}%`,
                }}
              />
            </div>
          </div>
        )}

        {activeSection === 'drive' && (
          <>
            <section className="space-y-1.5">
              <div className="flex items-center justify-between">
                <span className="text-[10px] font-semibold uppercase tracking-wider text-[#94A3B8]">
                  Simulation Mode
                </span>
                <div className="flex rounded border border-[#243244] bg-[#111C29] p-0.5 text-[10px]">
                  <button
                    onClick={() => setControlMode('manual')}
                    className={`rounded px-2 py-0.5 ${
                      controlMode === 'manual' ? 'bg-[#38BDF8]/20 text-[#38BDF8]' : 'text-[#94A3B8]'
                    }`}
                  >
                    Manual
                  </button>
                  <button
                    onClick={() => setControlMode('demo')}
                    className={`rounded px-2 py-0.5 ${
                      controlMode === 'demo' ? 'bg-[#14B8A6]/20 text-[#14B8A6]' : 'text-[#94A3B8]'
                    }`}
                  >
                    Auto Demo
                  </button>
                </div>
              </div>
            </section>

            <section className="space-y-1.5 border-t border-[#243244] pt-2.5">
              <h2 className="text-[10px] font-semibold uppercase tracking-wider text-[#94A3B8]">
                Pipeline Environment
              </h2>
              <div className="space-y-1">
                {ENV_OPTIONS.map((env) => (
                  <button
                    key={env.id}
                    onClick={() => setEnvironmentId(env.id)}
                    className={`w-full rounded border px-2.5 py-1.5 text-left transition ${
                      environmentId === env.id
                        ? 'border-[#38BDF8]/60 bg-[#38BDF8]/10 text-[#F1F5F9]'
                        : 'border-[#243244] bg-[#111C29] text-[#94A3B8] hover:border-[#38BDF8]/30 hover:text-[#F1F5F9]'
                    }`}
                  >
                    <div className="text-[11px] font-medium">{env.label}</div>
                    <div className="text-[10px] text-[#94A3B8]">{env.desc}</div>
                  </button>
                ))}
              </div>
            </section>

            <section className="space-y-2 border-t border-[#243244] pt-2.5">
              <div className="flex items-center justify-between">
                <h2 className="text-[10px] font-semibold uppercase tracking-wider text-[#94A3B8]">
                  Manual Drive (WASD / Arrows)
                </h2>
                <span className="font-mono text-[10px] text-[#38BDF8]">
                  {driveCommand.maxSpeed.toFixed(2)} m/s
                </span>
              </div>

              <div className="grid grid-cols-3 gap-1">
                <div />
                <button
                  disabled={controlMode === 'demo'}
                  onPointerDown={() => holdDrive(1, 0)}
                  onPointerUp={releaseDrive}
                  onPointerLeave={releaseDrive}
                  className="flex items-center justify-center rounded border border-[#243244] bg-[#111C29] py-2 text-[#F1F5F9] hover:border-[#38BDF8]/50 active:bg-[#38BDF8]/20 disabled:opacity-40"
                >
                  <ArrowUp className="h-3.5 w-3.5" />
                </button>
                <div />

                <button
                  disabled={controlMode === 'demo'}
                  onPointerDown={() => holdDrive(0.45, 1)}
                  onPointerUp={releaseDrive}
                  onPointerLeave={releaseDrive}
                  className="flex items-center justify-center rounded border border-[#243244] bg-[#111C29] py-2 text-[#F1F5F9] hover:border-[#38BDF8]/50 active:bg-[#38BDF8]/20 disabled:opacity-40"
                >
                  <ArrowLeft className="h-3.5 w-3.5" />
                </button>
                <button
                  onClick={triggerEmergencyStop}
                  className="flex items-center justify-center rounded border border-[#EF4444]/60 bg-[#EF4444]/15 py-2 text-[#EF4444] hover:bg-[#EF4444]/25"
                  title="Space: Emergency Stop"
                >
                  <OctagonAlert className="h-3.5 w-3.5" />
                </button>
                <button
                  disabled={controlMode === 'demo'}
                  onPointerDown={() => holdDrive(0.45, -1)}
                  onPointerUp={releaseDrive}
                  onPointerLeave={releaseDrive}
                  className="flex items-center justify-center rounded border border-[#243244] bg-[#111C29] py-2 text-[#F1F5F9] hover:border-[#38BDF8]/50 active:bg-[#38BDF8]/20 disabled:opacity-40"
                >
                  <ArrowRight className="h-3.5 w-3.5" />
                </button>

                <div />
                <button
                  disabled={controlMode === 'demo'}
                  onPointerDown={() => holdDrive(-1, 0)}
                  onPointerUp={releaseDrive}
                  onPointerLeave={releaseDrive}
                  className="flex items-center justify-center rounded border border-[#243244] bg-[#111C29] py-2 text-[#F1F5F9] hover:border-[#38BDF8]/50 active:bg-[#38BDF8]/20 disabled:opacity-40"
                >
                  <ArrowDown className="h-3.5 w-3.5" />
                </button>
                <div />
              </div>

              <input
                type="range"
                min={0.15}
                max={1.0}
                step={0.05}
                value={driveCommand.maxSpeed}
                onChange={(e) => setDriveCommand({ maxSpeed: Number(e.target.value) })}
                className="w-full accent-[#38BDF8]"
              />
            </section>

            <section className="space-y-1.5 border-t border-[#243244] pt-2.5">
              <h2 className="text-[10px] font-semibold uppercase tracking-wider text-[#94A3B8]">
                Defect Marking (Key: M)
              </h2>
              <select
                value={selectedDefectCategory}
                onChange={(e) => setSelectedDefectCategory(e.target.value as DefectCategory)}
                className="w-full rounded border border-[#243244] bg-[#111C29] px-2 py-1.5 text-[11px] text-[#F1F5F9]"
              >
                {DEFECT_CATEGORIES.map((cat) => (
                  <option key={cat} value={cat}>
                    {cat}
                  </option>
                ))}
              </select>
              <button
                onClick={() => requestMarkDefect()}
                disabled={!latestNav}
                className="flex w-full items-center justify-center gap-1.5 rounded border border-[#F59E0B]/50 bg-[#F59E0B]/15 py-1.5 text-[11px] font-semibold text-[#F59E0B] hover:bg-[#F59E0B]/25 disabled:opacity-40"
              >
                <Flag className="h-3.5 w-3.5" />
                Mark Defect at Estimate
              </button>
            </section>
          </>
        )}

        {activeSection === 'cal_gfx' && (
          <>
            <section className="space-y-2">
              <h2 className="text-[10px] font-semibold uppercase tracking-wider text-[#94A3B8]">
                Sensor Calibration
              </h2>
              <div className="flex justify-between text-[11px]">
                <span className="text-[#94A3B8]">Duration</span>
                <span className="font-mono text-[#F1F5F9] tabular-nums">{calDuration.toFixed(1)}s</span>
              </div>
              <input
                type="range"
                min={1}
                max={6}
                step={0.5}
                value={calDuration}
                onChange={(e) => setCalDuration(Number(e.target.value))}
                className="w-full accent-[#38BDF8]"
              />
              <button
                onClick={() => {
                  if (status !== 'running') setStatus('running');
                  requestCalibration('stationary', calDuration);
                }}
                className="w-full rounded border border-[#38BDF8]/50 bg-[#38BDF8]/15 py-1.5 text-[11px] font-semibold text-[#38BDF8] hover:bg-[#38BDF8]/25"
              >
                Stationary IMU Calibration
              </button>
              <button
                onClick={() => {
                  if (status !== 'running') setStatus('running');
                  requestCalibration('magnetometer_multi', 8.0);
                }}
                className="w-full rounded border border-[#243244] bg-[#111C29] py-1.5 text-[11px] text-[#F1F5F9] hover:border-[#14B8A6]/50"
              >
                Multi-Heading Mag Cal (8s)
              </button>

              {cal && (
                <div className="space-y-1 rounded border border-[#243244] bg-[#080D14] p-2 font-mono text-[10px] tabular-nums">
                  <div className="flex justify-between">
                    <span className="text-[#94A3B8]">STATUS</span>
                    <span
                      className={
                        cal.phase === 'complete'
                          ? 'text-[#14B8A6]'
                          : cal.phase === 'warning'
                            ? 'text-[#F59E0B]'
                            : 'text-[#38BDF8]'
                      }
                    >
                      {cal.phase.toUpperCase()} ({cal.sampleCount}/{cal.targetSamples})
                    </span>
                  </div>
                  <div className="h-1 w-full overflow-hidden rounded bg-[#243244]">
                    <div
                      className="h-full bg-[#38BDF8]"
                      style={{ width: `${cal.progress * 100}%` }}
                    />
                  </div>
                  <div className="text-[#94A3B8]">
                    Gb: [{cal.gyroBias.x.toFixed(4)}, {cal.gyroBias.y.toFixed(4)},{' '}
                    {cal.gyroBias.z.toFixed(4)}]
                  </div>
                  {cal.warnings.map((w, idx) => (
                    <div key={idx} className="text-[9px] text-[#F59E0B]">
                      ! {w}
                    </div>
                  ))}
                </div>
              )}
            </section>

            <section className="space-y-2 border-t border-[#243244] pt-2.5">
              <h2 className="text-[10px] font-semibold uppercase tracking-wider text-[#94A3B8]">
                Graphics Performance Mode
              </h2>
              <div className="grid grid-cols-2 gap-1">
                {(
                  [
                    { id: 'performance', label: 'Performance' },
                    { id: 'balanced', label: 'Balanced' },
                    { id: 'high', label: 'High Quality' },
                    { id: 'adaptive', label: 'Adaptive' },
                  ] as Array<{ id: GraphicsQuality; label: string }>
                ).map((q) => (
                  <button
                    key={q.id}
                    onClick={() => setGraphicsQuality(q.id)}
                    className={`rounded border py-1 text-[10.5px] font-medium ${
                      simConfig.renderQuality === q.id
                        ? 'border-[#38BDF8]/60 bg-[#38BDF8]/15 text-[#38BDF8]'
                        : 'border-[#243244] bg-[#111C29] text-[#94A3B8]'
                    }`}
                  >
                    {q.label}
                  </button>
                ))}
              </div>

              <div className="space-y-0.5">
                <div className="flex justify-between text-[11px]">
                  <span className="text-[#94A3B8]">Tone Exposure</span>
                  <span className="font-mono text-[#F1F5F9] tabular-nums">
                    {simConfig.exposure.toFixed(2)}
                  </span>
                </div>
                <input
                  type="range"
                  min={0.6}
                  max={1.8}
                  step={0.05}
                  value={simConfig.exposure}
                  onChange={(e) => updateSimConfig({ exposure: Number(e.target.value) })}
                  className="w-full accent-[#38BDF8]"
                />
              </div>

              <div className="space-y-1 text-[11px] text-[#94A3B8]">
                <label className="flex items-center justify-between">
                  <span>Selective LED Bloom (High)</span>
                  <input
                    type="checkbox"
                    checked={simConfig.bloomEnabled}
                    onChange={(e) => updateSimConfig({ bloomEnabled: e.target.checked })}
                    className="accent-[#38BDF8]"
                  />
                </label>
              </div>

              <div className="grid grid-cols-2 gap-1.5">
                <div>
                  <label className="text-[10px] text-[#94A3B8]">HUD Rate</label>
                  <select
                    value={simConfig.dashboardHz}
                    onChange={(e) => updateSimConfig({ dashboardHz: Number(e.target.value) })}
                    className="mt-0.5 w-full rounded border border-[#243244] bg-[#111C29] px-1.5 py-1 font-mono text-[11px] text-[#F1F5F9]"
                  >
                    <option value={10}>10 Hz</option>
                    <option value={15}>15 Hz</option>
                    <option value={20}>20 Hz</option>
                  </select>
                </div>
                <div>
                  <label className="text-[10px] text-[#94A3B8]">Chart Rate</label>
                  <select
                    value={simConfig.chartHz}
                    onChange={(e) => updateSimConfig({ chartHz: Number(e.target.value) })}
                    className="mt-0.5 w-full rounded border border-[#243244] bg-[#111C29] px-1.5 py-1 font-mono text-[11px] text-[#F1F5F9]"
                  >
                    <option value={5}>5 Hz</option>
                    <option value={8}>8 Hz</option>
                    <option value={10}>10 Hz</option>
                  </select>
                </div>
              </div>
            </section>

            <section className="space-y-2 border-t border-[#243244] pt-2.5">
              <h2 className="text-[10px] font-semibold uppercase tracking-wider text-[#94A3B8]">
                Filter &amp; Sampling
              </h2>
              <div className="flex justify-between text-[11px]">
                <span className="text-[#94A3B8]">Madgwick Beta</span>
                <span className="font-mono text-[#F1F5F9] tabular-nums">
                  {madgwickConfig.beta.toFixed(3)}
                </span>
              </div>
              <input
                type="range"
                min={0.005}
                max={0.3}
                step={0.005}
                value={madgwickConfig.beta}
                onChange={(e) => updateMadgwickConfig({ beta: Number(e.target.value) })}
                className="w-full accent-[#14B8A6]"
              />
              <div className="grid grid-cols-2 gap-1.5">
                <div>
                  <label className="text-[10px] text-[#94A3B8]">Physics Hz</label>
                  <select
                    value={simConfig.physicsHz}
                    onChange={(e) =>
                      updateSimConfig({
                        physicsHz: Number(e.target.value),
                        sensorHz: Number(e.target.value),
                        fusionHz: Number(e.target.value),
                      })
                    }
                    className="mt-0.5 w-full rounded border border-[#243244] bg-[#111C29] px-1.5 py-1 font-mono text-[11px] text-[#F1F5F9]"
                  >
                    <option value={50}>50 Hz</option>
                    <option value={100}>100 Hz</option>
                    <option value={150}>150 Hz</option>
                  </select>
                </div>
                <div>
                  <label className="text-[10px] text-[#94A3B8]">Encoder CPR</label>
                  <input
                    type="number"
                    min={128}
                    max={8192}
                    step={128}
                    value={simConfig.encoderCpr}
                    onChange={(e) =>
                      updateSimConfig({ encoderCpr: Math.max(64, Number(e.target.value)) })
                    }
                    className="mt-0.5 w-full rounded border border-[#243244] bg-[#111C29] px-1.5 py-1 font-mono text-[11px] text-[#F1F5F9]"
                  />
                </div>
              </div>
            </section>
          </>
        )}

        {activeSection === 'faults' && (
          <>
            <section className="space-y-1.5">
              <h2 className="text-[10px] font-semibold uppercase tracking-wider text-[#94A3B8]">
                Operating Condition Presets
              </h2>
              {(
                [
                  { id: 'normal', label: 'Normal Operating Conditions' },
                  { id: 'high_noise', label: 'High Sensor Noise' },
                  { id: 'challenging', label: 'Challenging Industrial Env' },
                ] as Array<{ id: Exclude<FaultPresetId, 'custom'>; label: string }>
              ).map((p) => (
                <button
                  key={p.id}
                  onClick={() => applyFaultPreset(p.id)}
                  className={`w-full rounded border px-2 py-1.5 text-left text-[11px] font-medium ${
                    faults.preset === p.id
                      ? 'border-[#38BDF8]/60 bg-[#38BDF8]/15 text-[#38BDF8]'
                      : 'border-[#243244] bg-[#111C29] text-[#94A3B8] hover:text-[#F1F5F9]'
                  }`}
                >
                  {p.label}
                </button>
              ))}
            </section>

            <section className="space-y-2 border-t border-[#243244] pt-2.5">
              <h2 className="text-[10px] font-semibold uppercase tracking-wider text-[#94A3B8]">
                Fault Injection Sliders
              </h2>
              {[
                {
                  label: 'Accel Noise (m/s²)',
                  val: faults.accelNoiseStd,
                  min: 0,
                  max: 0.6,
                  step: 0.02,
                  onChange: (v: number) => updateFaults({ accelNoiseStd: v }),
                },
                {
                  label: 'Gyro Noise (rad/s)',
                  val: faults.gyroNoiseStd,
                  min: 0,
                  max: 0.08,
                  step: 0.002,
                  onChange: (v: number) => updateFaults({ gyroNoiseStd: v }),
                },
                {
                  label: 'Gyro Yaw Bias (rad/s)',
                  val: faults.gyroBias.y,
                  min: -0.06,
                  max: 0.06,
                  step: 0.002,
                  onChange: (v: number) => updateFaults({ gyroBias: { ...faults.gyroBias, y: v } }),
                },
                {
                  label: 'Mag Interference (µT)',
                  val: faults.magInterferenceStrength,
                  min: 0,
                  max: 80,
                  step: 2,
                  onChange: (v: number) => updateFaults({ magInterferenceStrength: v }),
                },
                {
                  label: 'Encoder Noise (ticks)',
                  val: faults.encoderNoiseStdTicks,
                  min: 0,
                  max: 6,
                  step: 0.2,
                  onChange: (v: number) => updateFaults({ encoderNoiseStdTicks: v }),
                },
                {
                  label: 'Wheel Slip Ratio',
                  val: faults.wheelSlipRatio,
                  min: 0,
                  max: 0.75,
                  step: 0.05,
                  onChange: (v: number) => updateFaults({ wheelSlipRatio: v }),
                },
                {
                  label: 'Sim RF Latency (ms)',
                  val: faults.commLatencyMs,
                  min: 0,
                  max: 500,
                  step: 10,
                  onChange: (v: number) => updateFaults({ commLatencyMs: v }),
                },
                {
                  label: 'Sim Packet Loss (%)',
                  val: faults.commPacketLossProb * 100,
                  min: 0,
                  max: 60,
                  step: 2,
                  onChange: (v: number) => updateFaults({ commPacketLossProb: v / 100 }),
                },
              ].map((ctrl) => (
                <div key={ctrl.label} className="space-y-0.5">
                  <div className="flex justify-between text-[10px]">
                    <span className="text-[#94A3B8]">{ctrl.label}</span>
                    <span className="font-mono text-[#F1F5F9] tabular-nums">
                      {ctrl.val.toFixed(3)}
                    </span>
                  </div>
                  <input
                    type="range"
                    min={ctrl.min}
                    max={ctrl.max}
                    step={ctrl.step}
                    value={ctrl.val}
                    onChange={(e) => ctrl.onChange(Number(e.target.value))}
                    className="w-full accent-[#F59E0B]"
                  />
                </div>
              ))}
            </section>
          </>
        )}
      </div>
    </aside>
  );
}
