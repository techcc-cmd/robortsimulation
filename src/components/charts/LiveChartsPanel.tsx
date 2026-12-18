import React, { useMemo, useState } from 'react';
import type uPlot from 'uplot';
import {
  Download,
  FileSpreadsheet,
  Maximize2,
  Pause,
  Play,
  X,
} from 'lucide-react';
import { RAD_TO_DEG } from '../../algorithms/quaternion';
import { simulationBuffers, useSimulationStore } from '../../store/simulationStore';
import {
  buildDefectObservationsCsv,
  buildEstimatedNavigationCsv,
  buildGroundTruthComparisonCsv,
  buildPerformanceSummaryJson,
  buildRawSensorCsv,
  triggerFileDownload,
} from '../../utils/exportData';
import { TrajectoryCanvas2D } from './TrajectoryCanvas2D';
import { UPlotChart, type UPlotSeriesSpec } from './UPlotChart';

type AnalysisTab =
  | 'imu'
  | 'orientation'
  | 'position'
  | 'comparison'
  | 'pointing'
  | 'defects';

const ACC_SERIES: UPlotSeriesSpec[] = [
  { label: 'Ax', stroke: '#EF4444' },
  { label: 'Ay', stroke: '#14B8A6' },
  { label: 'Az', stroke: '#38BDF8' },
];
const GYR_SERIES: UPlotSeriesSpec[] = [
  { label: 'Gx', stroke: '#EF4444' },
  { label: 'Gy', stroke: '#14B8A6' },
  { label: 'Gz', stroke: '#38BDF8' },
];
const MAG_SERIES: UPlotSeriesSpec[] = [
  { label: 'Mx', stroke: '#F59E0B' },
  { label: 'My', stroke: '#14B8A6' },
  { label: 'Mz', stroke: '#38BDF8' },
];
const ENC_SERIES: UPlotSeriesSpec[] = [
  { label: 'Left', stroke: '#38BDF8' },
  { label: 'Right', stroke: '#a855f7' },
];
const RPY_SERIES: UPlotSeriesSpec[] = [
  { label: 'Roll', stroke: '#EF4444' },
  { label: 'Pitch', stroke: '#14B8A6' },
  { label: 'Yaw', stroke: '#38BDF8' },
];
const DIST_SERIES: UPlotSeriesSpec[] = [
  { label: 'Truth', stroke: '#F1F5F9' },
  { label: 'EKF', stroke: '#14B8A6' },
];
const ERR_SERIES: UPlotSeriesSpec[] = [
  { label: 'IMU', stroke: '#F59E0B' },
  { label: 'Enc', stroke: '#a855f7' },
  { label: 'EKF', stroke: '#14B8A6' },
];
const UNC_SERIES: UPlotSeriesSpec[] = [{ label: '1σ Uncert', stroke: '#38BDF8' }];
const PT_SERIES: UPlotSeriesSpec[] = [{ label: 'Pointing Err', stroke: '#38BDF8' }];

function ChartPanel({
  id,
  title,
  unit,
  onExpand,
  children,
}: {
  id: string;
  title: string;
  unit: string;
  onExpand: (id: string) => void;
  children: React.ReactNode;
}) {
  return (
    <div className="flex h-full min-h-[155px] flex-col rounded border border-[#243244] bg-[#111C29] p-2">
      <div className="mb-1 flex items-center justify-between">
        <div className="flex items-center gap-1.5 text-[11px] font-semibold text-[#F1F5F9]">
          <span>{title}</span>
          <span className="font-mono text-[9.5px] font-normal text-[#94A3B8]">[{unit}]</span>
        </div>
        <button
          onClick={() => onExpand(id)}
          className="rounded p-0.5 text-[#94A3B8] hover:bg-[#0D141E] hover:text-[#38BDF8]"
          title="Fullscreen Chart"
        >
          <Maximize2 className="h-3 w-3" />
        </button>
      </div>
      <div className="min-h-0 flex-1">{children}</div>
    </div>
  );
}

const CHART_META: Record<string, { title: string; unit: string }> = {
  acc: { title: 'Accelerometer X / Y / Z', unit: 'm/s²' },
  gyr: { title: 'Gyroscope X / Y / Z', unit: 'rad/s' },
  mag: { title: 'Magnetometer X / Y / Z', unit: 'µT' },
  enc: { title: 'Wheel Encoder Velocity', unit: 'm/s' },
  rpy: { title: 'Estimated Roll / Pitch / Yaw', unit: 'deg' },
  dist: { title: 'Travelled Distance: Ground Truth vs EKF', unit: 'm' },
  traj: { title: 'Trajectory Comparison (Z Forward vs X Lateral)', unit: 'm' },
  err: { title: 'Position Error: IMU vs Encoders vs Fused', unit: 'm' },
  unc: { title: 'EKF Position Uncertainty Norm (1σ)', unit: 'm' },
  pt: { title: 'Wireless Antenna Pointing Error', unit: 'deg' },
};

export function BottomAnalyticsPanel() {
  const [tab, setTab] = useState<AnalysisTab>('imu');
  const [expandedChartId, setExpandedChartId] = useState<string | null>(null);

  const status = useSimulationStore((s) => s.status);
  const setStatus = useSimulationStore((s) => s.setStatus);
  const chartSlice = useSimulationStore((s) => s.chartSlice);
  const metrics = useSimulationStore((s) => s.metrics);
  const defects = useSimulationStore((s) => s.defects);
  const selectedDefectId = useSimulationStore((s) => s.selectedDefectId);
  const setSelectedDefectId = useSimulationStore((s) => s.setSelectedDefectId);
  const clock = useSimulationStore((s) => s.clock);
  const pointing = useSimulationStore((s) => s.pointing);
  const latestNav = useSimulationStore((s) => s.latestNav);
  const latestTruth = useSimulationStore((s) => s.latestTruth);
  const environmentId = useSimulationStore((s) => s.environmentId);
  const simConfig = useSimulationStore((s) => s.simConfig);
  const updateSimConfig = useSimulationStore((s) => s.updateSimConfig);
  const faults = useSimulationStore((s) => s.faults);
  const bottomPanelHeight = useSimulationStore((s) => s.bottomPanelHeight);
  const setBottomPanelHeight = useSimulationStore((s) => s.setBottomPanelHeight);

  const handleResizePointerDown = (e: React.PointerEvent<HTMLDivElement>) => {
    e.preventDefault();
    const startY = e.clientY;
    const startH = bottomPanelHeight;
    const onMove = (ev: PointerEvent) => {
      setBottomPanelHeight(startH + (startY - ev.clientY));
    };
    const onUp = () => {
      window.removeEventListener('pointermove', onMove);
      window.removeEventListener('pointerup', onUp);
    };
    window.addEventListener('pointermove', onMove);
    window.addEventListener('pointerup', onUp);
  };

  // Build aligned columnar arrays once per chartHz tick ONLY for active tab charts
  const aligned = useMemo(() => {
    const n = chartSlice.length;
    const t = new Array<number>(n);
    const ax = new Array<number>(n);
    const ay = new Array<number>(n);
    const az = new Array<number>(n);
    const gx = new Array<number>(n);
    const gy = new Array<number>(n);
    const gz = new Array<number>(n);
    const mx = new Array<number>(n);
    const my = new Array<number>(n);
    const mz = new Array<number>(n);
    const encL = new Array<number>(n);
    const encR = new Array<number>(n);
    const roll = new Array<number>(n);
    const pitch = new Array<number>(n);
    const yaw = new Array<number>(n);
    const dTrue = new Array<number>(n);
    const dEst = new Array<number>(n);
    const eImu = new Array<number>(n);
    const eEnc = new Array<number>(n);
    const eFused = new Array<number>(n);
    const unc = new Array<number>(n);
    const ptErr = new Array<number>(n);

    for (let i = 0; i < n; i++) {
      const c = chartSlice[i];
      t[i] = c.t;
      ax[i] = c.ax;
      ay[i] = c.ay;
      az[i] = c.az;
      gx[i] = c.gx;
      gy[i] = c.gy;
      gz[i] = c.gz;
      mx[i] = c.mx;
      my[i] = c.my;
      mz[i] = c.mz;
      encL[i] = c.encL;
      encR[i] = c.encR;
      roll[i] = c.rollDeg;
      pitch[i] = c.pitchDeg;
      yaw[i] = c.yawDeg;
      dTrue[i] = c.distTrue;
      dEst[i] = c.distEst;
      eImu[i] = c.errImu;
      eEnc[i] = c.errEnc;
      eFused[i] = c.errFused;
      unc[i] = c.ekfUncertainty;
      ptErr[i] = c.pointingErrorDeg;
    }

    return {
      acc: [t, ax, ay, az] as uPlot.AlignedData,
      gyr: [t, gx, gy, gz] as uPlot.AlignedData,
      mag: [t, mx, my, mz] as uPlot.AlignedData,
      enc: [t, encL, encR] as uPlot.AlignedData,
      rpy: [t, roll, pitch, yaw] as uPlot.AlignedData,
      dist: [t, dTrue, dEst] as uPlot.AlignedData,
      err: [t, eImu, eEnc, eFused] as uPlot.AlignedData,
      unc: [t, unc] as uPlot.AlignedData,
      pt: [t, ptErr] as uPlot.AlignedData,
    };
  }, [chartSlice]);

  const exportHandler = (kind: string) => {
    const logs = simulationBuffers.logs.toArray();
    const stamp = new Date().toISOString().replace(/[:.]/g, '-');
    if (kind === 'raw') {
      triggerFileDownload(`inspect-nav-raw-sensors-${stamp}.csv`, buildRawSensorCsv(logs), 'text/csv');
    } else if (kind === 'est') {
      triggerFileDownload(
        `inspect-nav-estimated-${stamp}.csv`,
        buildEstimatedNavigationCsv(logs),
        'text/csv',
      );
    } else if (kind === 'truth') {
      triggerFileDownload(
        `inspect-nav-comparison-${stamp}.csv`,
        buildGroundTruthComparisonCsv(logs),
        'text/csv',
      );
    } else if (kind === 'defects') {
      triggerFileDownload(
        `inspect-nav-defects-${stamp}.csv`,
        buildDefectObservationsCsv(defects),
        'text/csv',
      );
    } else if (kind === 'config') {
      triggerFileDownload(
        `inspect-nav-config-${stamp}.json`,
        JSON.stringify({ environmentId, simConfig, faults }, null, 2),
        'application/json',
      );
    } else if (kind === 'summary') {
      const json = buildPerformanceSummaryJson({
        environmentId,
        clock,
        metrics,
        pointing,
        processedPackets: latestNav?.workerMetrics.processedPackets ?? 0,
        achievedFusionHz: latestNav?.workerMetrics.achievedFusionHz ?? 0,
        totalDistanceTruth: latestTruth?.distanceTravelled ?? 0,
        totalDistanceEst: latestNav?.fusedTrack.travelledDistance ?? 0,
        defectsCount: defects.length,
        simConfig,
        faults,
        recentCharts: chartSlice,
      });
      triggerFileDownload(`inspect-nav-summary-${stamp}.json`, json, 'application/json');
    }
  };

  const renderChartContent = (id: string) => {
    switch (id) {
      case 'acc':
        return <UPlotChart data={aligned.acc} series={ACC_SERIES} yUnit="m/s²" />;
      case 'gyr':
        return <UPlotChart data={aligned.gyr} series={GYR_SERIES} yUnit="rad/s" />;
      case 'mag':
        return <UPlotChart data={aligned.mag} series={MAG_SERIES} yUnit="µT" />;
      case 'enc':
        return <UPlotChart data={aligned.enc} series={ENC_SERIES} yUnit="m/s" />;
      case 'rpy':
        return <UPlotChart data={aligned.rpy} series={RPY_SERIES} yUnit="°" />;
      case 'dist':
        return <UPlotChart data={aligned.dist} series={DIST_SERIES} yUnit="m" />;
      case 'traj':
        return <TrajectoryCanvas2D samples={chartSlice} />;
      case 'err':
        return <UPlotChart data={aligned.err} series={ERR_SERIES} yUnit="m" />;
      case 'unc':
        return <UPlotChart data={aligned.unc} series={UNC_SERIES} yUnit="m" />;
      case 'pt':
        return <UPlotChart data={aligned.pt} series={PT_SERIES} yUnit="°" />;
      default:
        return null;
    }
  };

  const tabs: Array<{ id: AnalysisTab; label: string }> = [
    { id: 'imu', label: 'IMU Telemetry' },
    { id: 'orientation', label: 'Orientation' },
    { id: 'position', label: 'Position Tracking' },
    { id: 'comparison', label: 'Sensor Fusion Comparison' },
    { id: 'pointing', label: 'Wireless Pointing' },
    { id: 'defects', label: `Defect History (${defects.length})` },
  ];

  return (
    <section
      style={{ height: `${bottomPanelHeight}px` }}
      className="relative flex flex-col border-t border-[#243244] bg-[#0D141E]"
    >
      <div
        onPointerDown={handleResizePointerDown}
        className="h-1.5 w-full cursor-row-resize bg-[#080D14] transition hover:bg-[#38BDF8]/40"
        title="Drag to resize analysis panel"
      />

      <div className="flex flex-wrap items-center justify-between gap-2 border-b border-[#243244] px-3 py-1.5">
        <div className="flex flex-wrap items-center gap-1 text-[11px]">
          {tabs.map((t) => (
            <button
              key={t.id}
              onClick={() => setTab(t.id)}
              className={`rounded px-2.5 py-1 font-medium transition ${
                tab === t.id
                  ? 'border border-[#38BDF8]/50 bg-[#38BDF8]/15 text-[#38BDF8]'
                  : 'text-[#94A3B8] hover:bg-[#111C29] hover:text-[#F1F5F9]'
              }`}
            >
              {t.label}
            </button>
          ))}
        </div>

        <div className="flex flex-wrap items-center gap-1.5 text-[10.5px]">
          <div className="flex items-center rounded border border-[#243244] bg-[#111C29] p-0.5 font-mono">
            {([10, 30, 60] as const).map((w) => (
              <button
                key={w}
                onClick={() => updateSimConfig({ historyWindowSec: w })}
                className={`rounded px-1.5 py-0.5 ${
                  simConfig.historyWindowSec === w
                    ? 'bg-[#38BDF8]/20 text-[#38BDF8]'
                    : 'text-[#94A3B8]'
                }`}
              >
                {w}s
              </button>
            ))}
          </div>

          <button
            onClick={() => setStatus(status === 'running' ? 'paused' : 'running')}
            className="inline-flex items-center gap-1 rounded border border-[#243244] bg-[#111C29] px-2 py-1 text-[#F1F5F9] hover:border-[#38BDF8]/40"
          >
            {status === 'running' ? <Pause className="h-3 w-3" /> : <Play className="h-3 w-3" />}
            {status === 'running' ? 'Pause' : 'Resume'}
          </button>

          <button
            onClick={() => exportHandler('summary')}
            className="inline-flex items-center gap-1 rounded border border-[#14B8A6]/50 bg-[#14B8A6]/15 px-2 py-1 font-medium text-[#14B8A6] hover:bg-[#14B8A6]/25"
          >
            <Download className="h-3 w-3" />
            Summary JSON
          </button>
          <button
            onClick={() => exportHandler('truth')}
            className="inline-flex items-center gap-1 rounded border border-[#243244] bg-[#111C29] px-2 py-1 text-[#94A3B8] hover:text-[#F1F5F9]"
          >
            <FileSpreadsheet className="h-3 w-3" />
            Comparison CSV
          </button>
          <button
            onClick={() => exportHandler('raw')}
            className="rounded border border-[#243244] bg-[#111C29] px-2 py-1 text-[#94A3B8] hover:text-[#F1F5F9]"
          >
            Raw CSV
          </button>
          <button
            onClick={() => exportHandler('est')}
            className="rounded border border-[#243244] bg-[#111C29] px-2 py-1 text-[#94A3B8] hover:text-[#F1F5F9]"
          >
            Nav CSV
          </button>
          <button
            onClick={() => exportHandler('defects')}
            className="rounded border border-[#243244] bg-[#111C29] px-2 py-1 text-[#94A3B8] hover:text-[#F1F5F9]"
          >
            Defects CSV
          </button>
          <button
            onClick={() => exportHandler('config')}
            className="rounded border border-[#243244] bg-[#111C29] px-2 py-1 text-[#94A3B8] hover:text-[#F1F5F9]"
          >
            Config JSON
          </button>
        </div>
      </div>

      {/* Lazy rendered active tab only */}
      <div className="min-h-0 flex-1 overflow-y-auto p-2.5">
        {tab === 'imu' && (
          <div className="grid h-full grid-cols-1 gap-2.5 md:grid-cols-2 xl:grid-cols-4">
            <ChartPanel id="acc" title="Accelerometer X/Y/Z" unit="m/s²" onExpand={setExpandedChartId}>
              {renderChartContent('acc')}
            </ChartPanel>
            <ChartPanel id="gyr" title="Gyroscope X/Y/Z" unit="rad/s" onExpand={setExpandedChartId}>
              {renderChartContent('gyr')}
            </ChartPanel>
            <ChartPanel id="mag" title="Magnetometer X/Y/Z" unit="µT" onExpand={setExpandedChartId}>
              {renderChartContent('mag')}
            </ChartPanel>
            <ChartPanel id="enc" title="Wheel Encoder Velocity" unit="m/s" onExpand={setExpandedChartId}>
              {renderChartContent('enc')}
            </ChartPanel>
          </div>
        )}

        {tab === 'orientation' && (
          <div className="grid h-full grid-cols-1 gap-2.5 md:grid-cols-2">
            <ChartPanel id="rpy" title="Estimated Roll / Pitch / Yaw" unit="deg" onExpand={setExpandedChartId}>
              {renderChartContent('rpy')}
            </ChartPanel>
            <ChartPanel id="gyr" title="Body Angular Rates" unit="rad/s" onExpand={setExpandedChartId}>
              {renderChartContent('gyr')}
            </ChartPanel>
          </div>
        )}

        {tab === 'position' && (
          <div className="grid h-full grid-cols-1 gap-2.5 md:grid-cols-2">
            <ChartPanel id="traj" title="2D Trajectory Path (Z vs X)" unit="m" onExpand={setExpandedChartId}>
              {renderChartContent('traj')}
            </ChartPanel>
            <ChartPanel id="dist" title="Distance Travelled (Truth vs EKF)" unit="m" onExpand={setExpandedChartId}>
              {renderChartContent('dist')}
            </ChartPanel>
          </div>
        )}

        {tab === 'comparison' && (
          <div className="grid h-full grid-cols-1 gap-2.5 lg:grid-cols-12">
            <div className="lg:col-span-3">
              <ChartPanel id="traj" title="Trajectory Tracks" unit="m" onExpand={setExpandedChartId}>
                {renderChartContent('traj')}
              </ChartPanel>
            </div>
            <div className="lg:col-span-3">
              <ChartPanel id="err" title="Position Error Comparison" unit="m" onExpand={setExpandedChartId}>
                {renderChartContent('err')}
              </ChartPanel>
            </div>
            <div className="lg:col-span-3">
              <ChartPanel id="unc" title="EKF Uncertainty (1σ)" unit="m" onExpand={setExpandedChartId}>
                {renderChartContent('unc')}
              </ChartPanel>
            </div>
            <div className="rounded border border-[#243244] bg-[#111C29] p-2.5 lg:col-span-3">
              <div className="mb-1.5 text-[10px] font-semibold uppercase tracking-wider text-[#38BDF8]">
                Actual Evaluation Metrics ({metrics.sampleCount} samples)
              </div>
              <div className="grid grid-cols-2 gap-1.5 font-mono text-[10.5px] tabular-nums">
                <div className="rounded border border-[#243244] bg-[#080D14] p-1.5">
                  <div className="text-[9px] text-[#94A3B8]">Madgwick+EKF RMSE</div>
                  <div className="font-bold text-[#14B8A6]">{metrics.rmse.toFixed(4)} m</div>
                </div>
                <div className="rounded border border-[#243244] bg-[#080D14] p-1.5">
                  <div className="text-[9px] text-[#94A3B8]">IMU-Only RMSE</div>
                  <div className="font-bold text-[#F59E0B]">{metrics.imuOnlyRmse.toFixed(4)} m</div>
                </div>
                <div className="rounded border border-[#243244] bg-[#080D14] p-1.5">
                  <div className="text-[9px] text-[#94A3B8]">Encoder RMSE</div>
                  <div className="font-bold text-[#a855f7]">{metrics.encoderOnlyRmse.toFixed(4)} m</div>
                </div>
                <div className="rounded border border-[#243244] bg-[#080D14] p-1.5">
                  <div className="text-[9px] text-[#94A3B8]">Max / Final Drift</div>
                  <div className="text-[#F1F5F9]">
                    {metrics.maxError.toFixed(3)} / {metrics.finalDisplacementError.toFixed(3)}m
                  </div>
                </div>
                <div className="rounded border border-[#243244] bg-[#080D14] p-1.5">
                  <div className="text-[9px] text-[#94A3B8]">Heading / 3D Err</div>
                  <div className="text-[#F1F5F9]">
                    {metrics.headingErrorDeg.toFixed(2)}° / {metrics.orientationErrorDeg.toFixed(2)}°
                  </div>
                </div>
                <div className="rounded border border-[#243244] bg-[#080D14] p-1.5">
                  <div className="text-[9px] text-[#94A3B8]">Est Uncertainty</div>
                  <div className="text-[#38BDF8]">±{metrics.estimatedUncertainty.toFixed(3)} m</div>
                </div>
              </div>
            </div>
          </div>
        )}

        {tab === 'pointing' && (
          <div className="grid h-full grid-cols-1 gap-2.5 lg:grid-cols-12">
            <div className="lg:col-span-7">
              <ChartPanel id="pt" title="Wireless Pointing Error" unit="deg" onExpand={setExpandedChartId}>
                {renderChartContent('pt')}
              </ChartPanel>
            </div>
            <div className="rounded border border-[#243244] bg-[#111C29] p-3 font-mono text-[11px] tabular-nums lg:col-span-5">
              <div className="mb-2 text-[10px] font-semibold uppercase tracking-wider text-[#38BDF8]">
                Base Station Pointing Telemetry (Simulated Link)
              </div>
              <div className="grid grid-cols-2 gap-y-1.5">
                <span className="text-[#94A3B8]">Est Az / El</span>
                <span className="text-right text-[#14B8A6]">
                  {(pointing.estimatedAzimuthRad * RAD_TO_DEG).toFixed(2)}° /{' '}
                  {(pointing.estimatedElevationRad * RAD_TO_DEG).toFixed(2)}°
                </span>
                <span className="text-[#94A3B8]">True Az / El</span>
                <span className="text-right text-[#F1F5F9]">
                  {(pointing.trueAzimuthRad * RAD_TO_DEG).toFixed(2)}° /{' '}
                  {(pointing.trueElevationRad * RAD_TO_DEG).toFixed(2)}°
                </span>
                <span className="text-[#94A3B8]">Servo Az / El</span>
                <span className="text-right text-[#38BDF8]">
                  {(pointing.actualAntennaAzimuthRad * RAD_TO_DEG).toFixed(2)}° /{' '}
                  {(pointing.actualAntennaElevationRad * RAD_TO_DEG).toFixed(2)}°
                </span>
                <span className="text-[#94A3B8]">Pointing Error / Range</span>
                <span className="text-right text-[#F59E0B]">
                  {pointing.pointingErrorDeg.toFixed(2)}° · {pointing.rangeMeters.toFixed(2)} m
                </span>
                <span className="text-[#94A3B8]">Sim Signal / Packets</span>
                <span className="text-right text-[#94A3B8]">
                  {pointing.commStats.signalStrengthDbm.toFixed(1)} dBm · rx{' '}
                  {pointing.commStats.receivedPackets}/{pointing.commStats.totalPackets}
                </span>
              </div>
            </div>
          </div>
        )}

        {tab === 'defects' && (
          <div className="overflow-x-auto rounded border border-[#243244] bg-[#111C29] p-2.5">
            {defects.length === 0 ? (
              <div className="py-6 text-center text-xs text-[#94A3B8]">
                No defects marked yet. Drive inside the pipe and press{' '}
                <kbd className="rounded bg-[#080D14] px-1.5 py-0.5 text-[#F1F5F9]">M</kbd> or click
                &quot;Mark Defect&quot;. Click any marker or table row to inspect details.
              </div>
            ) : (
              <table className="w-full text-left font-mono text-[11px] tabular-nums">
                <thead className="border-b border-[#243244] text-[10px] text-[#94A3B8]">
                  <tr>
                    <th className="py-1 pr-2"># / ID</th>
                    <th className="py-1 pr-2">Time</th>
                    <th className="py-1 pr-2">Category</th>
                    <th className="py-1 pr-2">Est Defect (X,Y,Z)</th>
                    <th className="py-1 pr-2">True Ref (X,Y,Z)</th>
                    <th className="py-1 pr-2">Distance</th>
                    <th className="py-1">Loc Err / σ</th>
                  </tr>
                </thead>
                <tbody className="divide-y divide-[#243244]/50 text-[#F1F5F9]">
                  {defects.map((d, idx) => (
                    <tr
                      key={d.id}
                      onClick={() => setSelectedDefectId(d.id)}
                      className={`cursor-pointer hover:bg-[#080D14] ${
                        d.id === selectedDefectId ? 'bg-[#38BDF8]/10' : ''
                      }`}
                    >
                      <td className="py-1.5 pr-2 text-[#F59E0B]">
                        #{idx + 1} · {d.id}
                      </td>
                      <td className="py-1.5 pr-2">{d.timestamp.toFixed(1)}s</td>
                      <td className="py-1.5 pr-2">{d.category}</td>
                      <td className="py-1.5 pr-2 text-[#14B8A6]">
                        {d.estimatedDefectPosition.x.toFixed(2)},{' '}
                        {d.estimatedDefectPosition.y.toFixed(2)},{' '}
                        {d.estimatedDefectPosition.z.toFixed(2)}
                      </td>
                      <td className="py-1.5 pr-2 text-[#94A3B8]">
                        {d.trueDefectPosition.x.toFixed(2)}, {d.trueDefectPosition.y.toFixed(2)},{' '}
                        {d.trueDefectPosition.z.toFixed(2)}
                      </td>
                      <td className="py-1.5 pr-2">{d.travelledDistance.toFixed(2)}m</td>
                      <td className="py-1.5">
                        {d.localizationErrorAtMark.toFixed(3)}m / ±{d.positionUncertainty.toFixed(3)}m
                      </td>
                    </tr>
                  ))}
                </tbody>
              </table>
            )}
          </div>
        )}
      </div>

      {expandedChartId && (
        <div className="fixed inset-0 z-50 flex items-center justify-center bg-[#080D14]/92 p-6">
          <div className="flex h-[82vh] w-full max-w-6xl flex-col rounded border border-[#243244] bg-[#111C29] p-4">
            <div className="mb-3 flex items-center justify-between border-b border-[#243244] pb-2">
              <div className="text-sm font-semibold text-[#F1F5F9]">
                {CHART_META[expandedChartId]?.title}{' '}
                <span className="font-mono text-xs text-[#94A3B8]">
                  [{CHART_META[expandedChartId]?.unit}]
                </span>
              </div>
              <button
                onClick={() => setExpandedChartId(null)}
                className="rounded border border-[#243244] p-1 text-[#94A3B8] hover:text-[#F1F5F9]"
              >
                <X className="h-4 w-4" />
              </button>
            </div>
            <div className="min-h-0 flex-1">{renderChartContent(expandedChartId)}</div>
          </div>
        </div>
      )}
    </section>
  );
}

export default BottomAnalyticsPanel;
