import React, { useEffect, useRef } from 'react';
import uPlot from 'uplot';
import 'uplot/dist/uPlot.min.css';

export interface UPlotSeriesSpec {
  label: string;
  stroke: string;
  width?: number;
}

interface UPlotChartProps {
  data: uPlot.AlignedData;
  series: UPlotSeriesSpec[];
  yUnit?: string;
}

/**
 * High-performance Canvas 2D telemetry chart backed by uPlot.
 * Updates strictly via uplot.setData() without React SVG DOM diffing.
 */
export const UPlotChart = React.memo(function UPlotChart({
  data,
  series,
  yUnit,
}: UPlotChartProps) {
  const containerRef = useRef<HTMLDivElement>(null);
  const plotRef = useRef<uPlot | null>(null);
  const seriesKey = series.map((s) => `${s.label}:${s.stroke}`).join('|');

  useEffect(() => {
    const el = containerRef.current;
    if (!el) return;

    const width = Math.max(180, el.clientWidth);
    const height = Math.max(85, el.clientHeight - 24);

    const opts: uPlot.Options = {
      width,
      height,
      pxAlign: 0,
      scales: {
        x: { time: false },
        y: { auto: true },
      },
      axes: [
        {
          stroke: '#94A3B8',
          grid: { stroke: '#1d2939', width: 1 },
          ticks: { stroke: '#243244', width: 1 },
          font: '9px JetBrains Mono, monospace',
          size: 20,
          values: (_u, vals) => vals.map((v) => `${v.toFixed(1)}s`),
        },
        {
          stroke: '#94A3B8',
          grid: { stroke: '#1d2939', width: 1 },
          ticks: { stroke: '#243244', width: 1 },
          font: '9px JetBrains Mono, monospace',
          size: 42,
          values: (_u, vals) =>
            vals.map((v) => (Math.abs(v) >= 100 ? v.toFixed(0) : v.toFixed(2))),
        },
      ],
      cursor: {
        drag: { x: false, y: false },
        points: { size: 5 },
      },
      legend: {
        show: true,
        live: true,
      },
      series: [
        {
          label: 't (s)',
          value: (_u, v) => (v == null ? '--' : `${v.toFixed(2)}s`),
        },
        ...series.map((s) => ({
          label: s.label,
          stroke: s.stroke,
          width: s.width ?? 1.5,
          points: { show: false },
          value: (_u: uPlot, v: number | null) =>
            v == null ? '--' : `${v.toFixed(3)}${yUnit ? ` ${yUnit}` : ''}`,
        })),
      ],
    };

    const u = new uPlot(opts, data, el);
    plotRef.current = u;

    const ro = new ResizeObserver((entries) => {
      if (!plotRef.current || entries.length === 0) return;
      const rect = entries[0].contentRect;
      if (rect.width > 40 && rect.height > 40) {
        plotRef.current.setSize({
          width: Math.floor(rect.width),
          height: Math.max(70, Math.floor(rect.height - 24)),
        });
      }
    });
    ro.observe(el);

    return () => {
      ro.disconnect();
      u.destroy();
      plotRef.current = null;
    };
    // Rebuild uPlot only when series definition changes
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [seriesKey, yUnit]);

  useEffect(() => {
    if (plotRef.current) {
      plotRef.current.setData(data);
    }
  }, [data]);

  return <div ref={containerRef} className="h-full w-full overflow-hidden" />;
});
