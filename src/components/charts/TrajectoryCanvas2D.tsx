import React, { useEffect, useRef } from 'react';
import type { ChartSample } from '../../types';

interface TrajectoryCanvas2DProps {
  samples: ChartSample[];
}

/**
 * Equal-aspect Canvas 2D trajectory comparison plot (Forward Z vs Lateral X).
 * Colors follow Section 10: Truth White, EKF Teal, IMU Amber, Encoders Purple.
 */
export const TrajectoryCanvas2D = React.memo(function TrajectoryCanvas2D({
  samples,
}: TrajectoryCanvas2DProps) {
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const containerRef = useRef<HTMLDivElement>(null);

  useEffect(() => {
    const canvas = canvasRef.current;
    const container = containerRef.current;
    if (!canvas || !container) return;

    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const w = Math.max(180, container.clientWidth);
    const h = Math.max(95, container.clientHeight);
    if (canvas.width !== Math.floor(w * dpr) || canvas.height !== Math.floor(h * dpr)) {
      canvas.width = Math.floor(w * dpr);
      canvas.height = Math.floor(h * dpr);
      canvas.style.width = `${w}px`;
      canvas.style.height = `${h}px`;
    }

    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);

    const padL = 34;
    const padR = 12;
    const padT = 12;
    const padB = 22;
    const pw = Math.max(40, w - padL - padR);
    const ph = Math.max(40, h - padT - padB);

    let minZ = -0.5;
    let maxZ = 20.5;
    let minX = -2.0;
    let maxX = 2.0;

    if (samples.length > 0) {
      minZ = Infinity;
      maxZ = -Infinity;
      minX = Infinity;
      maxX = -Infinity;
      for (let i = 0; i < samples.length; i++) {
        const s = samples[i];
        minZ = Math.min(minZ, s.trueZ, s.estZ, s.encZ, s.imuZ);
        maxZ = Math.max(maxZ, s.trueZ, s.estZ, s.encZ, s.imuZ);
        minX = Math.min(minX, s.trueX, s.estX, s.encX, s.imuX);
        maxX = Math.max(maxX, s.trueX, s.estX, s.encX, s.imuX);
      }
      const spanZ = Math.max(2.0, maxZ - minZ);
      const spanX = Math.max(1.5, maxX - minX);
      minZ -= spanZ * 0.08;
      maxZ += spanZ * 0.08;
      minX -= spanX * 0.12;
      maxX += spanX * 0.12;
    }

    // Maintain aspect ratio reasonably without squashing wide curves
    const spanZ = Math.max(1e-3, maxZ - minZ);
    const spanX = Math.max(1e-3, maxX - minX);
    const scale = Math.min(pw / spanZ, ph / spanX);
    const midZ = 0.5 * (minZ + maxZ);
    const midX = 0.5 * (minX + maxX);
    const toPx = (z: number) => padL + pw * 0.5 + (z - midZ) * scale;
    const toPy = (x: number) => padT + ph * 0.5 - (x - midX) * scale;

    // Gridlines
    ctx.strokeStyle = '#1d2939';
    ctx.lineWidth = 1;
    for (let i = 0; i <= 4; i++) {
      const gx = padL + (pw * i) / 4;
      ctx.beginPath();
      ctx.moveTo(gx, padT);
      ctx.lineTo(gx, padT + ph);
      ctx.stroke();

      const gy = padT + (ph * i) / 4;
      ctx.beginPath();
      ctx.moveTo(padL, gy);
      ctx.lineTo(padL + pw, gy);
      ctx.stroke();
    }

    // Axis ticks
    ctx.fillStyle = '#94A3B8';
    ctx.font = '9px JetBrains Mono, monospace';
    ctx.fillText(`${minZ.toFixed(1)}m`, padL, h - 6);
    ctx.fillText(`${maxZ.toFixed(1)}m`, padL + pw - 28, h - 6);
    ctx.fillText(`${maxX.toFixed(1)}`, 3, padT + 8);
    ctx.fillText(`${minX.toFixed(1)}`, 3, padT + ph);

    const drawPath = (
      getZ: (s: ChartSample) => number,
      getX: (s: ChartSample) => number,
      color: string,
      width: number,
    ) => {
      if (samples.length < 2) return;
      ctx.strokeStyle = color;
      ctx.lineWidth = width;
      ctx.beginPath();
      ctx.moveTo(toPx(getZ(samples[0])), toPy(getX(samples[0])));
      for (let i = 1; i < samples.length; i++) {
        ctx.lineTo(toPx(getZ(samples[i])), toPy(getX(samples[i])));
      }
      ctx.stroke();
    };

    drawPath((s) => s.imuZ, (s) => s.imuX, '#F59E0B', 1.4);
    drawPath((s) => s.encZ, (s) => s.encX, '#a855f7', 1.4);
    drawPath((s) => s.trueZ, (s) => s.trueX, '#F1F5F9', 2.0);
    drawPath((s) => s.estZ, (s) => s.estX, '#14B8A6', 2.0);

    // Compact legend
    const legendItems: Array<[string, string]> = [
      ['Truth', '#F1F5F9'],
      ['EKF', '#14B8A6'],
      ['IMU', '#F59E0B'],
      ['Enc', '#a855f7'],
    ];
    let lx = padL + 4;
    for (const [lbl, col] of legendItems) {
      ctx.fillStyle = col;
      ctx.fillRect(lx, padT + 3, 7, 7);
      ctx.fillStyle = '#94A3B8';
      ctx.fillText(lbl, lx + 10, padT + 10);
      lx += 42;
    }
  }, [samples]);

  return (
    <div ref={containerRef} className="h-full w-full overflow-hidden">
      <canvas ref={canvasRef} className="block h-full w-full" />
    </div>
  );
});
