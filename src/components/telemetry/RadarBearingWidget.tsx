import type { PointingState } from '../../types';
import { RAD_TO_DEG } from '../../algorithms/quaternion';

interface RadarBearingWidgetProps {
  pointing: PointingState;
}

/**
 * Compact geometric radar-style bearing scope comparing:
 * - Actual antenna azimuth (cyan beam)
 * - Estimated target azimuth (teal marker)
 * - Ground-truth geometric bearing (white marker)
 */
export function RadarBearingWidget({ pointing }: RadarBearingWidgetProps) {
  const cx = 80;
  const cy = 80;
  const maxR = 64;
  const maxRangeM = 22;

  const rScaled = Math.min(maxR, Math.max(8, (pointing.rangeMeters / maxRangeM) * maxR));

  // Azimuth 0 = straight up (-Y on SVG), +Az = Left (-X on SVG, CCW)
  const toSvg = (azRad: number, r: number) => ({
    x: cx - Math.sin(azRad) * r,
    y: cy - Math.cos(azRad) * r,
  });

  const antPt = toSvg(pointing.actualAntennaAzimuthRad, maxR);
  const estPt = toSvg(pointing.estimatedAzimuthRad, rScaled);
  const truePt = toSvg(pointing.trueAzimuthRad, rScaled);

  const sectorLeft = toSvg(pointing.actualAntennaAzimuthRad + 0.14, maxR);
  const sectorRight = toSvg(pointing.actualAntennaAzimuthRad - 0.14, maxR);

  return (
    <div className="flex items-center gap-2.5 rounded border border-[#243244] bg-[#080D14] p-2">
      <svg viewBox="0 0 160 160" className="h-28 w-28 shrink-0">
        {/* Range rings (5m, 10m, 15m, 20m) */}
        {[0.25, 0.5, 0.75, 1.0].map((frac) => (
          <circle
            key={frac}
            cx={cx}
            cy={cy}
            r={maxR * frac}
            fill="none"
            stroke="#1e2d3f"
            strokeWidth="1"
          />
        ))}
        {/* Crosshairs */}
        <line x1={cx} y1={cy - maxR - 4} x2={cx} y2={cy + maxR + 4} stroke="#1e2d3f" strokeWidth="1" />
        <line x1={cx - maxR - 4} y1={cy} x2={cx + maxR + 4} y2={cy} stroke="#1e2d3f" strokeWidth="1" />

        {/* Antenna beam sector */}
        <path
          d={`M ${cx} ${cy} L ${sectorLeft.x} ${sectorLeft.y} A ${maxR} ${maxR} 0 0 1 ${sectorRight.x} ${sectorRight.y} Z`}
          fill="rgba(56, 189, 248, 0.14)"
        />
        <line x1={cx} y1={cy} x2={antPt.x} y2={antPt.y} stroke="#38BDF8" strokeWidth="1.8" />

        {/* Ground truth bearing */}
        <line
          x1={cx}
          y1={cy}
          x2={truePt.x}
          y2={truePt.y}
          stroke="#F1F5F9"
          strokeWidth="1"
          strokeDasharray="3 2"
          opacity={0.7}
        />
        <circle cx={truePt.x} cy={truePt.y} r="3" fill="#F1F5F9" />

        {/* Estimated target blip */}
        <circle cx={estPt.x} cy={estPt.y} r="3.5" fill="#14B8A6" />

        {/* Station center */}
        <circle cx={cx} cy={cy} r="3" fill="#38BDF8" />

        <text x={cx} y={11} textAnchor="middle" fill="#94A3B8" fontSize="8" fontFamily="monospace">
          +Z (0°)
        </text>
        <text x={11} y={cy + 3} textAnchor="start" fill="#94A3B8" fontSize="8" fontFamily="monospace">
          +X
        </text>
      </svg>

      <div className="min-w-0 flex-1 space-y-1 font-mono text-[10px] tabular-nums">
        <div className="flex justify-between">
          <span className="text-[#94A3B8]">Ant Az</span>
          <span className="text-[#38BDF8]">
            {(pointing.actualAntennaAzimuthRad * RAD_TO_DEG).toFixed(1)}°
          </span>
        </div>
        <div className="flex justify-between">
          <span className="text-[#94A3B8]">Ant El</span>
          <span className="text-[#38BDF8]">
            {(pointing.actualAntennaElevationRad * RAD_TO_DEG).toFixed(1)}°
          </span>
        </div>
        <div className="flex justify-between">
          <span className="text-[#94A3B8]">Pt Err</span>
          <span className={pointing.pointingErrorDeg > 10 ? 'text-[#F59E0B]' : 'text-[#14B8A6]'}>
            {pointing.pointingErrorDeg.toFixed(2)}°
          </span>
        </div>
        <div className="flex justify-between">
          <span className="text-[#94A3B8]">Range</span>
          <span className="text-[#F1F5F9]">{pointing.rangeMeters.toFixed(2)}m</span>
        </div>
        <div className="pt-0.5 text-[8.5px] leading-tight text-[#94A3B8]">
          Pointing simulation only; not validated RF propagation.
        </div>
      </div>
    </div>
  );
}
