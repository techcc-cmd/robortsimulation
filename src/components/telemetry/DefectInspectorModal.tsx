import { Flag, X } from 'lucide-react';
import { RAD_TO_DEG } from '../../algorithms/quaternion';
import { useSimulationStore } from '../../store/simulationStore';

export function DefectInspectorModal() {
  const defects = useSimulationStore((s) => s.defects);
  const selectedDefectId = useSimulationStore((s) => s.selectedDefectId);
  const setSelectedDefectId = useSimulationStore((s) => s.setSelectedDefectId);

  if (!selectedDefectId) return null;
  const idx = defects.findIndex((d) => d.id === selectedDefectId);
  const defect = idx >= 0 ? defects[idx] : null;
  if (!defect) return null;

  return (
    <div className="absolute bottom-24 right-3 z-30 w-72 rounded border border-[#38BDF8]/50 bg-[#0D141E]/95 p-3 text-xs shadow-xl">
      <div className="flex items-center justify-between border-b border-[#243244] pb-1.5">
        <div className="flex items-center gap-1.5 font-semibold text-[#F59E0B]">
          <Flag className="h-3.5 w-3.5" />
          <span>
            #{idx + 1} · {defect.id} ({defect.category})
          </span>
        </div>
        <button
          onClick={() => setSelectedDefectId(null)}
          className="rounded p-0.5 text-[#94A3B8] hover:bg-[#111C29] hover:text-[#F1F5F9]"
        >
          <X className="h-3.5 w-3.5" />
        </button>
      </div>

      <div className="mt-2 grid grid-cols-[112px_1fr] gap-y-1 font-mono text-[10.5px] tabular-nums">
        <span className="text-[#94A3B8]">Timestamp</span>
        <span className="text-right text-[#F1F5F9]">{defect.timestamp.toFixed(2)} s</span>

        <span className="text-[#94A3B8]">Distance Entry</span>
        <span className="text-right text-[#F1F5F9]">{defect.travelledDistance.toFixed(2)} m</span>

        <span className="text-[#94A3B8]">Est Defect XYZ</span>
        <span className="text-right text-[#14B8A6]">
          {defect.estimatedDefectPosition.x.toFixed(2)}, {defect.estimatedDefectPosition.y.toFixed(2)},{' '}
          {defect.estimatedDefectPosition.z.toFixed(2)}
        </span>

        <span className="text-[#94A3B8]">Est Orientation</span>
        <span className="text-right text-[#F1F5F9]">
          {(defect.estimatedOrientation.roll * RAD_TO_DEG).toFixed(1)}° /{' '}
          {(defect.estimatedOrientation.pitch * RAD_TO_DEG).toFixed(1)}° /{' '}
          {(defect.estimatedOrientation.yaw * RAD_TO_DEG).toFixed(1)}°
        </span>

        <span className="text-[#94A3B8]">Est Uncert (σ)</span>
        <span className="text-right text-[#F59E0B]">±{defect.positionUncertainty.toFixed(3)} m</span>

        <span className="text-[#94A3B8]">True Ref XYZ</span>
        <span className="text-right text-[#94A3B8]">
          {defect.trueDefectPosition.x.toFixed(2)}, {defect.trueDefectPosition.y.toFixed(2)},{' '}
          {defect.trueDefectPosition.z.toFixed(2)}
        </span>

        <span className="text-[#94A3B8]">Loc Discrepancy</span>
        <span className="text-right text-[#F1F5F9]">
          {defect.localizationErrorAtMark.toFixed(3)} m
        </span>
      </div>
    </div>
  );
}
