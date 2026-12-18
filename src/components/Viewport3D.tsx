import React, { useEffect, useMemo, useRef, useState } from 'react';
import { Canvas, useFrame, useThree } from '@react-three/fiber';
import {
  Environment,
  GizmoHelper,
  GizmoViewport,
  Grid,
  Lightformer,
  OrbitControls,
} from '@react-three/drei';
import * as THREE from 'three';
import { EffectComposer } from 'three/examples/jsm/postprocessing/EffectComposer.js';
import { OutputPass } from 'three/examples/jsm/postprocessing/OutputPass.js';
import { RenderPass } from 'three/examples/jsm/postprocessing/RenderPass.js';
import { UnrealBloomPass } from 'three/examples/jsm/postprocessing/UnrealBloomPass.js';
import type { OrbitControls as OrbitControlsImpl } from 'three-stdlib';
import { Expand, Minimize2 } from 'lucide-react';
import type {
  CameraPreset,
  ChartSample,
  DefectCategory,
  DemoStepInfo,
  PipelineVizMode,
  PointingState,
  Quat,
  SensorPacket,
  Vec3,
  WorkerNavigationSnapshot,
} from '../types';
import { RAD_TO_DEG, quatRotateVec, quatToEuler } from '../algorithms/quaternion';
import { buildDefectObservation } from '../evaluation/groundTruthComparison';
import { NavigationMetricsTracker } from '../evaluation/metrics';
import { DemoController } from '../simulation/demoController';
import { buildPipelineEnvironment } from '../simulation/environments';
import { RobotPhysicsEngine, type PhysicsRenderState } from '../simulation/physicsEngine';
import { SimulationClock } from '../simulation/simulationClock';
import { simulationBuffers, useSimulationStore } from '../store/simulationStore';
import type { WorkerInboundMessage, WorkerOutboundMessage } from '../workers/sensorFusion.worker';
import {
  decodeSnapshotFromBuffer,
  encodePhysicsBatch,
} from '../workers/transferableCodec';
import { SimulatedWirelessLink } from '../wireless/communication';
import { WirelessPointingSystem } from '../wireless/pointing';
import { BaseStation } from '../models/BaseStation';
import { DefectMarkers } from '../models/DefectMarker';
import { EngineeringOverlays3D } from '../models/EngineeringOverlays';
import { InspectionRobot } from '../models/InspectionRobot';
import { Pipeline } from '../models/Pipeline';
import { TrajectoryLines } from '../models/Trajectory';

const MAX_RENDER_TRAJ_POINTS = 600;

function appendBoundedPoint(
  arr: Array<{ x: number; y: number; z: number; t: number }>,
  pt: { x: number; y: number; z: number; t: number },
): void {
  arr.push(pt);
  if (arr.length > MAX_RENDER_TRAJ_POINTS) {
    const decimated: typeof arr = [];
    for (let i = 0; i < arr.length; i += 2) {
      decimated.push(arr[i]);
    }
    arr.length = 0;
    arr.push(...decimated);
  }
}

function SelectiveLedBloom({ enabled }: { enabled: boolean }) {
  const { gl, scene, camera, size } = useThree();
  const composerRef = useRef<EffectComposer | null>(null);

  useEffect(() => {
    if (!enabled) {
      if (composerRef.current) {
        composerRef.current.dispose();
        composerRef.current = null;
      }
      return;
    }

    try {
      const target = new THREE.WebGLRenderTarget(size.width, size.height, {
        type: THREE.HalfFloatType,
        samples: 2,
      });
      const composer = new EffectComposer(gl, target);
      composer.setPixelRatio(gl.getPixelRatio());
      composer.setSize(size.width, size.height);

      const renderPass = new RenderPass(scene, camera);
      const bloomPass = new UnrealBloomPass(
        new THREE.Vector2(size.width, size.height),
        0.26,
        0.32,
        1.15,
      );
      const outputPass = new OutputPass();

      composer.addPass(renderPass);
      composer.addPass(bloomPass);
      composer.addPass(outputPass);
      composerRef.current = composer;

      return () => {
        composer.dispose();
        target.dispose();
        composerRef.current = null;
      };
    } catch {
      composerRef.current = null;
      return undefined;
    }
  }, [enabled, gl, scene, camera, size.width, size.height]);

  useFrame(() => {
    if (enabled && composerRef.current) {
      composerRef.current.render();
    }
  }, 1);

  return null;
}

const SimulationSceneKernel = React.memo(function SimulationSceneKernel({
  onPhysicsReady,
}: {
  onPhysicsReady: (ready: boolean) => void;
}) {
  const { camera, gl, setDpr } = useThree();
  const orbitRef = useRef<OrbitControlsImpl | null>(null);

  // Only low-frequency configuration subscriptions here (ZERO 15-20 Hz telemetry subscriptions!)
  const status = useSimulationStore((s) => s.status);
  const environmentId = useSimulationStore((s) => s.environmentId);
  const pipelineVizMode = useSimulationStore((s) => s.pipelineVizMode);
  const controlMode = useSimulationStore((s) => s.controlMode);
  const cameraPreset = useSimulationStore((s) => s.cameraPreset);
  const cameraResetCounter = useSimulationStore((s) => s.cameraResetCounter);
  const resetCounter = useSimulationStore((s) => s.resetCounter);

  const simConfig = useSimulationStore((s) => s.simConfig);
  const effectiveTier = useSimulationStore((s) => s.effectiveTier);
  const activeDpr = useSimulationStore((s) => s.activeDpr);
  const faults = useSimulationStore((s) => s.faults);
  const madgwickConfig = useSimulationStore((s) => s.madgwickConfig);
  const ekfConfig = useSimulationStore((s) => s.ekfConfig);
  const pointingConfig = useSimulationStore((s) => s.pointingConfig);
  const overlays = useSimulationStore((s) => s.overlays);

  const defects = useSimulationStore((s) => s.defects);
  const selectedDefectId = useSimulationStore((s) => s.selectedDefectId);
  const setSelectedDefectId = useSimulationStore((s) => s.setSelectedDefectId);

  const pendingCalibration = useSimulationStore((s) => s.pendingCalibration);
  const pendingDefectCounter = useSimulationStore((s) => s.pendingDefectCounter);

  const envDef = useMemo(
    () =>
      buildPipelineEnvironment(
        environmentId,
        simConfig.pipelineLength,
        simConfig.pipelineDiameter,
      ),
    [environmentId, simConfig.pipelineLength, simConfig.pipelineDiameter],
  );

  const physicsRef = useRef<RobotPhysicsEngine | null>(null);
  const clockRef = useRef<SimulationClock>(new SimulationClock(simConfig.physicsHz));
  const workerRef = useRef<Worker | null>(null);
  const pointingSysRef = useRef<WirelessPointingSystem>(new WirelessPointingSystem(pointingConfig));
  const commLinkRef = useRef<SimulatedWirelessLink>(new SimulatedWirelessLink(simConfig.seed + 77));
  const metricsRef = useRef<NavigationMetricsTracker>(new NavigationMetricsTracker());
  const demoCtrlRef = useRef<DemoController>(new DemoController());

  const renderStateRef = useRef<PhysicsRenderState>({
    position: { x: 0, y: 0.095, z: 0.35 },
    orientation: { w: 1, x: 0, y: 0, z: 0 },
    wheelLeftRad: 0,
    wheelRightRad: 0,
    prevPosition: { x: 0, y: 0.095, z: 0.35 },
    prevOrientation: { w: 1, x: 0, y: 0, z: 0 },
  });
  const interpAlphaRef = useRef<number>(1);
  const pointingRef = useRef<PointingState>(useSimulationStore.getState().pointing);
  const telemetryOverlayRef = useRef<{
    hasEstimate: boolean;
    estPos: Vec3;
    estQuat: Quat;
    estVel: Vec3;
    uncertaintyStd: Vec3;
    packet: SensorPacket | null;
  }>({
    hasEstimate: false,
    estPos: { x: 0, y: 0.095, z: 0.35 },
    estQuat: { w: 1, x: 0, y: 0, z: 0 },
    estVel: { x: 0, y: 0, z: 0 },
    uncertaintyStd: { x: 0.05, y: 0.05, z: 0.05 },
    packet: null,
  });

  // Reusable scratch vectors for camera tracking (zero per-frame allocations)
  const tmpDesiredCam = useMemo(() => new THREE.Vector3(), []);

  const truthBySeqRef = useRef<Map<number, ReturnType<RobotPhysicsEngine['step']>>>(new Map());
  const latestTruthRef = useRef<ReturnType<RobotPhysicsEngine['step']> | null>(null);
  const latestNavRef = useRef<WorkerNavigationSnapshot | null>(null);
  const latestDemoInfoRef = useRef<DemoStepInfo>(useSimulationStore.getState().demoInfo);

  // Separate frequency schedulers
  const lastDashboardCommitMsRef = useRef<number>(0);
  const lastChartCommitMsRef = useRef<number>(0);
  const lastPerfCommitMsRef = useRef<number>(0);
  const dashCommitsWindowRef = useRef<number[]>([]);
  const chartCommitsWindowRef = useRef<number[]>([]);

  const lastCalIdRef = useRef<number>(0);
  const lastDefectCounterRef = useRef<number>(0);
  const defectSeqRef = useRef<number>(0);
  const lastRenderLimitTimeRef = useRef<number>(0);
  const lowFpsSecondsRef = useRef<number>(0);
  const highFpsSecondsRef = useRef<number>(0);
  const physicsReadyRef = useRef<boolean>(false);

  // Sync exposure & adaptive DPR imperatively without recreating Canvas
  useEffect(() => {
    gl.toneMapping = THREE.ACESFilmicToneMapping;
    gl.outputColorSpace = THREE.SRGBColorSpace;
    gl.toneMappingExposure = simConfig.exposure;
  }, [gl, simConfig.exposure]);

  useEffect(() => {
    setDpr(activeDpr);
  }, [setDpr, activeDpr]);

  useEffect(() => {
    let mounted = true;
    const physics = new RobotPhysicsEngine(environmentId, simConfig, faults);
    physicsRef.current = physics;

    const worker = new Worker(
      new URL('../workers/sensorFusion.worker.ts', import.meta.url),
      { type: 'module' },
    );
    workerRef.current = worker;

    worker.onmessage = (ev: MessageEvent<WorkerOutboundMessage>) => {
      const msg = ev.data;
      if (msg.type !== 'snapshot_buffer') return;

      for (let idx = 0; idx < msg.count; idx++) {
        const snap = decodeSnapshotFromBuffer(
          msg.buffer,
          idx,
          msg.calibration,
          msg.workerMetrics,
        );
        latestNavRef.current = snap;
        const truth = truthBySeqRef.current.get(snap.sequence);
        if (!truth) continue;
        truthBySeqRef.current.delete(snap.sequence);

        if (truthBySeqRef.current.size > 350) {
          for (const k of truthBySeqRef.current.keys()) {
            if (k < snap.sequence - 200) truthBySeqRef.current.delete(k);
          }
        }

        const truthEuler = quatToEuler(truth.orientation);
        const stPos = pointingSysRef.current.getConfig().stationPosition;
        const rawRange = Math.hypot(
          snap.fusedTrack.position.x - stPos.x,
          snap.fusedTrack.position.y - stPos.y,
          snap.fusedTrack.position.z - stPos.z,
        );
        const curFaults = useSimulationStore.getState().faults;
        const commOut = commLinkRef.current.transmitAndReceive(
          snap.timestamp,
          snap.sequence,
          snap.fusedTrack.position,
          rawRange,
          pointingRef.current.pointingErrorDeg,
          curFaults.commLatencyMs,
          curFaults.commPacketLossProb,
        );

        const nextPointing = pointingSysRef.current.update(
          commOut.receivedPositionForPointing,
          truth.position,
          snap.latestPacket.dt,
          commOut.stats,
        );
        pointingRef.current = nextPointing;

        const nextMetrics = metricsRef.current.update(
          truth,
          truthEuler.yaw,
          snap.fusedTrack,
          snap.imuOnlyTrack,
          snap.wheelOnlyTrack,
          snap.ekf.positionUncertaintyNorm,
        );

        telemetryOverlayRef.current = {
          hasEstimate: true,
          estPos: snap.fusedTrack.position,
          estQuat: snap.fusedTrack.orientation,
          estVel: snap.fusedTrack.velocity,
          uncertaintyStd: snap.ekf.positionStd,
          packet: snap.latestPacket,
        };

        const chartSample: ChartSample = {
          t: Number(snap.timestamp.toFixed(3)),
          ax: snap.latestPacket.accelerometer.x,
          ay: snap.latestPacket.accelerometer.y,
          az: snap.latestPacket.accelerometer.z,
          gx: snap.latestPacket.gyroscope.x,
          gy: snap.latestPacket.gyroscope.y,
          gz: snap.latestPacket.gyroscope.z,
          mx: snap.latestPacket.magnetometer.x,
          my: snap.latestPacket.magnetometer.y,
          mz: snap.latestPacket.magnetometer.z,
          encL: snap.encoderLeftVelocity,
          encR: snap.encoderRightVelocity,
          rollDeg: snap.madgwick.euler.roll * RAD_TO_DEG,
          pitchDeg: snap.madgwick.euler.pitch * RAD_TO_DEG,
          yawDeg: snap.madgwick.euler.yaw * RAD_TO_DEG,
          distTrue: truth.distanceTravelled,
          distEst: snap.fusedTrack.travelledDistance,
          trueX: truth.position.x,
          trueZ: truth.position.z,
          estX: snap.fusedTrack.position.x,
          estZ: snap.fusedTrack.position.z,
          imuX: snap.imuOnlyTrack.position.x,
          imuZ: snap.imuOnlyTrack.position.z,
          encX: snap.wheelOnlyTrack.position.x,
          encZ: snap.wheelOnlyTrack.position.z,
          errImu: nextMetrics.imuOnlyError,
          errEnc: nextMetrics.encoderOnlyError,
          errFused: nextMetrics.instantaneousError,
          ekfUncertainty: snap.ekf.positionUncertaintyNorm,
          pointingErrorDeg: nextPointing.pointingErrorDeg,
        };
        simulationBuffers.charts.push(chartSample);

        simulationBuffers.logs.push({
          packet: snap.latestPacket,
          truthPos: truth.position,
          truthDist: truth.distanceTravelled,
          truthEulerDeg: {
            roll: truthEuler.roll * RAD_TO_DEG,
            pitch: truthEuler.pitch * RAD_TO_DEG,
            yaw: truthEuler.yaw * RAD_TO_DEG,
          },
          fusedPos: snap.fusedTrack.position,
          fusedVel: snap.fusedTrack.velocity,
          fusedEulerDeg: {
            roll: snap.madgwick.euler.roll * RAD_TO_DEG,
            pitch: snap.madgwick.euler.pitch * RAD_TO_DEG,
            yaw: snap.madgwick.euler.yaw * RAD_TO_DEG,
          },
          fusedDist: snap.fusedTrack.travelledDistance,
          imuOnlyPos: snap.imuOnlyTrack.position,
          wheelOnlyPos: snap.wheelOnlyTrack.position,
          fusedError: nextMetrics.instantaneousError,
          imuError: nextMetrics.imuOnlyError,
          encError: nextMetrics.encoderOnlyError,
          ekfUncertainty: snap.ekf.positionUncertaintyNorm,
          pointingErrorDeg: nextPointing.pointingErrorDeg,
        });

        // Distance-based OR >= 0.12s trajectory sampling
        const dx = truth.position.x - simulationBuffers.lastTrajPos.x;
        const dy = truth.position.y - simulationBuffers.lastTrajPos.y;
        const dz = truth.position.z - simulationBuffers.lastTrajPos.z;
        const movedDist = Math.hypot(dx, dy, dz);
        if (movedDist >= 0.06 || snap.timestamp - simulationBuffers.lastTrajTime >= 0.2) {
          simulationBuffers.lastTrajTime = snap.timestamp;
          simulationBuffers.lastTrajPos = { ...truth.position };
          appendBoundedPoint(simulationBuffers.trajectories.truth, {
            ...truth.position,
            t: snap.timestamp,
          });
          appendBoundedPoint(simulationBuffers.trajectories.fused, {
            ...snap.fusedTrack.position,
            t: snap.timestamp,
          });
          appendBoundedPoint(simulationBuffers.trajectories.imuOnly, {
            ...snap.imuOnlyTrack.position,
            t: snap.timestamp,
          });
          appendBoundedPoint(simulationBuffers.trajectories.wheelOnly, {
            ...snap.wheelOnlyTrack.position,
            t: snap.timestamp,
          });
          simulationBuffers.trajectoryVersion += 1;
        }
      }
    };

    physics.init().then(() => {
      if (!mounted) {
        physics.dispose();
        return;
      }
      physicsReadyRef.current = true;
      onPhysicsReady(true);
      const spawn = physics.getSpawnPosition();
      renderStateRef.current = physics.getRenderState();
      telemetryOverlayRef.current = {
        hasEstimate: false,
        estPos: spawn,
        estQuat: { w: 1, x: 0, y: 0, z: 0 },
        estVel: { x: 0, y: 0, z: 0 },
        uncertaintyStd: { x: 0.05, y: 0.05, z: 0.05 },
        packet: null,
      };

      const initMsg: WorkerInboundMessage = {
        type: 'init',
        simConfig,
        faults,
        madgwickConfig,
        ekfConfig,
        initialPos: spawn,
        initialQuat: { w: 1, x: 0, y: 0, z: 0 },
      };
      worker.postMessage(initMsg);
    });

    return () => {
      mounted = false;
      physicsReadyRef.current = false;
      worker.terminate();
      workerRef.current = null;
      physics.dispose();
      physicsRef.current = null;
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  useEffect(() => {
    clockRef.current.setTargetPhysicsHz(simConfig.physicsHz);
    physicsRef.current?.setConfigs(simConfig, faults);
    pointingSysRef.current.setConfig(pointingConfig);
    if (workerRef.current) {
      const cfgMsg: WorkerInboundMessage = {
        type: 'config',
        simConfig,
        faults,
        madgwickConfig,
        ekfConfig,
      };
      workerRef.current.postMessage(cfgMsg);
    }
  }, [simConfig, faults, madgwickConfig, ekfConfig, pointingConfig]);

  useEffect(() => {
    const physics = physicsRef.current;
    if (!physics || !physicsReadyRef.current) return;

    physics.setEnvironment(environmentId);
    physics.reset();
    clockRef.current.reset();
    pointingSysRef.current.reset();
    commLinkRef.current.reset(simConfig.seed + 77);
    metricsRef.current.reset();
    demoCtrlRef.current.reset();
    truthBySeqRef.current.clear();
    latestTruthRef.current = null;
    latestNavRef.current = null;
    defectSeqRef.current = 0;

    const spawn = physics.getSpawnPosition();
    renderStateRef.current = physics.getRenderState();
    telemetryOverlayRef.current = {
      hasEstimate: false,
      estPos: spawn,
      estQuat: { w: 1, x: 0, y: 0, z: 0 },
      estVel: { x: 0, y: 0, z: 0 },
      uncertaintyStd: { x: 0.05, y: 0.05, z: 0.05 },
      packet: null,
    };

    const resetMsg: WorkerInboundMessage = {
      type: 'reset',
      initialPos: spawn,
      initialQuat: { w: 1, x: 0, y: 0, z: 0 },
      seed: simConfig.seed,
    };
    workerRef.current?.postMessage(resetMsg);
  }, [environmentId, resetCounter, simConfig.seed]);

  useEffect(() => {
    if (status !== 'running') {
      clockRef.current.pause();
    }
  }, [status]);

  useEffect(() => {
    if (!pendingCalibration || pendingCalibration.id === lastCalIdRef.current) return;
    lastCalIdRef.current = pendingCalibration.id;
    const msg: WorkerInboundMessage = {
      type: 'calibrate',
      mode: pendingCalibration.mode,
      durationSec: pendingCalibration.durationSec,
    };
    workerRef.current?.postMessage(msg);
  }, [pendingCalibration]);

  useEffect(() => {
    const store = useSimulationStore.getState();
    if (controlMode === 'demo') {
      demoCtrlRef.current.start(clockRef.current.getSimTime(), {
        onSelectEnvironment: (env) => {
          if (useSimulationStore.getState().environmentId !== env) {
            store.setEnvironmentId(env);
          }
        },
        onStartCalibration: (dur) => store.requestCalibration('stationary', dur),
        onSetFaults: (patch) => store.updateFaults(patch),
        onMarkDefect: (cat) => store.requestMarkDefect(cat),
      });
      if (store.status !== 'running') {
        store.setStatus('running');
      }
    } else {
      demoCtrlRef.current.stop();
    }
  }, [controlMode, resetCounter]);

  useEffect(() => {
    if (pendingDefectCounter === lastDefectCounterRef.current) return;
    lastDefectCounterRef.current = pendingDefectCounter;
    const truth = latestTruthRef.current;
    const nav = latestNavRef.current;
    if (!truth || !nav) return;

    defectSeqRef.current += 1;
    const category = useSimulationStore.getState().selectedDefectCategory;
    const obs = buildDefectObservation(
      defectSeqRef.current,
      category,
      nav.fusedTrack,
      nav.ekf.positionUncertaintyNorm,
      truth,
    );
    useSimulationStore.getState().addDefectObservation(obs);
  }, [pendingDefectCounter]);

  useEffect(() => {
    const mid = envDef.spine[Math.floor(envDef.spine.length * 0.45)].floorCenter;
    if (cameraPreset === 'orbit' || cameraPreset === 'reset' || cameraPreset === 'isometric') {
      camera.position.set(-5.2, 4.4, -3.2);
      if (orbitRef.current) {
        orbitRef.current.target.set(mid.x, mid.y + 0.4, mid.z);
        orbitRef.current.update();
      }
    } else if (cameraPreset === 'top') {
      camera.position.set(mid.x, 20.5, mid.z + 0.02);
      if (orbitRef.current) {
        orbitRef.current.target.set(mid.x, mid.y, mid.z);
        orbitRef.current.update();
      }
    } else if (cameraPreset === 'base_station') {
      const st = pointingConfig.stationPosition;
      camera.position.set(st.x - 1.1, st.y + 0.85, st.z - 1.3);
      if (orbitRef.current) {
        orbitRef.current.target.set(0.2, 0.4, 6.0);
        orbitRef.current.update();
      }
    }
  }, [cameraPreset, cameraResetCounter, camera, envDef, pointingConfig.stationPosition]);

  useFrame((_, rawDelta) => {
    const nowMs = performance.now();
    const store = useSimulationStore.getState();

    const minFrameMs =
      store.simConfig.renderFpsLimit < 58 ? 1000 / Math.max(15, store.simConfig.renderFpsLimit) : 0;
    if (minFrameMs > 0 && nowMs - lastRenderLimitTimeRef.current < minFrameMs * 0.85) {
      return;
    }
    lastRenderLimitTimeRef.current = nowMs;

    const physics = physicsRef.current;
    const worker = workerRef.current;

    if (store.status === 'running' && physics && physicsReadyRef.current && worker) {
      const batch: ReturnType<RobotPhysicsEngine['step']>[] = [];
      const alpha = clockRef.current.tick(nowMs, 5, (simTime, dt, seq) => {
        let cmd = useSimulationStore.getState().driveCommand;

        if (useSimulationStore.getState().controlMode === 'demo' && demoCtrlRef.current.isActive()) {
          const curState = physics.getRenderState();
          const demoRes = demoCtrlRef.current.update(
            simTime,
            curState.position,
            curState.orientation,
            physics.getEnvironment(),
            {
              onSelectEnvironment: (env) => {
                if (useSimulationStore.getState().environmentId !== env) {
                  useSimulationStore.getState().setEnvironmentId(env);
                }
              },
              onStartCalibration: (dur) =>
                useSimulationStore.getState().requestCalibration('stationary', dur),
              onSetFaults: (patch) => useSimulationStore.getState().updateFaults(patch),
              onMarkDefect: (cat: DefectCategory) =>
                useSimulationStore.getState().requestMarkDefect(cat),
            },
          );
          cmd = demoRes.command;
          latestDemoInfoRef.current = demoRes.info;
        }

        const sample = physics.step(simTime, dt, seq, cmd);
        latestTruthRef.current = sample;
        truthBySeqRef.current.set(sample.sequence, sample);
        batch.push(sample);
      });

      interpAlphaRef.current = alpha;
      renderStateRef.current = physics.getRenderState();

      if (batch.length > 0) {
        const buffer = encodePhysicsBatch(batch);
        const msg: WorkerInboundMessage = {
          type: 'physics_buffer',
          buffer,
          count: batch.length,
          enqueuedAtMs: nowMs,
        };
        worker.postMessage(msg, [buffer.buffer]);
      }

      const clockMetrics = clockRef.current.getMetrics();

      // Adaptive Mode hysteresis: smoothly degrades or restores DPR/Tier without touching 100 Hz physics
      if (store.simConfig.renderQuality === 'adaptive' && clockMetrics.simTime > 2.5) {
        const fps = clockMetrics.achievedRenderFps;
        if (fps > 0 && fps < 36) {
          lowFpsSecondsRef.current += rawDelta;
          highFpsSecondsRef.current = 0;
          if (lowFpsSecondsRef.current >= 3.5) {
            lowFpsSecondsRef.current = 0;
            if (store.effectiveTier === 'high') {
              store.setAdaptiveGraphicsRuntime('balanced', 1.0);
            } else if (store.effectiveTier === 'balanced') {
              store.setAdaptiveGraphicsRuntime('performance', 0.85);
            } else if (store.activeDpr > 0.78) {
              store.setAdaptiveGraphicsRuntime('performance', 0.75);
            }
          }
        } else if (fps >= 54) {
          highFpsSecondsRef.current += rawDelta;
          lowFpsSecondsRef.current = 0;
          if (highFpsSecondsRef.current >= 5.5) {
            highFpsSecondsRef.current = 0;
            if (store.activeDpr < 0.82) {
              store.setAdaptiveGraphicsRuntime('performance', 0.85);
            } else if (store.effectiveTier === 'performance') {
              store.setAdaptiveGraphicsRuntime('balanced', 1.0);
            }
          }
        } else {
          lowFpsSecondsRef.current = Math.max(0, lowFpsSecondsRef.current - rawDelta * 0.5);
          highFpsSecondsRef.current = Math.max(0, highFpsSecondsRef.current - rawDelta * 0.5);
        }
      }

      // 1. Dashboard numeric telemetry channel (10-20 Hz, default 15 Hz)
      const dashIntervalMs = 1000 / Math.max(5, store.simConfig.dashboardHz);
      if (
        nowMs - lastDashboardCommitMsRef.current >= dashIntervalMs &&
        latestTruthRef.current &&
        latestNavRef.current
      ) {
        lastDashboardCommitMsRef.current = nowMs;
        dashCommitsWindowRef.current.push(nowMs);
        const truth = latestTruthRef.current;
        const nav = latestNavRef.current;
        store.commitDashboardSnapshot({
          clock: clockMetrics,
          truth,
          truthEuler: quatToEuler(truth.orientation),
          nav,
          pointing: pointingRef.current,
          metrics: metricsRef.current.getLatest(),
          demoInfo: latestDemoInfoRef.current,
        });
      }

      // 2. Chart update channel (5-10 Hz, default 8 Hz) — SUSPENDED in Presentation Mode
      const chartIntervalMs = 1000 / Math.max(2, store.simConfig.chartHz);
      if (
        !store.presentationMode &&
        nowMs - lastChartCommitMsRef.current >= chartIntervalMs &&
        latestTruthRef.current
      ) {
        lastChartCommitMsRef.current = nowMs;
        chartCommitsWindowRef.current.push(nowMs);
        const minTime = Math.max(0, latestTruthRef.current.timestamp - store.simConfig.historyWindowSec);
        const chartSlice = simulationBuffers.charts.getDecimatedSlice(
          (c) => c.t >= minTime,
          220,
        );
        store.commitChartSlice(chartSlice);
      }
    } else {
      clockRef.current.recordRenderOnly(nowMs);
    }

    // 3. Engineering Performance Monitor channel (1 Hz)
    if (nowMs - lastPerfCommitMsRef.current >= 1000) {
      lastPerfCommitMsRef.current = nowMs;
      const cutoff = nowMs - 1000;
      while (dashCommitsWindowRef.current.length > 0 && dashCommitsWindowRef.current[0] < cutoff) {
        dashCommitsWindowRef.current.shift();
      }
      while (chartCommitsWindowRef.current.length > 0 && chartCommitsWindowRef.current[0] < cutoff) {
        chartCommitsWindowRef.current.shift();
      }
      const perfMem = (
        performance as unknown as {
          memory?: { usedJSHeapSize: number; jsHeapSizeLimit: number };
        }
      ).memory;

      store.commitPerfStats(clockRef.current.getMetrics(), {
        drawCalls: gl.info.render.calls,
        triangles: gl.info.render.triangles,
        geometries: gl.info.memory.geometries,
        textures: gl.info.memory.textures,
        effectiveTier: store.effectiveTier,
        activeDpr: store.activeDpr,
        dashboardHz: dashCommitsWindowRef.current.length,
        chartHz: chartCommitsWindowRef.current.length,
        jsHeapUsedMb: perfMem ? perfMem.usedJSHeapSize / (1024 * 1024) : null,
        jsHeapLimitMb: perfMem ? perfMem.jsHeapSizeLimit / (1024 * 1024) : null,
      });
    }

    // Smooth dynamic tracking cameras using preallocated scratch vector
    const rs = renderStateRef.current;
    const preset = store.cameraPreset;
    if (preset === 'follow' || preset === 'inspection' || preset === 'side_cutaway') {
      const fwd = quatRotateVec(rs.orientation, { x: 0, y: 0, z: 1 });
      const up = quatRotateVec(rs.orientation, { x: 0, y: 1, z: 0 });
      const left = quatRotateVec(rs.orientation, { x: 1, y: 0, z: 0 });
      const p = rs.position;

      if (preset === 'follow') {
        tmpDesiredCam.set(
          p.x - fwd.x * 1.9 + up.x * 1.15,
          p.y - fwd.y * 1.9 + up.y * 1.15 + 0.15,
          p.z - fwd.z * 1.9 + up.z * 1.15,
        );
        camera.position.lerp(tmpDesiredCam, 0.12);
        if (orbitRef.current) {
          orbitRef.current.target.set(p.x + fwd.x * 1.1, p.y + 0.1, p.z + fwd.z * 1.1);
          orbitRef.current.update();
        }
      } else if (preset === 'side_cutaway') {
        tmpDesiredCam.set(
          p.x - left.x * 2.8 + up.x * 0.85,
          p.y - left.y * 2.8 + up.y * 0.85,
          p.z - left.z * 2.8 + up.z * 0.85,
        );
        camera.position.lerp(tmpDesiredCam, 0.12);
        if (orbitRef.current) {
          orbitRef.current.target.set(p.x + fwd.x * 0.4, p.y + 0.15, p.z + fwd.z * 0.4);
          orbitRef.current.update();
        }
      } else if (preset === 'inspection') {
        camera.position.set(
          p.x + fwd.x * 0.25 + up.x * 0.04,
          p.y + fwd.y * 0.25 + up.y * 0.04,
          p.z + fwd.z * 0.25 + up.z * 0.04,
        );
        if (orbitRef.current) {
          orbitRef.current.target.set(
            p.x + fwd.x * 3.2,
            p.y + fwd.y * 3.2,
            p.z + fwd.z * 3.2,
          );
          orbitRef.current.update();
        }
      }
    }
  });

  const isInspection = pipelineVizMode === 'inspection';
  const ambientIntensity = isInspection ? 0.16 : 0.48;
  const dirIntensity = isInspection ? 0.35 : 1.25;
  const shadowSize = effectiveTier === 'high' ? 2048 : 1024;
  const allowShadows = effectiveTier !== 'performance';

  return (
    <>
      <color attach="background" args={['#080D14']} />
      <fog attach="fog" args={['#080D14', 24, 65]} />

      <ambientLight intensity={ambientIntensity} />
      <directionalLight
        position={[8, 16, 6]}
        intensity={dirIntensity}
        color="#f8fafc"
        castShadow={allowShadows}
        shadow-mapSize-width={shadowSize}
        shadow-mapSize-height={shadowSize}
        shadow-camera-near={1}
        shadow-camera-far={45}
        shadow-camera-left={-14}
        shadow-camera-right={14}
        shadow-camera-top={14}
        shadow-camera-bottom={-14}
        shadow-bias={-0.0005}
      />
      <hemisphereLight args={['#7dd3fc', '#1e293b', isInspection ? 0.08 : 0.32]} />

      {effectiveTier === 'high' && (
        <Environment resolution={128} frames={1}>
          <Lightformer form="rect" intensity={2.2} position={[0, 8, 5]} rotation={[Math.PI / 2, 0, 0]} scale={[22, 6, 1]} color="#e2e8f0" />
          <Lightformer form="rect" intensity={1.2} position={[-8, 4, 2]} rotation={[0, Math.PI / 2, 0]} scale={[14, 3, 1]} color="#bae6fd" />
          <Lightformer form="rect" intensity={0.8} position={[8, 3, -2]} rotation={[0, -Math.PI / 2, 0]} scale={[12, 3, 1]} color="#fde68a" />
        </Environment>
      )}

      <Grid
        position={[0, -0.025, 10]}
        args={[44, 44]}
        cellSize={1}
        cellThickness={0.5}
        cellColor="#1e293b"
        sectionSize={5}
        sectionThickness={1.1}
        sectionColor="#2b3d54"
        fadeDistance={36}
      />

      <Pipeline env={envDef} effectiveTier={effectiveTier} vizMode={pipelineVizMode} />
      <InspectionRobot
        dimensions={simConfig.robot}
        renderStateRef={renderStateRef}
        interpAlphaRef={interpAlphaRef}
        effectiveTier={effectiveTier}
        vizMode={pipelineVizMode}
      />
      <EngineeringOverlays3D
        overlays={overlays}
        renderStateRef={renderStateRef}
        interpAlphaRef={interpAlphaRef}
        telemetryOverlayRef={telemetryOverlayRef}
      />
      <BaseStation
        stationPosition={pointingConfig.stationPosition}
        pointingRef={pointingRef}
        showWirelessBearing={overlays.wirelessBearing}
        showTrueBearing={overlays.trueBearing}
        effectiveTier={effectiveTier}
      />
      <DefectMarkers
        defects={defects}
        visible={overlays.defectMarkers}
        selectedDefectId={selectedDefectId}
        onSelectDefect={(id) => setSelectedDefectId(id)}
      />
      <TrajectoryLines overlays={overlays} />

      <OrbitControls
        ref={orbitRef}
        enableDamping
        dampingFactor={0.08}
        maxDistance={42}
        minDistance={0.25}
      />

      <GizmoHelper alignment="bottom-right" margin={[62, 62]}>
        <GizmoViewport axisColors={['#ef4444', '#22c55e', '#38bdf8']} labelColor="#f8fafc" />
      </GizmoHelper>

      <SelectiveLedBloom enabled={effectiveTier === 'high' && simConfig.bloomEnabled} />
    </>
  );
});

const ViewportPoseHud = React.memo(function ViewportPoseHud() {
  const latestTruth = useSimulationStore((s) => s.latestTruth);
  const latestNav = useSimulationStore((s) => s.latestNav);
  const clock = useSimulationStore((s) => s.clock);

  const estPos = latestNav?.fusedTrack.position;
  const truthPos = latestTruth?.position;

  return (
    <div className="pointer-events-none absolute bottom-2.5 left-2.5 z-10 flex flex-col gap-1.5">
      <div className="rounded border border-[#243244] bg-[#0D141E]/90 px-2.5 py-1.5 font-mono text-[10px] tabular-nums">
        <div className="flex items-center gap-3">
          <span className="text-[#94A3B8]">
            EST{' '}
            <span className="text-[#14B8A6]">
              {estPos
                ? `${estPos.x.toFixed(2)}, ${estPos.y.toFixed(2)}, ${estPos.z.toFixed(2)}`
                : '0.00, 0.10, 0.35'}
            </span>
          </span>
          <span className="text-[#94A3B8]">
            TRUE{' '}
            <span className="text-[#F1F5F9]">
              {truthPos
                ? `${truthPos.x.toFixed(2)}, ${truthPos.y.toFixed(2)}, ${truthPos.z.toFixed(2)}`
                : '0.00, 0.10, 0.35'}
            </span>
          </span>
        </div>
        <div className="mt-0.5 flex items-center gap-3 text-[#94A3B8]">
          <span>
            R/P/Y:{' '}
            <span className="text-[#F1F5F9]">
              {latestNav
                ? `${(latestNav.madgwick.euler.roll * RAD_TO_DEG).toFixed(1)}° / ${(latestNav.madgwick.euler.pitch * RAD_TO_DEG).toFixed(1)}° / ${(latestNav.madgwick.euler.yaw * RAD_TO_DEG).toFixed(1)}°`
                : '0.0° / 0.0° / 0.0°'}
            </span>
          </span>
          <span>
            {clock.achievedRenderFps} FPS · {clock.achievedPhysicsHz} Hz
          </span>
        </div>
      </div>

      <div className="flex items-center gap-2.5 rounded border border-[#243244] bg-[#0D141E]/90 px-2.5 py-1 text-[10px] text-[#94A3B8]">
        <span className="flex items-center gap-1">
          <span className="h-2 w-2 rounded-full bg-[#f8fafc]" /> Truth
        </span>
        <span className="flex items-center gap-1">
          <span className="h-2 w-2 rounded-full bg-[#14B8A6]" /> Madgwick+EKF
        </span>
        <span className="flex items-center gap-1">
          <span className="h-2 w-2 rounded-full bg-[#F59E0B]" /> IMU-Only
        </span>
        <span className="flex items-center gap-1">
          <span className="h-2 w-2 rounded-full bg-[#a855f7]" /> Encoders
        </span>
      </div>
    </div>
  );
});

export function Viewport3D() {
  const containerRef = useRef<HTMLDivElement>(null);
  const [physicsReady, setPhysicsReady] = useState(false);
  const [isFullscreen, setIsFullscreen] = useState(false);

  const effectiveTier = useSimulationStore((s) => s.effectiveTier);
  const activeDpr = useSimulationStore((s) => s.activeDpr);
  const exposure = useSimulationStore((s) => s.simConfig.exposure);
  const pipelineVizMode = useSimulationStore((s) => s.pipelineVizMode);
  const setPipelineVizMode = useSimulationStore((s) => s.setPipelineVizMode);
  const cameraPreset = useSimulationStore((s) => s.cameraPreset);
  const setCameraPreset = useSimulationStore((s) => s.setCameraPreset);
  const triggerCameraReset = useSimulationStore((s) => s.triggerCameraReset);

  useEffect(() => {
    const onFsChange = () => {
      setIsFullscreen(Boolean(document.fullscreenElement));
    };
    document.addEventListener('fullscreenchange', onFsChange);
    return () => document.removeEventListener('fullscreenchange', onFsChange);
  }, []);

  const toggleFullscreen = () => {
    if (!containerRef.current) return;
    if (!document.fullscreenElement) {
      containerRef.current.requestFullscreen?.().catch(() => {});
    } else {
      document.exitFullscreen?.().catch(() => {});
    }
  };

  const cameras: Array<{ id: CameraPreset; label: string }> = [
    { id: 'orbit', label: 'Orbit' },
    { id: 'follow', label: 'Follow' },
    { id: 'inspection', label: 'FPV Cam' },
    { id: 'top', label: 'Top' },
    { id: 'side_cutaway', label: 'Side' },
    { id: 'isometric', label: 'Iso' },
    { id: 'base_station', label: 'Station' },
  ];

  const vizModes: Array<{ id: PipelineVizMode; label: string }> = [
    { id: 'inspection', label: 'Inspection' },
    { id: 'cutaway', label: 'Cutaway' },
    { id: 'digital_twin', label: 'Digital Twin' },
  ];

  return (
    <div
      ref={containerRef}
      className="relative h-full w-full overflow-hidden rounded border border-[#243244] bg-[#080D14]"
    >
      {!physicsReady && (
        <div className="absolute inset-0 z-20 flex items-center justify-center bg-[#080D14]/90 text-xs font-mono text-[#38BDF8]">
          Initializing Rapier 3D Physics &amp; Sensor Fusion Worker...
        </div>
      )}

      <div className="absolute left-2.5 top-2.5 z-10 flex flex-wrap items-center gap-1 rounded border border-[#243244] bg-[#0D141E]/95 p-1 text-[11px]">
        {cameras.map((c) => (
          <button
            key={c.id}
            onClick={() => setCameraPreset(c.id)}
            className={`rounded px-2 py-1 font-medium transition ${
              cameraPreset === c.id
                ? 'border border-[#38BDF8]/60 bg-[#38BDF8]/15 text-[#38BDF8]'
                : 'text-[#94A3B8] hover:bg-[#111C29] hover:text-[#F1F5F9]'
            }`}
          >
            {c.label}
          </button>
        ))}
        <button
          onClick={triggerCameraReset}
          className="rounded px-2 py-1 font-medium text-[#94A3B8] hover:bg-[#111C29] hover:text-[#F1F5F9]"
        >
          Reset
        </button>
      </div>

      <div className="absolute right-2.5 top-2.5 z-10 flex items-center gap-1.5">
        <div className="flex items-center gap-0.5 rounded border border-[#243244] bg-[#0D141E]/95 p-1 text-[11px]">
          {vizModes.map((m) => (
            <button
              key={m.id}
              onClick={() => setPipelineVizMode(m.id)}
              className={`rounded px-2 py-1 font-medium transition ${
                pipelineVizMode === m.id
                  ? 'border border-[#14B8A6]/60 bg-[#14B8A6]/15 text-[#14B8A6]'
                  : 'text-[#94A3B8] hover:bg-[#111C29] hover:text-[#F1F5F9]'
              }`}
            >
              {m.label}
            </button>
          ))}
        </div>

        <button
          onClick={toggleFullscreen}
          title="Toggle Viewport Fullscreen"
          className="rounded border border-[#243244] bg-[#0D141E]/95 p-1.5 text-[#94A3B8] hover:border-[#38BDF8]/50 hover:text-[#F1F5F9]"
        >
          {isFullscreen ? <Minimize2 className="h-3.5 w-3.5" /> : <Expand className="h-3.5 w-3.5" />}
        </button>
      </div>

      <ViewportPoseHud />

      <Canvas
        shadows={effectiveTier === 'performance' ? false : 'soft'}
        dpr={activeDpr}
        camera={{ position: [-5.2, 4.4, -3.2], fov: 46, near: 0.04, far: 140 }}
        gl={{
          antialias: effectiveTier !== 'performance',
          toneMapping: THREE.ACESFilmicToneMapping,
          toneMappingExposure: exposure,
          outputColorSpace: THREE.SRGBColorSpace,
          powerPreference: 'high-performance',
        }}
      >
        <SimulationSceneKernel onPhysicsReady={setPhysicsReady} />
      </Canvas>
    </div>
  );
}
