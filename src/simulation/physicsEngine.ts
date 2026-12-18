import RAPIER from '@dimforge/rapier3d-compat';
import type {
  DriveCommand,
  EnvironmentId,
  FaultConfig,
  PhysicsSample,
  Quat,
  SimulationConfig,
  Vec3,
} from '../types';
import { clamp, quatNormalize, quatRotateVec } from '../algorithms/quaternion';
import {
  buildPipelineEnvironment,
  evaluateSpineAtS,
  type PipelineEnvironmentDef,
} from './environments';

const ENV_COLLISION_GROUPS = ((0x0001 << 16) | 0xffff) >>> 0;
const ROBOT_COLLISION_GROUPS = ((0x0002 << 16) | 0x0001) >>> 0;

let rapierInitialized = false;

export async function ensureRapierInitialized(): Promise<void> {
  if (!rapierInitialized) {
    await RAPIER.init();
    rapierInitialized = true;
  }
}

export interface PhysicsRenderState {
  position: Vec3;
  orientation: Quat;
  wheelLeftRad: number;
  wheelRightRad: number;
  prevPosition: Vec3;
  prevOrientation: Quat;
}

/**
 * Real-time 3D Rapier physics simulation for the 4-wheeled inspection crawler
 * inside configurable pipeline environments.
 */
export class RobotPhysicsEngine {
  private world: RAPIER.World | null = null;
  private chassisBody: RAPIER.RigidBody | null = null;
  private envColliders: RAPIER.Collider[] = [];
  private robotColliders: RAPIER.Collider[] = [];
  private wheelCastBall: RAPIER.Ball | null = null;

  private envDef: PipelineEnvironmentDef;
  private simConfig: SimulationConfig;
  private faults: FaultConfig;

  private vMotorL = 0;
  private vMotorR = 0;
  private wheelLeftRad = 0;
  private wheelRightRad = 0;
  private wheelLeftOmega = 0;
  private wheelRightOmega = 0;

  private distanceTravelled = 0;
  private prevPos: Vec3 = { x: 0, y: 0.095, z: 0 };
  private prevOrientation: Quat = { w: 1, x: 0, y: 0, z: 0 };
  private actualSlipRatio = 0;
  private lastGroundContacts = 4;
  private lastColliding = false;

  constructor(
    envId: EnvironmentId,
    simConfig: SimulationConfig,
    faults: FaultConfig,
  ) {
    this.simConfig = simConfig;
    this.faults = faults;
    this.envDef = buildPipelineEnvironment(
      envId,
      simConfig.pipelineLength,
      simConfig.pipelineDiameter,
    );
  }

  public async init(): Promise<void> {
    await ensureRapierInitialized();
    this.rebuildWorld();
  }

  public getEnvironment(): PipelineEnvironmentDef {
    return this.envDef;
  }

  public setConfigs(simConfig: SimulationConfig, faults: FaultConfig): void {
    const pipeChanged =
      simConfig.pipelineLength !== this.simConfig.pipelineLength ||
      simConfig.pipelineDiameter !== this.simConfig.pipelineDiameter ||
      simConfig.robot.mass !== this.simConfig.robot.mass ||
      simConfig.robot.length !== this.simConfig.robot.length ||
      simConfig.robot.width !== this.simConfig.robot.width;
    this.simConfig = simConfig;
    this.faults = faults;
    if (pipeChanged && this.world) {
      this.envDef = buildPipelineEnvironment(
        this.envDef.id,
        simConfig.pipelineLength,
        simConfig.pipelineDiameter,
      );
      this.rebuildWorld();
    }
  }

  public setEnvironment(envId: EnvironmentId): void {
    this.envDef = buildPipelineEnvironment(
      envId,
      this.simConfig.pipelineLength,
      this.simConfig.pipelineDiameter,
    );
    if (this.world) {
      this.rebuildWorld();
    }
  }

  public reset(): void {
    if (this.world) {
      this.rebuildWorld();
    }
  }

  public dispose(): void {
    if (this.world) {
      this.world.free();
      this.world = null;
      this.chassisBody = null;
      this.envColliders = [];
      this.robotColliders = [];
      this.wheelCastBall = null;
    }
  }

  private rebuildWorld(): void {
    if (this.world) {
      this.world.free();
    }

    const world = new RAPIER.World({ x: 0, y: -9.80665, z: 0 });
    world.timestep = 1 / this.simConfig.physicsHz;
    world.numSolverIterations = 4;
    this.world = world;
    this.envColliders = [];
    this.robotColliders = [];

    this.buildPipelineColliders(world);
    this.buildRobotBody(world);
    world.updateSceneQueries();

    this.vMotorL = 0;
    this.vMotorR = 0;
    this.wheelLeftRad = 0;
    this.wheelRightRad = 0;
    this.wheelLeftOmega = 0;
    this.wheelRightOmega = 0;
    this.distanceTravelled = 0;
    this.actualSlipRatio = 0;
    this.lastGroundContacts = 4;
    this.lastColliding = false;

    const startPos = this.getSpawnPosition();
    this.prevPos = { ...startPos };
    this.prevOrientation = { w: 1, x: 0, y: 0, z: 0 };
  }

  public getSpawnPosition(): Vec3 {
    const startSpine = this.envDef.spine[0];
    const startHeight = this.simConfig.robot.wheelRadius + 0.03;
    return {
      x: startSpine.floorCenter.x,
      y: startSpine.floorCenter.y + startHeight,
      z: startSpine.floorCenter.z + 0.35,
    };
  }

  private buildPipelineColliders(world: RAPIER.World): void {
    const env = this.envDef;
    const radius = env.diameter * 0.5;
    const sides = 8; // Octagonal pipe cradle with flat bottom stave
    const staveWidth = 2 * radius * Math.tan(Math.PI / sides);
    const staveThickness = 0.05;

    const groundBody = world.createRigidBody(RAPIER.RigidBodyDesc.fixed());

    for (let i = 0; i < env.spine.length - 1; i++) {
      const a = env.spine[i];
      const b = env.spine[i + 1];
      const segVec: Vec3 = {
        x: b.pipeCenter.x - a.pipeCenter.x,
        y: b.pipeCenter.y - a.pipeCenter.y,
        z: b.pipeCenter.z - a.pipeCenter.z,
      };
      const segLen = Math.hypot(segVec.x, segVec.y, segVec.z);
      if (segLen < 1e-4) continue;

      const midCenter: Vec3 = {
        x: 0.5 * (a.pipeCenter.x + b.pipeCenter.x),
        y: 0.5 * (a.pipeCenter.y + b.pipeCenter.y),
        z: 0.5 * (a.pipeCenter.z + b.pipeCenter.z),
      };

      // Midpoint basis
      const midSpine = evaluateSpineAtS(env.spine, 0.5 * (a.s + b.s));

      for (let k = 0; k < sides; k++) {
        // k = 0 is bottom flat floor stave (-up direction)
        const angle = (k * 2 * Math.PI) / sides;
        const radialOutX = -Math.sin(angle); // along left
        const radialOutY = -Math.cos(angle); // along up (k=0 -> -1 = down)

        const offsetDist = radius + staveThickness * 0.5;
        const stavePos: Vec3 = {
          x:
            midCenter.x +
            (midSpine.left.x * radialOutX + midSpine.up.x * radialOutY) * offsetDist,
          y:
            midCenter.y +
            (midSpine.left.y * radialOutX + midSpine.up.y * radialOutY) * offsetDist,
          z:
            midCenter.z +
            (midSpine.left.z * radialOutX + midSpine.up.z * radialOutY) * offsetDist,
        };

        // Orientation around local forward tangent by angle
        const qBase = midSpine.orientation;
        const halfA = 0.5 * -angle;
        const qRoll = { w: Math.cos(halfA), x: 0, y: 0, z: Math.sin(halfA) };
        const qStave = {
          w: qBase.w * qRoll.w - qBase.x * qRoll.x - qBase.y * qRoll.y - qBase.z * qRoll.z,
          x: qBase.w * qRoll.x + qBase.x * qRoll.w + qBase.y * qRoll.z - qBase.z * qRoll.y,
          y: qBase.w * qRoll.y - qBase.x * qRoll.z + qBase.y * qRoll.w + qBase.z * qRoll.x,
          z: qBase.w * qRoll.z + qBase.x * qRoll.y - qBase.y * qRoll.x + qBase.z * qRoll.w,
        };

        const desc = RAPIER.ColliderDesc.cuboid(
          staveWidth * 0.52,
          staveThickness * 0.5,
          segLen * 0.54,
        )
          .setTranslation(stavePos.x, stavePos.y, stavePos.z)
          .setRotation(qStave)
          .setCollisionGroups(ENV_COLLISION_GROUPS)
          .setFriction(env.surfaceFriction)
          .setRestitution(0.05);

        this.envColliders.push(world.createCollider(desc, groundBody));
      }
    }

    // End-cap backstop behind entrance (z = -0.25) and exit bumper (s = L + 0.05)
    const entry = env.spine[0];
    const backWallDesc = RAPIER.ColliderDesc.cuboid(radius, radius, 0.08)
      .setTranslation(
        entry.pipeCenter.x - entry.tangent.x * 0.25,
        entry.pipeCenter.y - entry.tangent.y * 0.25,
        entry.pipeCenter.z - entry.tangent.z * 0.25,
      )
      .setRotation(entry.orientation);
    this.envColliders.push(world.createCollider(backWallDesc, groundBody));

    const exit = env.spine[env.spine.length - 1];
    const endWallDesc = RAPIER.ColliderDesc.cuboid(radius, radius, 0.08)
      .setTranslation(
        exit.pipeCenter.x + exit.tangent.x * 0.15,
        exit.pipeCenter.y + exit.tangent.y * 0.15,
        exit.pipeCenter.z + exit.tangent.z * 0.15,
      )
      .setRotation(exit.orientation);
    this.envColliders.push(world.createCollider(endWallDesc, groundBody));

    // Pipe floor obstacles and weld ridges
    for (const obs of env.obstacles) {
      const sp = evaluateSpineAtS(env.spine, obs.s);
      const pos: Vec3 = {
        x:
          sp.floorCenter.x +
          sp.left.x * obs.lateralOffset +
          sp.up.x * (obs.size.y * 0.5),
        y:
          sp.floorCenter.y +
          sp.left.y * obs.lateralOffset +
          sp.up.y * (obs.size.y * 0.5),
        z:
          sp.floorCenter.z +
          sp.left.z * obs.lateralOffset +
          sp.up.z * (obs.size.y * 0.5),
      };
      const obsDesc =
        obs.shape === 'cylinder'
          ? RAPIER.ColliderDesc.cylinder(obs.size.y * 0.5, obs.size.x * 0.5)
          : RAPIER.ColliderDesc.cuboid(obs.size.x * 0.5, obs.size.y * 0.5, obs.size.z * 0.5);
      obsDesc
        .setTranslation(pos.x, pos.y, pos.z)
        .setRotation(sp.orientation)
        .setCollisionGroups(ENV_COLLISION_GROUPS)
        .setFriction(env.surfaceFriction * 0.9)
        .setRestitution(0.05);
      this.envColliders.push(world.createCollider(obsDesc, groundBody));
    }
  }

  private buildRobotBody(world: RAPIER.World): void {
    const { robot } = this.simConfig;
    const spawn = this.getSpawnPosition();

    const bodyDesc = RAPIER.RigidBodyDesc.dynamic()
      .setTranslation(spawn.x, spawn.y, spawn.z)
      .setRotation({ w: 1, x: 0, y: 0, z: 0 })
      .setCanSleep(false)
      .setLinearDamping(0.25)
      .setAngularDamping(1.2)
      .setAdditionalMassProperties(
        robot.mass,
        { x: 0, y: -0.01, z: 0 },
        {
          x: (robot.mass * (robot.height ** 2 + robot.length ** 2)) / 12,
          y: (robot.mass * (robot.width ** 2 + robot.length ** 2)) / 12,
          z: (robot.mass * (robot.width ** 2 + robot.height ** 2)) / 12,
        },
        { w: 1, x: 0, y: 0, z: 0 },
      );

    const chassis = world.createRigidBody(bodyDesc);
    this.chassisBody = chassis;

    // Main chassis body collider (sits above 4cm ground clearance)
    const chassisHalfH = 0.05;
    const chassisCol = RAPIER.ColliderDesc.cuboid(
      robot.width * 0.48,
      chassisHalfH,
      robot.length * 0.48,
    )
      .setTranslation(0, 0.005, 0)
      .setCollisionGroups(ROBOT_COLLISION_GROUPS)
      .setDensity(0)
      .setFriction(0.3)
      .setRestitution(0.05);

    // Upper sensor mast / roll-cage guard collider
    const mastCol = RAPIER.ColliderDesc.cuboid(
      robot.width * 0.34,
      0.032,
      robot.length * 0.30,
    )
      .setTranslation(0, 0.085, -0.02)
      .setCollisionGroups(ROBOT_COLLISION_GROUPS)
      .setDensity(0)
      .setFriction(0.2);

    this.robotColliders.push(world.createCollider(chassisCol, chassis));
    this.robotColliders.push(world.createCollider(mastCol, chassis));

    this.wheelCastBall = new RAPIER.Ball(robot.wheelRadius * 0.9);
  }

  /**
   * Advances Rapier simulation by one fixed step dt (e.g. 0.01s)
   * and returns exact ground-truth PhysicsSample.
   */
  public step(
    simTime: number,
    dt: number,
    sequence: number,
    command: DriveCommand,
  ): PhysicsSample {
    if (!this.world || !this.chassisBody || !this.wheelCastBall) {
      throw new Error('RobotPhysicsEngine must be initialized before stepping.');
    }

    const world = this.world;
    const chassis = this.chassisBody;
    world.timestep = dt;

    const rawPos = chassis.translation();
    const rawRot = chassis.rotation();
    const q = quatNormalize({ w: rawRot.w, x: rawRot.x, y: rawRot.y, z: rawRot.z });
    const pos: Vec3 = { x: rawPos.x, y: rawPos.y, z: rawPos.z };

    this.prevPos = { ...pos };
    this.prevOrientation = { ...q };

    chassis.resetForces(true);
    chassis.resetTorques(true);

    const fwdWorld = quatRotateVec(q, { x: 0, y: 0, z: 1 });
    const upWorld = quatRotateVec(q, { x: 0, y: 1, z: 0 });
    const leftWorld = quatRotateVec(q, { x: 1, y: 0, z: 0 });

    const { robot } = this.simConfig;
    const halfTrack = robot.wheelTrack * 0.5;
    const halfBase = robot.wheelBase * 0.5;

    // 4 wheel mount offsets in body frame: FL, FR, RL, RR
    const wheelMounts: Array<{ side: 'L' | 'R'; offset: Vec3 }> = [
      { side: 'L', offset: { x: halfTrack, y: 0.03, z: halfBase } },
      { side: 'R', offset: { x: -halfTrack, y: 0.03, z: halfBase } },
      { side: 'L', offset: { x: halfTrack, y: 0.03, z: -halfBase } },
      { side: 'R', offset: { x: -halfTrack, y: 0.03, z: -halfBase } },
    ];

    // Motor speed targets with realistic acceleration limits
    const vTargetCenter = command.emergencyStop
      ? 0
      : clamp(command.throttle, -1, 1) * command.maxSpeed;
    const omegaTarget = command.emergencyStop ? 0 : clamp(command.steer, -1, 1) * 1.4;

    const vTargetL = vTargetCenter - 0.5 * omegaTarget * robot.wheelTrack;
    const vTargetR = vTargetCenter + 0.5 * omegaTarget * robot.wheelTrack;

    const maxDeltaV = (command.emergencyStop ? 10.0 : 2.2) * dt;
    this.vMotorL += clamp(vTargetL - this.vMotorL, -maxDeltaV, maxDeltaV);
    this.vMotorR += clamp(vTargetR - this.vMotorR, -maxDeltaV, maxDeltaV);

    const linVel = chassis.linvel();
    const angVel = chassis.angvel();

    const castRadius = robot.wheelRadius * 0.9;
    const restToi = 0.03 + 0.03 + robot.wheelRadius - castRadius; // 0.0665m nominal
    const maxToi = restToi + 0.025; // 0.0915m
    const springK = (robot.mass * 9.80665) / (4 * 0.025);
    const damperC = 38.0;

    const castDir: Vec3 = { x: -upWorld.x, y: -upWorld.y, z: -upWorld.z };
    const slipFault = clamp(this.faults.wheelSlipRatio, 0, 0.85);
    const muEff = this.envDef.surfaceFriction * (1 - 0.82 * slipFault);
    const driveGain = 52.0 * (1 - 0.65 * slipFault);

    let groundContacts = 0;
    let sumPatchFwdL = 0;
    let countL = 0;
    let sumPatchFwdR = 0;
    let countR = 0;
    let sumSlipMag = 0;

    for (let i = 0; i < 4; i++) {
      const wm = wheelMounts[i];
      const mountWorld = {
        x:
          pos.x +
          leftWorld.x * wm.offset.x +
          upWorld.x * wm.offset.y +
          fwdWorld.x * wm.offset.z,
        y:
          pos.y +
          leftWorld.y * wm.offset.x +
          upWorld.y * wm.offset.y +
          fwdWorld.y * wm.offset.z,
        z:
          pos.z +
          leftWorld.z * wm.offset.x +
          upWorld.z * wm.offset.y +
          fwdWorld.z * wm.offset.z,
      };

        const hit = world.castShape(
          mountWorld,
          q,
          castDir,
          this.wheelCastBall,
          0,
          maxToi,
          true,
          RAPIER.QueryFilterFlags.ONLY_FIXED,
          undefined,
          undefined,
          chassis,
        );

      if (!hit) {
        continue;
      }

      groundContacts += 1;
      const compression = Math.max(0, maxToi - hit.time_of_impact);

      const forcePoint: Vec3 = {
        x:
          pos.x +
          leftWorld.x * wm.offset.x +
          upWorld.x * -0.02 +
          fwdWorld.x * wm.offset.z,
        y:
          pos.y +
          leftWorld.y * wm.offset.x +
          upWorld.y * -0.02 +
          fwdWorld.y * wm.offset.z,
        z:
          pos.z +
          leftWorld.z * wm.offset.x +
          upWorld.z * -0.02 +
          fwdWorld.z * wm.offset.z,
      };

      const rx = forcePoint.x - pos.x;
      const ry = forcePoint.y - pos.y;
      const rz = forcePoint.z - pos.z;

      const vPatchX = linVel.x + (angVel.y * rz - angVel.z * ry);
      const vPatchY = linVel.y + (angVel.z * rx - angVel.x * rz);
      const vPatchZ = linVel.z + (angVel.x * ry - angVel.y * rx);

      const vPatchUp = vPatchX * upWorld.x + vPatchY * upWorld.y + vPatchZ * upWorld.z;
      const vPatchFwd = vPatchX * fwdWorld.x + vPatchY * fwdWorld.y + vPatchZ * fwdWorld.z;
      const vPatchLat = vPatchX * leftWorld.x + vPatchY * leftWorld.y + vPatchZ * leftWorld.z;

      // Smooth suspension damping directly from wheel mount vertical velocity (no 1/dt TOI jitter)
      const normalForce = Math.max(0, springK * compression - damperC * vPatchUp);

      if (wm.side === 'L') {
        sumPatchFwdL += vPatchFwd;
        countL += 1;
      } else {
        sumPatchFwdR += vPatchFwd;
        countR += 1;
      }

      const vMotorSide = wm.side === 'L' ? this.vMotorL : this.vMotorR;
      const maxTraction = muEff * normalForce;

      const rawDriveForce = (vMotorSide - vPatchFwd) * driveGain - vPatchFwd * (slipFault * 8.0);
      const longForce = clamp(rawDriveForce, -maxTraction, maxTraction);
      const latForce = clamp(-vPatchLat * 58.0, -maxTraction * 1.15, maxTraction * 1.15);

      const totalFx = upWorld.x * normalForce + fwdWorld.x * longForce + leftWorld.x * latForce;
      const totalFy = upWorld.y * normalForce + fwdWorld.y * longForce + leftWorld.y * latForce;
      const totalFz = upWorld.z * normalForce + fwdWorld.z * longForce + leftWorld.z * latForce;

      chassis.addForceAtPoint({ x: totalFx, y: totalFy, z: totalFz }, forcePoint, true);

      const demandRatio = Math.abs(rawDriveForce) / Math.max(0.5, maxTraction);
      if (demandRatio > 1 || slipFault > 0) {
        sumSlipMag += Math.max(slipFault, clamp((demandRatio - 1) * 0.25, 0, 0.7));
      }
    }

    // Check chassis collisions against environment walls/obstacles
    let colliding = false;
    for (const col of this.robotColliders) {
      world.contactPairsWith(col, () => {
        colliding = true;
      });
      if (colliding) break;
    }

    world.step();

    const newRawPos = chassis.translation();
    const newRawRot = chassis.rotation();
    const newLinVel = chassis.linvel();
    const newAngVel = chassis.angvel();

    const newPos: Vec3 = { x: newRawPos.x, y: newRawPos.y, z: newRawPos.z };
    const newQuat = quatNormalize({
      w: newRawRot.w,
      x: newRawRot.x,
      y: newRawRot.y,
      z: newRawRot.z,
    });

    const stepDist = Math.hypot(
      newPos.x - pos.x,
      newPos.y - pos.y,
      newPos.z - pos.z,
    );
    if (stepDist > 1e-6) {
      this.distanceTravelled += stepDist;
    }

    // Compute physical wheel angular velocities & displacements including traction/fault slip
    const groundFwdL = countL > 0 ? sumPatchFwdL / countL : 0;
    const groundFwdR = countR > 0 ? sumPatchFwdR / countR : 0;
    this.actualSlipRatio = groundContacts > 0 ? sumSlipMag / groundContacts : slipFault;

    const effWheelSpeed = (vGround: number, vMotor: number): number => {
      if (Math.abs(vMotor) < 0.004 && Math.abs(vGround) < 0.012) {
        return 0;
      }
      // Under traction saturation or biofilm/wet slip, wheels spin faster than ground speed
      const slipExcess = Math.abs(vMotor) > 0.01 ? vMotor * (0.55 * slipFault) : 0;
      const slipBlend = clamp(0.18 + 0.82 * this.actualSlipRatio, 0, 1);
      return vGround + (vMotor - vGround) * slipBlend + slipExcess;
    };

    const wheelLinL = effWheelSpeed(groundFwdL, this.vMotorL);
    const wheelLinR = effWheelSpeed(groundFwdR, this.vMotorR);

    this.wheelLeftOmega = wheelLinL / robot.wheelRadius;
    this.wheelRightOmega = wheelLinR / robot.wheelRadius;
    this.wheelLeftRad += this.wheelLeftOmega * dt;
    this.wheelRightRad += this.wheelRightOmega * dt;

    this.lastGroundContacts = groundContacts;
    this.lastColliding = colliding;

    // Evaluate localized ferromagnetic disturbance in world frame from pipeline zones
    const localMagneticDisturbance = this.computeLocalMagneticDisturbance(newPos);

    return {
      timestamp: simTime,
      sequence,
      dt,
      position: newPos,
      velocity: { x: newLinVel.x, y: newLinVel.y, z: newLinVel.z },
      orientation: newQuat,
      angularVelocity: { x: newAngVel.x, y: newAngVel.y, z: newAngVel.z },
      wheelLeftRad: this.wheelLeftRad,
      wheelRightRad: this.wheelRightRad,
      wheelLeftOmega: this.wheelLeftOmega,
      wheelRightOmega: this.wheelRightOmega,
      actualSlipRatio: this.actualSlipRatio,
      localMagneticDisturbance,
      isColliding: this.lastColliding,
      groundContactCount: this.lastGroundContacts,
      distanceTravelled: this.distanceTravelled,
    };
  }

  private computeLocalMagneticDisturbance(pos: Vec3): Vec3 {
    const out: Vec3 = { x: 0, y: 0, z: 0 };
    for (const zone of this.envDef.magneticZones) {
      const center = evaluateSpineAtS(this.envDef.spine, zone.s).floorCenter;
      const dist = Math.hypot(pos.x - center.x, pos.y - center.y, pos.z - center.z);
      if (dist < zone.radius) {
        const w = Math.cos((dist / zone.radius) * Math.PI * 0.5) ** 2;
        out.x += zone.peakFieldWorld.x * w;
        out.y += zone.peakFieldWorld.y * w;
        out.z += zone.peakFieldWorld.z * w;
      }
    }
    return out;
  }

  public getRenderState(): PhysicsRenderState {
    if (!this.chassisBody) {
      return {
        position: { ...this.prevPos },
        orientation: { ...this.prevOrientation },
        wheelLeftRad: this.wheelLeftRad,
        wheelRightRad: this.wheelRightRad,
        prevPosition: { ...this.prevPos },
        prevOrientation: { ...this.prevOrientation },
      };
    }
    const t = this.chassisBody.translation();
    const r = this.chassisBody.rotation();
    return {
      position: { x: t.x, y: t.y, z: t.z },
      orientation: quatNormalize({ w: r.w, x: r.x, y: r.y, z: r.z }),
      wheelLeftRad: this.wheelLeftRad,
      wheelRightRad: this.wheelRightRad,
      prevPosition: { ...this.prevPos },
      prevOrientation: { ...this.prevOrientation },
    };
  }
}
