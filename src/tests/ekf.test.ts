import { describe, expect, it } from 'vitest';
import {
  NavigationEKF,
  computeBodyVelocityJacobian,
  computeBodyVelocityMeasurement,
  computeStateTransitionJacobian,
  propagateEkfState,
} from '../algorithms/extendedKalmanFilter';
import { matGet } from '../algorithms/matrix';
import { quatFromEuler, quatInvRotateVec } from '../algorithms/quaternion';

describe('Extended Kalman Filter (9-state loosely coupled)', () => {
  it('matches analytical state transition Jacobian F against numerical finite differences', () => {
    const orientation = quatFromEuler(0.12, -0.18, 0.72);
    const dt = 0.01;
    const accelMeas = { x: 0.35, y: 9.85, z: 1.2 };
    const x0 = Float64Array.from([1.5, 0.4, 3.2, 0.2, -0.05, 0.6, 0.04, -0.03, 0.02]);

    const F = computeStateTransitionJacobian(orientation, dt);
    const eps = 1e-6;

    for (let col = 0; col < 9; col++) {
      const xp = new Float64Array(x0);
      const xm = new Float64Array(x0);
      xp[col] += eps;
      xm[col] -= eps;
      const fp = propagateEkfState(xp, accelMeas, orientation, dt);
      const fm = propagateEkfState(xm, accelMeas, orientation, dt);

      for (let row = 0; row < 9; row++) {
        const num = (fp[row] - fm[row]) / (2 * eps);
        expect(matGet(F, row, col)).toBeCloseTo(num, 6);
      }
    }
  });

  it('matches analytical body velocity Jacobian H against numerical finite differences', () => {
    const orientation = quatFromEuler(-0.08, 0.21, -1.1);
    const x0 = Float64Array.from([0, 0, 0, 0.45, -0.12, 0.85, 0.01, 0.02, -0.01]);
    const H = computeBodyVelocityJacobian(orientation);
    const eps = 1e-6;

    for (let col = 0; col < 9; col++) {
      const xp = new Float64Array(x0);
      const xm = new Float64Array(x0);
      xp[col] += eps;
      xm[col] -= eps;
      const hp = computeBodyVelocityMeasurement(xp, orientation);
      const hm = computeBodyVelocityMeasurement(xm, orientation);

      for (let row = 0; row < 3; row++) {
        const num = (hp[row] - hm[row]) / (2 * eps);
        expect(matGet(H, row, col)).toBeCloseTo(num, 6);
      }
    }
  });

  it('keeps covariance finite, symmetric, and positive-definite on diagonal during operation', () => {
    const ekf = new NavigationEKF();
    const q = quatFromEuler(0.05, 0.08, 0.4);

    for (let i = 0; i < 300; i++) {
      const accel = quatInvRotateVec(q, { x: 0, y: 9.80665, z: 0 });
      ekf.predict(accel, q, 0.01);
      ekf.updateWheelVelocity(0.4, 0, 0, q);

      const P = ekf.getCovariance();
      for (let r = 0; r < 9; r++) {
        expect(Number.isFinite(matGet(P, r, r))).toBe(true);
        expect(matGet(P, r, r)).toBeGreaterThan(0);
        for (let c = r + 1; c < 9; c++) {
          expect(matGet(P, r, c)).toBeCloseTo(matGet(P, c, r), 10);
        }
      }
    }
  });

  it('triggers sensor-only ZUPT when stationary and suppresses velocity drift', () => {
    const ekf = new NavigationEKF();
    ekf.reset({ x: 0, y: 0.1, z: 0 }, { x: 0, y: 0, z: 0 });
    const q = { w: 1, x: 0, y: 0, z: 0 };

    // Inject bias error in accel while stationary
    for (let i = 0; i < 100; i++) {
      ekf.predict({ x: 0.12, y: 9.85, z: 0.15 }, q, 0.01);
      ekf.updateWheelVelocity(0, 0, 0, q);
      ekf.evaluateAndApplyZupt({ x: 0, y: 0, z: 0 }, { x: 0.12, y: 9.85, z: 0.15 }, 0, 0, 0.01);
    }

    const out = ekf.getOutput();
    expect(out.zuptActive).toBe(true);
    expect(Math.hypot(out.velocity.x, out.velocity.y, out.velocity.z)).toBeLessThan(0.02);
    expect(Math.hypot(out.position.x, out.position.z)).toBeLessThan(0.05);
  });

  it('gates extreme wheel slip outliers and inflates uncertainty without crashing', () => {
    const ekf = new NavigationEKF();
    const q = { w: 1, x: 0, y: 0, z: 0 };

    // Settle at steady 0.4 m/s
    for (let i = 0; i < 80; i++) {
      ekf.predict({ x: 0, y: 9.80665, z: 0 }, q, 0.01);
      ekf.updateWheelVelocity(0.4, 0, 0, q);
    }

    // Sudden unphysical encoder slip spike (4.5 m/s while gyro=0 and yawRate discrepancy high)
    ekf.predict({ x: 0, y: 9.80665, z: 0 }, q, 0.01);
    ekf.updateWheelVelocity(4.5, 2.5, 0, q);

    const out = ekf.getOutput();
    expect(out.slipDetected).toBe(true);
    expect(out.measurementGated).toBe(true);
    expect(out.velocity.z).toBeCloseTo(0.4, 1);
  });

  it('recovers safely if given NaN inputs', () => {
    const ekf = new NavigationEKF();
    const q = { w: 1, x: 0, y: 0, z: 0 };
    ekf.predict({ x: NaN, y: 9.81, z: 0 }, q, 0.01);
    ekf.updateWheelVelocity(NaN, 0, 0, q);

    const out = ekf.getOutput();
    expect(Number.isFinite(out.position.x)).toBe(true);
    expect(Number.isFinite(out.positionUncertaintyNorm)).toBe(true);
  });
});
