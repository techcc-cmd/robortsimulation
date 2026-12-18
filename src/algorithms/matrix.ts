/**
 * Lightweight dense matrix algebra (row-major flat Float64Array)
 * tailored for small EKF state dimensions (3x3, 9x9, 3x9, 9x3).
 */
export interface DenseMatrix {
  rows: number;
  cols: number;
  data: Float64Array;
}

export function matCreate(rows: number, cols: number): DenseMatrix {
  return { rows, cols, data: new Float64Array(rows * cols) };
}

export function matFromArray(rows: number, cols: number, values: number[]): DenseMatrix {
  if (values.length !== rows * cols) {
    throw new Error(`Expected ${rows * cols} values, got ${values.length}`);
  }
  return { rows, cols, data: Float64Array.from(values) };
}

export function matClone(A: DenseMatrix): DenseMatrix {
  return { rows: A.rows, cols: A.cols, data: new Float64Array(A.data) };
}

export function matIdentity(n: number): DenseMatrix {
  const M = matCreate(n, n);
  for (let i = 0; i < n; i++) {
    M.data[i * n + i] = 1;
  }
  return M;
}

export function matGet(A: DenseMatrix, r: number, c: number): number {
  return A.data[r * A.cols + c];
}

export function matSet(A: DenseMatrix, r: number, c: number, val: number): void {
  A.data[r * A.cols + c] = val;
}

export function matAdd(A: DenseMatrix, B: DenseMatrix): DenseMatrix {
  const out = matCreate(A.rows, A.cols);
  for (let i = 0; i < out.data.length; i++) {
    out.data[i] = A.data[i] + B.data[i];
  }
  return out;
}

export function matSub(A: DenseMatrix, B: DenseMatrix): DenseMatrix {
  const out = matCreate(A.rows, A.cols);
  for (let i = 0; i < out.data.length; i++) {
    out.data[i] = A.data[i] - B.data[i];
  }
  return out;
}

export function matMul(A: DenseMatrix, B: DenseMatrix): DenseMatrix {
  if (A.cols !== B.rows) {
    throw new Error(`Dimension mismatch: ${A.rows}x${A.cols} * ${B.rows}x${B.cols}`);
  }
  const out = matCreate(A.rows, B.cols);
  const { rows, cols } = out;
  const inner = A.cols;
  for (let r = 0; r < rows; r++) {
    const rOff = r * inner;
    const outOff = r * cols;
    for (let k = 0; k < inner; k++) {
      const a = A.data[rOff + k];
      if (a === 0) continue;
      const kOff = k * cols;
      for (let c = 0; c < cols; c++) {
        out.data[outOff + c] += a * B.data[kOff + c];
      }
    }
  }
  return out;
}

export function matTranspose(A: DenseMatrix): DenseMatrix {
  const out = matCreate(A.cols, A.rows);
  for (let r = 0; r < A.rows; r++) {
    for (let c = 0; c < A.cols; c++) {
      out.data[c * A.rows + r] = A.data[r * A.cols + c];
    }
  }
  return out;
}

export function matMulVec(A: DenseMatrix, x: Float64Array): Float64Array {
  const out = new Float64Array(A.rows);
  for (let r = 0; r < A.rows; r++) {
    let sum = 0;
    const off = r * A.cols;
    for (let c = 0; c < A.cols; c++) {
      sum += A.data[off + c] * x[c];
    }
    out[r] = sum;
  }
  return out;
}

export function matSymmetrize(A: DenseMatrix): DenseMatrix {
  const n = A.rows;
  const out = matClone(A);
  for (let r = 0; r < n; r++) {
    for (let c = r + 1; c < n; c++) {
      const avg = 0.5 * (A.data[r * n + c] + A.data[c * n + r]);
      out.data[r * n + c] = avg;
      out.data[c * n + r] = avg;
    }
  }
  return out;
}

export function matIsFinite(A: DenseMatrix): boolean {
  for (let i = 0; i < A.data.length; i++) {
    if (!Number.isFinite(A.data[i])) return false;
  }
  return true;
}

export function vecIsFinite(v: Float64Array): boolean {
  for (let i = 0; i < v.length; i++) {
    if (!Number.isFinite(v[i])) return false;
  }
  return true;
}

/**
 * Solves A * x = b for square matrix A (n x n) using Gaussian elimination
 * with scaled partial pivoting. Returns { ok: false } if singular or non-finite.
 */
export function solveLinearSystem(
  A: DenseMatrix,
  b: Float64Array,
  singularTol = 1e-12,
): { ok: boolean; x: Float64Array } {
  const n = A.rows;
  if (A.cols !== n || b.length !== n) {
    return { ok: false, x: new Float64Array(n) };
  }

  const M = new Float64Array(A.data);
  const rhs = new Float64Array(b);

  for (let col = 0; col < n; col++) {
    let pivotRow = col;
    let maxVal = Math.abs(M[col * n + col]);
    for (let r = col + 1; r < n; r++) {
      const val = Math.abs(M[r * n + col]);
      if (val > maxVal) {
        maxVal = val;
        pivotRow = r;
      }
    }

    if (!Number.isFinite(maxVal) || maxVal < singularTol) {
      return { ok: false, x: new Float64Array(n) };
    }

    if (pivotRow !== col) {
      for (let c = col; c < n; c++) {
        const tmp = M[col * n + c];
        M[col * n + c] = M[pivotRow * n + c];
        M[pivotRow * n + c] = tmp;
      }
      const tmpB = rhs[col];
      rhs[col] = rhs[pivotRow];
      rhs[pivotRow] = tmpB;
    }

    const pivot = M[col * n + col];
    for (let r = col + 1; r < n; r++) {
      const factor = M[r * n + col] / pivot;
      if (factor === 0) continue;
      M[r * n + col] = 0;
      for (let c = col + 1; c < n; c++) {
        M[r * n + c] -= factor * M[col * n + c];
      }
      rhs[r] -= factor * rhs[col];
    }
  }

  const x = new Float64Array(n);
  for (let r = n - 1; r >= 0; r--) {
    let sum = rhs[r];
    for (let c = r + 1; c < n; c++) {
      sum -= M[r * n + c] * x[c];
    }
    const diag = M[r * n + r];
    if (!Number.isFinite(diag) || Math.abs(diag) < singularTol) {
      return { ok: false, x: new Float64Array(n) };
    }
    x[r] = sum / diag;
    if (!Number.isFinite(x[r])) {
      return { ok: false, x: new Float64Array(n) };
    }
  }

  return { ok: true, x };
}

/**
 * Solves K * S = B (where S is symmetric m x m and B is n x m)
 * by solving S^T * K^T = B^T column-by-column without forming S^-1.
 */
export function solveKalmanGain(
  PHT: DenseMatrix, // n x m
  S: DenseMatrix, // m x m
  singularTol = 1e-12,
): { ok: boolean; K: DenseMatrix } {
  const n = PHT.rows;
  const m = PHT.cols;
  const K = matCreate(n, m);
  const ST = matTranspose(S);

  for (let row = 0; row < n; row++) {
    const bRow = new Float64Array(m);
    for (let c = 0; c < m; c++) {
      bRow[c] = PHT.data[row * m + c];
    }
    const solved = solveLinearSystem(ST, bRow, singularTol);
    if (!solved.ok) {
      return { ok: false, K };
    }
    for (let c = 0; c < m; c++) {
      K.data[row * m + c] = solved.x[c];
    }
  }
  return { ok: true, K };
}
