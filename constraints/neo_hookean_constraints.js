function det3x3(m)
{
  return m[0]*m[4]*m[8] + m[1]*m[5]*m[6] + m[2]*m[3]*m[7]
       - m[2]*m[4]*m[6] - m[1]*m[3]*m[8] - m[0]*m[5]*m[7];
}

function trace3x3(m)
{
  return m[0] + m[4] + m[8];
}

function mulMat3x3(A, B)
{
  const out = new Array(9);
  for (let i = 0; i < 3; i++)
  {
    for (let j = 0; j < 3; j++)
    {
      let sum = 0;
      for (let k = 0; k < 3; k++)
      {
        sum += A[i*3 + k] * B[k*3 + j];
      }
      out[i*3 + j] = sum;
    }
  }
  return out;
}

function transpose3x3(m)
{
  return [
    m[0], m[3], m[6],
    m[1], m[4], m[7],
    m[2], m[5], m[8]
  ];
}

function invert3x3(m)
{
  const det = det3x3(m);
  if (Math.abs(det) < 1e-12) return null;
  const invDet = 1.0 / det;
  const out = new Array(9);
  out[0] = (m[4]*m[8] - m[5]*m[7]) * invDet;
  out[1] = (m[2]*m[7] - m[1]*m[8]) * invDet;
  out[2] = (m[1]*m[5] - m[2]*m[4]) * invDet;
  out[3] = (m[5]*m[6] - m[3]*m[8]) * invDet;
  out[4] = (m[0]*m[8] - m[2]*m[6]) * invDet;
  out[5] = (m[2]*m[3] - m[0]*m[5]) * invDet;
  out[6] = (m[3]*m[7] - m[4]*m[6]) * invDet;
  out[7] = (m[1]*m[6] - m[0]*m[7]) * invDet;
  out[8] = (m[0]*m[4] - m[1]*m[3]) * invDet;
  return out;
}

function mat3x3VecMul(m, v)
{
  return {
    x: m[0]*v.x + m[1]*v.y + m[2]*v.z,
    y: m[3]*v.x + m[4]*v.y + m[5]*v.z,
    z: m[6]*v.x + m[7]*v.y + m[8]*v.z
  };
}

class NeoHookeanConstraint extends Constraint
{
  constructor(indices, restVolume, lambda, mu, invDm)
  {
    super(indices);
    this.restVolume = restVolume;
    this.lambda = Math.max(lambda, 1e-9);
    this.mu = Math.max(mu, 1e-9);
    this.gamma = 1.0 + mu / lambda;
    this.invDm = invDm.slice();
    this.delta = 1e-4;
  }

  static stableDet(J, delta)
  {
    const s = Math.sqrt(J * J + delta);
    const Jtilde = 0.5 * (J + s);
    const dJtilde_dJ = 0.5 * (1.0 + J / s);
    const d2Jtilde_dJ2 = delta / (2.0 * s * s * s);
    return { Jtilde, dJtilde_dJ, d2Jtilde_dJ2 };
  }

  _computeF(Ds)
  {
    return mulMat3x3(Ds, this.invDm);
  }

  _computeGradientF(F)
  {
    const J = det3x3(F);
    const { Jtilde, dJtilde_dJ } = NeoHookeanConstraint.stableDet(J, this.delta);
    const CH = Jtilde - this.gamma;
    const V = this.restVolume;

    const grad_D = F.map(v => v * this.mu * V);

    let grad_H = new Array(9).fill(0);
    if (Math.abs(J) > 1e-9)
    {
      const invF = invert3x3(F);
      if (invF)
      {
        const invFT = transpose3x3(invF);
        const factor = this.lambda * V * CH * dJtilde_dJ * J;
        grad_H = invFT.map(v => v * factor);
      }
    }
    return grad_D.map((v, i) => v + grad_H[i]);
  }

  _computeHessianF(F)
  {
    const J = det3x3(F);
    const { Jtilde, dJtilde_dJ, d2Jtilde_dJ2 } = NeoHookeanConstraint.stableDet(J, this.delta);
    const CH = Jtilde - this.gamma;
    const V = this.restVolume;
    const lambda = this.lambda;
    const mu = this.mu;

    const H = new Array(81).fill(0);

    for (let i = 0; i < 9; i++) H[i * 9 + i] += mu * V;

    if (Math.abs(J) < 1e-9) return H;

    const invF = invert3x3(F);
    if (!invF) return H;
    const invFT = transpose3x3(invF);

    const dJdf = new Array(9);
    for (let i = 0; i < 9; i++) dJdf[i] = J * invFT[i];

    const alpha = dJtilde_dJ;
    const beta = d2Jtilde_dJ2;
    const g = CH;

    const dgdf = dJdf.map(v => v * alpha);

    for (let i = 0; i < 9; i++) {
      for (let j = 0; j < 9; j++) {
        H[i * 9 + j] += lambda * V * dgdf[i] * dgdf[j];
      }
    }

    if (Math.abs(g) > 1e-12)
    {
      const H_J = new Array(81).fill(0);
      for (let i = 0; i < 3; i++)
      {
        for (let j = 0; j < 3; j++)
        {
          const idx_ij = i * 3 + j;
          const val_ij = invFT[idx_ij];
          for (let k = 0; k < 3; k++)
          {
            for (let l = 0; l < 3; l++)
            {
              const idx_kl = k * 3 + l;
              const val_kl = invFT[idx_kl];
              const val_il = invFT[i * 3 + l];
              const val_kj = invFT[k * 3 + j];
              H_J[idx_ij * 9 + idx_kl] = J * (val_ij * val_kl - val_il * val_kj);
            }
          }
        }
      }

      const H_g = new Array(81).fill(0);
      for (let i = 0; i < 9; i++)
      {
        for (let j = 0; j < 9; j++)
        {
          H_g[i * 9 + j] = beta * dJdf[i] * dJdf[j] + alpha * H_J[i * 9 + j];
        }
      }

      for (let i = 0; i < 81; i++)
      {
        H[i] += lambda * V * g * H_g[i];
      }
    }

    return H;
  }

  _computeJfx(k)
  {
    const P = new Array(27).fill(0);
    const invDm = this.invDm;

    for (let i = 0; i < 3; i++)
    {
      for (let j = 0; j < 3; j++)
      {
        const fRow = i * 3 + j;
        if (k === 0)
        {
          let sum = 0;
          for (let q = 0; q < 3; q++)
          {
            sum += invDm[q * 3 + j];
          }
          P[fRow * 3 + i] = -sum;
        }
        else
        {
          const l = k - 1;
          P[fRow * 3 + i] = invDm[l * 3 + j];
        }
      }
    }
    return P;
  }

  computeLocal(localIdx, vertices, globalOffset)
  {
    const offset = globalOffset;
    const [i0, i1, i2, i3] = this.indices.map(i => i + offset);
    const p0 = vertices[i0], p1 = vertices[i1], p2 = vertices[i2], p3 = vertices[i3];

    const d1 = { x: p1.x - p0.x, y: p1.y - p0.y, z: p1.z - p0.z };
    const d2 = { x: p2.x - p0.x, y: p2.y - p0.y, z: p2.z - p0.z };
    const d3 = { x: p3.x - p0.x, y: p3.y - p0.y, z: p3.z - p0.z };
    const Ds = [
      d1.x, d2.x, d3.x,
      d1.y, d2.y, d3.y,
      d1.z, d2.z, d3.z
    ];

    const F = this._computeF(Ds);
    const J = det3x3(F);
    const { Jtilde } = NeoHookeanConstraint.stableDet(J, this.delta);
    const CH = Jtilde - this.gamma;

    const FtF = mulMat3x3(transpose3x3(F), F);
    const trFtF = trace3x3(FtF);
    const energy_H = 0.5 * this.lambda * this.restVolume * CH * CH;
    const energy_D = 0.5 * this.mu * this.restVolume * (trFtF - 3.0);
    const energy = energy_H + energy_D;

    const gradF = this._computeGradientF(F);
    const Jfx = this._computeJfx(localIdx);

    const grad = { x: 0, y: 0, z: 0 };
    for (let i = 0; i < 9; i++)
    {
      grad.x += Jfx[i * 3 + 0] * gradF[i];
      grad.y += Jfx[i * 3 + 1] * gradF[i];
      grad.z += Jfx[i * 3 + 2] * gradF[i];
    }

    const HF = this._computeHessianF(F);
    const H = [0, 0, 0, 0, 0, 0, 0, 0, 0];
    const HF_Jfx = new Array(27).fill(0);
    for (let i = 0; i < 9; i++)
    {
      for (let j = 0; j < 3; j++)
      {
        let sum = 0;
        for (let k = 0; k < 9; k++)
        {
          sum += HF[i * 9 + k] * Jfx[k * 3 + j];
        }
        HF_Jfx[i * 3 + j] = sum;
      }
    }

    for (let i = 0; i < 3; i++)
    {
      for (let j = 0; j < 3; j++)
      {
        let sum = 0;
        for (let k = 0; k < 9; k++)
        {
          sum += Jfx[k * 3 + i] * HF_Jfx[k * 3 + j];
        }
        H[i * 3 + j] = sum;
      }
    }

    return { energy, gradient: grad, hessian: H };
  }

  getError(vertices, globalOffset)
  {
    const offset = globalOffset;
    const [i0, i1, i2, i3] = this.indices.map(i => i + offset);
    const p0 = vertices[i0], p1 = vertices[i1], p2 = vertices[i2], p3 = vertices[i3];
    const d1 = { x: p1.x - p0.x, y: p1.y - p0.y, z: p1.z - p0.z };
    const d2 = { x: p2.x - p0.x, y: p2.y - p0.y, z: p2.z - p0.z };
    const d3 = { x: p3.x - p0.x, y: p3.y - p0.y, z: p3.z - p0.z };
    const Ds = [
      d1.x, d2.x, d3.x,
      d1.y, d2.y, d3.y,
      d1.z, d2.z, d3.z
    ];
    const F = mulMat3x3(Ds, this.invDm);
    const J = det3x3(F);
    const { Jtilde } = NeoHookeanConstraint.stableDet(J, this.delta);
    const CH = Jtilde - this.gamma;
    const energy_H = 0.5 * this.lambda * this.restVolume * CH * CH;
    const FtF = mulMat3x3(transpose3x3(F), F);
    const trFtF = trace3x3(FtF);
    const energy_D = 0.5 * this.mu * this.restVolume * (trFtF - 3.0);
    return Math.sqrt(energy_H + energy_D);
  }
}