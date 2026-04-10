class FixedPointConstraint extends Constraint
{
  constructor(vertexIndex, target, stiffness = 1000)
  {
    super([vertexIndex]);
    this.target = { ...target };
    this.stiffness = stiffness;
  }

  computeLocal(localIdx, vertices, globalOffset)
  {
    const i = this.indices[0] + globalOffset;
    const vi = vertices[i];

    const dx = vi.x - this.target.x;
    const dy = vi.y - this.target.y;
    const dz = vi.z - this.target.z;
    const len = Math.sqrt(dx*dx + dy*dy + dz*dz);
    
    if (len < 1e-8)
    {
      return {
        energy: 0,
        gradient: { x: 0, y: 0, z: 0 },
        hessian: [0, 0, 0, 0, 0, 0, 0, 0, 0]
      };
    }

    const C = len;
    const k = this.stiffness;

    const gradFactor = k * C / len;
    const gx = gradFactor * dx;
    const gy = gradFactor * dy;
    const gz = gradFactor * dz;

    const n = [dx/len, dy/len, dz/len];
    const H = [
      k * n[0]*n[0], k * n[0]*n[1], k * n[0]*n[2],
      k * n[1]*n[0], k * n[1]*n[1], k * n[1]*n[2],
      k * n[2]*n[0], k * n[2]*n[1], k * n[2]*n[2]
    ];

    const energy = 0.5 * k * C * C;
    return {
      energy,
      gradient: { x: gx, y: gy, z: gz },
      hessian: H
    };
  }

  getError(vertices, globalOffset)
  {
    const i = this.indices[0] + globalOffset;
    const vi = vertices[i];
    const dx = vi.x - this.target.x;
    const dy = vi.y - this.target.y;
    const dz = vi.z - this.target.z;
    return Math.sqrt(dx*dx + dy*dy + dz*dz);
  }
}