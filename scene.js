class Scene
{
  constructor()
  {
    this.vertices = [];
    this.constraints = [];
    this.tempConstraints = [];
    this.softBodies = [];
    this._adjacencyBuilt = false;
    this.damping = 0.995;
  }
    
  addSoftBody(body)
  {
    const offset = this.vertices.length;
    body.vertexOffset = offset;
    
    const w = body.defaultW || 1.0;
    for (let loc of body.localVertices)
    {
      const v = new Vertex(loc.x, loc.y, loc.z);
      v.w = w;
      this.vertices.push(v);
    }
    
    body.constraints.forEach(c => {
      const globalIndices = c.indices.map(i => i + offset);
      const newC = Object.create(Object.getPrototypeOf(c));
      Object.assign(newC, c);
      newC.indices = globalIndices;
      this.constraints.push(newC);
    });
        
    body.globalIndices = body.indices.map(i => i + offset);
    this.softBodies.push(body);
    this._adjacencyBuilt = false;
  }
    
  _buildAdjacency(allConstraints)
  {
    this._vertexToConstraints = [];
    for (let i = 0; i < this.vertices.length; i++)
    {
      this._vertexToConstraints[i] = [];
    }
    allConstraints.forEach((c, cIdx) => {
      c.indices.forEach(vi => {
        if (vi >= 0 && vi < this.vertices.length)
        {
          this._vertexToConstraints[vi].push(cIdx);
        }
      });
    });
    this._adjacencyBuilt = true;
  }
    
  update(dt, iterations)
  {
    this.handleCollisions();
    const allConstraints = this.constraints.concat(this.tempConstraints);

    this._buildAdjacency(allConstraints);
        
    const h = Math.min(dt, 0.016);
    const vertices = this.vertices;
    const N = vertices.length;
        
    const y = vertices.map(v => ({
      x: v.x + h * v.vx,
      y: v.y + h * v.vy + h*h * simParams.gravity,
      z: v.z + h * v.vz
    }));
        
    const xPrev = vertices.map(v => ({x: v.x, y: v.y, z: v.z}));
        
    for (let iter = 0; iter < iterations; iter++)
    {
      for (let i = 0; i < N; i++)
      {
        const vi = vertices[i];
        if (vi.w === 0 || vi.pinned) continue;
                
        const m_eff = 1.0 / vi.w;
        const invH2 = 1.0 / (h * h);
        
        let gx = m_eff * invH2 * (vi.x - y[i].x);
        let gy = m_eff * invH2 * (vi.y - y[i].y);
        let gz = m_eff * invH2 * (vi.z - y[i].z);
        
        let H = [
          m_eff * invH2, 0, 0,
          0, m_eff * invH2, 0,
          0, 0, m_eff * invH2
        ];
                
        const adj = this._vertexToConstraints[i] || [];
        for (let cIdx of adj) {
          const c = allConstraints[cIdx];
          const localPos = c.indices.indexOf(i);
          if (localPos === -1) continue;
          
          const contrib = c.computeLocal(localPos, vertices, 0); 

          gx += contrib.gradient.x;
          gy += contrib.gradient.y;
          gz += contrib.gradient.z;
                    
          for (let r = 0; r < 3; r++) {
            for (let col = 0; col < 3; col++) {
              H[r*3 + col] += contrib.hessian[r*3 + col];
            }
          }
        }
                
        const det = H[0]*H[4]*H[8] +
                    H[1]*H[5]*H[6] +
                    H[2]*H[3]*H[7] -
                    H[2]*H[4]*H[6] -
                    H[1]*H[3]*H[8] -
                    H[0]*H[5]*H[7];
                
        if (Math.abs(det) > 1e-9) {
          const invDet = 1.0 / det;
          const rhs = [-gx, -gy, -gz];
          
          const dx = invDet * (
            rhs[0] * (H[4]*H[8] - H[5]*H[7]) +
            rhs[1] * (H[2]*H[7] - H[1]*H[8]) +
            rhs[2] * (H[1]*H[5] - H[2]*H[4])
          );
          const dy = invDet * (
            rhs[0] * (H[5]*H[6] - H[3]*H[8]) +
            rhs[1] * (H[0]*H[8] - H[2]*H[6]) +
            rhs[2] * (H[2]*H[3] - H[0]*H[5])
          );
          const dz = invDet * (
            rhs[0] * (H[3]*H[7] - H[4]*H[6]) +
            rhs[1] * (H[1]*H[6] - H[0]*H[7]) +
            rhs[2] * (H[0]*H[4] - H[1]*H[3])
          );
                    
          vi.x += dx;
          vi.y += dy;
          vi.z += dz;
        }
      }
    }

    for (let i = 0; i < N; i++)
    {
      const vi = vertices[i];
      vi.vx = (vi.x - xPrev[i].x) / h;
      vi.vy = (vi.y - xPrev[i].y) / h;
      vi.vz = (vi.z - xPrev[i].z) / h;

      vi.vx *= this.damping;
      vi.vy *= this.damping;
      vi.vz *= this.damping;
    }
  }
  
  handleCollisions()
  {
    this.tempConstraints = [];

    const stiffness = 2000;
    const friction = simParams.friction;
    const groundY = simParams.groundY - 10;

    for (let i = 0; i < this.vertices.length; i++)
    {
      const v = this.vertices[i];
      if (v.pinned || v.w === 0) continue;

      if (v.y > groundY)
      {
        const penetration = v.y - groundY;

        const target = { x: v.x, y: groundY, z: v.z };
        const c = new FixedPointConstraint(i, target, stiffness);
        this.tempConstraints.push(c);

        const frictionFactor = Math.min(1.0, friction * penetration * 10);

        v.vx *= (1.0 - frictionFactor);
        v.vz *= (1.0 - frictionFactor);
      }
    }
  }
    
  draw(g)
  {
    this.drawGroundGrid(g, 10000, 20);

    
    for (let body of this.softBodies)
    {
      g.fill(body.material.color);
      g.noStroke();
      g.beginShape(g.TRIANGLES);
      for (let idx of body.globalIndices)
      {
        const v = this.vertices[idx];
        g.vertex(v.x, v.y, v.z);
      }
      g.endShape();
    }
  }
  
  drawGroundGrid(g, size = 100, divisions = 20)
  {
    g.push();
    g.stroke(100, 150, 200, 150);
    g.strokeWeight(1);
    g.noFill();

    const half = size / 2;
    const step = size / divisions;
    const y = simParams.groundY;

    for (let i = 0; i <= divisions; i++)
    {
      const x = -half + i * step;
      g.line(x, y, -half, x, y, half);
    }

    for (let i = 0; i <= divisions; i++)
    {
      const z = -half + i * step;
      g.line(-half, y, z, half, y, z);
    }

    g.strokeWeight(2);
    g.stroke(255, 0, 0, 200);
    g.line(-half, y, 0, half, y, 0);
    g.stroke(0, 0, 255, 200);
    g.line(0, y, -half, 0, y, half);

    g.pop();
  }
    
  getVertices()
  {
    return this.vertices;
  }

  debugDraw(g)
  {
    const vertices = this.vertices;

    g.push();
    g.noStroke();
    for (let i = 0; i < vertices.length; i++)
    {
      const v = vertices[i];
      g.push();
      g.translate(v.x, v.y, v.z);
      if (v.pinned || v.w === 0)
      {
        g.fill(0, 0, 255);
      }
      else
      {
        g.fill(255, 0, 0);
      }
      g.sphere(4);
      g.pop();
    }
    g.pop();

    g.push();
    g.strokeWeight(2);
    for (let c of this.constraints)
    {
      if (c instanceof DistanceConstraint) {
        const error = c.getError(vertices, 0);
        const absError = Math.abs(error);
        const maxStrain = 0.2;
        const t = Math.min(absError / (c.restLength * maxStrain), 1.0);
        const r = t * 255;
        const gVal = (1 - t) * 255;
        g.stroke(r, gVal, 0);
        
        const i = c.indices[0];
        const j = c.indices[1];
        const vi = vertices[i];
        const vj = vertices[j];
        g.line(vi.x, vi.y, vi.z, vj.x, vj.y, vj.z);
      }
      else if (c instanceof NeoHookeanConstraint)
      {
        const idx = c.indices;
        if (idx.length !== 4) continue;
        const v0 = vertices[idx[0]];
        const v1 = vertices[idx[1]];
        const v2 = vertices[idx[2]];
        const v3 = vertices[idx[3]];

        const error = c.getError(vertices, 0);
        const absError = Math.abs(error);
        let t = (absError - 300) / 200;
        if (t < 0) t = 0;
        if (t > 1) t = 1;
        const r = t * 255;
        const gVal = (1 - t) * 255;
        g.stroke(r, gVal, 0);

        g.line(v0.x, v0.y, v0.z, v1.x, v1.y, v1.z);
        g.line(v0.x, v0.y, v0.z, v2.x, v2.y, v2.z);
        g.line(v0.x, v0.y, v0.z, v3.x, v3.y, v3.z);
        g.line(v1.x, v1.y, v1.z, v2.x, v2.y, v2.z);
        g.line(v1.x, v1.y, v1.z, v3.x, v3.y, v3.z);
        g.line(v2.x, v2.y, v2.z, v3.x, v3.y, v3.z);
      }
    }
    g.pop();
  }
  
  getVertexUnderMouse(p5, mouseX, mouseY, grabRadius = 8.0)
  {
    if (!this.vertices.length) return null;

    let closestIdx = null;
    let minDist = grabRadius;

    for (let i = 0; i < this.vertices.length; i++)
    {
      const v = this.vertices[i];
      const screenPos = worldToScreen(v.x, v.y, v.z);
      if (!screenPos) continue;      

      const dx = screenPos.x - mouseX;
      const dy = screenPos.y - mouseY;
      const dist = Math.sqrt(dx*dx + dy*dy);

      if (dist < minDist)
      {
        minDist = dist;
        closestIdx = i;
      }
    }
    return closestIdx;
  }

  moveVertexInCameraPlane(vertexIdx, mouseX, mouseY, pmouseX, pmouseY, p5)
  {
    const v = this.vertices[vertexIdx];
    if (!v) return;

    let screenPos = worldToScreen(v.x, v.y, v.z);
    if (!screenPos) return;

    let newWorld = screenToWorld(mouseX, mouseY, screenPos.z);
    if (newWorld) {
      v.x = newWorld.x;
      v.y = newWorld.y;
      v.z = newWorld.z;
    }
  }

  _invertMat4(m)
  {
    let out = new Float32Array(16);
    let a00 = m[0], a01 = m[1], a02 = m[2], a03 = m[3];
    let a10 = m[4], a11 = m[5], a12 = m[6], a13 = m[7];
    let a20 = m[8], a21 = m[9], a22 = m[10], a23 = m[11];
    let a30 = m[12], a31 = m[13], a32 = m[14], a33 = m[15];
    
    let b00 = a00 * a11 - a01 * a10;
    let b01 = a00 * a12 - a02 * a10;
    let b02 = a00 * a13 - a03 * a10;
    let b03 = a01 * a12 - a02 * a11;
    let b04 = a01 * a13 - a03 * a11;
    let b05 = a02 * a13 - a03 * a12;
    let b06 = a20 * a31 - a21 * a30;
    let b07 = a20 * a32 - a22 * a30;
    let b08 = a20 * a33 - a23 * a30;
    let b09 = a21 * a32 - a22 * a31;
    let b10 = a21 * a33 - a23 * a31;
    let b11 = a22 * a33 - a23 * a32;
    
    let det = b00 * b11 - b01 * b10 + b02 * b09 + b03 * b08 - b04 * b07 + b05 * b06;
    if (det === 0) return null;
    det = 1.0 / det;
    
    out[0] = (a11 * b11 - a12 * b10 + a13 * b09) * det;
    out[1] = (a02 * b10 - a01 * b11 - a03 * b09) * det;
    out[2] = (a31 * b05 - a32 * b04 + a33 * b03) * det;
    out[3] = (a22 * b04 - a21 * b05 - a23 * b03) * det;
    out[4] = (a12 * b08 - a10 * b11 - a13 * b07) * det;
    out[5] = (a00 * b11 - a02 * b08 + a03 * b07) * det;
    out[6] = (a32 * b02 - a30 * b05 - a33 * b01) * det;
    out[7] = (a20 * b05 - a22 * b02 + a23 * b01) * det;
    out[8] = (a10 * b10 - a11 * b08 + a13 * b06) * det;
    out[9] = (a01 * b08 - a00 * b10 - a03 * b06) * det;
    out[10] = (a30 * b04 - a31 * b02 + a33 * b00) * det;
    out[11] = (a21 * b02 - a20 * b04 - a23 * b00) * det;
    out[12] = (a11 * b07 - a10 * b09 - a12 * b06) * det;
    out[13] = (a00 * b09 - a01 * b07 + a02 * b06) * det;
    out[14] = (a31 * b01 - a30 * b03 - a32 * b00) * det;
    out[15] = (a20 * b03 - a21 * b01 + a22 * b00) * det;
    return out;
  }

  _multiplyMatrixVector(m, v, w = 1.0)
  {
    return {
      x: m[0]*v.x + m[4]*v.y + m[8]*v.z  + m[12]*w,
      y: m[1]*v.x + m[5]*v.y + m[9]*v.z  + m[13]*w,
      z: m[2]*v.x + m[6]*v.y + m[10]*v.z + m[14]*w,
      w: m[3]*v.x + m[7]*v.y + m[11]*v.z + m[15]*w
    };
  }
}