class Cube extends SoftBody
{
  constructor(width, height, depth, stiffness, w = 1.0)
  {
    super();
    const w2 = width / 2, h2 = height / 2, d2 = depth / 2;

    this.localVertices = [
      { x: -w2, y: -h2, z: -d2 },
      { x:  w2, y: -h2, z: -d2 },
      { x:  w2, y:  h2, z: -d2 },
      { x: -w2, y:  h2, z: -d2 },
      { x: -w2, y: -h2, z:  d2 },
      { x:  w2, y: -h2, z:  d2 },
      { x:  w2, y:  h2, z:  d2 },
      { x: -w2, y:  h2, z:  d2 }
    ];
    this.vertexCount = this.localVertices.length;

    this.indices = [
      0, 1, 2, 0, 2, 3,
      1, 5, 6, 1, 6, 2,
      5, 4, 7, 5, 7, 6,
      4, 0, 3, 4, 3, 7,
      3, 2, 6, 3, 6, 7,
      4, 5, 1, 4, 1, 0
    ];

    const edges = [
      [0, 1], [1, 2], [2, 3], [3, 0],
      [4, 5], [5, 6], [6, 7], [7, 4],
      [0, 4], [1, 5], [2, 6], [3, 7]
    ];

    edges.forEach(([a, b]) => {
      const va = this.localVertices[a];
      const vb = this.localVertices[b];
      const dx = va.x - vb.x;
      const dy = va.y - vb.y;
      const dz = va.z - vb.z;
      const rest = Math.sqrt(dx*dx + dy*dy + dz*dz);
      this.constraints.push(new DistanceConstraint(a, b, rest, stiffness));
    });

    const faceDiagonals = [
      [0, 2], [1, 3],
      [4, 6], [5, 7],
      [0, 7], [3, 4],
      [1, 6], [2, 5],
      [2, 7], [3, 6],
      [0, 5], [1, 4]
    ];

    faceDiagonals.forEach(([a, b]) => {
      const va = this.localVertices[a];
      const vb = this.localVertices[b];
      const dx = va.x - vb.x;
      const dy = va.y - vb.y;
      const dz = va.z - vb.z;
      const rest = Math.sqrt(dx*dx + dy*dy + dz*dz);
      this.constraints.push(new DistanceConstraint(a, b, rest, stiffness * 0.8));
    });

    this.defaultW = w;
  }
}