class Icosahedron extends SoftBody
{
  constructor(radius, lambda, mu, w = 1.0)
  {
    super();
    this.defaultW = w;
    this.material.color = [100, 200, 150];

    const phi = (1 + Math.sqrt(5)) / 2;
    const scale = radius / Math.sqrt(1 + phi * phi);

    const localVerts = [
      { x: 0,           y: scale,       z: scale*phi },
      { x: 0,           y: scale,       z: -scale*phi },
      { x: 0,           y: -scale,      z: scale*phi },
      { x: 0,           y: -scale,      z: -scale*phi },
      { x: scale,       y: scale*phi,   z: 0 },
      { x: scale,       y: -scale*phi,  z: 0 },
      { x: -scale,      y: scale*phi,   z: 0 },
      { x: -scale,      y: -scale*phi,  z: 0 },
      { x: scale*phi,   y: 0,           z: scale },
      { x: scale*phi,   y: 0,           z: -scale },
      { x: -scale*phi,  y: 0,           z: scale },
      { x: -scale*phi,  y: 0,           z: -scale },
      { x: 0,           y: 0,           z: 0}
    ];

    const faceIndices = [
      [0, 2, 8], [0, 8, 4], [0, 4, 6], [0, 6, 10], [0, 10, 2],
      [3, 1, 9], [3, 9, 5], [3, 5, 7], [3, 7, 11], [3, 11, 1],
      [7, 5, 2], [2, 5, 8], [8, 5, 9], [8, 9,  4], [4, 9, 1],
      [4, 1, 6], [6, 1, 11], [6, 11, 10], [10, 11, 7], [10, 7, 2]
    ];

    const centerIdx = localVerts.length - 1;

    this.localVertices = localVerts;
    this.vertexCount = localVerts.length;

    this.indices = faceIndices.flat();

    for (let tri of faceIndices)
    {
      const i0 = tri[1];
      const i1 = tri[0];
      const i2 = tri[2];
      const tetIndices = [i0, i1, i2, centerIdx];

      const p0 = localVerts[i0];
      const p1 = localVerts[i1];
      const p2 = localVerts[i2];
      const p3 = localVerts[centerIdx];

      const d1 = { x: p1.x - p0.x, y: p1.y - p0.y, z: p1.z - p0.z };
      const d2 = { x: p2.x - p0.x, y: p2.y - p0.y, z: p2.z - p0.z };
      const d3 = { x: p3.x - p0.x, y: p3.y - p0.y, z: p3.z - p0.z };
      const Dm = [
        d1.x, d2.x, d3.x,
        d1.y, d2.y, d3.y,
        d1.z, d2.z, d3.z
      ];

      let detDm = det3x3(Dm);
      if (detDm < 0)
      {
        [tetIndices[0], tetIndices[1]] = [tetIndices[1], tetIndices[0]];
        detDm = -detDm;
      }

      const restVolume = detDm / 6.0;
      if (restVolume < 1e-9) continue;

      const invDm = invert3x3(Dm);
      if (!invDm) continue;

      this.constraints.push(new NeoHookeanConstraint(
        tetIndices, restVolume, lambda, mu, invDm
      ));
    }
  }
}