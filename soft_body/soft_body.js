class SoftBody
{
  constructor()
  {
    this.localVertices = [];
    this.indices = [];
    this.constraints = [];
    this.material = { color: [100, 150, 200] };
    this.vertexOffset = -1;
    this.vertexCount = 0;
    this.globalIndices = [];
    this.defaultW = 1.0;
  }
}