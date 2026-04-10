class Constraint
{
  constructor(indices)
  {
    this.indices = indices;
  }
  
  computeLocal(localIdx, vertices, globalOffset)
  {
    throw new Error('Not implemented');
  }

  getError(vertices, globalOffset)
  {
    return 0;
  }
}