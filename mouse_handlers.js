let grabbedVertexIndex = -1;
let wasPinned = false;
let orbitEnabled = true;

function mousePressed()
{
  const idx = scene.getVertexUnderMouse(this, mouseX, mouseY, 20.0);
  if (idx !== null)
  {
    grabbedVertexIndex = idx;
    const v = scene.vertices[idx];
    wasPinned = v.pinned;
    v.pinned = true;
    orbitEnabled = false;
  }
  else
  {
    orbitEnabled = true;
  }
}

function mouseDragged()
{
  if (grabbedVertexIndex !== -1)
  {
    scene.moveVertexInCameraPlane(grabbedVertexIndex, mouseX, mouseY, pmouseX, pmouseY, this);
  }
}

function mouseReleased()
{
  if (grabbedVertexIndex !== -1)
  {
    const v = scene.vertices[grabbedVertexIndex];
    v.pinned = wasPinned;
    grabbedVertexIndex = -1;
  }
  orbitEnabled = true;
}