let scene;
let uiDiv;

function setup()
{
  createCanvas(windowWidth, windowHeight, WEBGL);

  uiDiv = setupUI();

  resetScene();
}

function draw()
{
  background(30);
  
  directionalLight(255, 255, 255, 0.5, 1, -0.5);
  ambientLight(100);
  
  if (scene) {
    let dt = deltaTime / 1000;
    scene.update(dt, simParams.iterations);

    if (orbitEnabled && !uiHovered) {
      orbitControl();
    }

    scene.draw(this);
    scene.debugDraw(this);
  }
}