let stiffnessSlider, iterationsSlider, gravitySlider, frictionSlider, groundSlider, muSlider, lambdaSlider;
let scene1Button, scene2Button, scene3Button, resetButton;
let uiHovered;

let simParams = {
  stiffness: 5000,
  iterations: 15,
  gravity: 4900,
  groundY: 200,
  friction: 0.0,
  mu: 40,
  lambda: 100
};

let currentSceneType = 1;

function setupUI()
{
  const uiDiv = createDiv('');
  uiDiv.style('position', 'absolute');
  uiDiv.style('top', '10px');
  uiDiv.style('left', '10px');
  uiDiv.style('background', 'rgba(0,0,0,0.7)');
  uiDiv.style('color', 'white');
  uiDiv.style('padding', '10px');
  uiDiv.style('border-radius', '5px');
  uiDiv.style('font-family', 'Arial');
  uiDiv.style('font-size', '12px');
  uiDiv.style('z-index', '1000');

  const sceneLabel = createDiv('Scene:');
  sceneLabel.parent(uiDiv);
  sceneLabel.style('margin-bottom', '5px');
  
  const buttonDiv = createDiv('');
  buttonDiv.parent(uiDiv);
  buttonDiv.style('display', 'flex');
  buttonDiv.style('gap', '5px');
  buttonDiv.style('margin-bottom', '10px');
  
  scene1Button = createButton('Pinned');
  scene1Button.parent(buttonDiv);
  scene1Button.style('padding', '5px 10px');
  scene1Button.style('background', currentSceneType === 1 ? '#4CAF50' : '#555');
  scene1Button.style('color', 'white');
  scene1Button.style('border', 'none');
  scene1Button.style('border-radius', '3px');
  scene1Button.style('cursor', 'pointer');
  scene1Button.mousePressed(() => setScene(1));
  
  scene2Button = createButton('Falling');
  scene2Button.parent(buttonDiv);
  scene2Button.style('padding', '5px 10px');
  scene2Button.style('background', currentSceneType === 2 ? '#4CAF50' : '#555');
  scene2Button.style('color', 'white');
  scene2Button.style('border', 'none');
  scene2Button.style('border-radius', '3px');
  scene2Button.style('cursor', 'pointer');
  scene2Button.mousePressed(() => setScene(2));
  
  scene3Button = createButton('Conflict');
  scene3Button.parent(buttonDiv);
  scene3Button.style('padding', '5px 10px');
  scene3Button.style('background', currentSceneType === 3 ? '#4CAF50' : '#555');
  scene3Button.style('color', 'white');
  scene3Button.style('border', 'none');
  scene3Button.style('border-radius', '3px');
  scene3Button.style('cursor', 'pointer');
  scene3Button.mousePressed(() => setScene(3));

  resetButton = createButton('Reset Scene');
  resetButton.parent(uiDiv);
  resetButton.style('padding', '5px 10px');
  resetButton.style('background', '#f44336');
  resetButton.style('color', 'white');
  resetButton.style('border', 'none');
  resetButton.style('border-radius', '3px');
  resetButton.style('cursor', 'pointer');
  resetButton.style('margin-bottom', '10px');
  resetButton.style('width', '100%');
  resetButton.mousePressed(resetScene);

  const stiffnessLabel = createDiv(`Stiffness: ${simParams.stiffness}`);
  stiffnessLabel.parent(uiDiv);
  stiffnessLabel.style('margin-bottom', '5px');
  
  stiffnessSlider = createSlider(100, 50000, simParams.stiffness, 100);
  stiffnessSlider.parent(uiDiv);
  stiffnessSlider.style('width', '200px');
  stiffnessSlider.style('margin-bottom', '10px');
  stiffnessSlider.input(() => {
    simParams.stiffness = stiffnessSlider.value();
    stiffnessLabel.html(`Stiffness: ${simParams.stiffness}`);
    applyParamsToScene();
  });

  const iterationsLabel = createDiv(`Iterations: ${simParams.iterations}`);
  iterationsLabel.parent(uiDiv);
  iterationsLabel.style('margin-bottom', '5px');
  
  iterationsSlider = createSlider(1, 50, simParams.iterations, 1);
  iterationsSlider.parent(uiDiv);
  iterationsSlider.style('width', '200px');
  iterationsSlider.style('margin-bottom', '10px');
  iterationsSlider.input(() => {
    simParams.iterations = iterationsSlider.value();
    iterationsLabel.html(`Iterations: ${simParams.iterations}`);
  });

  const gravityLabel = createDiv(`Gravity: ${simParams.gravity / 500}`);
  gravityLabel.parent(uiDiv);
  gravityLabel.style('margin-bottom', '5px');
  
  gravitySlider = createSlider(0, 100, simParams.gravity / 500, 0.1);
  gravitySlider.parent(uiDiv);
  gravitySlider.style('width', '200px');
  gravitySlider.style('margin-bottom', '10px');
  gravitySlider.input(() => {
    simParams.gravity = gravitySlider.value() * 500;
    gravityLabel.html(`Gravity: ${simParams.gravity / 500}`);
  });

  const frictionLabel = createDiv(`Friction: ${simParams.friction}`);
  frictionLabel.parent(uiDiv);
  frictionLabel.style('margin-bottom', '5px');
  
  frictionSlider = createSlider(0, 1, simParams.friction, 0.01);
  frictionSlider.parent(uiDiv);
  frictionSlider.style('width', '200px');
  frictionSlider.style('margin-bottom', '10px');
  frictionSlider.input(() => {
    simParams.friction = frictionSlider.value();
    frictionLabel.html(`Friction: ${simParams.friction}`);
  });
  
  const groundLabel = createDiv(`Ground Y: ${-simParams.groundY}`);
    groundLabel.parent(uiDiv);
    groundSlider = createSlider(-1000, 0, -simParams.groundY, 1);
    groundSlider.parent(uiDiv);
    groundSlider.style('width', '200px');
    groundSlider.input(() => {
    simParams.groundY = -groundSlider.value();
    groundLabel.html(`Ground Y: ${-simParams.groundY}`);
  });

  uiDiv.mouseOver(() => { uiHovered = true; });
  uiDiv.mouseOut(() => { uiHovered = false; });

  return uiDiv;
}

function setScene(type)
{
  currentSceneType = type;

  scene1Button.style('background', type === 1 ? '#4CAF50' : '#555');
  scene2Button.style('background', type === 2 ? '#4CAF50' : '#555');
  scene3Button.style('background', type === 3 ? '#4CAF50' : '#555');
  
  resetScene();
}

function resetScene()
{
  scene = new Scene();

  switch(currentSceneType)
  {
    case 1:
    {
      const cube = new Cube(80, 80, 80, simParams.stiffness, 1.0);
      scene.addSoftBody(cube);
      let pinnedIdx = cube.vertexOffset + 3;
      scene.vertices[pinnedIdx].pinned = true;
      scene.vertices[pinnedIdx].w = 0;
      break;
    }
    
    case 2:
    {
      const ico = new Icosahedron(60, simParams.lambda, simParams.mu, 1.0);
      scene.addSoftBody(ico);
      break;
    }
    
    case 3: 
    {
      const cube = new Cube(60, 60, 60, simParams.stiffness, 1.0);
      scene.addSoftBody(cube);

      const offset = cube.vertexOffset;
      const verts = scene.vertices;

      const stretchIndices = [0, 3, 4, 7];

      const stretchAmount = 30;

      stretchIndices.forEach((idx, i) => {
        const v = verts[offset + idx];
        v.pinned = true;
        v.w = 0;

        switch(i) {
          case 0:
            v.x -= stretchAmount;
            v.z -= stretchAmount;
            break;
          case 1:
            v.x += stretchAmount;
            v.z -= stretchAmount;
            break;
          case 2:
            v.x -= stretchAmount;
            v.z += stretchAmount;
            break;
          case 3:
            v.x += stretchAmount;
            v.z += stretchAmount;
            break;
        }
      });

      for (let i = 0; i < cube.vertexCount; i++)
      {
        verts[offset + i].y += 40;
      }

      break;
    }
  }

  grabbedVertexIndex = -1;
  orbitEnabled = true;
}

function applyParamsToScene()
{
  if (!scene) return;

  scene.constraints.forEach(c => {
    if (c instanceof DistanceConstraint)
    {
      c.stiffness = simParams.stiffness;
    }
  });
}