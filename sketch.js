let scene = 0;

let mode0 = 0;
let q0, omega_body0;
let I_body0, I_inv0;
let L0_world_const;

let method1 = 0;
let x1, v1, q1, omega1;
let I_body1, I_inv1;
let m1 = 1.0;
let restLength = 1.0;
let stiffness = 10.0;
let frequencyHz = 0.7;
let omega_freq = 2.0 * Math.PI * frequencyHz;
let damping = 0.5;
let dampingRatio = 0.5;
let p_world_fixed;
let r_local1;

let method2 = 0;
let xA, vA, qA, omegaA;
let xB, vB, qB, omegaB;
let I_body2, I_inv2;
let m2 = 1.0;
let r_localA, r_localB;
let L0_2;
let constraint2;
let frequencyHz2 = 0.7;
let dampingRatio2 = 0.5;
let betaBaumgarte = 0.2;

let sceneSelect, modeSelect0, methodSelect1, methodSelect2;
let infoDiv;

function diag(v) {
  return [v[0],0,0, 0,v[1],0, 0,0,v[2]];
}

function multVecMatrix(v, A) {
  return [
    A[0]*v[0] + A[1]*v[1] + A[2]*v[2],
    A[3]*v[0] + A[4]*v[1] + A[5]*v[2],
    A[6]*v[0] + A[7]*v[1] + A[8]*v[2]
  ];
}

function cross(a, b) {
  return [a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]];
}

function vecLength(v) {
  return Math.sqrt(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]);
}

function vecNormalize(v) {
  let l = vecLength(v);
  if (l<1e-12) return [0,0,0];
  return [v[0]/l, v[1]/l, v[2]/l];
}

function skew(v) {
  return [0, -v[2], v[1], v[2], 0, -v[0], -v[1], v[0], 0];
}

function quatToMatrix(q) {
  let w = q[0], x = q[1], y = q[2], z = q[3];
  return [
    1-2*y*y-2*z*z, 2*x*y-2*w*z,   2*x*z+2*w*y,
    2*x*y+2*w*z,   1-2*x*x-2*z*z, 2*y*z-2*w*x,
    2*x*z-2*w*y,   2*y*z+2*w*x,   1-2*x*x-2*y*y
  ];
}

function quatMul(q1, q2) {
  return [
    q1[0]*q2[0] - q1[1]*q2[1] - q1[2]*q2[2] - q1[3]*q2[3],
    q1[0]*q2[1] + q1[1]*q2[0] + q1[2]*q2[3] - q1[3]*q2[2],
    q1[0]*q2[2] - q1[1]*q2[3] + q1[2]*q2[0] + q1[3]*q2[1],
    q1[0]*q2[3] + q1[1]*q2[2] - q1[2]*q2[1] + q1[3]*q2[0]
  ];
}

function quatConjugate(q) {
  return [q[0], -q[1], -q[2], -q[3]];
}

function quatRotate(q, v) {
  let qv = [0, v[0], v[1], v[2]];
  let qres = quatMul(quatMul(q, qv), quatConjugate(q));
  return [qres[1], qres[2], qres[3]];
}

function quatNormalize(q) {
  let len = Math.sqrt(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
  return q.map(v => v/len);
}

function invert3x3(m) {
  let a=m[0],b=m[1],c=m[2],d=m[3],e=m[4],f=m[5],g=m[6],h=m[7],i=m[8];
  let det = a*(e*i-f*h) - b*(d*i-f*g) + c*(d*h-e*g);
  if (Math.abs(det)<1e-12) return [1,0,0,0,1,0,0,0,1];
  let id = 1/det;
  return [
    (e*i-f*h)*id, (c*h-b*i)*id, (b*f-c*e)*id,
    (f*g-d*i)*id, (a*i-c*g)*id, (c*d-a*f)*id,
    (d*h-e*g)*id, (b*g-a*h)*id, (a*e-b*d)*id
  ];
}

function integrateQuaternion(q, omega, dt) {
  let wq = [0, omega[0], omega[1], omega[2]];
  let qdot = quatMul(wq, q);
  let s = 0.5*dt;
  let qn = [q[0]+s*qdot[0], q[1]+s*qdot[1], q[2]+s*qdot[2], q[3]+s*qdot[3]];
  return quatNormalize(qn);
}

function setup() {
  createCanvas(800, 600, WEBGL);
  let cam = createCamera();
  cam.setPosition(0, -4, 10);
  cam.lookAt(0, 0, 0);
  cam.perspective(PI/3, width/height, 0.01, 20000);
  setCamera(cam);

  I_body0 = [ (1*1+0.5*0.5)/12, (3*3+0.5*0.5)/12, (3*3+1*1)/12 ];
  I_inv0 = I_body0.map(v => 1/v);
  q0 = [1,0,0,0];
  omega_body0 = [0.15, 3.0, 0.0];
  L0_world_const = multVecMatrix(omega_body0, diag(I_body0));

  p_world_fixed = [0, 2, 0];
  r_local1 = [1.5, 0, 0];
  I_body1 = I_body0.slice();
  I_inv1 = I_inv0.slice();
  resetScene1();

  I_body2 = I_body0.slice();
  I_inv2 = I_inv0.slice();
  r_localA = [1.5, 0, 0];
  r_localB = [-1.5, 0, 0];
  resetScene2();

  sceneSelect = createSelect();
  sceneSelect.option('Эффект Джанибекова', 0);
  sceneSelect.option('Пружина', 1);
  sceneSelect.option('Два тела', 2);
  sceneSelect.selected(0);
  sceneSelect.changed(() => {
    scene = parseInt(sceneSelect.value());
    updateUI();
  });
  sceneSelect.position(10, 10);

  modeSelect0 = createSelect();
  modeSelect0.option('Глобальные (L=const)', 0);
  modeSelect0.option('Локальные без гиро', 1);
  modeSelect0.option('Явный гиро (E↑)', 2);
  modeSelect0.option('Неявный гиро (E↓)', 3);
  modeSelect0.selected(0);
  modeSelect0.changed(() => { mode0 = parseInt(modeSelect0.value()); resetScene0(); });
  modeSelect0.position(10, 35);

  methodSelect1 = createSelect();
  methodSelect1.option('Внешняя сила', 0);
  methodSelect1.option('Soft constraint', 1);
  methodSelect1.selected(0);
  methodSelect1.changed(() => { method1 = parseInt(methodSelect1.value()); resetScene1(); });
  methodSelect1.position(10, 35);
  methodSelect1.hide();

  methodSelect2 = createSelect();
  methodSelect2.option('XPBD', 0);
  methodSelect2.option('SI + Baumgarte', 1);
  methodSelect2.option('SI + NGS', 2);
  methodSelect2.option('SI + Soft', 3);
  methodSelect2.selected(0);
  methodSelect2.changed(() => { method2 = parseInt(methodSelect2.value()); resetScene2(); });
  methodSelect2.position(10, 35);
  methodSelect2.hide();

  infoDiv = createDiv('');
  infoDiv.position(10, 70);
  infoDiv.style('color', 'white');
  infoDiv.style('background', 'rgba(0,0,0,0.7)');
  infoDiv.style('padding', '8px');
  updateUI();
}

function resetScene0() {
  q0 = [1,0,0,0];
  omega_body0 = [0.15, 3.0, 0.0];
}
function resetScene1() {
  x1 = [0, 0.5, 0];
  v1 = [0, 0, 0];
  q1 = [1,0,0,0];
  omega1 = [0, 0, 0];
}
function resetScene2() {
  xA = [-2, 5, 2.0];
  vA = [0, 0, 0];
  qA = [1,0,0,0];
  omegaA = [0, 0, 0];

  xB = [1, -5, 0.0];
  vB = [0, 0, 0];
  qB = [1,0,0,0];
  omegaB = [0, 0, 0];

  L0_2 = 3.0;

  constraint2 = {
    compliance: 0.001,
    lambdaXPBD: 0,
    lambdaAccum: 0.0
  };
}

function updateUI() {
  if (scene === 0) {
    modeSelect0.show();
    methodSelect1.hide();
    methodSelect2.hide();
    resetScene0();
  } else if (scene === 1) {
    modeSelect0.hide();
    methodSelect1.show();
    methodSelect2.hide();
    resetScene1();
  } else {
    modeSelect0.hide();
    methodSelect1.hide();
    methodSelect2.show();
    resetScene2();
  }
}

function draw() {
  orbitControl();
  background(20);
  let dt = min(deltaTime / 1000, 0.05);

  if (scene === 0) {
    simulateScene0(dt);
    renderScene0();
  } else if (scene === 1) {
    simulateScene1(dt);
    renderScene1();
  } else {
    simulateScene2(dt);
    renderScene2();
  }
}

function simulateScene0(dt) {
  switch (mode0) {
    case 0: stepGlobal(dt); break;
    case 1: stepLocalNoGyro(dt); break;
    case 2: stepExplicitGyro(dt); break;
    case 3: stepImplicitGyro(dt); break;
  }
  let L_local = multVecMatrix(omega_body0, diag(I_body0));
  let R = quatToMatrix(q0);
  let L_world = multVecMatrix(L_local, R);
  let E = 0.5 * (I_body0[0]*omega_body0[0]*omega_body0[0] +
                 I_body0[1]*omega_body0[1]*omega_body0[1] +
                 I_body0[2]*omega_body0[2]*omega_body0[2]);
  let mn = ['Глобальные','Лок.б/гиро','Явный гиро','Неявный гиро'];
  infoDiv.html(`Режим: <b>${mn[mode0]}</b><br>Энергия: ${E.toFixed(5)}<br>L тек: (${L_world[0].toFixed(3)}, ${L_world[1].toFixed(3)}, ${L_world[2].toFixed(3)})<br>L нач: (${L0_world_const[0].toFixed(3)}, ${L0_world_const[1].toFixed(3)}, ${L0_world_const[2].toFixed(3)})`);
}

function renderScene0() {
  let R = quatToMatrix(q0);
  let L_local = multVecMatrix(omega_body0, diag(I_body0));
  let L_world = multVecMatrix(L_local, R);
  push();
  applyMatrix(R[0],R[1],R[2],0, R[3],R[4],R[5],0, R[6],R[7],R[8],0, 0,0,0,1);
  fill(100,200,255); noStroke();
  box(3,1,0.5);
  pop();
  drawArrow(L0_world_const, 'green');
  drawArrow(L_world, 'red');
}

function stepGlobal(dt) {
  let R = quatToMatrix(q0);
  let L_body = [0,0,0];
  for (let i = 0; i<3; i++) {
    L_body[i] = R[i]*L0_world_const[0] + R[3+i]*L0_world_const[1] + R[6+i]*L0_world_const[2];
  }
  omega_body0 = [I_inv0[0]*L_body[0], I_inv0[1]*L_body[1], I_inv0[2]*L_body[2]];
  let omega_world = multVecMatrix(omega_body0, R);
  q0 = integrateQuaternion(q0, omega_world, dt);
}

function stepLocalNoGyro(dt) {
  let R = quatToMatrix(q0);
  let omega_world = multVecMatrix(omega_body0, R);
  q0 = integrateQuaternion(q0, omega_world, dt);
}

function stepExplicitGyro(dt) {
  let omega_old = omega_body0.slice();
  let R = quatToMatrix(q0);
  let omega_world = multVecMatrix(omega_old, R);
  q0 = integrateQuaternion(q0, omega_world, dt);
  let L_body = [I_body0[0]*omega_old[0], I_body0[1]*omega_old[1], I_body0[2]*omega_old[2]];
  let torque = cross(omega_old, L_body).map(v => -v);
  omega_body0[0] += dt * I_inv0[0] * torque[0];
  omega_body0[1] += dt * I_inv0[1] * torque[1];
  omega_body0[2] += dt * I_inv0[2] * torque[2];
}

function stepImplicitGyro(dt) {
  let omega_old = omega_body0.slice();
  let R = quatToMatrix(q0);
  let omega_world = multVecMatrix(omega_old, R);
  q0 = integrateQuaternion(q0, omega_world, dt);
  const I = I_body0;
  const I_diag = diag(I);
  const Iw0 = [I[0]*omega_old[0], I[1]*omega_old[1], I[2]*omega_old[2]];
  let wp = omega_old.slice();
  for (let iter=0; iter<5; iter++) {
    const Iwp = [I[0]*wp[0], I[1]*wp[1], I[2]*wp[2]];
    const crossTerm = cross(wp, Iwp);
    const f = [Iwp[0]-Iw0[0]+dt*crossTerm[0], Iwp[1]-Iw0[1]+dt*crossTerm[1], Iwp[2]-Iw0[2]+dt*crossTerm[2]];
    const Wx = skew(wp), IWx = skew(Iwp);
    const WI = [Wx[0]*I[0],Wx[1]*I[1],Wx[2]*I[2], Wx[3]*I[0],Wx[4]*I[1],Wx[5]*I[2], Wx[6]*I[0],Wx[7]*I[1],Wx[8]*I[2]];
    const J = [
      I_diag[0]+dt*(WI[0]-IWx[0]),I_diag[1]+dt*(WI[1]-IWx[1]),I_diag[2]+dt*(WI[2]-IWx[2]),
      I_diag[3]+dt*(WI[3]-IWx[3]),I_diag[4]+dt*(WI[4]-IWx[4]),I_diag[5]+dt*(WI[5]-IWx[5]),
      I_diag[6]+dt*(WI[6]-IWx[6]),I_diag[7]+dt*(WI[7]-IWx[7]),I_diag[8]+dt*(WI[8]-IWx[8])
    ];
    const Jinv = invert3x3(J);
    const dW = multVecMatrix([-f[0],-f[1],-f[2]], Jinv);
    wp = [wp[0]+dW[0], wp[1]+dW[1], wp[2]+dW[2]];
    if (dW[0]*dW[0]+dW[1]*dW[1]+dW[2]*dW[2] < 1e-12) break;
  }
  omega_body0 = wp;
}

function simulateScene1(dt) {
  let R = quatToMatrix(q1);
  let p_body = [
    x1[0] + (R[0]*r_local1[0] + R[1]*r_local1[1] + R[2]*r_local1[2]),
    x1[1] + (R[3]*r_local1[0] + R[4]*r_local1[1] + R[5]*r_local1[2]),
    x1[2] + (R[6]*r_local1[0] + R[7]*r_local1[1] + R[8]*r_local1[2])
  ];
  let dx = [p_body[0]-p_world_fixed[0], p_body[1]-p_world_fixed[1], p_body[2]-p_world_fixed[2]];
  let dist = Math.sqrt(dx[0]*dx[0]+dx[1]*dx[1]+dx[2]*dx[2]);
  let ndir = dist < 1e-6 ? [0,1,0] : [dx[0]/dist, dx[1]/dist, dx[2]/dist];

  if (method1 === 0) {
    let v_body = [
      v1[0] + (omega1[1]*(R[2]*r_local1[0]+R[5]*r_local1[1]+R[8]*r_local1[2]) - omega1[2]*(R[1]*r_local1[0]+R[4]*r_local1[1]+R[7]*r_local1[2])),
      v1[1] + (omega1[2]*(R[0]*r_local1[0]+R[3]*r_local1[1]+R[6]*r_local1[2]) - omega1[0]*(R[2]*r_local1[0]+R[5]*r_local1[1]+R[8]*r_local1[2])),
      v1[2] + (omega1[0]*(R[1]*r_local1[0]+R[4]*r_local1[1]+R[7]*r_local1[2]) - omega1[1]*(R[0]*r_local1[0]+R[3]*r_local1[1]+R[6]*r_local1[2]))
    ];
    let vrel = v_body[0]*ndir[0] + v_body[1]*ndir[1] + v_body[2]*ndir[2];
    let forceMag = -stiffness*(dist - restLength) - damping*vrel;
    let Fs = [forceMag*ndir[0], forceMag*ndir[1], forceMag*ndir[2]];
    let Fg = [0, -9.8*m1, 0];
    let Ftotal = [Fs[0]+Fg[0], Fs[1]+Fg[1], Fs[2]+Fg[2]];
    let r_world = multVecMatrix(r_local1, R);
    let tau = cross(r_world, Fs);
    let invMass = 1.0/m1;
    v1[0] += dt * invMass * Ftotal[0];
    v1[1] += dt * invMass * Ftotal[1];
    v1[2] += dt * invMass * Ftotal[2];
    let Iworld_inv = multMatrix3x3(diag(I_inv1), R, true);
    let dw = multVecMatrix(tau, Iworld_inv);
    omega1[0] += dt * dw[0];
    omega1[1] += dt * dw[1];
    omega1[2] += dt * dw[2];
    x1[0] += dt * v1[0]; x1[1] += dt * v1[1]; x1[2] += dt * v1[2];
    q1 = integrateQuaternion(q1, omega1, dt);
  } else {
    let h = dt;
    let r_world = multVecMatrix(r_local1, R);
    let p_body = [x1[0] + r_world[0], x1[1] + r_world[1], x1[2] + r_world[2]];
    let dx = [p_body[0]-p_world_fixed[0], p_body[1]-p_world_fixed[1], p_body[2]-p_world_fixed[2]];
    let dist = Math.sqrt(dx[0]*dx[0]+dx[1]*dx[1]+dx[2]*dx[2]);
    let ndir = dist < 1e-9 ? [0,1,0] : [dx[0]/dist, dx[1]/dist, dx[2]/dist];
    let r = r_world;
    let rxn = cross(r, ndir);
    let Jv = [ndir[0], ndir[1], ndir[2]];
    let Jw = [rxn[0], rxn[1], rxn[2]];
    let C = dist - restLength;
    let invMass = 1.0/m1;
    let Iworld_inv = multMatrix3x3(diag(I_inv1), R, true);
    let Iinv_rxn = multVecMatrix(rxn, Iworld_inv);
    let A = invMass + (rxn[0]*Iinv_rxn[0] + rxn[1]*Iinv_rxn[1] + rxn[2]*Iinv_rxn[2]);
    let effectiveMass = 1.0/A;
    let k = effectiveMass * omega_freq * omega_freq;
    let c = 2.0 * effectiveMass * omega_freq * dampingRatio;
    let denom = c + h * k;
    let gamma = 1.0 / denom;
    let beta = (h * k) / denom;
    let Fext_v = [0, -9.8 * m1, 0];
    let Fext_w = [0, 0, 0];
    let JV = Jv[0]*v1[0] + Jv[1]*v1[1] + Jv[2]*v1[2] + Jw[0]*omega1[0] + Jw[1]*omega1[1] + Jw[2]*omega1[2];
    let MinvF_v = [Fext_v[0] * invMass, Fext_v[1] * invMass, Fext_v[2] * invMass];
    let MinvF_w = multVecMatrix(Fext_w, Iworld_inv);
    let JMinvF = Jv[0]*MinvF_v[0] + Jv[1]*MinvF_v[1] + Jv[2]*MinvF_v[2] + Jw[0]*MinvF_w[0] + Jw[1]*MinvF_w[1] + Jw[2]*MinvF_w[2];
    let rhs = -JV - h * JMinvF - (beta / h) * C;
    let lambda = 0;
    if (Math.abs(h * A + gamma) > 1e-12) lambda = rhs / (h * A + gamma);
    let totalForce_v = [Jv[0] * lambda + Fext_v[0], Jv[1] * lambda + Fext_v[1], Jv[2] * lambda + Fext_v[2]];
    let totalForce_w = [Jw[0] * lambda + Fext_w[0], Jw[1] * lambda + Fext_w[1], Jw[2] * lambda + Fext_w[2]];
    v1[0] += h * totalForce_v[0] * invMass;
    v1[1] += h * totalForce_v[1] * invMass;
    v1[2] += h * totalForce_v[2] * invMass;
    let dw = multVecMatrix(totalForce_w, Iworld_inv);
    omega1[0] += h * dw[0];
    omega1[1] += h * dw[1];
    omega1[2] += h * dw[2];
    x1[0] += h * v1[0]; x1[1] += h * v1[1]; x1[2] += h * v1[2];
    q1 = integrateQuaternion(q1, omega1, h);
  }
}

function renderScene1() {
  let R = quatToMatrix(q1);
  let p_body = [x1[0] + (R[0]*r_local1[0] + R[1]*r_local1[1] + R[2]*r_local1[2]),
                x1[1] + (R[3]*r_local1[0] + R[4]*r_local1[1] + R[5]*r_local1[2]),
                x1[2] + (R[6]*r_local1[0] + R[7]*r_local1[1] + R[8]*r_local1[2])];
  push(); translate(x1[0], x1[1], x1[2]);
  applyMatrix(R[0], R[3], R[6], 0, R[1], R[4], R[7], 0, R[2], R[5], R[8], 0, 0,0,0,1);
  fill(100,200,255,200); noStroke(); box(3,1,0.5);
  pop();
  drawSpring(p_world_fixed, p_body, 12, 0.2);
  push(); noStroke(); fill(255,0,0); translate(p_body[0],p_body[1],p_body[2]); sphere(0.1); pop();
  push(); noStroke(); fill(0,255,0); translate(p_world_fixed[0],p_world_fixed[1],p_world_fixed[2]); sphere(0.1); pop();
  let dist = vecLength([p_body[0]-p_world_fixed[0], p_body[1]-p_world_fixed[1], p_body[2]-p_world_fixed[2]]);
  infoDiv.html(`Метод: <b>${method1===0?'Внешняя сила':'Soft constraint'}</b><br>Расстояние: ${dist.toFixed(3)} (L0=${restLength})<br>ЦМ: (${x1[0].toFixed(2)}, ${x1[1].toFixed(2)}, ${x1[2].toFixed(2)})`);
}

function worldPoint(x, q, rLocal) {
  let rWorld = quatRotate(q, rLocal);
  return [x[0]+rWorld[0], x[1]+rWorld[1], x[2]+rWorld[2]];
}

function integrateImplicitGyro(omega, I_body, I_inv, dt) {
  let wp = omega.slice();
  let I = I_body;
  let Iw0 = [I[0]*omega[0], I[1]*omega[1], I[2]*omega[2]];
  let I_diag = diag(I);
  for (let iter=0; iter<5; iter++) {
    let Iwp = [I[0]*wp[0], I[1]*wp[1], I[2]*wp[2]];
    let crossTerm = cross(wp, Iwp);
    let f = [Iwp[0]-Iw0[0]+dt*crossTerm[0], Iwp[1]-Iw0[1]+dt*crossTerm[1], Iwp[2]-Iw0[2]+dt*crossTerm[2]];
    let Wx = skew(wp), IWx = skew(Iwp);
    let WI = [Wx[0]*I[0],Wx[1]*I[1],Wx[2]*I[2], Wx[3]*I[0],Wx[4]*I[1],Wx[5]*I[2], Wx[6]*I[0],Wx[7]*I[1],Wx[8]*I[2]];
    let J = [
      I_diag[0]+dt*(WI[0]-IWx[0]), I_diag[1]+dt*(WI[1]-IWx[1]), I_diag[2]+dt*(WI[2]-IWx[2]),
      I_diag[3]+dt*(WI[3]-IWx[3]), I_diag[4]+dt*(WI[4]-IWx[4]), I_diag[5]+dt*(WI[5]-IWx[5]),
      I_diag[6]+dt*(WI[6]-IWx[6]), I_diag[7]+dt*(WI[7]-IWx[7]), I_diag[8]+dt*(WI[8]-IWx[8])
    ];
    let Jinv = invert3x3(J);
    let dW = multVecMatrix([-f[0],-f[1],-f[2]], Jinv);
    wp = [wp[0]+dW[0], wp[1]+dW[1], wp[2]+dW[2]];
    if (dW[0]*dW[0]+dW[1]*dW[1]+dW[2]*dW[2] < 1e-12) break;
  }
  return wp;
}

function simulateScene2(dt) {
  if (method2 === 0) stepXPBD(dt);
  else if (method2 === 1) stepSI_Baumgarte(dt);
  else if (method2 === 2) stepSI_NGS(dt);
  else if (method2 === 3) stepSI_Soft(dt);
}

function applyVelocityImpulse(body, impulse, rWorld) {
  body.v[0] += impulse[0] * body.invM;
  body.v[1] += impulse[1] * body.invM;
  body.v[2] += impulse[2] * body.invM;
  let I_inv_vec = body.I_inv;
  let R = quatToMatrix(body.q);
  let I_inv_world = multMatrix3x3(diag(I_inv_vec), R, true);
  let dw = multVecMatrix(cross(rWorld, impulse), I_inv_world);
  body.w[0] += dw[0];
  body.w[1] += dw[1];
  body.w[2] += dw[2];
}

function applyPositionCorrection(body, correction, rWorld) {
  body.x[0] += correction[0] * body.invM;
  body.x[1] += correction[1] * body.invM;
  body.x[2] += correction[2] * body.invM;
  let I_inv_vec = body.I_inv;
  let R = quatToMatrix(body.q);
  let I_inv_world = multMatrix3x3(diag(I_inv_vec), R, true);
  let p = correction;
  let dw = multVecMatrix(cross(rWorld, p), I_inv_world);
  let qd = [0, dw[0]*0.5, dw[1]*0.5, dw[2]*0.5];
  let res = quatMul(qd, body.q);
  let newQ = quatNormalize([body.q[0]+res[0], body.q[1]+res[1], body.q[2]+res[2], body.q[3]+res[3]]);
  body.q[0] = newQ[0];
  body.q[1] = newQ[1];
  body.q[2] = newQ[2];
  body.q[3] = newQ[3];
}

function stepXPBD(dt) {
  let numSubsteps = 4;
  let subDt = dt / numSubsteps;
  for (let s = 0; s < numSubsteps; s++) {
    let prevXA = xA.slice(), prevQA = qA.slice();
    let prevXB = xB.slice(), prevQB = qB.slice();
    xA[0] += vA[0]*subDt; xA[1] += vA[1]*subDt; xA[2] += vA[2]*subDt;
    qA = integrateQuaternion(qA, omegaA, subDt);
    xB[0] += vB[0]*subDt; xB[1] += vB[1]*subDt; xB[2] += vB[2]*subDt;
    qB = integrateQuaternion(qB, omegaB, subDt);
    constraint2.lambdaXPBD = 0;
    for (let it = 0; it < 2; it++) {
      xpbdSolve(subDt);
    }
    vA = [(xA[0]-prevXA[0])/subDt, (xA[1]-prevXA[1])/subDt, (xA[2]-prevXA[2])/subDt];
    vB = [(xB[0]-prevXB[0])/subDt, (xB[1]-prevXB[1])/subDt, (xB[2]-prevXB[2])/subDt];

    omegaA = angularVelocityFromQuat(prevQA, qA, subDt);
    omegaB = angularVelocityFromQuat(prevQB, qB, subDt);
  }
}

function xpbdSolve(subDt) {
  let pA = worldPoint(xA, qA, r_localA);
  let pB = worldPoint(xB, qB, r_localB);
  let dx = [pB[0]-pA[0], pB[1]-pA[1], pB[2]-pA[2]];

  let dist = vecLength(dx);
  if (dist < 1e-9) return;

  let n = [dx[0]/dist, dx[1]/dist, dx[2]/dist];
  let C = L0_2 - dist;

  let rA = quatRotate(qA, r_localA);
  let rB = quatRotate(qB, r_localB);
  let rAxn = cross(rA, n);
  let rBxn = cross(rB, n);
  let I_invA = diag(I_inv2);
  let I_invB = diag(I_inv2);
  let RA = quatToMatrix(qA), RB = quatToMatrix(qB);
  let I_invA_w = multMatrix3x3(I_invA, RA, true);
  let I_invB_w = multMatrix3x3(I_invB, RB, true);

  let w1 = 1/m2 + dotVec( multVecMatrix(rAxn, I_invA_w), rAxn );
  let w2 = 1/m2 + dotVec( multVecMatrix(rBxn, I_invB_w), rBxn );

  let alpha_tilde = constraint2.compliance / (subDt*subDt);
  let dl = -(C + alpha_tilde * constraint2.lambdaXPBD) / (w1 + w2 + alpha_tilde);
  constraint2.lambdaXPBD += dl;
  let pVec = [dl*n[0], dl*n[1], dl*n[2]];

  xA[0] += pVec[0]/m2; xA[1] += pVec[1]/m2; xA[2] += pVec[2]/m2;
  xB[0] -= pVec[0]/m2; xB[1] -= pVec[1]/m2; xB[2] -= pVec[2]/m2;

  qA = quatAddVec(qA, multVecMatrix(cross(rA, pVec), I_invA_w));
  qB = quatAddVec(qB, multVecMatrix(cross(rB, pVec).map(v=>-v), I_invB_w));
}

function dotVec(a, b) { return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]; }

function quatAddVec(q, omegaVec) {
  let qd = [0, omegaVec[0]*0.5, omegaVec[1]*0.5, omegaVec[2]*0.5];
  let res = quatMul(qd, q);
  return quatNormalize([q[0]+res[0], q[1]+res[1], q[2]+res[2], q[3]+res[3]]);
}

function angularVelocityFromQuat(prevQ, newQ, dt) {
  let dq = quatMul(newQ, quatConjugate(prevQ));
  if (dq[0] < 0) dq = dq.map(v=>-v);
  let angle = 2 * Math.acos(Math.min(1, dq[0]));
  if (angle < 1e-9) return [0,0,0];
  let axis = [dq[1], dq[2], dq[3]];
  let len = vecLength(axis);
  if (len < 1e-9) return [0,0,0];
  axis = [axis[0]/len, axis[1]/len, axis[2]/len];
  return [axis[0]*angle/dt, axis[1]*angle/dt, axis[2]*angle/dt];
}

function stepSI_Baumgarte(dt) {
  omegaA = integrateImplicitGyro(omegaA, I_body2, I_inv2, dt);
  omegaB = integrateImplicitGyro(omegaB, I_body2, I_inv2, dt);
  constraint2.lambdaAccum = 0;
  let iterations = 5;
  for (let it = 0; it < iterations; it++) {
    solveVelocityConstraint(dt, betaBaumgarte / dt, 0);
  }
  xA[0] += dt*vA[0]; xA[1] += dt*vA[1]; xA[2] += dt*vA[2];
  xB[0] += dt*vB[0]; xB[1] += dt*vB[1]; xB[2] += dt*vB[2];
  qA = integrateQuaternion(qA, omegaA, dt);
  qB = integrateQuaternion(qB, omegaB, dt);
}

function stepSI_NGS(dt) {
  omegaA = integrateImplicitGyro(omegaA, I_body2, I_inv2, dt);
  omegaB = integrateImplicitGyro(omegaB, I_body2, I_inv2, dt);

  constraint2.lambdaAccum = 0;
  for (let it = 0; it < 5; it++) {
    solveVelocityConstraint(dt, 0, 0);
  }

  xA[0] += dt*vA[0]; xA[1] += dt*vA[1]; xA[2] += dt*vA[2];
  xB[0] += dt*vB[0]; xB[1] += dt*vB[1]; xB[2] += dt*vB[2];
  qA = integrateQuaternion(qA, omegaA, dt);
  qB = integrateQuaternion(qB, omegaB, dt);

  for (let it = 0; it < 2; it++) {
    solvePositionConstraint();
  }
}

function stepSI_Soft(dt) {
  omegaA = integrateImplicitGyro(omegaA, I_body2, I_inv2, dt);
  omegaB = integrateImplicitGyro(omegaB, I_body2, I_inv2, dt);

  let pA = worldPoint(xA, qA, r_localA);
  let pB = worldPoint(xB, qB, r_localB);
  let dx = [pB[0]-pA[0], pB[1]-pA[1], pB[2]-pA[2]];
  let dist = vecLength(dx);
  if (dist < 1e-9) dist = 1e-9;
  let n = [dx[0]/dist, dx[1]/dist, dx[2]/dist];
  let rA = quatRotate(qA, r_localA);
  let rB = quatRotate(qB, r_localB);
  let rAxn = cross(rA, n);
  let rBxn = cross(rB, n);
  let RA = quatToMatrix(qA), RB = quatToMatrix(qB);
  let I_invA_w = multMatrix3x3(diag(I_inv2), RA, true);
  let I_invB_w = multMatrix3x3(diag(I_inv2), RB, true);
  let w1 = 1/m2 + dotVec( multVecMatrix(rAxn, I_invA_w), rAxn );
  let w2 = 1/m2 + dotVec( multVecMatrix(rBxn, I_invB_w), rBxn );
  let A = w1 + w2;
  let effectiveMass = 1/A;
  let omegaFreq = 2*Math.PI*frequencyHz2;
  let k = effectiveMass * omegaFreq * omegaFreq;
  let c = 2 * effectiveMass * omegaFreq * dampingRatio2;
  let denom = c + dt * k;
  let gamma = 1/denom;
  let beta = (dt * k)/denom;

  constraint2.lambdaAccum = 0;
  for (let it = 0; it < 5; it++) {
    solveVelocityConstraintSoft(dt, beta, gamma);
  }

  xA[0] += dt*vA[0]; xA[1] += dt*vA[1]; xA[2] += dt*vA[2];
  xB[0] += dt*vB[0]; xB[1] += dt*vB[1]; xB[2] += dt*vB[2];
  qA = integrateQuaternion(qA, omegaA, dt);
  qB = integrateQuaternion(qB, omegaB, dt);
}

function solveVelocityConstraint(dt, biasFactor, softGamma) {
  let pA = worldPoint(xA, qA, r_localA);
  let pB = worldPoint(xB, qB, r_localB);
  let dx = [pB[0]-pA[0], pB[1]-pA[1], pB[2]-pA[2]];
  let dist = vecLength(dx);
  if (dist < 1e-9) return;
  let n = [dx[0]/dist, dx[1]/dist, dx[2]/dist];
  let C = dist - L0_2;
  let rA = quatRotate(qA, r_localA);
  let rB = quatRotate(qB, r_localB);
  let rAxn = cross(rA, n);
  let rBxn = cross(rB, n);
  let RA = quatToMatrix(qA), RB = quatToMatrix(qB);
  let I_invA_w = multMatrix3x3(diag(I_inv2), RA, true);
  let I_invB_w = multMatrix3x3(diag(I_inv2), RB, true);
  let w1 = 1/m2 + dotVec( multVecMatrix(rAxn, I_invA_w), rAxn );
  let w2 = 1/m2 + dotVec( multVecMatrix(rBxn, I_invB_w), rBxn );
  let A = w1 + w2;

  let vRelA = [vA[0] + cross(omegaA, rA)[0], vA[1] + cross(omegaA, rA)[1], vA[2] + cross(omegaA, rA)[2]];
  let vRelB = [vB[0] + cross(omegaB, rB)[0], vB[1] + cross(omegaB, rB)[1], vB[2] + cross(omegaB, rB)[2]];
  let JV = dotVec(n, vRelB) - dotVec(n, vRelA);
  let bias = biasFactor * C;
  let denom = A + softGamma;
  let delta_lambda = -(JV + bias) / denom;

  let lambdaOld = constraint2.lambdaAccum;
  constraint2.lambdaAccum += delta_lambda;
  let impulse = [delta_lambda*n[0], delta_lambda*n[1], delta_lambda*n[2]];

  applyVelocityImpulse({v: vA, w: omegaA, invM: 1/m2, I_inv: I_inv2, q: qA}, [-impulse[0],-impulse[1],-impulse[2]], rA);
  applyVelocityImpulse({v: vB, w: omegaB, invM: 1/m2, I_inv: I_inv2, q: qB}, impulse, rB);
}

function solveVelocityConstraintSoft(dt, beta, gamma) {
  solveVelocityConstraint(dt, beta/dt, gamma);
}

function solvePositionConstraint() {
  let pA = worldPoint(xA, qA, r_localA);
  let pB = worldPoint(xB, qB, r_localB);
  let dx = [pB[0]-pA[0], pB[1]-pA[1], pB[2]-pA[2]];
  let dist = vecLength(dx);
  if (dist < 1e-9) return;
  let n = [dx[0]/dist, dx[1]/dist, dx[2]/dist];
  let C = dist - L0_2;
  let rA = quatRotate(qA, r_localA);
  let rB = quatRotate(qB, r_localB);
  let rAxn = cross(rA, n);
  let rBxn = cross(rB, n);
  let RA = quatToMatrix(qA), RB = quatToMatrix(qB);
  let I_invA_w = multMatrix3x3(diag(I_inv2), RA, true);
  let I_invB_w = multMatrix3x3(diag(I_inv2), RB, true);
  let w1 = 1/m2 + dotVec( multVecMatrix(rAxn, I_invA_w), rAxn );
  let w2 = 1/m2 + dotVec( multVecMatrix(rBxn, I_invB_w), rBxn );
  let A = w1 + w2;
  let correction = -(C / A);
  let pVec = [correction*n[0], correction*n[1], correction*n[2]];

  applyPositionCorrection({x: xA, q: qA, invM: 1/m2, I_inv: I_inv2}, [-pVec[0],-pVec[1],-pVec[2]], rA);
  applyPositionCorrection({x: xB, q: qB, invM: 1/m2, I_inv: I_inv2}, pVec, rB);
}

function renderScene2() {
  renderBody(xA, qA, [100,200,255]);
  renderBody(xB, qB, [255,200,100]);
  let pA = worldPoint(xA, qA, r_localA);
  let pB = worldPoint(xB, qB, r_localB);
  drawSpring(pA, pB, 12, 0.15);
  push(); fill(255,0,0); noStroke(); translate(pA[0],pA[1],pA[2]); sphere(0.1); pop();
  push(); fill(255,0,0); noStroke(); translate(pB[0],pB[1],pB[2]); sphere(0.1); pop();
  let dist = vecLength([pB[0]-pA[0], pB[1]-pA[1], pB[2]-pA[2]]);
  let names = ['XPBD','SI+Baumgarte','SI+NGS','SI+Soft'];
  infoDiv.html(`Метод: <b>${names[method2]}</b><br>Расстояние: ${dist.toFixed(3)} (L0=${L0_2.toFixed(3)})<br>Ошибка: ${Math.abs(dist-L0_2).toFixed(4)}`);
}

function renderBody(x, q, col) {
  push(); translate(x[0],x[1],x[2]);
  let R = quatToMatrix(q);
  applyMatrix(R[0],R[3],R[6],0, R[1],R[4],R[7],0, R[2],R[5],R[8],0, 0,0,0,1);
  fill(col[0],col[1],col[2],200); noStroke();
  box(3,1,0.5);
  pop();
}

function drawSpring(p1, p2, coils, radius) {
  let dir = [p2[0]-p1[0], p2[1]-p1[1], p2[2]-p1[2]];
  let len = vecLength(dir);
  if (len < 0.001) return;
  let axis = [dir[0]/len, dir[1]/len, dir[2]/len];
  let perp1 = Math.abs(axis[0])<0.9 ? [0,1,0] : [1,0,0];
  let u = cross(axis, perp1);
  u = vecNormalize(u);
  let v = cross(axis, u);
  stroke(255); strokeWeight(0.08); noFill();
  beginShape();
  let steps = coils*20;
  for (let i=0; i<=steps; i++) {
    let t = i/steps;
    let alpha = 2*PI*coils*t;
    let offset = [radius*(Math.cos(alpha)*u[0]+Math.sin(alpha)*v[0]),
                  radius*(Math.cos(alpha)*u[1]+Math.sin(alpha)*v[1]),
                  radius*(Math.cos(alpha)*u[2]+Math.sin(alpha)*v[2])];
    let pt = [p1[0]+t*dir[0]+offset[0], p1[1]+t*dir[1]+offset[1], p1[2]+t*dir[2]+offset[2]];
    vertex(pt[0], pt[1], pt[2]);
  }
  endShape();
}

function drawArrow(vec, colStr) {
  let s = 1;
  let endX = vec[0]*s, endY = vec[1]*s, endZ = vec[2]*s;
  push();
  stroke(colStr); strokeWeight(s/30);
  line(0,0,0, endX,endY,endZ);
  noStroke(); fill(colStr);
  translate(endX,endY,endZ); sphere(s/40);
  pop();
}

function multMatrix3x3(diagMat, R, transposeR) {
  let d = [diagMat[0], diagMat[4], diagMat[8]];
  let r = R;
  let rd00 = r[0]*d[0], rd01 = r[1]*d[1], rd02 = r[2]*d[2];
  let rd10 = r[3]*d[0], rd11 = r[4]*d[1], rd12 = r[5]*d[2];
  let rd20 = r[6]*d[0], rd21 = r[7]*d[1], rd22 = r[8]*d[2];
  return [
    rd00*r[0] + rd01*r[1] + rd02*r[2],
    rd00*r[3] + rd01*r[4] + rd02*r[5],
    rd00*r[6] + rd01*r[7] + rd02*r[8],
    rd10*r[0] + rd11*r[1] + rd12*r[2],
    rd10*r[3] + rd11*r[4] + rd12*r[5],
    rd10*r[6] + rd11*r[7] + rd12*r[8],
    rd20*r[0] + rd21*r[1] + rd22*r[2],
    rd20*r[3] + rd21*r[4] + rd22*r[5],
    rd20*r[6] + rd21*r[7] + rd22*r[8]
  ];
}