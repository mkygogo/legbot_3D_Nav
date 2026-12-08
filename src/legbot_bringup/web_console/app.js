'use strict';

const ui = Object.fromEntries([...document.querySelectorAll('[id]')].map(el => [el.id, el]));
const robotPreview = new RobotPreview(ui['robot-panel'], ui['robot-preview'], ui['robot-model-status']);
let renderer;
try {
  renderer = new THREE.WebGLRenderer({ antialias: false, powerPreference: 'high-performance' });
} catch (error) {
  ui.viewport.classList.add('error');
  ui.viewport.textContent = '浏览器无法启动 WebGL，请启用硬件加速。';
  ui.status.textContent = '地图不可用';
  throw error;
}

renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.7));
ui.viewport.append(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0b1621);
const camera = new THREE.PerspectiveCamera(52, 1, 0.04, 240);
const center = new THREE.Vector3();
const orbitRadius = 8;
const overheadRadius = 15;
const orbit = new THREE.Spherical(orbitRadius, 0.82, 0.47);
const overhead = new THREE.Spherical(overheadRadius, 0.012, 0);
let spherical = orbit;
const fpsPosition = new THREE.Vector3();
const fpsTarget = new THREE.Vector3();
let fpsYaw = 0;
let fpsPitch = 0;
const gridSize = 32;
const grid = new THREE.GridHelper(gridSize, gridSize, 0x35596c, 0x1d3546);
grid.visible = false;
scene.add(grid);
const robot = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0),
  new THREE.Vector3(), 0.85, 0x61eee2, 0.30, 0.24);
robot.visible = false;
scene.add(robot);

const goal = new THREE.Group();
const ring = new THREE.Mesh(new THREE.RingGeometry(0.22, 0.31, 36),
  new THREE.MeshBasicMaterial({ color: 0xffba70, side: THREE.DoubleSide }));
ring.rotation.x = -Math.PI / 2;
goal.add(ring);
goal.add(new THREE.Mesh(new THREE.SphereGeometry(0.085, 12, 8),
  new THREE.MeshBasicMaterial({ color: 0xffba70 })));
goal.visible = false;
scene.add(goal);

const pathGeometry = new THREE.BufferGeometry();
const pathAttribute = new THREE.BufferAttribute(new Float32Array(300 * 3), 3);
pathGeometry.setAttribute('position', pathAttribute);
pathGeometry.setDrawRange(0, 0);
const pathLine = new THREE.Line(pathGeometry, new THREE.LineBasicMaterial({ color: 0xa8b7ff }));
pathLine.frustumCulled = false;
scene.add(pathLine);

const measureGeometry = new THREE.BufferGeometry();
const measurePositions = new THREE.BufferAttribute(new Float32Array(6), 3);
measureGeometry.setAttribute('position', measurePositions);
const measureLine = new THREE.Line(measureGeometry,
  new THREE.LineBasicMaterial({ color: 0xedc7ff, depthTest: false, depthWrite: false }));
measureLine.frustumCulled = false;
measureLine.renderOrder = 3;
measureLine.visible = false;
scene.add(measureLine);
const measurePoints = [];
const measureMarkers = [ui['measure-a'], ui['measure-b']];
const projectedPoint = new THREE.Vector3();
let measuring = false;

const frames = [];
const rgbFrames = [];
const occupancyCellSize = 0.096;
let occupancyMesh = null;
let occupancySeq = 0;
const historyVoxelSize = 0.12;
const historyLimit = 400000;
let history = null;
const ray = new THREE.Raycaster();
const up = new THREE.Vector3(0, 1, 0);
const floor = new THREE.Plane();
ray.params.Points.threshold = 0.10;
const directions = new THREE.Vector3();
const pointer = new THREE.Vector2();
const cameraKeys = new Set(['KeyW', 'KeyA', 'KeyS', 'KeyD', 'KeyQ', 'KeyE']);
const driveButtons = [...ui['drive-controls'].querySelectorAll('button')];
const pressed = new Set();
const keyboardRight = new THREE.Vector3();
const keyboardMove = new THREE.Vector3();
let movementFrame = 0;
let movementTime = 0;
let state;
let connected = false;
let sending = false;
let viewMode = 'orbit';
let initialFocus = false;
let pending = null;
let lastPick = null;
let drag = null;
let cloudSeq = 0;
let rgbSeq = 0;
let cameraSequence = 0;
let cameraUrl = null;
let cameraLive = false;
let headDrag = null;
let headTarget = null;
let headSending = false;
let headTimer = 0;
let headError = false;
let driveInput = null;
let driveSending = false;
let driveStop = false;
let driveTimer = 0;

function world(out, xyz) {
  return out.set(xyz[0], xyz[2], -xyz[1]);
}

function adjustCamera() {
  if (viewMode === 'fps') {
    const horizontal = Math.cos(fpsPitch);
    fpsTarget.set(horizontal * Math.cos(fpsYaw), Math.sin(fpsPitch), -horizontal * Math.sin(fpsYaw));
    camera.position.copy(fpsPosition);
    camera.lookAt(fpsTarget.add(fpsPosition));
    return;
  }
  camera.position.setFromSpherical(spherical).add(center);
  camera.lookAt(center);
}

function moveCamera(now) {
  movementFrame = 0;
  if (!pressed.size) return;
  const elapsed = Math.min(0.05, (now - movementTime) / 1000);
  movementTime = now;
  const right = Number(pressed.has('KeyD')) - Number(pressed.has('KeyA'));
  const ahead = Number(pressed.has('KeyW')) - Number(pressed.has('KeyS'));
  const rise = Number(pressed.has('KeyE')) - Number(pressed.has('KeyQ'));
  keyboardRight.setFromMatrixColumn(camera.matrixWorld, 0);
  keyboardRight.y = 0;
  keyboardRight.normalize();
  keyboardMove.crossVectors(up, keyboardRight).multiplyScalar(ahead);
  keyboardMove.addScaledVector(keyboardRight, right).addScaledVector(up, rise).normalize();
  const position = viewMode === 'fps' ? fpsPosition : center;
  const speed = viewMode === 'fps' ? 2.5 : THREE.MathUtils.clamp(spherical.radius * 0.35, 1.5, 12);
  position.addScaledVector(keyboardMove, elapsed * speed);
  draw();
  movementFrame = requestAnimationFrame(moveCamera);
}

function draw() {
  adjustCamera();
  robot.visible = Boolean(state?.pose) &&
    (viewMode !== 'fps' || camera.position.distanceToSquared(robot.position) > 1);
  const showHistory = Boolean(ui['keep-history'].checked && history?.cells.size);
  if (history) {
    const { layer, cells, bounds } = history;
    layer.visible = showHistory;
    if (history.dirty) {
      layer.geometry.setDrawRange(0, cells.size);
      bounds.getBoundingSphere(layer.geometry.boundingSphere);
      for (const name of ['position', 'color']) {
        const attribute = layer.geometry.getAttribute(name);
        attribute.updateRange.count = cells.size * 3;
        attribute.needsUpdate = true;
      }
      history.dirty = false;
    }
  }
  for (const layer of frames) layer.visible = !showHistory;
  for (const layer of rgbFrames) layer.visible = !showHistory;
  if (occupancyMesh) occupancyMesh.visible = connected && ui['show-occupancy'].checked;
  renderer.render(scene, camera);
  if (!measurePoints.length) return;
  const { clientWidth, clientHeight } = renderer.domElement;
  measurePoints.forEach((point, i) => {
    const marker = measureMarkers[i];
    const { x, y, z } = projectedPoint.copy(point).project(camera);
    marker.hidden = Math.abs(x) > 1 || Math.abs(y) > 1 || Math.abs(z) > 1;
    if (marker.hidden) return;
    marker.style.left = `${(x + 1) * clientWidth / 2}px`;
    marker.style.top = `${(1 - y) * clientHeight / 2}px`;
  });
}

function resize() {
  const { clientWidth, clientHeight } = ui.viewport;
  if (!clientWidth || !clientHeight) return;
  renderer.setSize(clientWidth, clientHeight);
  camera.aspect = clientWidth / clientHeight;
  camera.updateProjectionMatrix();
  draw();
}
new ResizeObserver(resize).observe(ui.viewport);

function setView(mode) {
  if (viewMode === mode) return;
  viewMode = mode;
  camera.fov = mode === 'fps' ? 68 : 52;
  camera.updateProjectionMatrix();
  for (const name of ['orbit', 'overhead', 'fps']) {
    ui[name].setAttribute('aria-pressed', String(name === mode));
  }
  updateMapHint();
  if (mode === 'fps') {
    focus();
    return;
  }
  spherical = mode === 'overhead' ? overhead : orbit;
  draw();
}

function focus() {
  const pose = state?.pose;
  if (viewMode === 'fps') {
    if (pose) world(fpsPosition, pose.position);
    else fpsPosition.copy(center);
    fpsYaw = pose?.yaw ?? 0;
    fpsPitch = -0.14;
    fpsPosition.x += 0.32 * Math.cos(fpsYaw);
    fpsPosition.z -= 0.32 * Math.sin(fpsYaw);
    fpsPosition.y += 0.20;
  } else {
    if (pose) world(center, pose.position);
    spherical.radius = viewMode === 'overhead' ? overheadRadius : orbitRadius;
  }
  draw();
}

function feedback(message, error = false) {
  ui.feedback.textContent = message;
  ui.feedback.classList.toggle('error', error);
}

function updateGround() {
  const ground = connected && state?.cloud_live && state.ground;
  grid.visible = Boolean(ground);
  if (!ground) return;
  world(grid.position, ground.point);
  world(floor.normal, ground.normal).normalize();
  floor.setFromNormalAndCoplanarPoint(floor.normal, grid.position);
  grid.quaternion.setFromUnitVectors(up, floor.normal);
}

function updateGoal() {
  ui.viewport.classList.toggle('picking', measuring || Boolean(connected && state?.ready && !sending));
  const target = pending ?? state?.goal;
  ui['target-x'].textContent = target ? target[0].toFixed(2) : '—';
  ui['target-y'].textContent = target ? target[1].toFixed(2) : '—';
  goal.visible = false;
  if (!target) return;

  const normal = grid.visible ? floor.normal : up;
  if (lastPick && Math.hypot(target[0] - lastPick.x, target[1] + lastPick.z) < 0.001) {
    goal.position.copy(lastPick);
  } else if (grid.visible) {
    const [x, y] = target;
    const height = -(floor.constant + normal.x * x - normal.z * y) / normal.y;
    world(goal.position, [x, y, height]);
  } else {
    return;
  }
  goal.position.addScaledVector(normal, 0.06);
  goal.quaternion.setFromUnitVectors(up, normal);
  goal.visible = true;
}

function updateState() {
  updateGround();
  updateNavigationSpeed();
  const online = connected && state?.ready;
  const slamLabels = {
    'fast-lio': 'FAST-LIO', 'fast-livo2-lio': 'FAST-LIVO2 LIO', 'fast-livo2-livo': 'FAST-LIVO2 LIVO',
  };
  const cloudStatus = state?.rgb_live && rgbSeq ? '相机 RGB' :
    state?.cloud_live ? '高度着色' : '等待点云';
  ui['cloud-status'].textContent = connected ?
    [state?.robot_label, slamLabels[state?.slam], cloudStatus].filter(Boolean).join(' · ') : '等待点云';
  ui['camera-panel'].hidden = state?.camera_enabled === false;
  updateHeadControl();
  ui['frame-label'].textContent = state?.frame?.toUpperCase() ?? 'ODOM';
  ui['point-count'].textContent = state?.points ? state.points.toLocaleString() : '—';
  const mission = {
    idle: '待命', planning: '规划中', no_plan: '未收到轨迹', moving: '执行中', arrived: '已到达',
  };
  const motion = connected ? state?.motion : null;
  const diagnostics = {
    stalled: ['步态卡住', '持续收到移动指令，但近 6 秒的实际平移未达到 0.12 m。'],
    turn_stalled: ['转向卡住', '持续收到转向指令，但近 6 秒的实际转角未达到约 9°。'],
    waiting_for_motion: ['等待移动指令', '导航任务仍在进行，暂时没有足以驱动步态的速度指令。'],
    command_stale: ['速度指令中断', '导航任务未结束，近期没有收到速度指令。'],
    fallen: ['机器人摔倒', 'MuJoCo 检测到摔倒，已停止步态。'],
    localization_stale: ['定位中断', '近期没有收到 FAST-LIO 里程计。'],
    cloud_stale: ['点云中断', '近期没有收到注册点云。'],
    simulation_stale: ['仿真数据中断', '近期没有收到 MuJoCo 机身位姿。'],
  };
  const warning = diagnostics[motion?.state];
  ui.status.textContent = warning?.[0] ?? (online ? '导航就绪' : connected ? '等待导航' : '连接已断开');
  ui['status-light'].className = warning ? 'warning' : online ? 'online' : connected ? '' : 'offline';
  ui.mission.classList.toggle('motion-warning', Boolean(warning));
  const missionLabel = warning?.[0] ?? (connected ? mission[state?.mission] : '连接中断') ?? '—';
  if (ui.mission.textContent !== missionLabel) ui.mission.textContent = missionLabel;
  ui['motion-detail'].hidden = !warning;
  ui['motion-detail'].textContent = warning?.[1] ?? '';
  ui['motion-command-row'].hidden = !motion;
  const command = motion?.command;
  ui['motion-command'].textContent = command ?
    `${command.speed.toFixed(2)} m/s · ${command.yaw_rate.toFixed(2)} rad/s` : '—';
  const pose = state?.pose;
  if (pose) {
    world(robot.position, pose.position);
    robot.position.y += 0.11;
    robot.setDirection(directions.set(Math.cos(pose.yaw), 0, -Math.sin(pose.yaw)));
    ui.position.textContent = `${pose.position[0].toFixed(2)}, ${pose.position[1].toFixed(2)} m`;
    ui.speed.textContent = pose.speed === null ? '—' : `${pose.speed.toFixed(2)} m/s`;
    if (!initialFocus) {
      initialFocus = true;
      focus();
    }
  }
  const path = state?.path ?? [];
  path.forEach(([x, y, z], i) => pathAttribute.setXYZ(i, x, z + 0.05, -y));
  pathAttribute.needsUpdate = true;
  pathGeometry.setDrawRange(0, path.length);
  updateGoal();
}

function displayCloud(buffer, rgb = false) {
  const count = buffer.byteLength / (rgb ? 15 : 12);
  const points = new Float32Array(buffer, 0, count * 3);
  const rgbBytes = rgb ? new Uint8Array(buffer, count * 12) : null;
  const colors = new Float32Array(points.length);
  for (let i = 0; i < points.length; i += 3) {
    const y = points[i + 1];
    const z = points[i + 2];
    points[i + 1] = z;
    points[i + 2] = -y;
    if (rgbBytes) {
      colors[i] = rgbBytes[i] / 255;
      colors[i + 1] = rgbBytes[i + 1] / 255;
      colors[i + 2] = rgbBytes[i + 2] / 255;
    } else {
      const height = Math.max(0, Math.min(1, (z - grid.position.y) / 3));
      colors[i] = 0.32 + height * 0.57;
      colors[i + 1] = 0.66 + height * 0.23;
      colors[i + 2] = 0.96 - height * 0.15;
    }
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(points, 3));
  geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
  const layer = new THREE.Points(geometry, new THREE.PointsMaterial({
    size: rgb ? 0.070 : 0.055, vertexColors: true, transparent: true, depthWrite: false,
  }));
  layer.renderOrder = rgb ? 1 : 0;
  scene.add(layer);
  const layers = rgb ? rgbFrames : frames;
  layers.push(layer);
  const limit = Math.max(2, Math.min(7, Math.floor(100000 / count)));
  trimCloudLayers(layers, limit);
  if (ui['keep-history'].checked) mergeHistory(layer, rgb);
}

function mergeHistory(frame, rgb) {
  if (!history) {
    const geometry = new THREE.BufferGeometry();
    for (const name of ['position', 'color']) {
      const attribute = new THREE.BufferAttribute(new Float32Array(historyLimit * 3), 3);
      geometry.setAttribute(name, attribute.setUsage(THREE.DynamicDrawUsage));
    }
    geometry.setDrawRange(0, 0);
    geometry.boundingSphere = new THREE.Sphere();
    const layer = new THREE.Points(geometry, new THREE.PointsMaterial({
      size: 0.060, vertexColors: true,
    }));
    scene.add(layer);
    history = { layer, cells: new Map(), colored: new Uint8Array(historyLimit),
      bounds: new THREE.Box3(), point: new THREE.Vector3(), dirty: false };
  }

  const { layer, cells, colored, bounds, point } = history;
  const positions = frame.geometry.getAttribute('position').array;
  const colors = frame.geometry.getAttribute('color').array;
  const position = layer.geometry.getAttribute('position');
  const color = layer.geometry.getAttribute('color');
  const brightness = rgb || state?.slam !== 'fast-livo2-livo' ? 1 : 0.62;
  for (let i = 0; i < positions.length; i += 3) {
    const x = positions[i], y = positions[i + 1], z = positions[i + 2];
    const key = `${Math.floor(x / historyVoxelSize)},${Math.floor(y / historyVoxelSize)},${Math.floor(z / historyVoxelSize)}`;
    let index = cells.get(key);
    if (index === undefined) {
      if (cells.size >= historyLimit) continue;
      index = cells.size;
      cells.set(key, index);
    } else if (!rgb || colored[index]) {
      continue;
    }
    colored[index] = Number(rgb);
    position.setXYZ(index, x, y, z);
    color.setXYZ(index, colors[i] * brightness, colors[i + 1] * brightness, colors[i + 2] * brightness);
    bounds.expandByPoint(point.set(x, y, z));
    history.dirty = true;
  }
  const count = cells.size.toLocaleString();
  ui['history-count'].textContent = cells.size >= historyLimit ? `${count} 点（已达上限）` : `${count} 点`;
}

function trimCloudLayers(layers, limit) {
  while (layers.length > limit) {
    const oldest = layers.shift();
    scene.remove(oldest);
    oldest.geometry.dispose();
    oldest.material.dispose();
  }
}

async function refresh() {
  try {
    const response = await fetch('/api/state', { signal: AbortSignal.timeout(2500) });
    if (!response.ok) throw new Error('state');
    const nextState = await response.json();
    if (state && (nextState.session_id !== state.session_id ||
        (!nextState.session_id && nextState.cloud_seq < cloudSeq))) {
      trimCloudLayers(frames, 0);
      trimCloudLayers(rgbFrames, 0);
      cloudSeq = rgbSeq = 0;
      clearOccupancy();
      navigationSpeedEdited = false;
      ui['navigation-speed-status'].textContent = '';
      measurePoints.length = 0;
      updateMeasurement();
      initialFocus = false;
      if (history) {
        scene.remove(history.layer);
        history.layer.geometry.dispose();
        history.layer.material.dispose();
        history = null;
        ui['history-count'].textContent = '';
      }
    }
    state = nextState;
    robotPreview.setAvailable(state.robot_model);
    connected = true;
    updateHeadControl();
    updateDriveControls();
    updateGround();
    if (state.cloud_seq && state.cloud_seq !== cloudSeq) {
      const cloud = await fetch(`/api/cloud?after=${cloudSeq}`, { signal: AbortSignal.timeout(2500) });
      if (cloud.status === 200) {
        displayCloud(await cloud.arrayBuffer());
        cloudSeq = Number(cloud.headers.get('X-Cloud-Seq'));
      }
    }
    if (state.rgb_live && state.rgb_seq !== rgbSeq) {
      const cloud = await fetch(`/api/cloud/rgb?after=${rgbSeq}`, { signal: AbortSignal.timeout(2500) });
      if (cloud.status === 200) {
        displayCloud(await cloud.arrayBuffer(), true);
        rgbSeq = Number(cloud.headers.get('X-Cloud-Seq'));
      }
    }
    if (!state.rgb_live) trimCloudLayers(rgbFrames, 0);
    const geometryOpacity = rgbFrames.length ? 0.30 : 1;
    frames.forEach((frame, i) => {
      frame.material.opacity = geometryOpacity * (0.24 + 0.55 * (i + 1) / frames.length);
    });
    rgbFrames.forEach((frame, i) => {
      frame.material.opacity = 0.35 + 0.65 * (i + 1) / rgbFrames.length;
    });
  } catch {
    connected = false;
  } finally {
    updateState();
    draw();
    setTimeout(refresh, 175);
  }
}

function clearOccupancy() {
  occupancySeq = 0;
  if (occupancyMesh) occupancyMesh.count = 0;
  ui['occupancy-count'].textContent = ui['show-occupancy'].checked ? '等待栅格' : '';
}

function displayOccupancy(buffer, sampled) {
  const positions = new Float32Array(buffer);
  const count = positions.length / 3;
  if (!Number.isInteger(count)) throw new Error('occupancy');
  if (count && (!occupancyMesh || occupancyMesh.instanceMatrix.count < count)) {
    if (occupancyMesh) {
      scene.remove(occupancyMesh);
      occupancyMesh.geometry.dispose();
      occupancyMesh.material.dispose();
      occupancyMesh.dispose();
    }
    occupancyMesh = new THREE.InstancedMesh(
      new THREE.BoxGeometry(1, 1, 1),
      new THREE.MeshBasicMaterial({ color: 0x50b4ff, transparent: true, opacity: 0.32, depthWrite: false }),
      2 ** Math.ceil(Math.log2(count)));
    occupancyMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
    occupancyMesh.frustumCulled = false;
    scene.add(occupancyMesh);
  }
  if (occupancyMesh) {
    const matrix = new THREE.Matrix4().makeScale(occupancyCellSize, occupancyCellSize, occupancyCellSize);
    for (let i = 0; i < count; i++) {
      const j = i * 3;
      matrix.setPosition(positions[j], positions[j + 2], -positions[j + 1]);
      occupancyMesh.setMatrixAt(i, matrix);
    }
    occupancyMesh.count = count;
    occupancyMesh.instanceMatrix.needsUpdate = true;
  }
  ui['occupancy-count'].textContent = `${count.toLocaleString()} 格${sampled ? '（抽样）' : ''}`;
}

async function refreshOccupancy() {
  try {
    if (!ui['show-occupancy'].checked || !connected) return;
    const session = state?.session_id;
    const response = await fetch(`/api/occupancy?after=${occupancySeq}`,
      { signal: AbortSignal.timeout(2500) });
    const buffer = response.status === 200 ? await response.arrayBuffer() : null;
    if (!ui['show-occupancy'].checked || !connected || session !== state?.session_id) return;
    if (buffer) {
      displayOccupancy(buffer, response.headers.get('X-Occupancy-Sampled') === '1');
      occupancySeq = Number(response.headers.get('X-Occupancy-Seq'));
    } else if (response.headers.get('X-Occupancy-Live') !== '1') {
      clearOccupancy();
    }
  } catch {
    clearOccupancy();
  } finally {
    setTimeout(refreshOccupancy, 400);
  }
}

let navigationSpeedEdited = false;
let navigationSpeedSending = false;
const navigationSpeedInput = ui['navigation-speed'];
const navigationSpeedStatus = ui['navigation-speed-status'];

function updateNavigationSpeed() {
  const limit = state?.navigation_speed;
  ui['navigation-speed-form'].hidden = !limit;
  if (!limit) return;
  navigationSpeedInput.max = limit.max;
  if (!navigationSpeedEdited && !navigationSpeedSending) navigationSpeedInput.value = limit.value;
  const disabled = !connected || !limit.available || navigationSpeedSending;
  navigationSpeedInput.disabled = disabled;
  ui['navigation-speed-apply'].disabled = disabled;
}

navigationSpeedInput.addEventListener('input', () => {
  navigationSpeedEdited = true;
  navigationSpeedStatus.textContent = '';
});
ui['navigation-speed-form'].addEventListener('submit', async event => {
  event.preventDefault();
  if (navigationSpeedSending || !connected || !state?.navigation_speed?.available) return;
  navigationSpeedSending = true;
  updateNavigationSpeed();
  try {
    const response = await fetch('/api/navigation-speed', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ speed: navigationSpeedInput.valueAsNumber }),
      signal: AbortSignal.timeout(2500),
    });
    const result = await response.json();
    if (!response.ok) throw new Error(result.error);
    state.navigation_speed.value = result.speed;
    navigationSpeedEdited = false;
    navigationSpeedStatus.classList.remove('error');
    navigationSpeedStatus.textContent = `已应用 ${result.speed} m/s`;
  } catch (error) {
    navigationSpeedStatus.classList.add('error');
    navigationSpeedStatus.textContent = error.name === 'Error' ? error.message : '限速设置失败，请重试。';
  } finally {
    navigationSpeedSending = false;
    updateNavigationSpeed();
  }
});

function updateDriveControls() {
  const available = state.manual_available;
  ui['drive-panel'].hidden = !state.manual_enabled;
  const range = state.manual_speed_range;
  const slider = ui['drive-speed'];
  ui['drive-speed-control'].hidden = !range;
  if (range && (slider.min !== String(range[0]) || slider.max !== String(range[1]))) {
    slider.min = range[0];
    slider.max = range[1];
    updateDriveSpeed();
  }
  ui['drive-controls'].title = available ? '' : '请等机器人就绪或当前导航结束';
  for (const button of driveButtons) button.disabled = !available;
  if (!available) stopDrive();
}

function updateDriveSpeed() {
  const slider = ui['drive-speed'];
  const value = `${slider.value}%`;
  ui['drive-speed-value'].value = value;
  slider.setAttribute('aria-valuetext', value);
}
ui['drive-speed'].addEventListener('input', updateDriveSpeed);

function startDrive(button, input) {
  if (driveInput || !state?.manual_available) return;
  driveInput = { button, ...input };
  button.classList.add('is-driving');
  sendDrive();
}

function stopDrive() {
  if (!driveInput) return;
  driveInput.button.classList.remove('is-driving');
  driveInput = null;
  clearTimeout(driveTimer);
  driveStop = true;
  sendDrive();
}

async function sendDrive() {
  if (driveSending || (!driveStop && !driveInput)) return;
  const input = driveStop ? null : driveInput;
  driveStop = false;
  driveSending = true;
  try {
    const command = { direction: input?.button.dataset.drive ?? 'stop' };
    if (input && state?.manual_speed_range) command.speed_percent = ui['drive-speed'].valueAsNumber;
    const response = await fetch('/api/drive', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(command),
      keepalive: !input, signal: AbortSignal.timeout(350),
    });
    if (!response.ok) throw new Error((await response.json()).error);
  } catch (error) {
    if (input && driveInput === input) {
      stopDrive();
      feedback(error.name === 'Error' ? error.message : '移动指令发送失败，请重新按住按钮。', true);
    }
  } finally {
    driveSending = false;
    if (driveStop || (driveInput && driveInput !== input)) sendDrive();
    else if (driveInput) driveTimer = setTimeout(sendDrive, 100);
  }
}

for (const button of driveButtons) {
  button.addEventListener('pointerdown', event => {
    if (event.button !== 0 || driveInput) return;
    event.preventDefault();
    button.setPointerCapture(event.pointerId);
    startDrive(button, { pointerId: event.pointerId });
  });
  button.addEventListener('keydown', event => {
    if (!['Space', 'Enter'].includes(event.code)) return;
    event.preventDefault();
    if (!event.repeat) startDrive(button, { key: event.code });
  });
}

for (const type of ['pointerup', 'pointercancel', 'pointermove']) {
  window.addEventListener(type, event => {
    if (driveInput?.pointerId === event.pointerId &&
        (type !== 'pointermove' || !(event.buttons & 1))) stopDrive();
  });
}
window.addEventListener('keyup', event => {
  if (driveInput?.key === event.code) stopDrive();
});
window.addEventListener('blur', stopDrive);
document.addEventListener('visibilitychange', () => {
  if (document.hidden) stopDrive();
});

function updateHeadControl() {
  const available = cameraUrl && state?.head_available;
  ui['camera-preview'].classList.toggle('head-control', Boolean(available));
  ui['camera-preview'].classList.toggle('head-dragging', Boolean(available && headDrag));
  if (!available) {
    headDrag = null;
    headTarget = null;
    headError = false;
  }
  ui['camera-status'].textContent = !cameraUrl ? '等待画面' :
    headError ? '转头指令发送失败' :
    headDrag ? '转头中' :
    !cameraLive ? '画面重连中' :
    state?.head_enabled ? (available ? '左键拖动转头' : '停稳后可转头') : '实时';
}

function showCameraStatus(live) {
  cameraLive = live;
  ui['camera-status'].classList.toggle('live', live);
  ui['camera-image'].hidden = !cameraUrl;
  ui['camera-placeholder'].hidden = Boolean(cameraUrl);
  updateHeadControl();
}

function scheduleHeadTarget() {
  if (!headSending && !headTimer) headTimer = setTimeout(sendHeadTarget, 65);
}

async function sendHeadTarget() {
  headTimer = 0;
  if (!headTarget || !state?.head_available) return;
  const target = headTarget;
  headTarget = null;
  headSending = true;
  try {
    const response = await fetch('/api/head', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(target), signal: AbortSignal.timeout(1000),
    });
    if (response.status === 409) state.head_available = false;
    headError = !response.ok && response.status !== 409;
  } catch {
    headError = true;
  } finally {
    headSending = false;
    updateHeadControl();
    if (headTarget) scheduleHeadTarget();
  }
}

ui['camera-preview'].addEventListener('pointerdown', event => {
  if (event.button !== 0 || headDrag || !cameraUrl || !state?.head_available || !state.head) return;
  event.preventDefault();
  ui['camera-preview'].setPointerCapture(event.pointerId);
  headDrag = { id: event.pointerId, x: event.clientX, y: event.clientY, ...state.head };
  headError = false;
  updateHeadControl();
});
window.addEventListener('pointermove', event => {
  if (headDrag?.id !== event.pointerId || !state?.head_available) return;
  if (!(event.buttons & 1)) {
    endHeadDrag(event);
    return;
  }
  const sensitivity = 0.007;
  headTarget = {
    yaw: headDrag.yaw - (event.clientX - headDrag.x) * sensitivity,
    pitch: headDrag.pitch + (event.clientY - headDrag.y) * sensitivity,
  };
  scheduleHeadTarget();
});
function endHeadDrag(event) {
  if (headDrag?.id !== event.pointerId) return;
  headDrag = null;
  if (event.type === 'pointercancel') headTarget = null;
  updateHeadControl();
}

window.addEventListener('pointerup', endHeadDrag);
window.addEventListener('pointercancel', endHeadDrag);
window.addEventListener('blur', () => {
  if (!headDrag) return;
  headDrag = null;
  headTarget = null;
  updateHeadControl();
});

async function refreshCamera() {
  if (state?.camera_enabled === false) {
    setTimeout(refreshCamera, 1000);
    return;
  }
  try {
    const response = await fetch('/api/camera?after=' + cameraSequence,
      { signal: AbortSignal.timeout(2500) });
    if (response.status === 200) {
      const nextUrl = URL.createObjectURL(await response.blob());
      ui['camera-image'].src = nextUrl;
      if (cameraUrl) URL.revokeObjectURL(cameraUrl);
      cameraUrl = nextUrl;
      cameraSequence = Number(response.headers.get('X-Camera-Seq'));
      showCameraStatus(true);
    } else {
      showCameraStatus(response.headers.get('X-Camera-Live') === '1' && Boolean(cameraUrl));
    }
  } catch {
    showCameraStatus(false);
  } finally {
    setTimeout(refreshCamera, 120);
  }
}

function pickLocation(event) {
  const rect = renderer.domElement.getBoundingClientRect();
  pointer.set(2 * (event.clientX - rect.left) / rect.width - 1,
    1 - 2 * (event.clientY - rect.top) / rect.height);
  ray.setFromCamera(pointer, camera);

  // Prefer a visible LiDAR return. In gaps, intersect the fitted local ground
  // patch so the user can still navigate across sparsely sampled floor.
  const points = history?.layer.visible ? [history.layer] : frames.slice(-2);
  const [hit] = ray.intersectObjects(points, false);
  if (hit) {
    return new THREE.Vector3().fromBufferAttribute(
      hit.object.geometry.getAttribute('position'), hit.index);
  }
  if (!grid.visible) return null;
  const location = ray.ray.intersectPlane(floor, new THREE.Vector3());
  if (!location) return null;
  const local = grid.worldToLocal(location.clone());
  return Math.max(Math.abs(local.x), Math.abs(local.z)) <= gridSize / 2 ? location : null;
}

function updateMapHint() {
  const hints = {
    orbit: '拖动旋转 · 滚轮缩放 · 右键平移',
    overhead: '拖动平移 · 滚轮缩放',
    fps: '拖动转头 · 滚轮前后移动',
  };
  const [a, b] = measurePoints;
  const measureHint = b ? `A–B ${a.distanceTo(b).toFixed(3)} m · 单击重新选点` :
    a ? '选点 B' : '选点 A';
  const action = measuring ? `测距中 · ${measureHint} · Esc 退出` : '单击设目标';
  ui['map-hint'].classList.toggle('measuring', measuring);
  ui['map-hint'].textContent = `${action} · ${hints[viewMode]}`;
}

function updateMeasurement(message) {
  const [a, b] = measurePoints;
  measureLine.visible = Boolean(b);
  if (b) {
    measurePositions.setXYZ(0, a.x, a.y, a.z);
    measurePositions.setXYZ(1, b.x, b.y, b.z);
    measurePositions.needsUpdate = true;
  }
  measureMarkers.forEach((marker, i) => { if (!measurePoints[i]) marker.hidden = true; });
  ui['measure-toggle'].setAttribute('aria-pressed', String(measuring));
  ui['measure-clear'].disabled = !a;
  const status = ui['measure-status'];
  status.classList.toggle('has-distance', Boolean(b && !message));
  status.textContent = message ?? (b ?
    `A–B 三维距离 ${a.distanceTo(b).toFixed(3)} m` :
    measuring ? `单击点云选取点 ${a ? 'B' : 'A'}。` : '开启后，在点云中依次选两点。');
  updateMapHint();
  updateGoal();
  draw();
}

function pickMeasurementPoint(event) {
  const { left, top, width, height } = renderer.domElement.getBoundingClientRect();
  const layers = history?.layer.visible ? [history.layer] : [...frames, ...rgbFrames];
  const worldToClip = new THREE.Matrix4().multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse);
  const localToClip = new THREE.Matrix4();
  let distanceSquared = 9 ** 2;
  let depth = Infinity;
  let point = null;
  for (const layer of layers) {
    if (!layer.visible) continue;
    localToClip.multiplyMatrices(worldToClip, layer.matrixWorld);
    const positions = layer.geometry.getAttribute('position');
    const { start, count } = layer.geometry.drawRange;
    const end = Math.min(positions.count, start + count);
    for (let i = start; i < end; i++) {
      const { x, y, z } = projectedPoint.fromBufferAttribute(positions, i).applyMatrix4(localToClip);
      if (Math.abs(z) > 1) continue;
      const dx = left + (x + 1) * width / 2 - event.clientX;
      const dy = top + (1 - y) * height / 2 - event.clientY;
      const candidate = dx * dx + dy * dy;
      if (candidate > distanceSquared || (candidate === distanceSquared && z >= depth)) continue;
      point ??= new THREE.Vector3();
      point.fromBufferAttribute(positions, i).applyMatrix4(layer.matrixWorld);
      distanceSquared = candidate;
      depth = z;
    }
  }
  return point;
}

function measureAt(event) {
  const point = pickMeasurementPoint(event);
  if (!point) {
    if (measurePoints.length < 2) updateMeasurement('未选中点云，请点击有点的位置。');
    return;
  }
  if (measurePoints.length === 2) measurePoints.length = 0;
  measurePoints.push(point);
  updateMeasurement();
}

async function choose(event) {
  if (!connected || !state?.ready || sending) return;
  const location = pickLocation(event);
  if (!location) {
    feedback('未选中点云或地面，请在地图内点击。', true);
    return;
  }
  const previousPick = lastPick;
  lastPick = location;
  pending = [location.x, -location.z];
  sending = true;
  feedback('正在发送目标…');
  updateGoal();
  draw();
  try {
    const response = await fetch('/api/goal', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ x: pending[0], y: pending[1] }),
      signal: AbortSignal.timeout(4000),
    });
    if (!response.ok) throw new Error((await response.json()).error);
    feedback('目标已发送');
  } catch (error) {
    lastPick = previousPick;
    feedback(error.name === 'TimeoutError' ? '发送超时，请先检查任务状态' : error.message, true);
  } finally {
    pending = null;
    sending = false;
    updateGoal();
    draw();
  }
}

ui.viewport.addEventListener('contextmenu', event => event.preventDefault());
ui.viewport.addEventListener('pointerdown', event => {
  if (drag || (event.button !== 0 && event.button !== 2)) return;
  drag = { id: event.pointerId, button: event.button, x: event.clientX, y: event.clientY, moved: false };
  ui.viewport.setPointerCapture(event.pointerId);
});
ui.viewport.addEventListener('pointermove', event => {
  if (drag?.id !== event.pointerId) return;
  const dx = event.clientX - drag.x;
  const dy = event.clientY - drag.y;
  if (!drag.moved && Math.hypot(dx, dy) < 5) return;
  drag.moved = true;
  drag.x = event.clientX;
  drag.y = event.clientY;
  if (viewMode === 'fps') {
    fpsYaw -= dx * 0.005;
    fpsPitch = THREE.MathUtils.clamp(fpsPitch - dy * 0.005, -1.45, 1.45);
  } else if (viewMode === 'overhead' || drag.button === 2 || event.shiftKey) {
    const scale = 2 * spherical.radius * Math.tan(camera.fov * Math.PI / 360) / ui.viewport.clientHeight;
    const right = directions.setFromMatrixColumn(camera.matrixWorld, 0);
    right.y = 0;
    right.normalize();
    center.addScaledVector(right, -dx * scale);
    center.addScaledVector(directions.cross(camera.up), -dy * scale);
  } else {
    const radiansPerPixel = 0.0045 / Math.sqrt(Math.max(1, spherical.radius / orbitRadius));
    spherical.theta -= dx * radiansPerPixel;
    spherical.phi = THREE.MathUtils.clamp(spherical.phi - dy * radiansPerPixel, 0.10, 1.49);
  }
  draw();
});
ui.viewport.addEventListener('pointerup', event => {
  if (drag?.id !== event.pointerId) return;
  if (!drag.moved && drag.button === 0 &&
      Math.hypot(event.clientX - drag.x, event.clientY - drag.y) < 5) {
    if (measuring) measureAt(event);
    else choose(event);
  }
  drag = null;
});
ui.viewport.addEventListener('pointercancel', () => { drag = null; });
ui.viewport.addEventListener('wheel', event => {
  event.preventDefault();
  if (viewMode === 'fps') {
    fpsPosition.addScaledVector(camera.getWorldDirection(directions),
      -THREE.MathUtils.clamp(event.deltaY, -120, 120) * 0.007);
  } else {
    spherical.radius = Math.max(2, Math.min(95, spherical.radius * Math.exp(event.deltaY * 0.0014)));
  }
  draw();
}, { passive: false });

ui.orbit.onclick = () => setView('orbit');
ui.overhead.onclick = () => setView('overhead');
ui.fps.onclick = () => {
  if (viewMode === 'fps') focus();
  else setView('fps');
};
ui.focus.onclick = focus;
ui['keep-history'].addEventListener('change', event => {
  if (event.target.checked && !history) {
    for (const layer of frames) mergeHistory(layer, false);
    for (const layer of rgbFrames) mergeHistory(layer, true);
  }
  ui['history-count'].hidden = !event.target.checked;
  draw();
});
ui['show-occupancy'].addEventListener('change', () => {
  clearOccupancy();
  draw();
});
ui['measure-toggle'].addEventListener('click', () => {
  measuring = !measuring;
  updateMeasurement();
});
ui['measure-clear'].addEventListener('click', () => {
  measurePoints.length = 0;
  updateMeasurement();
});
for (const panel of [ui.sidebar, ui['drive-panel'], ui['camera-panel']]) {
  panel.addEventListener('toggle', () => {
    if (panel.open) return;
    if (panel !== ui['camera-panel']) stopDrive();
    if (panel !== ui['drive-panel']) {
      headDrag = null;
      headTarget = null;
      updateHeadControl();
    }
  });
}
window.addEventListener('keydown', event => {
  if (event.code === 'Escape' && measuring) {
    measuring = false;
    updateMeasurement();
  }
  if (!cameraKeys.has(event.code) || event.altKey || event.ctrlKey || event.metaKey ||
      event.target.closest?.('input, textarea, select, [contenteditable]:not([contenteditable="false"])')) return;
  event.preventDefault();
  pressed.add(event.code);
  if (!movementFrame) {
    movementTime = performance.now();
    movementFrame = requestAnimationFrame(moveCamera);
  }
});
window.addEventListener('keyup', event => pressed.delete(event.code));
window.addEventListener('blur', () => pressed.clear());
refresh();
refreshCamera();
refreshOccupancy();
