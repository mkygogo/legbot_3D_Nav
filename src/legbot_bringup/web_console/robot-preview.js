'use strict';

class RobotPreview {
  constructor(panel, viewport, status) {
    this.panel = panel;
    this.viewport = viewport;
    this.status = status;
  }

  setAvailable(available) {
    this.panel.hidden = !available;
    if (!available || this.started) return;
    this.started = true;
    try {
      this.load();
    } catch {
      this.setStatus('无法显示模型');
    }
  }

  setStatus(text, live = false) {
    if (this.status.textContent !== text) this.status.textContent = text;
    this.status.classList.toggle('live', live);
  }

  load() {
    const renderer = new THREE.WebGLRenderer();
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.5));
    this.viewport.append(renderer.domElement);

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x0b1621);
    const camera = new THREE.PerspectiveCamera(36, 1, 0.02, 40);
    const controls = new THREE.OrbitControls(camera, renderer.domElement);
    controls.enablePan = false;
    this.draw = () => renderer.render(scene, camera);
    controls.addEventListener('change', this.draw);
    new ResizeObserver(([entry]) => {
      const { width, height } = entry.contentRect;
      if (!width || !height) return;
      renderer.setSize(width, height, false);
      camera.aspect = width / height;
      camera.updateProjectionMatrix();
      this.draw();
    }).observe(this.viewport);

    const light = new THREE.DirectionalLight(0xfff0df, 0.85);
    light.position.set(3, 5, 4);
    scene.add(light, new THREE.HemisphereLight(0xd0eaff, 0x425069, 0.95));
    const frame = new THREE.Group();
    // URDF uses Z-up; this preview uses Three.js Y-up.
    frame.rotation.x = -Math.PI / 2;
    scene.add(frame);

    const manager = new THREE.LoadingManager();
    let loadFailed = false;
    manager.onError = () => { loadFailed = true; };
    manager.onLoad = () => {
      if (loadFailed || !this.model) {
        this.setStatus('模型加载失败');
        return;
      }
      const bounds = new THREE.Box3().setFromObject(frame);
      if (bounds.isEmpty()) {
        this.setStatus('模型为空');
        return;
      }
      const { center, radius } = bounds.getBoundingSphere(new THREE.Sphere());
      const grid = new THREE.GridHelper(4 * radius, 12, 0x3a5b6c, 0x223b4c);
      grid.position.set(center.x, bounds.min.y - 0.01, center.z);
      scene.add(grid);
      controls.target.copy(center);
      controls.minDistance = radius;
      controls.maxDistance = 9 * radius;
      camera.position.set(1, 0.55, 0.85).setLength(3.7 * radius).add(center);
      controls.update();
      this.draw();
      this.refresh();
    };

    const loader = new URDFLoader(manager);
    loader.load('/robot/model.urdf', model => {
      for (const joint of Object.values(model.joints)) joint.ignoreLimits = true;
      this.model = model;
      frame.add(model);
    }, undefined, () => { loadFailed = true; });
  }

  async refresh() {
    if (!this.panel.hidden && this.panel.open && !document.hidden) {
      try {
        const response = await fetch('/api/robot/state', { signal: AbortSignal.timeout(1200) });
        if (!response.ok) throw new Error('robot state');
        const state = await response.json();
        if (state.status === 'live') {
          for (const [name, angle] of Object.entries(state.joints)) {
            this.model.joints[name]?.setJointValue(angle);
          }
          if (state.orientation) this.model.quaternion.fromArray(state.orientation).normalize();
          this.draw();
          this.setStatus('实时', true);
        } else {
          this.setStatus(state.status === 'stale' ? '关节数据已中断' : '等待关节数据');
        }
      } catch {
        this.setStatus('连接中断');
      }
    }
    setTimeout(() => this.refresh(), 100);
  }
}
