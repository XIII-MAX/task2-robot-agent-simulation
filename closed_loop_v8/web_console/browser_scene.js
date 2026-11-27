const radians = Math.PI / 180;
const clamp = (value, low, high) => Math.max(low, Math.min(high, value));

export async function loadBrowserScene(canvas, manifest, baseUrl, initial) {
  const url = name => baseUrl + name + '?v=' + manifest.assets[name];
  const pc = await import(url('engine.mjs'));
  const device = await pc.createGraphicsDevice(canvas, {
    deviceTypes: ['webgpu', 'webgl2'],
    antialias: false,
    alpha: false,
    powerPreference: 'high-performance',
    failIfMajorPerformanceCaveat: true,
  });
  if (!['webgpu', 'webgl2'].includes(device.deviceType)) {
    device.destroy();
    throw Error('浏览器图形加速不可用');
  }
  if (device.deviceType === 'webgl2' && /llvmpipe|swiftshader|software/i.test(device.unmaskedRenderer ?? '')) {
    device.destroy();
    throw Error('当前浏览器使用软件渲染，请使用原生画面');
  }
  const options = new pc.AppOptions();
  options.graphicsDevice = device;
  options.componentSystems = [pc.CameraComponentSystem, pc.GSplatComponentSystem, pc.RenderComponentSystem];
  options.resourceHandlers = [pc.GSplatHandler, pc.ContainerHandler, pc.TextureHandler];
  const app = new pc.AppBase(canvas);
  app.init(options);
  app.autoRender = true;
  let renderedFrames = 0;
  app.on('postrender', () => { renderedFrames++; });
  const camera = new pc.Entity('ATLAS Camera');
  camera.addComponent('camera', {
    clearColor: new pc.Color(0.10, 0.13, 0.15),
    nearClip: .03,
    farClip: 10000,
    horizontalFov: true,
    fov: 2 * Math.atan(20.955 / 36) / radians,
  });
  app.root.addChild(camera);
  const up = new pc.Vec3(0, 0, 1);
  let target, distance, yaw, pitch;
  function setPose(pose) {
    target = pose.target.slice();
    const d = pose.eye.map((v, i) => v - target[i]);
    distance = Math.max(.5, Math.hypot(...d));
    yaw = Math.atan2(d[1], d[0]);
    pitch = Math.asin(clamp(d[2] / distance, -1, 1));
  }
  function pose() {
    const cp = Math.cos(pitch);
    return {
      eye: [
        target[0] + distance * cp * Math.cos(yaw),
        target[1] + distance * cp * Math.sin(yaw),
        target[2] + distance * Math.sin(pitch),
      ],
      target: target.slice(),
      focal_mm: 18,
      resolution: [canvas.width, canvas.height],
    };
  }
  function resize() {
    const viewport = canvas.parentElement;
    const ratio = Math.min(devicePixelRatio || 1, 1.5, 1600 / Math.max(1, viewport.clientWidth));
    const width = Math.max(2, Math.round(viewport.clientWidth * ratio));
    const height = Math.max(2, Math.round(viewport.clientHeight * ratio));
    if (canvas.width !== width || canvas.height !== height) device.resizeCanvas(width, height);
    app.renderNextFrame = true;
  }
  function update(command = {}) {
    if (command.reset) setPose(initial);
    if (command.focus) target = command.focus.slice();
    if (command.orbit) {
      yaw += clamp(command.orbit[0], -Math.PI, Math.PI);
      pitch = clamp(pitch + command.orbit[1], -1.45, 1.55);
    }
    distance = clamp(command.distance ?? distance * clamp(command.zoom ?? 1, .25, 4), .5, 5000);
    if (command.pan) {
      const [x, y] = command.pan.map(v => clamp(v, -1, 1) * distance);
      const right = [-Math.sin(yaw), Math.cos(yaw), 0];
      const vertical = [-Math.sin(pitch) * Math.cos(yaw), -Math.sin(pitch) * Math.sin(yaw), Math.cos(pitch)];
      target = target.map((v, i) => v + x * right[i] + y * vertical[i]);
    }
    const current = pose();
    camera.setPosition(...current.eye);
    camera.lookAt(new pc.Vec3(...target), up);
    app.renderNextFrame = true;
    return current;
  }
  const load = (name, type) => new Promise((resolve, reject) => {
    app.assets.loadFromUrlAndFilename(url(name), name, type, (error, asset) => {
      if (error) reject(Error(String(error)));
      else resolve(asset);
    });
  });
  let observer;
  try {
    const [site, terrain] = await Promise.all([load('site.sog', 'gsplat'), load('terrain.glb', 'container')]);
    const content = new pc.Entity('Original reconstruction');
    const [w, x, y, z] = manifest.orientation;
    content.setLocalPosition(...manifest.translation);
    content.setLocalRotation(x, y, z, w);
    content.setLocalScale(manifest.scale, manifest.scale, manifest.scale);
    content.addComponent('gsplat', { asset: site, unified: true });
    app.root.addChild(content);
    app.root.addChild(terrain.resource.instantiateRenderEntity());
    setPose(initial);
    update();
    resize();
    observer = new ResizeObserver(resize);
    observer.observe(canvas.parentElement);
    app.start();
    return {
      device: device.deviceType,
      renderedFrames: () => renderedFrames,
      pose,
      update,
      align(view) {
        setPose(view);
        return update();
      },
      setActive(active) {
        app.autoRender = active;
      },
      close() {
        observer.disconnect();
        app.destroy();
      },
    };
  } catch (error) {
    observer?.disconnect();
    app.destroy();
    throw error;
  }
}
