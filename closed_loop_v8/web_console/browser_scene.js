const radians = Math.PI / 180;
const clamp = (value, low, high) => Math.max(low, Math.min(high, value));

// Coordinates are metres relative to the corresponding Isaac articulation root.
const robotParts = {
  ground: [
    ['box', 'shell', [0, 0, .07], [.59, .47, .24]],
    ['box', 'trim', [.20, 0, .06], [.26, .46, .12]],
    ['box', 'shell', [-.10, 0, .23], [.32, .36, .14]],
    ['cylinder', 'trim', [-.10, 0, .35], [.13, .12, .13], [90, 0, 0]],
    ...[-.26, .26].map(y => ['cylinder', 'dark', [0, y, -.01], [.48, .102, .48]]),
  ],
  aerial: [
    ['box', 'shell', [0, 0, .009], [.048, .028, .021]],
    ['box', 'dark', [0, 0, .006], [.090, .008, .005], [0, 0, 29]],
    ['box', 'dark', [0, 0, .006], [.090, .008, .005], [0, 0, -29]],
    ...[-.036, .036].flatMap(x => [-.020, .020].map(y =>
      ['cylinder', x > 0 ? 'trim' : 'dark', [x, y, .022], [.036, .005, .036], [90, 0, 0]])),
  ],
  humanoid: [
    ['box', 'dark', [0, 0, -.02], [.19, .29, .17]],
    ['box', 'shell', [0, 0, .30], [.22, .37, .38]],
    ['box', 'trim', [.10, 0, .37], [.044, .25, .18]],
    ['sphere', 'shell', [.01, 0, .64], [.20, .22, .24]],
    ['box', 'dark', [.105, 0, .65], [.041, .16, .080]],
    ...[-1, 1].flatMap(side => [
      ['box', 'shell', [0, side * .265, .25], [.13, .14, .29], [-side * 9, 0, 0]],
      ['box', 'dark', [.01, side * .30, .018], [.11, .115, .23]],
      ['box', 'shell', [0, side * .11, -.29], [.16, .15, .40]],
      ['box', 'dark', [-.015, side * .11, -.69], [.12, .13, .37]],
      ['box', 'shell', [.055, side * .11, -.865], [.24, .145, .09]],
    ]),
  ],
  manipulator: [
    ['cylinder', 'dark', [0, 0, .055], [.27, .11, .27], [90, 0, 0]],
    ['cylinder', 'shell', [0, 0, .20], [.17, .24, .17], [90, 0, 0]],
    ['sphere', 'trim', [0, 0, .31], [.17, .17, .17]],
    ['box', 'shell', [.08, 0, .48], [.13, .13, .37], [0, 25, 0]],
    ['sphere', 'dark', [.16, 0, .65], [.13, .13, .13]],
    ['box', 'shell', [.30, 0, .67], [.30, .12, .11], [0, -6, 0]],
    ['sphere', 'trim', [.43, 0, .66], [.12, .13, .13]],
    ['box', 'dark', [.46, 0, .56], [.10, .12, .16]],
    ...[-.045, .045].map(y => ['box', 'shell', [.46, y, .46], [.040, .025, .09]]),
  ],
};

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
  options.componentSystems = [pc.CameraComponentSystem, pc.GSplatComponentSystem, pc.RenderComponentSystem, pc.LightComponentSystem];
  options.resourceHandlers = [pc.GSplatHandler, pc.ContainerHandler, pc.TextureHandler];
  const app = new pc.AppBase(canvas);
  app.init(options);
  app.autoRender = false;
  app.scene.ambientLight.set(.54, .54, .54);
  const sunlight = new pc.Entity('Preview lighting');
  sunlight.addComponent('light', { type: 'directional', intensity: 1.05, castShadows: false });
  sunlight.setLocalEulerAngles(45, 20, -40);
  app.root.addChild(sunlight);
  let enabled = true, closed = false, tier = 'detail';
  let resizeFrame = 0, motionTimer = 0, resolutionScale = 1;
  let lastDraw = 0, slowFrames = 0, lastAdjustment = 0;
  let renderedFrames = 0;
  let coarseAsset = null, refinedAsset = null;
  let detailRequested = false;
  const robots = new Map();
  const materials = new Map();
  const requestFrame = () => {
    if (enabled) app.renderNextFrame = true;
  };
  app.systems.gsplat.on('frame:request', requestFrame);
  app.on('postrender', () => {
    renderedFrames++;
    const now = performance.now();
    if (enabled && motionTimer && lastDraw && now - lastDraw > 21) slowFrames++;
    else slowFrames = 0;
    lastDraw = now;
    if (slowFrames >= 3 && resolutionScale > .65 && now - lastAdjustment >= 180) {
      resolutionScale = Math.max(.65, resolutionScale - .15);
      lastAdjustment = now;
      slowFrames = 0;
      if (!resizeFrame) resizeFrame = requestAnimationFrame(() => { resizeFrame = 0; resize(); });
    }
  });
  function setActors(agents) {
    for (const [id, entity] of robots) {
      if (agents[id]?.position) continue;
      entity.destroy();
      robots.delete(id);
    }
    for (const [id, actor] of Object.entries(agents)) {
      const parts = robotParts[actor.kind];
      if (!parts || !actor.position?.every(Number.isFinite)) continue;
      let root = robots.get(id);
      if (!root) {
        root = new pc.Entity(id);
        for (const [type, color, position, scale, rotation] of parts) {
          if (!materials.has(color)) {
            const material = new pc.StandardMaterial();
            material.diffuse.fromString({shell:'#d6dce0', trim:'#e4a03e', dark:'#30373e'}[color]);
            material.emissive.copy(material.diffuse);
            material.emissiveIntensity = .18;
            material.update();
            materials.set(color, material);
          }
          const part = new pc.Entity();
          part.setLocalPosition(...position);
          part.setLocalScale(...scale);
          if (rotation) part.setLocalEulerAngles(...rotation);
          part.addComponent('render', { type, material: materials.get(color), castShadows: false, receiveShadows: false });
          root.addChild(part);
        }
        robots.set(id, root);
        app.root.addChild(root);
      }
      root.setPosition(...actor.position);
      if (actor.orientation?.length === 4 && actor.orientation.every(Number.isFinite)) {
        const [w, x, y, z] = actor.orientation;
        root.setRotation(x, y, z, w);
      } else root.setEulerAngles(0, 0, (actor.yaw || 0) / radians);
    }
    requestFrame();
  }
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
  let content;
  function applyDetail() {
    if (closed || !enabled || motionTimer || !refinedAsset || tier === 'detail') return;
    content.gsplat.asset = refinedAsset;
    tier = 'detail';
    requestFrame();
  }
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
    const ratio = resolutionScale * Math.min(devicePixelRatio || 1, 1.5, 1600 / Math.max(1, viewport.clientWidth));
    const width = Math.max(2, Math.round(viewport.clientWidth * ratio));
    const height = Math.max(2, Math.round(viewport.clientHeight * ratio));
    if (canvas.width !== width || canvas.height !== height) device.resizeCanvas(width, height);
    requestFrame();
  }
  function update(command = {}, interactive = false) {
    if (interactive) {
      if (!motionTimer) { lastDraw = 0; slowFrames = 0; }
      clearTimeout(motionTimer);
      motionTimer = setTimeout(settleMotion, 235);
      if (coarseAsset && tier === 'detail' && distance > 45) {
        content.gsplat.asset = coarseAsset;
        tier = 'preview';
      }
    }
    if (command.reset) setPose(initial);
    if (command.focus) target = command.focus.slice();
    if (command.heading !== undefined) {
      yaw = command.heading;
      pitch = command.pitch ?? .24;
    }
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
    requestFrame();
    return current;
  }
  function settleMotion() {
    motionTimer = 0;
    if (resolutionScale !== 1) {
      resolutionScale = 1;
      resize();
    }
    applyDetail();
  }
  const load = (name, type) => new Promise((resolve, reject) => {
    app.assets.loadFromUrlAndFilename(url(name), name, type, (error, asset) => {
      if (error) reject(Error(String(error)));
      else resolve(asset);
    });
  });
  function requestDetail() {
    if (detailRequested || tier !== 'preview') return;
    detailRequested = true;
    load('site.sog', 'gsplat').then(asset => {
      refinedAsset = asset;
      applyDetail();
    }).catch(() => {});
  }
  let observer;
  try {
    const firstName = manifest.assets['coarse.sog'] ? 'coarse.sog' : 'site.sog';
    const loadFirst = load(firstName, 'gsplat').catch(error => {
      if (firstName === 'site.sog') throw error;
      return load('site.sog', 'gsplat');
    });
    const [site, terrain] = await Promise.all([loadFirst, load('terrain.glb', 'container')]);
    tier = site.name === 'coarse.sog' ? 'preview' : 'detail';
    if (tier === 'preview') coarseAsset = site;
    content = new pc.Entity('Original reconstruction');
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
    const visibleFrame = new Promise((resolve, reject) => {
      const system = app.systems.gsplat;
      const onReady = (camera, layer, ready) => {
        if (!ready) return;
        clearTimeout(timeout);
        system.off('frame:ready', onReady);
        app.once('postrender', resolve);
        requestFrame();
      };
      const timeout = setTimeout(() => {
        system.off('frame:ready', onReady);
        reject(Error('浏览器三维首帧绘制超时'));
      }, 8000);
      system.on('frame:ready', onReady);
    });
    app.start();
    await visibleFrame;
    return {
      device: device.deviceType,
      renderedFrames: () => renderedFrames,
      tier: () => tier,
      pose,
      update,
      setActors,
      align(view) {
        setPose(view);
        return update();
      },
      setActive(active) {
        enabled = active;
        if (active) {
          requestDetail();
          applyDetail();
          requestFrame();
        } else {
          clearTimeout(motionTimer);
          settleMotion();
          app.renderNextFrame = false;
        }
      },
      close() {
        closed = true;
        clearTimeout(motionTimer);
        cancelAnimationFrame(resizeFrame);
        observer.disconnect();
        app.destroy();
        for (const material of materials.values()) material.destroy();
      },
    };
  } catch (error) {
    observer?.disconnect();
    app.destroy();
    throw error;
  }
}
