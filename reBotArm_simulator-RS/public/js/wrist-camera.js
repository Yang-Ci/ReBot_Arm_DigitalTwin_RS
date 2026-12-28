(function () {
  const MODELS = Object.freeze({ none: '', d405: 'D405', d435i: 'D435i', gemini2: 'Gemini 2', uvc32: 'UVC 32×32 · ET-S231' });
  const ASSET_VERSION = '20261228-mount2';
  const STORAGE_KEY = 'rebotarm.rs.wristCamera';
  const SIM_STORAGE_KEY = STORAGE_KEY + '.simulation';

  // Geometry is shared by the solid assembly and its ghost. Dispose each
  // resource once, only after both have been detached.
  function disposeAssemblies(...roots) {
    const resources = new Set();
    roots.filter(Boolean).forEach((root) => {
      if (root.parent) root.parent.remove(root);
      root.traverse((child) => {
        if (child.geometry) resources.add(child.geometry);
        const materials = Array.isArray(child.material) ? child.material : [child.material];
        materials.filter(Boolean).forEach((material) => {
          resources.add(material);
          Object.values(material).forEach((value) => {
            if (value?.isTexture) resources.add(value);
          });
        });
      });
    });
    resources.forEach((resource) => resource.dispose());
  }

  // Finishes local to the wrist attachment. The URDF palette is display RGB.
  const FINISHES = {
    silver: [0.33, 0.48], graphite: [0.38, 0.39], mount_black: [0.57, 0.03],
    fastener: [0.36, 0.63], drive: [0.52, 0.21],
    mask: [0.17, 0.19], barrel: [0.36, 0.22], trim: [0.29, 0.62],
    glass: [0.13, 0.24], projector: [0.17, 0.18], pupil: [0.19, 0.12],
    board: [0.47, 0.08], gold: [0.31, 0.54], ceramic: [0.56, 0.02]
  };

  // STL doesn't carry UVs. Project in the generated panel's local XY plane.
  // Each optical dome has one apex on its axis. Use these to fit the same
  // coating to different lens diameters without duplicating the CAD layout.
  function projectFront(geometry, kind) {
    const lenses = kind === 'glass' || kind === 'projector';
    geometry.computeBoundingBox();
    const { min, max } = geometry.boundingBox;
    const positions = geometry.getAttribute('position');
    const uv = new Float32Array(positions.count * 2);
    const axes = new Set();
    if (lenses) {
      for (let i = 0; i < positions.count; i++) {
        if (positions.getZ(i) === max.z) axes.add(positions.getX(i));
      }
    }
    const spans = Array.from(axes, x => ({ x, radius: 0 }));
    const closest = x => spans.reduce((a, b) => Math.abs(x - a.x) < Math.abs(x - b.x) ? a : b);
    if (lenses) {
      for (let i = 0; i < positions.count; i++) {
        const span = closest(positions.getX(i));
        span.radius = Math.max(span.radius, Math.abs(positions.getY(i)));
      }
    }
    for (let i = 0; i < positions.count; i++) {
      const x = positions.getX(i), y = positions.getY(i);
      if (kind === 'board') {
        // The board axes point right and down as seen from behind the module.
        // Use a blank patch of solder mask on the back and cut edges.
        const front = geometry.attributes.normal.getZ(i) > 0.99;
        uv[2 * i] = front ? (max.x - x) / (max.x - min.x) : 0.5;
        uv[2 * i + 1] = front ? (max.y - y) / (max.y - min.y) : 0.5;
      } else if (lenses) {
        const span = closest(x);
        const dx = (x - span.x) / span.radius, dy = y / span.radius;
        uv[2 * i] = 0.5 + dx * 0.5;
        uv[2 * i + 1] = 0.5 + dy * 0.5;
        // A continuous crown normal prevents the STL's individual facets
        // from breaking up specular highlights. Keep the flat rear unchanged.
        const normals = geometry.attributes.normal;
        if (normals.getZ(i) > 0.5) {
          const slope = 2 * (max.z - min.z) / span.radius;
          const nz = 1 / Math.hypot(slope * dx, slope * dy, 1);
          normals.setXYZ(i, slope * dx * nz, slope * dy * nz, nz);
        }
      } else {
        uv[2 * i] = (x - min.x) / (max.x - min.x);
        uv[2 * i + 1] = (y - min.y) / (max.y - min.y);
      }
    }
    geometry.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
  }

  // Match the print direction of the black PLA brackets. The CAD vertices
  // are in mm, so the 0.2 mm layers stay the same size on all three mounts.
  function projectLayers(geometry) {
    const p = geometry.getAttribute('position');
    const uv = new Float32Array(2 * p.count);
    for (let i = 0; i < p.count; i++) {
      uv[2 * i] = (p.getX(i) + 0.73 * p.getZ(i)) / 6.4;
      uv[2 * i + 1] = p.getY(i) / 6.4;
    }
    geometry.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
  }

  function printLayers() {
    const size = 256;
    const pixels = new Uint8Array(size * size * 4);
    let seed = 601;
    for (let y = 0; y < size; y++) {
      const ridge = Math.cos(y * Math.PI / 4);
      const layer = 5 * Math.sin(Math.floor(y / 8) * 3.7);
      for (let x = 0; x < size; x++) {
        seed = (1664525 * seed + 1013904223) >>> 0;
        const shade = Math.round(215 + layer + 23 * ridge + 12 * (seed / 2147483648 - 1));
        const i = (y * size + x) * 4;
        pixels[i] = pixels[i + 1] = pixels[i + 2] = shade;
        pixels[i + 3] = 255;
      }
    }
    const texture = new THREE.DataTexture(pixels, size, size, THREE.RGBAFormat);
    texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
    texture.magFilter = THREE.LinearFilter;
    texture.minFilter = THREE.LinearMipmapLinearFilter;
    texture.generateMipmaps = true;
    texture.needsUpdate = true;
    return texture;
  }

  function finishCamera(root) {
    const palette = new Map();
    root.traverse(child => {
      if (!child.isMesh) return;
      const source = child.material;
      const kind = source.name?.replace(/^camera_/, '');
      if (!Object.hasOwn(FINISHES, kind)) return;
      if (source.map) {
        projectFront(child.geometry, kind);
        source.map.encoding = THREE.sRGBEncoding;
      }
      if (kind === 'mount_black') projectLayers(child.geometry);
      if (!palette.has(kind)) {
        const [roughness, metalness] = FINISHES[kind];
        const layers = kind === 'mount_black' ? printLayers() : null;
        palette.set(kind, new THREE.MeshStandardMaterial({
          name: source.name, roughness, metalness,
          color: source.map ? 0xffffff : source.color.clone().convertSRGBToLinear(),
          map: source.map || layers, bumpMap: layers, bumpScale: 0.000048,
          side: THREE.DoubleSide
        }));
      }
      child.material = palette.get(kind);
    });
  }

  function loadAssembly(model) {
    return new Promise((resolve, reject) => {
      let assembly;
      let failure;
      const manager = new THREE.LoadingManager();
      manager.onError = (url) => { failure = new Error(`Camera asset failed: ${url}`); };
      manager.onLoad = () => {
        if (failure || !assembly) {
          disposeAssemblies(assembly);
          reject(failure || new Error('Camera URDF did not load'));
        } else {
          resolve(assembly);
        }
      };
      const loader = new URDFLoader(manager);
      // Supply error callbacks for both formats: an incomplete assembly must
      // never replace the previously visible camera.
      loader.loadMeshCb = (url, loadingManager, done) => {
        const onError = (error) => {
          failure = error || new Error(`Camera mesh failed: ${url}`);
          done(null, failure);
        };
        if (/\.dae$/i.test(url)) {
          new THREE.ColladaLoader(loadingManager).load(url, (dae) => {
            // D435 Collada groups bypass URDFLoader's mesh material assignment.
            dae.scene.traverse((child) => {
              if (!child.isMesh) return;
              child.material.name = 'camera_silver';
              if (!child.geometry.getAttribute('normal')) {
                child.geometry.computeVertexNormals();
              }
            });
            done(dae.scene);
          }, undefined, onError);
        } else {
          // The service worker keeps meshes cache-first. Refresh changed
          // parts without refetching the large unmodified vendor housings.
          const changed = url.includes('/details/') || url.endsWith('/uvc32/board.stl');
          new THREE.STLLoader(loadingManager).load(changed ? url + '?v=' + ASSET_VERSION : url, (geometry) => {
            done(new THREE.Mesh(geometry, new THREE.MeshPhongMaterial()));
          }, undefined, onError);
        }
      };
      loader.load(new URL(`models/wrist-cameras/urdf/${model}.urdf?v=${ASSET_VERSION}`, document.baseURI).href,
        (loaded) => { assembly = loaded; }, undefined,
        (error) => { failure = error; });
    });
  }

  class WristCamera {
    constructor(select, status, styleRobot, onChange) {
      this.select = select;
      this.status = status;
      this.styleRobot = styleRobot;
      this.onChange = onChange;
      this.active = 'none';
      this.revision = 0;
      this.statusKey = 'wrist.none';
      this.statusModel = 'none';
      let saved, simulation;
      try {
        saved = localStorage.getItem(STORAGE_KEY);
        simulation = localStorage.getItem(SIM_STORAGE_KEY);
      } catch (_) {}
      this.localModel = Object.hasOwn(MODELS, saved) ? saved : 'none';
      this.simulationChoice = Object.hasOwn(MODELS, simulation) ? simulation : 'simulation';
      this.simulationModel = '';
      this.followOption = this.select.querySelector('option[value="simulation"]');
      this.requested = this.localModel;
      this.select.value = this.requested;
      this.select.disabled = true;
      this.select.addEventListener('change', () => this.setModel(this.select.value, true));
      window.rebotI18n?.onLangChange(() => this.renderStatus());
      this.renderStatus();
    }

    attach(robot, ghostRobot) {
      this.wrist = robot.getObjectByName('gripper_end');
      this.ghostWrist = ghostRobot.getObjectByName('gripper_end');
      this.select.disabled = !this.wrist || !this.ghostWrist;
      if (this.select.disabled) {
        this.setStatus('wrist.failed', this.requested);
        return;
      }
      this.setModel(this.simulationModel ? this.simulationChoice : this.localModel);
    }

    // A live simulation has its own layer preference. Its model updates never
    // write to the simulator, the USB selector, or the offline assembly.
    setSimulationModel(model) {
      if (model === this.simulationModel || (model && !Object.hasOwn(MODELS, model))) return;
      this.simulationModel = model;
      this.followOption.hidden = !model;
      const choice = model ? this.simulationChoice : this.localModel;
      if (choice === 'simulation' || choice !== this.select.value) this.setModel(choice);
    }

    setStatus(key, model) {
      this.statusKey = key;
      this.statusModel = model;
      this.renderStatus();
    }

    renderStatus() {
      this.status.textContent = window.rebotI18n.t(this.statusKey, { model: MODELS[this.statusModel] });
    }

    async setModel(choice, remember = false) {
      const model = choice === 'simulation' ? this.simulationModel : choice;
      if (!Object.hasOwn(MODELS, model) || !this.wrist) return false;
      const revision = ++this.revision;
      this.requested = model;
      this.select.value = choice;
      this.select.setAttribute('aria-busy', model === 'none' ? 'false' : 'true');
      this.setStatus(model === 'none' ? 'wrist.none' : 'wrist.loading', model);
      let next;
      let nextGhost;
      try {
        if (model !== 'none') {
          next = await loadAssembly(model);
          if (revision !== this.revision) {
            disposeAssemblies(next);
            return false;
          }
          this.styleRobot(next, false);
          finishCamera(next);
          nextGhost = next.clone(true);
          this.styleRobot(nextGhost, true);
        }
        disposeAssemblies(this.assembly, this.ghostAssembly);
        this.assembly = next;
        this.ghostAssembly = nextGhost;
        if (next) this.wrist.add(next);
        if (nextGhost) this.ghostWrist.add(nextGhost);
        this.active = model;
        this.onChange?.();
        if (remember) {
          if (this.simulationModel) this.simulationChoice = choice;
          else this.localModel = choice;
          try { localStorage.setItem(this.simulationModel ? SIM_STORAGE_KEY : STORAGE_KEY, choice); } catch (_) {}
        }
        this.setStatus(model === 'none' ? 'wrist.none' : 'wrist.ready', model);
        return true;
      } catch (error) {
        disposeAssemblies(next, nextGhost);
        if (revision !== this.revision) return false;
        console.warn('Wrist camera switch failed:', error);
        this.requested = this.active;
        this.select.value = this.active;
        this.setStatus('wrist.failed', model);
        return false;
      } finally {
        if (revision === this.revision) this.select.setAttribute('aria-busy', 'false');
      }
    }

    getDiagnostics() {
      const pose = (root, name) => {
        const link = root?.getObjectByName(name);
        if (!link) return null;
        link.updateWorldMatrix(true, false);
        const position = link.getWorldPosition(new THREE.Vector3());
        const rotation = link.getWorldQuaternion(new THREE.Quaternion());
        return { position: position.toArray(), quaternion: rotation.toArray() };
      };
      return {
        active: this.active,
        requested: this.requested,
        loading: this.select.getAttribute('aria-busy') === 'true',
        mount: pose(this.assembly, 'camera_mount_link'),
        camera: pose(this.assembly, 'camera_link'),
        ghostCamera: pose(this.ghostAssembly, 'camera_link')
      };
    }
  }

  window.RebotWristCamera = WristCamera;
})();
