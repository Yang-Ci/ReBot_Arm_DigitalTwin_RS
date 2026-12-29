(function () {
  // A missing viewer script must not break the independent camera console.
  if (!window.THREE || !window.createJointCallouts || !window.createTcpKinematics ||
      !window.createTcpGizmo || !window.RebotWristCamera) {
    failLoad('Missing 3D viewer dependency');
    return;
  }
  const DEG = Math.PI / 180;
  const t = window.rebotI18n ? window.rebotI18n.t : (k) => k;
  const RAD = 180 / Math.PI;
  const NOMINAL_REACH = 0.56;
  const GRIPPER_COMMAND_MAX = 0.10;
  const GRIPPER_FINGER_TRAVEL_M = GRIPPER_COMMAND_MAX / 2;
  const GRIPPER_ANIMATION_MS = 520;
  const FAKE_GRASP_LOCAL_OFFSET = new THREE.Vector3(-0.05, 0, -0.02);
  const TABLE_CENTER_X = 0.38;
  const TABLE_WIDTH = 0.50;
  const TABLE_DEPTH = 0.90;
  const TABLE_SURFACE_Y = 0.10;
  const TABLE_THICKNESS = 0.03;
  const LANDING_MARKER_MS = 250;
  const MUJOCO_OBJECT_COLORS = Object.freeze({
    red_cube: 'red',
    blue_block: 'blue',
    yellow_cylinder: 'yellow'
  });
  const ROS_TO_THREE_FRAME = new THREE.Quaternion().setFromAxisAngle(
    new THREE.Vector3(1, 0, 0),
    -Math.PI / 2
  );
  const THREE_TO_ROS_FRAME = ROS_TO_THREE_FRAME.clone().invert();

  // URDF supplies all nine colours. Tune the shaded appearance for Three.js.
  const URDF_FINISH_PARAMS = Object.freeze({
    rs_base_black: { roughness: 0.43, metalness: 0.54 },
    rs_motor_black: { roughness: 0.40, metalness: 0.32 },
    rs_pla_black: { roughness: 0.67, metalness: 0 },
    rs_wordmark_black: { roughness: 0.76, metalness: 0 },
    rs_anodized_silver: { roughness: 0.37, metalness: 0.48 },
    rs_seeed_green: { roughness: 0.54, metalness: 0 },
    rs_mount_graphite: { roughness: 0.42, metalness: 0.42, color: 0x292c2e },
    rs_cd_silver: { roughness: 0.48, metalness: 0.36, color: 0x929d99 },
    rs_fastener_steel: { roughness: 0.31, metalness: 0.53, color: 0x414548 }
  });

  const jointDefs = [
    { name: 'joint1', label: 'joint.j1', min: -2.8, max: 2.8, home: 0 },
    { name: 'joint2', label: 'joint.j2', min: 0, max: 3.14, home: 0 },
    { name: 'joint3', label: 'joint.j3', min: 0, max: 3.14, home: 0 },
    { name: 'joint4', label: 'joint.j4', min: -1.57, max: 1.57, home: 0 },
    { name: 'joint5', label: 'joint.j5', min: -1.57, max: 1.57, home: 0 },
    { name: 'joint6', label: 'joint.j6', min: -3.14, max: 3.14, home: 0 },
    { name: 'gripper', label: 'joint.gripper', min: 0, max: GRIPPER_COMMAND_MAX, home: 0, unit: 'm' }
  ];

  const armJoints = jointDefs.filter(joint => joint.name !== 'gripper');
  const armNames = armJoints.map(joint => joint.name);
  let kinematics;
  let poseLibrary;
  let assistantPreview = false;

  // J1–J6 in degrees, then jaw opening in mm. In base_link, +X is forward
  // and +Y is left. J1 rotates about -Z. The RS model folds at zero.
  const presets = {
    ready: { label: 'preset.ready', angles: [0, 45, 60, -40, 0, 0, 0] },
    forward: { label: 'preset.forward', angles: [0, 82, 82, -45, 0, 0, 90] },
    left: { label: 'preset.left', angles: [-30, 100, 108, -78, 0, 0, 90] },
    right: { label: 'preset.right', angles: [30, 100, 108, -78, 0, 0, 20] },
    inspect: { label: 'preset.inspect', angles: [0, 70, 105, -80, 0, 0, 45] },
    fold: { label: 'preset.fold', angles: [0, 0, 0, 0, 0, 0, 0] }
  };
  const PRESET_MIN_DURATION_MS = 1200;
  const PRESET_MAX_DURATION_MS = 6000;
  const PRESET_PEAK_SPEED_RAD_S = 0.55;

  let scene;
  let camera;
  let jointControls;
  const viewCenter = new THREE.Vector3(0.20, 0.15, 0);
  const viewSize = new THREE.Vector2();
  let sceneDirty = true;
  let sceneResizeObserver;
  let renderer;
  let controls;
  let robot;
  let robotFrame;
  let ghostRobot;
  const ghostAngles = {};
  let wristCamera;
  let ghostDisplayActive = false;
  let hardwareFeedbackDriven = false;
  let simulationFeedbackDriven = false;
  let mujocoSceneGroup;
  let wristSnapshot;
  let depthSnapshot;
  let showDepthPoints = false;
  let envelopeGroup;
  let workspacePlanarReach = NOMINAL_REACH;
  let workspaceVerticalReach = NOMINAL_REACH;
  let targetGhost;
  let tcpMarker;
  let dragErrorLine;
  let tableContactMarker;
  let contactAt = 0;
  let objectContact = null;
  let measuredGrasp = null;
  let physicalObjects = false;
  const contactMarkers = [];
  let dragStatus = { text: '', action: '', limited: false };
  let animation = null;
  let currentAngles = {};
  let targetAngles = {};
  let moveStartAngles = {};
  let moveStart = 0;
  let moveSource;
  let moveDuration = 900;
  let gripperMotion = null;
  let rosMotionActive = false;
  let dragMode = false;
  let draggingTcp = false;
  let holdDragView = false;
  let tcpGizmo;
  const tcpOrientation = new THREE.Quaternion();
  const tcpRpy = new THREE.Euler();
  let dragConstraint = null;
  let dragMoved = false;
  let dragPending = false;
  let dragPlane = null;
  const dragGrabOffset = new THREE.Vector3();
  let dragBounds;
  const dragRay = new THREE.Raycaster();
  const dragPointer = new THREE.Vector2();
  let dragTarget = new THREE.Vector3();
  let dragLastTime = 0;
  let dragPointerId = null;
  let dragTargetClamped = false;
  let dragSettling = false;
  let dragSettleStart = 0;
  let dragSettleLastTime = 0;
  // The IK reference and the measured arm can diverge at a physical contact.
  // Always continue solving from the previous command in mirrored simulation.
  let dragCommandAngles = null;
  const DRAG_SETTLE_TIMEOUT_MS = 1400;
  const DRAG_SETTLE_TARGET_ERROR = 0.002;
  let teachingRecording = false;
  let teachingStart = 0;
  let teachingLastSample = 0;
  let teachingWaypoints = [];
  let teachingPlayback = null;
  let teachingSource = 'web';
  let teachingMode = 'path';
  const teachingZero = Object.fromEntries(armJoints.map(joint => [joint.name, joint.home]));
  let teachingInitialJoints = teachingZero;
  let readTeachingPose = () => hardwareFeedbackDriven ? null : currentAngles;
  const teachingStartOptions = new Map();
  let hardwareTeachOriginNs = null;
  let hardwareTeachFallbackStart = 0;
  const TEACH_SAMPLE_INTERVAL_MS = 90;
  const TEACH_MIN_TCP_STEP = 0.004;
  const TEACH_REPLAY_SAMPLE_HZ = 30;
  const TEACH_REPLAY_MAX_POINTS = 1500;
  const TEACH_REPLAY_RETURN_SPEED_RAD_S = 1.2;
  const TEACH_ENDPOINT_DURATION_MS = 3000;
 const commandListeners = new Set();
  let carriedObject = null;
  let mujocoObjectFeedbackAt = 0;
  const taskObjects = new Map();

  const els = {
    host: document.getElementById('scene-host'),
    cameraDialog: document.getElementById('camera-dialog'),
    loading: document.getElementById('loading-mask'),
    loadingText: document.getElementById('loading-text'),
    status: document.getElementById('load-status'),
    tcp: ['x', 'y', 'z'].map(axis => document.getElementById('tcp-' + axis)),
    reach: document.getElementById('reach-state'),
    dragMarker: document.getElementById('drag-marker'),
    tcpFrame: document.getElementById('tcp-frame'),
    tcpRpy: ['roll', 'pitch', 'yaw'].map(name => document.getElementById('tcp-' + name)),
    dragAction: document.getElementById('drag-action'),
    showGhost: document.getElementById('toggle-ghost'),
    dragHud: document.getElementById('drag-hud'),
    dragStatus: document.getElementById('drag-status'),
    teachRecord: document.getElementById('teach-record'),
    teachHardwareRecord: document.getElementById('teach-hardware-record'),
    teachHardwareMode: document.getElementById('teach-hardware-mode'),
    teachStartRow: document.getElementById('teach-start-row'),
    teachStartPose: document.getElementById('teach-start-pose'),
    teachStartCapture: document.getElementById('teach-start-capture'),
    teachStartAngles: document.getElementById('teach-start-angles'),
    teachReplay: document.getElementById('teach-replay'),
    teachExport: document.getElementById('teach-export'),
    teachImport: document.getElementById('teach-import'),
    teachImportFile: document.getElementById('teach-import-file'),
    teachClear: document.getElementById('teach-clear'),
    teachStatus: document.getElementById('teach-status'),
    teachExportText: document.getElementById('teach-export-text'),
    joints: document.getElementById('joint-controls'),
    presets: document.getElementById('preset-buttons'),
    customPoses: document.getElementById('custom-poses'),
    planTrajectory: document.getElementById('plan-trajectory'),
    playPath: document.getElementById('play-path'),
    stopPath: document.getElementById('stop-path'),
    toggleDrag: document.getElementById('toggle-drag')
  };

  jointDefs.forEach((joint) => {
    currentAngles[joint.name] = joint.home;
    targetAngles[joint.name] = joint.home;
  });

  init();

  function init() {
    buildControls();
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    } catch (error) {
      failLoad(error, 'load.webgl');
      return;
    }
    setupScene();
    setupEvents();
    wristCamera = new window.RebotWristCamera(
      document.getElementById('wrist-camera-model'),
      document.getElementById('wrist-camera-model-status'),
      styleRobot,
      () => invalidateScene(true)
    );
    updateTeachingStatus();
    loadRobot().catch(error => failLoad(error));
    animate();
  }

  function buildControls() {
    Object.entries(presets).forEach(([key, preset]) => {
      const button = document.createElement('button');
      button.type = 'button';
      button.dataset.preset = key;
      button.textContent = t(preset.label);
      button.addEventListener('click', () => applyPreset(key));
      els.presets.appendChild(button);
    });

    if (window.createPoseLibrary) {
      poseLibrary = window.createPoseLibrary(els.customPoses, jointDefs, () => ({ ...currentAngles }), moveToPreset);
    } else {
      els.customPoses.hidden = true;
    }
    jointControls = window.createJointCallouts(els.joints, jointDefs, editJoint);
  }

  function editJoint(name, value, phase) {
    cancelTcpDrag();
    if (phase === 'input') stopPath();
    setGhostDisplay(false);
    if (hardwareFeedbackDriven || (name === 'gripper' && simulationFeedbackDriven)) {
      emitCommand({ type: 'joint', name, value, source: 'slider', phase, stamp: performance.now() });
      return;
    }
    setJoint(name, value, true, { source: 'slider', phase });
    syncGhostToRobot();
  }

  // Camera motion and overlays can reuse the directional light's shadow map.
  function invalidateScene(shadows = false) {
    sceneDirty = true;
    if (shadows && renderer) renderer.shadowMap.needsUpdate = true;
  }

  function setupScene() {
    scene = new THREE.Scene();

    camera = new THREE.PerspectiveCamera(46, getAspect(), 0.01, 20);
    resetCamera();

    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setSize(els.host.clientWidth, els.host.clientHeight);
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.autoUpdate = false;
    renderer.shadowMap.needsUpdate = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    renderer.domElement.addEventListener('webglcontextrestored', () => invalidateScene(true));
    // This project ships Three.js r128, which uses outputEncoding. Keep the
    // newer property as a forward-compatible path when the library is updated.
    if ('outputColorSpace' in renderer && THREE.SRGBColorSpace) {
      renderer.outputColorSpace = THREE.SRGBColorSpace;
    } else if (THREE.sRGBEncoding !== undefined) {
      renderer.outputEncoding = THREE.sRGBEncoding;
    }
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 0.98;
    els.host.appendChild(renderer.domElement);

    controls = createOrbit(camera, renderer.domElement, viewCenter);

    robotFrame = new THREE.Group();
    robotFrame.rotation.x = -Math.PI / 2;
    scene.add(robotFrame);

    setupLights();
    createWorkbench();
    createDirectionAxes();
    envelopeGroup = createEnvelope();
    scene.add(envelopeGroup);

    tcpMarker = new THREE.Mesh(
      new THREE.SphereGeometry(0.012, 24, 16),
      new THREE.MeshStandardMaterial({ color: 0x33d6b0, emissive: 0x0a4d3d, emissiveIntensity: 0.9 })
    );
    tcpMarker.visible = false;
    scene.add(tcpMarker);

    targetGhost = new THREE.Mesh(
      new THREE.SphereGeometry(0.018, 28, 18),
      new THREE.MeshBasicMaterial({ color: 0xf2a541, transparent: true, opacity: 0.85 })
    );
    targetGhost.visible = false;
    scene.add(targetGhost);

    dragErrorLine = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
      new THREE.LineBasicMaterial({ color: 0xff6b5f, transparent: true, opacity: 0.82 })
    );
    dragErrorLine.frustumCulled = false;
    dragErrorLine.visible = false;
    scene.add(dragErrorLine);
  }

  function setupLights() {
    scene.add(new THREE.HemisphereLight(0xf6f9ff, 0x777f87, 0.78));

    const key = new THREE.DirectionalLight(0xfffaf2, 1.23);
    key.position.set(1.4, 2.2, 1.2);
    key.castShadow = true;
    key.shadow.mapSize.set(2048, 2048);
    key.shadow.normalBias = 0.00065;
    key.shadow.bias = -0.00004;
    key.shadow.camera.near = 0.1;
    key.shadow.camera.far = 6;
    key.shadow.camera.left = -1.4;
    key.shadow.camera.right = 1.4;
    key.shadow.camera.top = 1.4;
    key.shadow.camera.bottom = -1.4;
    scene.add(key);

    const side = new THREE.DirectionalLight(0xe4ecff, 0.38);
    side.position.set(-1, 0.6, -1.2);
    scene.add(side);

    const rim = new THREE.DirectionalLight(0xf4f8ff, 0.42);
    rim.position.set(-0.8, 1.5, 1.8);
    scene.add(rim);
  }

  function createWorkbench() {
    // Fade the 5 cm grid into the background before its outer edges.
    const grid = new THREE.GridHelper(3.6, 72);
    grid.material.dispose();
    grid.material = new THREE.ShaderMaterial({
      transparent: true,
      depthWrite: false,
      vertexShader: `
        varying vec2 ground;
        void main() {
          ground = position.xz;
          gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
        }`,
      fragmentShader: `
        varying vec2 ground;
        void main() {
          float fade = 1.0 - smoothstep(0.32, 1.52, length(ground - vec2(0.15, 0.0)));
          gl_FragColor = vec4(0.46, 0.51, 0.60, 0.19 * fade);
        }`
    });
    scene.add(grid);

    // Ground the base on the transparent stage using the existing key-light map.
    const ground = new THREE.Mesh(
      new THREE.PlaneGeometry(3.6, 3.6),
      new THREE.ShadowMaterial({ color: 0x182235, opacity: 0.13, depthWrite: false })
    );
    ground.rotation.x = -Math.PI / 2;
    ground.position.y = -0.001;
    ground.receiveShadow = true;
    scene.add(ground);

    mujocoSceneGroup = new THREE.Group();
    mujocoSceneGroup.name = 'mujoco-task-scene';

    const table = new THREE.Mesh(
      new THREE.BoxGeometry(TABLE_WIDTH, TABLE_THICKNESS, TABLE_DEPTH),
      new THREE.MeshStandardMaterial({
        color: 0x697181,
        map: createTableTexture(),
        roughness: 0.66,
        metalness: 0.08
      })
    );
    table.name = 'mujoco-task-table';
    table.position.set(TABLE_CENTER_X, TABLE_SURFACE_Y - TABLE_THICKNESS / 2, 0);
    table.castShadow = true;
    table.receiveShadow = true;
    table.userData.collisionKind = 'table';
    mujocoSceneGroup.add(table);

    tableContactMarker = new THREE.Mesh(
      new THREE.SphereGeometry(0.007, 16, 12),
      new THREE.MeshBasicMaterial({ color: 0xff6b35, depthTest: false, depthWrite: false, transparent: true })
    );
    tableContactMarker.name = 'arm-table-contact';
    tableContactMarker.renderOrder = 100;
    tableContactMarker.visible = false;
    mujocoSceneGroup.add(tableContactMarker);

    const tableOutline = new THREE.LineSegments(
      new THREE.EdgesGeometry(table.geometry, 28),
      new THREE.LineBasicMaterial({ color: 0xb9c3c0, transparent: true, opacity: 0.34 })
    );
    tableOutline.position.copy(table.position);
    mujocoSceneGroup.add(tableOutline);
    mujocoSceneGroup.add(createTaskSpace());

    const sceneToggle = document.getElementById('toggle-mujoco-scene');
    mujocoSceneGroup.visible = !sceneToggle || sceneToggle.checked;
    scene.add(mujocoSceneGroup);
  }

  function createTableTexture() {
    const canvas = document.createElement('canvas');
    canvas.width = 192;
    canvas.height = 192;
    const ctx = canvas.getContext('2d');
    const image = ctx.createImageData(canvas.width, canvas.height);
    let seed = 601;
    for (let y = 0; y < canvas.height; y += 1) {
      for (let x = 0; x < canvas.width; x += 1) {
        seed = (seed * 1664525 + 1013904223) >>> 0;
        const grain = ((seed >>> 24) / 255 - 0.5) * 10;
        const streak = Math.sin(y * 0.19) * 1.8;
        const index = (y * canvas.width + x) * 4;
        image.data[index] = clamp(88 + grain + streak, 0, 255);
        image.data[index + 1] = clamp(96 + grain + streak, 0, 255);
        image.data[index + 2] = clamp(93 + grain + streak, 0, 255);
        image.data[index + 3] = 255;
      }
    }
    ctx.putImageData(image, 0, 0);
    const texture = new THREE.CanvasTexture(canvas);
    texture.wrapS = THREE.RepeatWrapping;
    texture.wrapT = THREE.RepeatWrapping;
    texture.repeat.set(2.8, 2.8);
    texture.anisotropy = Math.min(8, renderer.capabilities.getMaxAnisotropy());
    if ('colorSpace' in texture && THREE.SRGBColorSpace) texture.colorSpace = THREE.SRGBColorSpace;
    else if (THREE.sRGBEncoding !== undefined) texture.encoding = THREE.sRGBEncoding;
    return texture;
  }

  function createDirectionAxes() {
    const origin = new THREE.Vector3(0, 0.006, 0);
    scene.add(
      new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), origin, 0.18, 0xef5a4d, 0.035, 0.012),
      new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), origin, 0.18, 0x77c96b, 0.035, 0.012),
      new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), origin, 0.18, 0x5fa8ff, 0.035, 0.012)
    );
  }

  function createEnvelope() {
    const group = new THREE.Group();
    const mainMat = new THREE.LineBasicMaterial({ color: 0x33d6b0, transparent: true, opacity: 0.32 });
    const guideMat = new THREE.LineBasicMaterial({ color: 0x33d6b0, transparent: true, opacity: 0.18 });
    const radius = workspacePlanarReach;
    const heightLimit = workspaceVerticalReach;

    [0, 0.25, 0.5, 0.75, 0.95].forEach((ratio) => {
      const height = heightLimit * ratio;
      const ringRadius = radius * Math.sqrt(Math.max(0, 1 - ratio * ratio));
      group.add(makeCircleLine(ringRadius, height, height === 0 ? mainMat : guideMat));
    });

    for (let i = 0; i < 12; i += 1) {
      group.add(makeVerticalArc(radius, heightLimit, (i / 12) * Math.PI * 2, i % 3 === 0 ? mainMat : guideMat));
    }
    return group;
  }

  function makeCircleLine(radius, y, mat) {
    const points = [];
    for (let i = 0; i <= 128; i++) {
      const a = (i / 128) * Math.PI * 2;
      points.push(new THREE.Vector3(Math.cos(a) * radius, y, Math.sin(a) * radius));
    }
    return new THREE.Line(new THREE.BufferGeometry().setFromPoints(points), mat);
  }

  function makeVerticalArc(radius, heightLimit, yaw, mat) {
    const points = [];
    for (let i = 0; i <= 72; i++) {
      const a = (i / 72) * Math.PI / 2;
      const r = Math.cos(a) * radius;
      const y = Math.sin(a) * heightLimit;
      points.push(new THREE.Vector3(Math.cos(yaw) * r, y, Math.sin(yaw) * r));
    }
    return new THREE.Line(new THREE.BufferGeometry().setFromPoints(points), mat);
  }

  const wristColors = { red: 0xe13932, blue: 0x236bd0, yellow: 0xfabb0b, green: 0x239a63, orange: 0xf77b23, purple: 0x8f53db };

  function measuredPart(target, block, destination = false) {
    const width = block.width_mm / 1000, height = block.height_mm / 1000, length = block.length_mm / 1000;
    const geom = block.shape === 'cylinder' ? new THREE.CylinderGeometry(width/2, width/2, height, 48)
      : new THREE.BoxGeometry(length, height, width);
    const mesh = new THREE.Mesh(geom, new THREE.MeshStandardMaterial({
      color: wristColors[block.color], roughness: .55, metalness: .03,
      transparent: destination, opacity: destination ? .18 : 1, depthWrite: !destination
    }));
    mesh.position.set(target.x, target.z, -target.y);
    mesh.rotation.y = target.yaw;
    mesh.castShadow = !destination;
    if (destination) {
      mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(geom, 20),
        new THREE.LineBasicMaterial({ color: wristColors[block.color] })));
    }
    return mesh;
  }

  function depthTriangles(cloud, positions) {
    if (!Array.isArray(cloud.grid) || cloud.grid.length !== 2 ||
        !cloud.grid.every(d => Number.isInteger(d) && d >= 2 && d <= 640)) return [];
    const [rows, cols] = cloud.grid;
    const length = rows*cols;
    if (length > 19200 || typeof cloud.mask !== 'string' || cloud.mask.length > 3200) return [];
    let mask, solids;
    if (typeof cloud.solids !== 'string' || cloud.solids.length > 3200) return [];
    try { mask = atob(cloud.mask); solids = atob(cloud.solids); } catch { return []; }
    if (mask.length !== Math.ceil(length/8) || solids.length !== Math.ceil(cloud.count/8)) return [];
    const grid = new Int32Array(length);
    let n = 0;
    for (let i = 0; i < length; i++) {
      grid[i] = -1;
      if (!(mask.charCodeAt(i >> 3) & (1 << (i & 7)))) continue;
      if (!(solids.charCodeAt(n >> 3) & (1 << (n & 7)))) grid[i] = n;
      n++;
    }
    if (n !== cloud.count) return [];
    const indices = [];
    // Only join adjacent samples on the same visible surface. Never span
    // invalid pixels, a depth discontinuity or an occluded region.
    function edge(a, b) {
      const dx = positions[3*a] - positions[3*b];
      const dy = positions[3*a+1] - positions[3*b+1];
      const dz = positions[3*a+2] - positions[3*b+2];
      return Math.abs(dy) <= .009 && dx*dx + dy*dy + dz*dz < .014**2;
    }
    function face(a, b, c) {
      if (a >= 0 && b >= 0 && c >= 0 && edge(a, b) && edge(b, c) && edge(a, c)) indices.push(a, b, c);
    }
    for (let row = 1; row < rows; row++) {
      for (let col = 1; col < cols; col++) {
        const i = row*cols + col;
        face(grid[i-cols-1], grid[i-cols], grid[i-1]);
        face(grid[i-cols], grid[i], grid[i-1]);
      }
    }
    return indices;
  }

  function setDepthPoints(enabled) {
    showDepthPoints = Boolean(enabled);
    if (!depthSnapshot) return;
    const surface = depthSnapshot.getObjectByName('rgbd-surface');
    const points = depthSnapshot.getObjectByName('rgbd-points');
    points.visible = showDepthPoints || !surface;
    if (surface) surface.visible = !showDepthPoints;
    depthSnapshot.userData.view = points.visible ? 'points' : 'surface';
    invalidateScene(true);
  }

  // Cloud records are XYZ int16 millimetres in ROS base coordinates plus
  // three sRGB bytes. The physical surfaces are never MuJoCo collision bodies.
  function previewDepthScene(depth) {
    if (depthSnapshot) {
      scene.remove(depthSnapshot);
      depthSnapshot.traverse(part => {
        part.geometry?.dispose();
        part.material?.dispose();
      });
      depthSnapshot = null;
      invalidateScene(true);
    }
    const cloud = depth?.cloud;
    if (!hardwareFeedbackDriven || cloud?.format !== 'xyz16le-rgb8-mm' ||
        !Number.isInteger(cloud.count) || cloud.count < 1 || cloud.count > 19200 ||
        typeof cloud.data !== 'string' || cloud.data.length !== cloud.count*12 ||
        !Array.isArray(depth.rim) || depth.rim.length > 256 ||
        (depth.rim.length < 3 && !(depth.preview_only && depth.mount === 'urdf' && !depth.rim.length)) ||
        !depth.rim.every(p => Array.isArray(p) && p.length === 3 && p.every(Number.isFinite))) return;
    let binary;
    try { binary = atob(cloud.data); } catch { return; }
    if (binary.length !== cloud.count*9) return;
    const bytes = new DataView(Uint8Array.from(binary, c => c.charCodeAt(0)).buffer);
    const positions = new Float32Array(cloud.count*3);
    const colors = new Float32Array(cloud.count*3);
    const linear = Float32Array.from({ length: 256 }, (_, i) =>
      new THREE.Color(i/255, 0, 0).convertSRGBToLinear().r);
    for (let i = 0; i < cloud.count; i++) {
      const offset = i*9;
      positions[i*3] = bytes.getInt16(offset, true)/1000;
      positions[i*3+1] = bytes.getInt16(offset+4, true)/1000;
      positions[i*3+2] = -bytes.getInt16(offset+2, true)/1000;
      for (let c = 0; c < 3; c++) colors[i*3+c] = linear[bytes.getUint8(offset+6+c)];
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
    const points = new THREE.Points(geometry, new THREE.PointsMaterial({
      size: .006, vertexColors: true, sizeAttenuation: true, toneMapped: false
    }));
    points.name = 'rgbd-points';
    const rim = depth.rim.map(([x, y, z]) => new THREE.Vector3(x, z+.001, -y));
    depthSnapshot = new THREE.Group();
    depthSnapshot.name = 'rgbd-scene';
    depthSnapshot.add(points);
    if (rim.length) {
      const outline = new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(rim),
        new THREE.LineBasicMaterial({ color: depth.preview_only ? 0xe4a240 : 0x169787, toneMapped: false }));
      outline.name = 'rgbd-table';
      depthSnapshot.add(outline);
    }
    const triangles = depthTriangles(cloud, positions);
    if (triangles.length) {
      const surface = new THREE.Group();
      surface.name = 'rgbd-surface';
      const surfaceGeometry = geometry.clone();
      surfaceGeometry.setIndex(triangles);
      surface.add(new THREE.Mesh(surfaceGeometry, new THREE.MeshBasicMaterial({
        vertexColors: true, side: THREE.DoubleSide, toneMapped: false
      })));
      // Filled solids represent the measured upright shapes, including the
      // sides the camera cannot see. The points view hides all fitted solids.
      if (Array.isArray(depth.objects) && depth.objects.length <= 24) {
        for (const item of depth.objects) {
          if (!item || !Object.hasOwn(wristColors, item.color) ||
              ![item.x, item.y, item.z, item.yaw, item.width_mm, item.length_mm, item.height_mm]
                .every(Number.isFinite)) continue;
          const part = measuredPart(item, item);
          part.name = 'rgbd-part-' + item.number;
          surface.add(part);
        }
      }
      depthSnapshot.add(surface);
    }
    depthSnapshot.userData = { points: cloud.count, triangles: triangles.length/3,
      mount: depth.mount, rmsMm: depth.rms_mm };
    scene.add(depthSnapshot);
    setDepthPoints(showDepthPoints);
  }

  // A measured snapshot has no contact or carrying semantics.
  // Retire it before motion, or when its camera/selection expires.
  function previewWristObservation(target, block, plan, depth) {
    if (!hardwareFeedbackDriven || !scene) return;
    previewDepthScene(depth);
    if (wristSnapshot) {
      scene.remove(wristSnapshot);
      wristSnapshot.traverse(part => {
        part.geometry?.dispose();
        part.material?.dispose();
      });
      if (wristSnapshot.userData.plan) setGhostDisplay(false);
      wristSnapshot = null;
      invalidateScene(true);
    }
    if (!target || !block) return;
    const { x, y, z, yaw, table_z } = target;
    const width = block.width_mm / 1000;
    const height = block.height_mm / 1000;
    const length = block.length_mm / 1000;
    if (![x, y, z, yaw, table_z, width, height, length].every(Number.isFinite)) return;
    wristSnapshot = depth ? new THREE.Group() : measuredPart(target, block);
    if (depth) {
      wristSnapshot.position.set(x, z, -y);
      wristSnapshot.rotation.y = yaw;
    }
    wristSnapshot.name = 'wrist-observation';
    wristSnapshot.userData.plan = Boolean(plan);
    const radius = Math.hypot(length, width)/2 + .009;
    const ring = new THREE.Mesh(new THREE.RingGeometry(radius, radius+.0025, 64),
      new THREE.MeshBasicMaterial({ color: 0x168873, side: THREE.DoubleSide }));
    ring.rotation.x = -Math.PI/2;
    ring.position.y = table_z-z+.0005;
    wristSnapshot.add(ring);
    scene.add(wristSnapshot);
    if (plan) {
      const q = plan.down.at(-1);
      const goal = Object.fromEntries(armNames.map((name, i) => [name, q[i]]));
      updateGhostTarget({ ...goal, gripper: width });
      setGhostDisplay(true);
    }
    invalidateScene(true);
  }

  function previewWristStorage({ targets, jobs, depth }, slots) {
    if (!hardwareFeedbackDriven || !scene) return;
    previewWristObservation(null, null, null, depth);
    if (!targets.length || targets.some(p => ![p.x, p.y, p.z, p.yaw, p.table_z].every(Number.isFinite) ||
        !slots.some(s => s.color === p.color)) || slots.some(s =>
          ![s.x, s.y, s.table_z, s.length_mm, s.width_mm, s.height_mm].every(Number.isFinite)) ||
        jobs.some(j => !slots[j.slot] || slots[j.slot].color !== targets[j.target]?.color)) return;
    const snapshot = new THREE.Group();
    snapshot.name = 'wrist-storage';
    for (const target of depth ? [] : targets) {
      const block = slots.find(slot => slot.color === target.color);
      snapshot.add(measuredPart(target, block));
    }
    for (const job of jobs) {
      const source = targets[job.target], slot = slots[job.slot];
      const dest = { ...slot, z: slot.table_z + slot.height_mm/2000, yaw: source.yaw };
      const outline = measuredPart(dest, slot, true);
      outline.name = 'wrist-slot-' + (job.slot + 1);
      snapshot.add(outline);
      // Show the assignment at table level, not a simulated collision body.
      const points = [source, dest].map(p => new THREE.Vector3(p.x, p.table_z + .001, -p.y));
      const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(points),
        new THREE.LineDashedMaterial({color: wristColors[slot.color], dashSize: .009, gapSize: .005}));
      line.computeLineDistances();
      snapshot.add(line);
    }
    snapshot.userData.storage = { targets: targets.length, assignments: jobs.length };
    wristSnapshot = snapshot;
    scene.add(snapshot);
    invalidateScene(true);
  }

  function createTaskSpace() {
    const group = new THREE.Group();
    group.name = 'mujoco-task-objects';

    // Storage zones matching the MuJoCo grasp scene (red/blue/yellow bins).
    const zones = [
      { color: 0xeb5248, center: [0.49, -0.160, 0.1015], size: 0.08 },
      { color: 0x459df2, center: [0.49, 0.000, 0.1015], size: 0.08 },
      { color: 0xffd02b, center: [0.49, 0.160, 0.1015], size: 0.08 }
    ];
    zones.forEach((zone) => {
      const [rosX, rosY, rosZ] = zone.center;
      const half = zone.size / 2;
      const x = rosX;
      const y = rosZ;
      const z = -rosY;
      const points = [
        new THREE.Vector3(x - half, y, z - half),
        new THREE.Vector3(x + half, y, z - half),
        new THREE.Vector3(x + half, y, z + half),
        new THREE.Vector3(x - half, y, z + half),
        new THREE.Vector3(x - half, y, z - half)
      ];
      const geometry = new THREE.BufferGeometry().setFromPoints(points);
      const material = new THREE.LineBasicMaterial({ color: zone.color, transparent: true, opacity: 0.86 });
      group.add(new THREE.Line(geometry, material));
    });

    const objects = [
      {
        key: 'red',
        label: 'sim.redBlock',
        color: 0xeb140f,
        position: [0.24, -0.30, 0.1225],
        geometry: new THREE.BoxGeometry(0.045, 0.045, 0.045)
      },
      {
        key: 'blue',
        label: 'sim.blueBlock',
        color: 0x086bf0,
        position: [0.34, 0.06, 0.119],
        geometry: new THREE.BoxGeometry(0.052, 0.038, 0.032)
      },
      {
        key: 'yellow',
        label: 'sim.cylinder',
        color: 0xffb80a,
        position: [0.33, -0.20, 0.126],
        geometry: new THREE.CylinderGeometry(0.020, 0.020, 0.052, 32)
      }
    ];

    objects.forEach((object) => {
      const item = new THREE.Mesh(
        object.geometry,
        new THREE.MeshStandardMaterial({
          color: object.color,
          roughness: 0.34,
          metalness: 0.06
        })
      );
      const [rosX, rosY, rosZ] = object.position;
      item.position.set(rosX, rosZ, -rosY);
      item.castShadow = true;
      item.receiveShadow = true;
      item.userData.clickTarget = true;
      item.userData.targetKind = 'object';
      item.userData.targetLabel = t(object.label);
      item.userData.targetColor = object.key;
      item.userData.tableY = rosZ;
      item.userData.restPosition = item.position.clone();
      taskObjects.set(object.key, item);
      group.add(item);

      const outline = new THREE.LineSegments(
        new THREE.EdgesGeometry(object.geometry, 32),
        new THREE.LineBasicMaterial({ color: 0x18201e, transparent: true, opacity: 0.36 })
      );
      item.add(outline);
    });
    return group;
  }

  function setGripperTravel(model, command) {
    const travel = command / GRIPPER_COMMAND_MAX * GRIPPER_FINGER_TRAVEL_M;
    // URDFLoader drives the pinion from gripper_joint1 via the URDF mimic tag.
    for (const name of ['gripper_joint1', 'gripper_joint2']) {
      getJoint(model, name)?.setJointValue(travel);
    }
  }

  // Keep the bundle indexed on the GPU. The material shades each triangle
  // independently, so shared CAD vertices don't round off hard edges.
  function unpackVisuals(buffer, indexed = true) {
    const length = new DataView(buffer).getUint32(0, true);
    const entries = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, 4, length)));
    let offset = 4 + Math.ceil(length / 4) * 4;
    const parts = new Map();
    for (const [file, count, size] of entries) {
      const vertices = new Float32Array(buffer, offset, count * 3);
      offset += vertices.byteLength;
      const deltas = new Int32Array(buffer, offset, size);
      offset += deltas.byteLength;
      const indices = count <= 65535 ? new Uint16Array(size) : new Uint32Array(size);
      let vertex = 0;
      for (let i = 0; i < size; i++) {
        vertex += deltas[i];
        if (vertex < 0 || vertex >= count) throw new Error('Invalid mesh index');
        indices[i] = vertex;
      }
      let geometry = new THREE.BufferGeometry();
      // Copy the positions so the source buffer and all deltas can be freed.
      geometry.setAttribute('position', new THREE.BufferAttribute(vertices.slice(), 3));
      geometry.setIndex(new THREE.BufferAttribute(indices, 1));
      if (!indexed) geometry = geometry.toNonIndexed();
      geometry.computeVertexNormals();
      parts.set(file, geometry);
    }
    return parts;
  }

  async function loadRobot() {
    if (typeof URDFLoader === 'undefined') {
      failLoad('URDFLoader is not loaded.');
      return;
    }

    const manager = new THREE.LoadingManager();
    manager.onProgress = (url, loaded, total) => {
      if (els.status.classList.contains('failed')) return;
      els.loadingText.textContent = t('load.progress', { percent: Math.round(loaded / Math.max(total, 1) * 100) });
    };
    manager.onLoad = () => {
      if (!robot) return;
      finishRobotLoad();
    };

    const loader = new URDFLoader(manager);
    try {
      const buffer = await window.reBotVisuals;
      if (buffer) {
        const indexed = renderer.capabilities.isWebGL2 ||
          (renderer.extensions.has('OES_element_index_uint') && renderer.extensions.has('OES_standard_derivatives'));
        const parts = unpackVisuals(buffer, indexed);
        const fallback = loader.loadMeshCb;
        loader.loadMeshCb = (url, loadingManager, done) => {
          const geometry = parts.get(url.split('/').pop());
          if (geometry) done(new THREE.Mesh(geometry));
          else fallback(url, loadingManager, done);
        };
      }
    } catch (err) {
      console.warn('Loading original STL files instead', err);
    } finally {
      delete window.reBotVisuals;
    }
    loader.packages = {
      rebotarm_description: new URL('api', document.baseURI).href
    };

    loader.load(new URL('api/urdf', document.baseURI).href, (loadedRobot) => {
      robot = loadedRobot;
      robotFrame.add(robot);
      // Keep the input controls and the solver on the loaded URDF ranges.
      for (const joint of armJoints) {
        const { lower, upper } = robot.joints[joint.name].limit;
        joint.min = lower;
        joint.max = upper;
      }
      jointControls.attach(robot, tcpLink(robot));
      kinematics = window.createTcpKinematics(robot, tcpLink(robot), armJoints);
    }, undefined, (error) => {
      failLoad(`URDF load failed: ${error && error.message ? error.message : error}`);
    });
  }

  function finishRobotLoad() {
    try {
      styleRobot(robot, false);
      createGhostRobot();
      wristCamera.attach(robot, ghostRobot);
      // ROS feedback can arrive while geometry is still downloading.
      for (const { name } of jointDefs) setJoint(name, currentAngles[name], false, { emit: false });
      estimateWorkspaceEnvelope();
      rebuildEnvelope();
      syncGhostToRobot();
    } catch (error) {
      console.warn('finishRobotLoad partial error:', error);
    }
    invalidateScene(true);
    updateReadyState();
  }

  function estimateWorkspaceEnvelope() {
    if (!robot) return;

    const sample = {};
    let maxPlanar = NOMINAL_REACH;
    let maxVertical = NOMINAL_REACH;

    for (let i = 0; i < 960; i += 1) {
      armJoints.forEach((joint, index) => {
        const t = seededUnit(i + 1, index + 3);
        sample[joint.name] = joint.min + (joint.max - joint.min) * t;
      });
      const pos = kinematics.forward(sample);
      maxPlanar = Math.max(maxPlanar, Math.sqrt(pos.x * pos.x + pos.z * pos.z));
      maxVertical = Math.max(maxVertical, Math.max(0, pos.y));
    }

    workspacePlanarReach = clamp(Math.ceil(maxPlanar * 100) / 100, NOMINAL_REACH, 1.2);
    workspaceVerticalReach = clamp(Math.ceil(maxVertical * 100) / 100, NOMINAL_REACH, 1.2);
  }

  function seededUnit(a, b) {
    const x = Math.sin(a * 12.9898 + b * 78.233) * 43758.5453;
    return x - Math.floor(x);
  }

  function rebuildEnvelope() {
    if (!scene) return;
    const wasVisible = envelopeGroup ? envelopeGroup.visible : true;
    if (envelopeGroup) scene.remove(envelopeGroup);
    envelopeGroup = createEnvelope();
    const toggle = document.getElementById('toggle-envelope');
    envelopeGroup.visible = toggle ? toggle.checked && wasVisible : wasVisible;
    scene.add(envelopeGroup);
  }

  function styleRobot(root, ghost) {
    const materials = new Map();
    const ghostMaterial = ghost && new THREE.MeshStandardMaterial({
      color: hardwareFeedbackDriven ? 0x33d6b0 : new THREE.Color(0x069e89).convertSRGBToLinear(),
      roughness: 0.28, metalness: 0.05,
      flatShading: renderer.capabilities.isWebGL2 || renderer.extensions.has('OES_standard_derivatives'),
      transparent: true, opacity: hardwareFeedbackDriven ? 0.22 : 0.34, side: THREE.DoubleSide
    });
    // Collect the palette before replacing any shared URDF material.
    if (!ghost) root.traverse(child => {
      const source = child.material;
      if (!child.isMesh || !source || !URDF_FINISH_PARAMS[source.name] || materials.has(source.name)) return;
      const color = source.color.clone();
      // Preserve the saturation of the lime inlay through ACES tone mapping.
      if (source.name === 'rs_seeed_green') color.convertSRGBToLinear();
      if (source.name === 'rs_base_black') color.multiplyScalar(0.60);
      materials.set(source.name, new THREE.MeshStandardMaterial({
        color, name: source.name, flatShading: Boolean(child.geometry.index),
        side: THREE.DoubleSide, ...URDF_FINISH_PARAMS[source.name]
      }));
    });

    root.traverse(child => {
      if (!child.isMesh) return;
      child.castShadow = child.receiveShadow = !ghost;
      if (ghost) {
        child.material = ghostMaterial;
        return;
      }
      const primary = materials.get(child.material?.name);
      if (!primary) return;
      child.material = primary;
    });
  }

  function createGhostRobot() {
    if (!robot) return;
    ghostRobot = robot.clone(true);
    styleRobot(ghostRobot, true);
    // URDFLoader shallow-copies mimic references. Preview commands must
    // move the preview's follower without turning the measured robot.
    for (const joint of Object.values(ghostRobot.joints)) {
      joint.mimicJoints = joint.mimicJoints.map(follower => ghostRobot.joints[follower.urdfName]);
    }
    ghostRobot.visible = false;
    robotFrame.add(ghostRobot);
  }

  function setGhostDisplay(active) {
    ghostDisplayActive = Boolean(active);
    if (!active) jointControls.setTargets(null);
    updateGhostVisibility();
  }

  function updateGhostVisibility() {
    if (!ghostRobot) return;
    // TCP dragging normally puts the target exactly on the solid model.
    // Keep the ghost when a preset or measured feedback separates them.
    const visible = ghostDisplayActive && els.showGhost.checked &&
      jointDefs.some(({ name }) => ghostAngles[name] !== currentAngles[name]);
    if (ghostRobot.visible === visible) return;
    ghostRobot.visible = visible;
    invalidateScene();
  }

  function updateReadyState() {
    els.status.classList.remove('failed');
    els.status.classList.add('ready');
    els.status.lastElementChild.dataset.i18n = 'app.ready';
    els.status.lastElementChild.textContent = t('app.ready');
    els.loading.classList.add('hidden');
    window.dispatchEvent(new Event('rebot-model-ready'));
  }

  function failLoad(error, key = 'load.error') {
    console.error('B601-RS model unavailable', error);
    window.dispatchEvent(new CustomEvent('rebot-model-error', { detail: key }));
  }

  function setupEvents() {
    window.addEventListener('resize', resize);
    window.addEventListener('scroll', () => { dragBounds = null; }, { capture: true, passive: true });
    if (window.ResizeObserver) {
      sceneResizeObserver = new ResizeObserver(() => resize());
      sceneResizeObserver.observe(els.host);
    }
    document.getElementById('reset-camera').addEventListener('click', resetCamera);
    els.playPath.addEventListener('click', playPath);
    els.stopPath.addEventListener('click', stopActiveMotion);
    if (els.planTrajectory) els.planTrajectory.addEventListener('click', generateTrajectory);
    if (els.toggleDrag) els.toggleDrag.addEventListener('click', toggleDragMode);
    setupTeachingControls();
    tcpGizmo = window.createTcpGizmo(
      document.getElementById('tcp-gizmo'), els.tcpFrame, ROS_TO_THREE_FRAME, () => {
        if (!draggingTcp && !dragSettling) setDragStatus(t('sim.dragHint'));
        invalidateScene();
      });
    if (els.dragMarker) {
      els.dragMarker.addEventListener('pointerdown', startTcpDrag);
      els.dragMarker.addEventListener('lostpointercapture', cancelTcpDrag);
      els.dragMarker.addEventListener('pointermove', event => {
        if (draggingTcp || event.pointerType !== 'mouse') return;
        const rect = dragBounds ??= els.host.getBoundingClientRect();
        tcpGizmo.hover(tcpGizmo.pick(event.clientX - rect.left, event.clientY - rect.top));
      });
      els.dragMarker.addEventListener('pointerleave', () => tcpGizmo.hover(null));
    }
    window.addEventListener('pointermove', moveTcpDrag);
    window.addEventListener('pointerup', endTcpDrag);
    window.addEventListener('pointercancel', cancelTcpDrag);
    window.addEventListener('blur', cancelTcpDrag);
    document.getElementById('open-gripper')?.addEventListener('click', () => setGripperWidth(GRIPPER_COMMAND_MAX));
    document.getElementById('close-gripper')?.addEventListener('click', () => setGripperWidth(0));

    document.getElementById('toggle-envelope').addEventListener('change', (event) => {
      envelopeGroup.visible = event.target.checked;
      invalidateScene();
    });
    document.getElementById('toggle-mujoco-scene')?.addEventListener('change', (event) => {
      if (mujocoSceneGroup) mujocoSceneGroup.visible = event.target.checked;
      renderDragStatus();
      invalidateScene(true);
    });
    els.showGhost.addEventListener('change', updateGhostVisibility);
  }

  function presetAngles(preset) {
    const next = {};
    jointDefs.forEach((joint, index) => {
      const raw = preset.angles[index] || 0;
      next[joint.name] = clamp(joint.unit === 'm' ? raw / 1000 : raw * DEG, joint.min, joint.max);
    });
    return next;
  }

  function applyPreset(key) {
    const preset = presets[key];
    if (preset) moveToPreset(presetAngles(preset), t(preset.label));
  }

  // Built-in and user poses share one motion path, in radians and metres.
  function moveToPreset(next, label) {
    if (animation || rosMotionActive) return;
    cancelTcpDrag();
    const transitionDuration = presetTransitionDurationMs(next);
    // When connected feedback drives the robot, show the preset as a target
    // and let measured joint positions move the solid model.
    if (hardwareFeedbackDriven || simulationFeedbackDriven) {
      stopTeachingReplay();
      moveStart = 0;
      targetAngles = { ...next };
      // The simulation bridge displays the accepted endpoint. A second click
      // during a running preset must not replace that target.
      if (hardwareFeedbackDriven) {
        updateGhostTarget(next);
        setGhostDisplay(true);
      } else gripperMotion = null;
      emitJointBatch(next, 'preset', label, {
        durationMs: transitionDuration
      });
      return;
    }
    moveToAngles(next, transitionDuration, { source: 'preset', label, emitBatch: true });
  }

  function presetTransitionDurationMs(next) {
    let maxDelta = 0;
    armNames.forEach((name) => {
      const start = Number(currentAngles[name]) || 0;
      const end = Number(next[name]);
      if (Number.isFinite(end)) maxDelta = Math.max(maxDelta, Math.abs(end - start));
    });
    // A smoothstep reaches 1.5x its average speed at mid-trajectory.
    return clamp(
      (1.5 * maxDelta / PRESET_PEAK_SPEED_RAD_S) * 1000,
      PRESET_MIN_DURATION_MS,
      PRESET_MAX_DURATION_MS
    );
  }

  function setJoint(name, rad, fromUser, options) {
    const def = jointDefs.find((item) => item.name === name);
    if (!def) return;
    const value = clamp(rad, def.min, def.max);
    if (currentAngles[name] !== value) invalidateScene(true);
    currentAngles[name] = value;

    if (name === 'gripper') setGripperTravel(robot, value);

    const joint = getJoint(robot, name);
    if (joint) {
      if (typeof joint.setJointValue === 'function') {
        joint.setJointValue(value);
      } else if (typeof joint.setAngle === 'function') {
        joint.setAngle(value);
      }
    }

    jointControls.update(name, value, fromUser);

    const source = options && options.source ? options.source : (fromUser ? 'user' : 'sim');
    if (source !== 'ros' && !(options && options.emit === false)) {
      emitJointCommand(name, value, source, options?.phase || 'commit');
    }
  }

  function emitJointCommand(name, value, source, phase, stamp = performance.now()) {
    emitCommand({ type: 'joint', name, value, source, phase, stamp });
  }

  function setGhostJoint(name, rad) {
    if (ghostAngles[name] === rad) return;
    ghostAngles[name] = rad;
    if (ghostRobot.visible) invalidateScene();
    if (name === 'gripper') {
      setGripperTravel(ghostRobot, rad);
      return;
    }
    const joint = getJoint(ghostRobot, name);
    if (!joint) return;
    if (typeof joint.setJointValue === 'function') {
      joint.setJointValue(rad);
    } else if (typeof joint.setAngle === 'function') {
      joint.setAngle(rad);
    }
  }

  function getJoint(root, name) {
    if (!root) return null;
    if (root.joints && root.joints[name]) return root.joints[name];
    return root.getObjectByName(name);
  }

  function moveToAngles(nextAngles, duration, options) {
    stopTeachingReplay();
    moveStartAngles = { ...currentAngles };
    targetAngles = { ...nextAngles };
    moveStart = performance.now();
    moveSource = options?.source;
    moveDuration = Math.max(duration || 850, 1);
    updateGhostTarget(nextAngles);
    setGhostDisplay(true);
    if (options && options.emitBatch) {
      emitJointBatch(nextAngles, options.source || 'trajectory-target', options.label || '', {
        durationMs: moveDuration
      });
    }
  }

  function updateMotion(now) {
    if (!moveStart) return;
    const t = clamp((now - moveStart) / moveDuration, 0, 1);
    const eased = t < 0.5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2;
    jointDefs.forEach((joint) => {
      const start = moveStartAngles[joint.name] ?? currentAngles[joint.name];
      const end = targetAngles[joint.name] ?? start;
      setJoint(joint.name, start + (end - start) * eased, false, { source: 'trajectory', emit: false });
    });
    if (t >= 1) {
      moveStart = 0;
      setGhostDisplay(false);
    }
  }

  function updateGhostTarget(angles) {
    jointControls.setTargets(angles);
    if (!ghostRobot) return;
    jointDefs.forEach((joint) => setGhostJoint(joint.name, angles[joint.name] ?? 0));

    const pos = getTcpPosition(ghostRobot);
    if (pos) {
      targetGhost.position.copy(pos);
      targetGhost.userData.active = true;
      targetGhost.visible = false;
    }
  }

  function syncGhostToRobot() {
    if (!ghostRobot || wristSnapshot?.userData.plan || assistantPreview) return;
    jointDefs.forEach((joint) => setGhostJoint(joint.name, currentAngles[joint.name] ?? 0));
  }

  function generateTrajectory() {
    if (!robot || hasActiveMotion()) return;
    cancelTcpDrag();
    setGhostDisplay(false);
    // Snapshot the six arm joints before the first return-to-zero frame.
    const joints = Object.fromEntries(armNames.map(name => [name, currentAngles[name]]));
    emitCommand({
      type: 'execute-current-pose',
      joints,
      source: 'current-pose-command',
      label: t('adv.plan'),
      stamp: performance.now()
    });
  }

  function toggleDragMode() {
    dragMode = !dragMode;
    holdDragView = false;
    cancelTcpDrag();
    setGhostDisplay(false);

    els.toggleDrag?.setAttribute('aria-pressed', String(dragMode));
    els.tcpFrame.hidden = !dragMode;
    if (els.dragMarker) {
      els.dragMarker.classList.toggle('active', dragMode);
      els.dragMarker.classList.remove('dragging');
      if (!dragMode) els.dragMarker.style.display = 'none';
    }
    if (els.dragHud) {
      els.dragHud.classList.toggle('active', dragMode);
    }

    const pos = getTcpPosition(robot);
    if (pos) {
      dragTarget.copy(pos);
      showTargetGhost(pos);
    }
    invalidateScene();
    setDragStatus(dragMode ? t('sim.dragHint') : t('app.dragDisabled'));
  }

  function startTcpDrag(event) {
    if (!dragMode || !robot || draggingTcp || teachingPlayback || event.button !== 0 || event.isPrimary === false) return;
    event.preventDefault();
    event.stopPropagation();
    dragBounds = els.host.getBoundingClientRect();
    const handle = tcpGizmo.pick(event.clientX - dragBounds.left, event.clientY - dragBounds.top);
    // Preset/replay feedback animation may still own the solid robot even
    // after its ghost appears to have settled.  Give the ROS UI a synchronous
    // handoff point before the IK solver starts changing currentAngles.
    emitCommand({
      type: 'tcp-drag-start',
      source: 'tcp-drag',
      stamp: performance.now()
    });
    draggingTcp = true;
    dragMoved = false;
    dragPending = false;
    setGhostDisplay(true);
    dragSettling = false;
    dragTargetClamped = false;
    stopPath();
    moveStart = 0;
    dragPointerId = event.pointerId;
    dragLastTime = performance.now();
    dragCommandAngles = { ...currentAngles };
    const handoffTcp = getTcpPosition(robot);
    if (handoffTcp) {
      // Re-anchor an already-enabled TCP teaching session at the current
      // post-preset feedback pose.  The old dragTarget belongs to the previous
      // drag and must not become an implicit command on pointer-down.
      dragTarget.copy(handoffTcp);
      showTargetGhost(handoffTcp, false);
    }
    dragConstraint = null;
    if (handle && handoffTcp) {
      tcpLink(robot).getWorldQuaternion(tcpOrientation);
      updateDragMarker();
      dragConstraint = tcpGizmo.start(handle, event.clientX - dragBounds.left, event.clientY - dragBounds.top,
        handoffTcp, tcpOrientation);
    }
    dragPlane = dragConstraint ? null : createDragPlane();
    if (dragPlane) {
      const grab = screenToDragPlane(event.clientX, event.clientY, dragPlane);
      dragGrabOffset.copy(dragTarget).sub(grab || dragTarget);
    }
    setDragStatus(dragConstraint
      ? t(dragConstraint.kind === 'move' ? 'sim.slideAxis' : 'sim.turnAxis', { axis: dragConstraint.name })
      : t('app.dragTcp'));
    invalidateScene();
    recordTeachingWaypoint(true);
    if (els.dragMarker) {
      els.dragMarker.classList.add('dragging');
      els.dragMarker.setPointerCapture(event.pointerId);
    }
    // Wait for a real pointermove before solving IK.  Calling moveTcpDrag on
    // pointer-down uses screen coordinates captured before the preset-feedback
    // handoff and can create one false jump.
  }

  function advanceDrag(dt, source, constraint) {
    if (!kinematics) return null;
    const seed = simulationFeedbackDriven ? dragCommandAngles : currentAngles;
    const result = kinematics.step(seed, dragTarget, dt, constraint?.orientation, constraint?.kind === 'rotate');
    // The ROS bridge throttles input per joint. Only publish the final
    // substep so a slow frame cannot leave the bridge on the first sample.
    if (result.angles && simulationFeedbackDriven) {
      // The mouse drives the reference; MuJoCo drives the solid arm and
      // recorded waypoints. Never overwrite contact motion with an IK trial.
      dragCommandAngles = result.angles;
      const stamp = performance.now();
      for (const name of armNames) emitJointCommand(name, result.angles[name], source, 'input', stamp);
    } else if (!simulationFeedbackDriven) {
      if (result.angles) {
        const options = { source, emit: true, phase: 'input' };
        for (const name of armNames) setJoint(name, result.angles[name], false, options);
      }
      dragCommandAngles = { ...currentAngles };
    }
    syncGhostToRobot();
    recordTeachingWaypoint(false);
    return result;
  }

  function moveTcpDrag(event) {
    if (!draggingTcp || event.pointerId !== dragPointerId || !robot) return;
    const now = performance.now();
    if (dragConstraint) {
      const rect = dragBounds ??= els.host.getBoundingClientRect();
      dragConstraint.move(event.clientX - rect.left, event.clientY - rect.top);
      const { position, start, kind } = dragConstraint;
      dragTarget.copy(position);
      dragTargetClamped = kind === 'move' && clampToWorkspaceEnvelope(position).clamped;
      if (dragTargetClamped) {
        // Stop at the workspace boundary along the selected axis. A radial
        // projection onto the envelope would move the other two coordinates.
        let lo = 0, hi = 1;
        for (let i = 0; i < 16; i++) {
          const mid = (lo + hi) / 2;
          if (clampToWorkspaceEnvelope(dragTarget.lerpVectors(start, position, mid)).clamped) hi = mid;
          else lo = mid;
        }
        dragTarget.lerpVectors(start, position, lo);
      }
      dragPending = true;
      dragSettleStart = now;
    } else {
      const hit = screenToDragPlane(event.clientX, event.clientY, dragPlane);
      if (!hit) return;
      const boundedTarget = clampToWorkspaceEnvelope(hit.add(dragGrabOffset));
      dragTarget.copy(boundedTarget.point);
      dragTargetClamped = boundedTarget.clamped;
      const dt = Math.min(0.05, Math.max(0.012, (now - dragLastTime) / 1000 || 0.016));
      dragLastTime = now;
      const result = advanceDrag(dt, 'drag');
      dragPending = simulationFeedbackDriven && result && !dragReached(result);
      dragSettleStart = now;
      if (result) setDragStatus((dragTargetClamped ? t('sim.edgeSnap') : '') +
        t('sim.errorMm', { mm: (result.error * 1000).toFixed(1) }));
    }
    dragMoved = true;
    showTargetGhost(dragTarget, dragTargetClamped);
    invalidateScene();
  }

  function releaseDragPointer() {
    const id = dragPointerId;
    draggingTcp = false;
    dragPointerId = null;
    dragPlane = null;
    dragPending = false;
    tcpGizmo.release();
    els.dragMarker.classList.remove('dragging');
    if (id !== null && els.dragMarker.hasPointerCapture(id)) els.dragMarker.releasePointerCapture(id);
  }

  function cancelTcpDrag(event) {
    if (event?.pointerId != null && event.pointerId !== dragPointerId) return;
    if (!draggingTcp && !dragSettling) return;
    releaseDragPointer();
    dragSettling = false;
    dragTargetClamped = false;
    dragConstraint = null;
    dragCommandAngles = null;
    setGhostDisplay(false);
    setDragStatus(t('sim.dragHint'));
    invalidateScene();
  }

  function endTcpDrag(event) {
    if (!draggingTcp || event.pointerId !== dragPointerId) return;
    if (!dragMoved) {
      cancelTcpDrag();
      return;
    }
    // Keep a raised TCP under the pointer after release. Reframing at this
    // instant looks like a reverse movement even when every joint is still.
    holdDragView = true;
    releaseDragPointer();
    invalidateScene();
    const seed = simulationFeedbackDriven ? dragCommandAngles : currentAngles;
    const result = kinematics.step(seed, dragTarget, 0, dragConstraint?.orientation);
    if (!dragReached(result)) {
      dragSettling = true;
      dragSettleStart = performance.now();
      dragSettleLastTime = dragSettleStart;
      showDragProgress(result, 'settling');
      return;
    }
    finishDrag(result);
  }

  function updateDragMarker() {
    if (!dragMode || !els.dragMarker || !camera || !robot) return;
    // The full-size scene host and marker share the viewport's origin. Read
    // the renderer's CSS size without forcing layout after updating the HUD.
    const preview = (draggingTcp || dragSettling) && !simulationFeedbackDriven;
    const pos = preview ? dragTarget : tcpMarker.position;
    renderer.getSize(viewSize);
    const projected = pos.clone().project(camera);
    const x = ((projected.x + 1) / 2) * viewSize.x;
    const y = ((1 - projected.y) / 2) * viewSize.y;
    const visible = projected.z >= -1 && projected.z <= 1;
    els.dragMarker.style.display = visible ? 'block' : 'none';
    if (!visible) return;
    els.dragMarker.style.transform = `translate3d(${x}px, ${y}px, 0)`;
    tcpGizmo.layout(camera, viewSize, pos, (preview && dragConstraint?.orientation) || tcpOrientation, x, y);
  }

  function dragReached(result) {
    return result.reached || (!dragConstraint && result.error <= DRAG_SETTLE_TARGET_ERROR);
  }

  function showDragProgress(result, phase) {
    const mm = (result.error * 1000).toFixed(1);
    if (!dragConstraint) {
      const key = phase === 'input' ? 'sim.errorMm' : phase === 'done' ? 'sim.doneMm' :
        phase === 'limited' ? 'sim.bestEffortMm' : 'sim.converging';
      setDragStatus(t(key, { mm }));
      return;
    }
    const { kind, name, amount, start } = dragConstraint;
    const turn = kind === 'rotate';
    const value = turn ? amount * RAD : Math.sign(amount) * start.distanceTo(dragTarget) * 1000;
    const delta = (turn ? 'R' : '') + name + ' ' + (value > 0 ? '+' : '') + value.toFixed(1) + (turn ? '°' : ' mm');
    const limited = phase === 'limited' || dragTargetClamped;
    const label = limited ? t('sim.poseLimited') : phase === 'done' ? t('sim.poseReached') :
      phase === 'settling' ? t('sim.poseMoving') : delta;
    const error = t('sim.poseError', { mm, deg: (result.angleError * RAD).toFixed(1) });
    setDragStatus(error, label, limited);
  }

  function finishDrag(result) {
    showDragProgress(result, dragReached(result) ? 'done' : 'limited');
    dragSettling = false;
    dragTargetClamped = false;
    dragConstraint = null;
    recordTeachingWaypoint(true);
    commitTcpDragTarget();
    setGhostDisplay(false);
    invalidateScene();
  }

  function updateDragSettling(now) {
    if (!dragMode || !robot) return;
    // Continue towards the requested pose even while the pointer pauses.
    if (draggingTcp && dragPending) {
      const dt = clamp((now - dragLastTime) / 1000, 0, 0.05);
      if (!dt) return;
      dragLastTime = now;
      const result = advanceDrag(dt, 'drag', dragConstraint);
      const reached = dragReached(result);
      const stalled = result.blocked || (now - dragSettleStart >= DRAG_SETTLE_TIMEOUT_MS && !reached);
      dragPending = !reached && !stalled;
      showDragProgress(result, stalled ? 'limited' : 'input');
      invalidateScene();
      return;
    }
    if (!dragSettling || draggingTcp) return;
    const dt = clamp((now - dragSettleLastTime) / 1000, dragConstraint ? 0 : 0.012, 0.05);
    if (!dt) return;
    dragSettleLastTime = now;
    const result = advanceDrag(dt, 'drag-settle', dragConstraint);
    if (result.blocked || dragReached(result) || now - dragSettleStart >= DRAG_SETTLE_TIMEOUT_MS) finishDrag(result);
    else showDragProgress(result, 'settling');
    invalidateScene();
  }

  function createDragPlane() {
    const tcp = getTcpPosition(robot) || new THREE.Vector3();
    const normal = new THREE.Vector3();
    camera.getWorldDirection(normal);
    return new THREE.Plane().setFromNormalAndCoplanarPoint(normal, tcp);
  }

  function commitTcpDragTarget() {
    const finalAngles = dragCommandAngles
      ? { ...dragCommandAngles }
      : { ...currentAngles };
    // TCP IK only controls the arm.  Re-sending the measured gripper value on
    // pointer-up can wake the J7 stream even though the user never touched it.
    delete finalAngles.gripper;
    emitJointBatch(finalAngles, 'tcp-drag-commit', 'TCP 拖拽', {
      // Confirm the exact IK endpoint once, keeping the solid arm on feedback.
      handoffToFeedback: hardwareFeedbackDriven || simulationFeedbackDriven
    });
    dragCommandAngles = null;
  }

  function screenToDragPlane(clientX, clientY, plane) {
    const rect = dragBounds ??= els.host.getBoundingClientRect();
    if (!rect.width || !rect.height) return null;
    dragPointer.set(
      ((clientX - rect.left) / rect.width) * 2 - 1,
      -((clientY - rect.top) / rect.height) * 2 + 1
    );
    dragRay.setFromCamera(dragPointer, camera);
    const hit = new THREE.Vector3();
    return dragRay.ray.intersectPlane(plane, hit);
  }

  function clampToWorkspaceEnvelope(pos) {
    const point = pos.clone();
    let clamped = false;
    const radius = Math.max(workspacePlanarReach, 0.05);
    const heightLimit = Math.max(workspaceVerticalReach, 0.05);

    if (point.y < 0) {
      point.y = 0;
      clamped = true;
    } else if (point.y > heightLimit) {
      point.y = heightLimit;
      clamped = true;
    }

    const verticalRatio = clamp(point.y / heightLimit, 0, 1);
    const planarLimit = Math.max(0.03, radius * Math.sqrt(Math.max(0, 1 - verticalRatio * verticalRatio)));
    const planar = Math.sqrt(point.x * point.x + point.z * point.z);
    if (planar > planarLimit) {
      const scale = planarLimit / planar;
      point.x *= scale;
      point.z *= scale;
      clamped = true;
    }

    return { point, clamped };
  }

  function updateDragErrorLine() {
    if (!dragErrorLine || !robot) return;
    const active = dragMode && (draggingTcp || dragSettling || dragTargetClamped);
    if (!active) {
      dragErrorLine.visible = false;
      return;
    }

    const tcp = tcpMarker.position;
    const error = tcp.distanceTo(dragTarget);
    if (error < 0.001) {
      dragErrorLine.visible = false;
      return;
    }

    const vertices = dragErrorLine.geometry.attributes.position;
    vertices.setXYZ(0, tcp.x, tcp.y, tcp.z);
    vertices.setXYZ(1, dragTarget.x, dragTarget.y, dragTarget.z);
    vertices.needsUpdate = true;
    dragErrorLine.material.opacity = clamp(error / 0.08, 0.28, 0.9);
    dragErrorLine.visible = true;
  }

  function showTargetGhost(pos, clamped) {
    if (!targetGhost || !pos) return;
    targetGhost.position.copy(pos);
    targetGhost.userData.active = true;
    targetGhost.userData.clamped = !!clamped;
    if (targetGhost.material && targetGhost.material.color) {
      targetGhost.material.color.set(clamped ? 0xff6b5f : 0xf2a541);
      targetGhost.material.opacity = clamped ? 0.95 : 0.85;
    }
    targetGhost.visible = false;
  }

  function setDragStatus(text, action = '', limited = false) {
    dragStatus = { text, action, limited };
    renderDragStatus();
  }

  function renderDragStatus() {
    let { text, action, limited } = dragStatus;
    const showContact = mujocoSceneGroup?.visible !== false;
    const hit = showContact && objectContact;
    const table = showContact && tableContactMarker?.visible;
    if (hit) {
      const object = t('camera.' + hit.color);
      const key = hit.grasped ? (hit.lifted ? 'sim.lifted' : 'sim.gripping')
        : hit.landing ? 'sim.landing' : 'sim.touching';
      action = hit.other ? object + ' ↔ ' + t('camera.' + hit.other) : t(key) + ' · ' + object;
      text = t('sim.normalForce', { force: hit.force.toFixed(1) });
      limited = !hit.grasped;
    } else if (table) {
      action = t('sim.tableContact');
      text = t('sim.normalForce', { force: tableContactMarker.userData.force.toFixed(1) });
      limited = true;
    }
    els.dragHud.classList.toggle('contact', Boolean(hit || table));
    els.dragHud.classList.toggle('gripping', Boolean(hit?.grasped));
    if (els.dragAction.textContent !== action) els.dragAction.textContent = action;
    els.dragHud.classList.toggle('limited', limited);
    if (els.dragStatus && els.dragStatus.textContent !== text) els.dragStatus.textContent = text;
  }

  function validContact(contact) {
    const force = contact?.normal_force_n;
    const point = contact?.position;
    return Number.isFinite(force) && force > 0 &&
      Array.isArray(point) && point.length === 3 && point.every(Number.isFinite);
  }

  function updateContacts(table, contacts, objects) {
    if (!tableContactMarker) return;
    const wasActive = tableContactMarker.visible || objectContact;
    tableContactMarker.visible = simulationFeedbackDriven && validContact(table);
    if (tableContactMarker.visible) {
      const [x, y, z] = table.position;
      tableContactMarker.position.set(x, z, -y);
      tableContactMarker.userData.force = table.normal_force_n;
    }
    // Keep a short impact visible across otherwise empty scene updates. Any
    // new contact takes priority, and the object pose is never held here.
    const lastLanding = objectContact?.landing;
    const keepLanding = lastLanding && !tableContactMarker.visible &&
      contacts?.length === 0 && performance.now() - contactAt < LANDING_MARKER_MS;
    objectContact = null;
    let used = 0;
    if (simulationFeedbackDriven && Array.isArray(contacts) && Array.isArray(objects)) {
      const hits = new Map();
      for (const contact of keepLanding ? [lastLanding] : contacts) {
        const color = MUJOCO_OBJECT_COLORS[contact?.object];
        const mesh = taskObjects.get(color);
        if (!mesh || !validContact(contact)) continue;
        const state = objects.find(item => item?.name === contact.object);
        if (!Array.isArray(state?.position) || state.position.length !== 3 ||
            !state.position.every(Number.isFinite)) continue;
        const other = Object.hasOwn(MUJOCO_OBJECT_COLORS, contact.link) && MUJOCO_OBJECT_COLORS[contact.link];
        const finger = contact.link === 'gripper_left' || contact.link === 'gripper_right';
        const grasped = state.grasped === true && finger;
        const landing = contact.link === 'task_table' ? contact : null;
        // A tiny bounce during closure can briefly unload the table.
        const lifted = state.table_contact === false && mesh.position.y > mesh.userData.tableY + 0.002;
        const key = color + (other || (landing ? '-table' : grasped ? '-grip' : ''));
        if (!hits.has(key)) hits.set(key, { color, other, landing, grasped, lifted, force: 0 });
        const hit = hits.get(key);
        hit.force += contact.normal_force_n;
        if (!contactMarkers[used]) {
          const marker = new THREE.Mesh(tableContactMarker.geometry, tableContactMarker.material.clone());
          marker.name = 'object-contact';
          marker.renderOrder = tableContactMarker.renderOrder;
          marker.scale.setScalar(0.73);
          mujocoSceneGroup.add(marker);
          contactMarkers.push(marker);
        }
        const marker = contactMarkers[used++];
        const [x, y, z] = contact.position;
        marker.position.set(x, z, -y);
        marker.material.color.set(grasped ? 0x00ce86 : 0xff6b35);
        marker.visible = true;
      }
      // Show a single readout for the held object, otherwise the strongest hit.
      for (const hit of hits.values()) {
        if (!objectContact || (hit.grasped && !objectContact.grasped) ||
            (hit.grasped === objectContact.grasped && hit.force > objectContact.force)) objectContact = hit;
      }
    }
    for (; used < contactMarkers.length; used++) contactMarkers[used].visible = false;
    if (objectContact || tableContactMarker.visible) {
      if (!keepLanding) contactAt = performance.now();
    } else if (!wasActive) return;
    renderDragStatus();
    invalidateScene();
  }

  let hardwareTeachLastStatusAt = 0;

  function selectedTeachingMode() {
    return els.teachHardwareMode?.value === 'endpoint' ? 'endpoint' : 'path';
  }

  function setupTeachingControls() {
    els.teachRecord?.addEventListener('click', toggleTeachingRecord);
    els.teachReplay?.addEventListener('click', replayTeaching);
    els.teachExport?.addEventListener('click', exportTeachingWaypoints);
    els.teachImport?.addEventListener('click', () => els.teachImportFile?.click());
    els.teachImportFile?.addEventListener('change', () => {
      const file = els.teachImportFile.files?.[0];
      if (file) importTeachingFile(file);
      els.teachImportFile.value = '';
    });
    els.teachClear?.addEventListener('click', clearTeaching);
    els.teachHardwareMode?.addEventListener('change', () => {
      if (teachingRecording || teachingPlayback) return;
      teachingMode = selectedTeachingMode();
      if (els.teachExportText) els.teachExportText.value = '';
      if (teachingMode === 'endpoint') renderTeachingStart();
      updateTeachingStatus();
    });
    els.teachStartPose?.addEventListener('focus', renderTeachingStart);
    els.teachStartPose?.addEventListener('change', () => {
      setTeachingStart(teachingStartOptions.get(els.teachStartPose.value));
    });
    els.teachStartCapture?.addEventListener('click', () => setTeachingStart(readTeachingPose()));
    renderTeachingStart();
  }

  // The start is a snapshot of J1–J6, independent of later edits to a saved
  // pose. Choosing it must never apply a preset or change the gripper.
  function renderTeachingStart() {
    const select = els.teachStartPose;
    if (!select) return;
    teachingStartOptions.clear();
    const options = [];
    let selected;
    function add(key, label, joints) {
      const option = document.createElement('option');
      option.value = key;
      option.textContent = label;
      options.push(option);
      teachingStartOptions.set(key, joints);
      if (!selected && armNames.every(name => joints[name] === teachingInitialJoints[name])) selected = key;
    }
    add('zero', t('teach.startZero'), teachingZero);
    for (const [key, preset] of Object.entries(presets)) {
      if (key !== 'fold') add(key, t(preset.label), presetAngles(preset));
    }
    poseLibrary?.list().forEach((pose, index) => add('saved-' + index, pose.name, pose.joints));
    if (!selected) add('custom', t('teach.startCustom'), teachingInitialJoints);
    if (select.firstElementChild?.localName === 'button') options.unshift(select.firstElementChild);
    select.replaceChildren(...options);
    select.value = selected;
    select.title = select.selectedOptions?.[0]?.textContent || '';
    els.teachStartAngles.hidden = selected === 'zero';
    els.teachStartAngles.replaceChildren(...armNames.map((name, index) => {
      const item = document.createElement('span');
      item.textContent = 'J' + (index + 1) + '  ' + (teachingInitialJoints[name] * RAD).toFixed(1) + '°';
      return item;
    }));
  }

  function validTeachingStart(joints, tolerance = 0) {
    return armJoints.every(({ name, min, max }) => Number.isFinite(joints?.[name]) &&
      joints[name] >= min - tolerance && joints[name] <= max + tolerance);
  }

  function setTeachingStart(joints) {
    if (teachingPlayback || teachingMode !== 'endpoint') return;
    if (!joints) return updateTeachingStatus(t('adv.planFeedback'));
    // Allow a small encoder error at the physical stops, never an out-of-range goal.
    if (!validTeachingStart(joints, 0.005)) return updateTeachingStatus(t('teach.startInvalid'));
    teachingInitialJoints = Object.fromEntries(armJoints.map(({ name, min, max }) =>
      [name, clamp(joints[name], min, max)]));
    if (els.teachExportText) els.teachExportText.value = '';
    renderTeachingStart();
    updateTeachingStatus(t('teach.startSet'));
  }

  function beginHardwareTeaching() {
    if (teachingPlayback) {
      updateTeachingStatus('回放中，请先停止或等待完成');
      return false;
    }
    stopPath();
    moveStart = 0;
    gripperMotion = null;
    teachingRecording = true;
    teachingSource = 'hardware';
    teachingMode = selectedTeachingMode();
    teachingWaypoints = [];
    hardwareTeachOriginNs = null;
    hardwareTeachFallbackStart = performance.now();
    hardwareTeachLastStatusAt = 0;
    if (els.teachExportText) els.teachExportText.value = '';
    updateTeachingStatus();
    return true;
  }

  function appendHardwareTeachingSample(joints, stamp, gripperPosition) {
    if (!teachingRecording || teachingSource !== 'hardware') return false;
    const sample = {};
    armNames.forEach((name) => {
      const value = Number(joints && joints[name]);
      if (Number.isFinite(value)) sample[name] = value;
    });
    if (Object.keys(sample).length !== armNames.length) return false;
    const gripper = gripperPosition == null ? NaN : Number(gripperPosition);
    if (Number.isFinite(gripper)) sample.gripper = clamp(gripper, 0, GRIPPER_COMMAND_MAX);

    const fallbackElapsedMs = Math.max(0, performance.now() - hardwareTeachFallbackStart);
    const stampNs = rosStampToNs(stamp);
    let elapsedMs = fallbackElapsedMs;
    let rosStamp = null;
    if (stampNs !== null) {
      if (hardwareTeachOriginNs === null) hardwareTeachOriginNs = stampNs;
      const deltaNs = stampNs - hardwareTeachOriginNs;
      if (deltaNs >= 0n) {
        const stampElapsedMs = nanosecondsToMilliseconds(deltaNs);
        const allowedClockDriftMs = Math.max(250, fallbackElapsedMs * 0.25);
        if (Math.abs(stampElapsedMs - fallbackElapsedMs) <= allowedClockDriftMs) {
          elapsedMs = stampElapsedMs;
          rosStamp = nsToRosStamp(stampNs);
        }
      }
    }

    const point = {
      t: elapsedMs,
      joints: sample,
      source: 'hardware',
      raw: true,
      stamp: rosStamp
    };
    const previous = teachingWaypoints[teachingWaypoints.length - 1];
    const sameSourceStamp = previous
      && rosStamp
      && previous.stamp
      && rosStamp.sec === previous.stamp.sec
      && rosStamp.nanosec === previous.stamp.nanosec;
    if (teachingMode === 'endpoint') {
      teachingWaypoints = [point];
    } else if (sameSourceStamp) {
      teachingWaypoints[teachingWaypoints.length - 1] = point;
    } else {
      teachingWaypoints.push(point);
    }

    const now = performance.now();
    if (now - hardwareTeachLastStatusAt >= 120) {
      hardwareTeachLastStatusAt = now;
      updateTeachingStatus();
    }
    return true;
  }

  function endHardwareTeaching() {
    if (!teachingRecording || teachingSource !== 'hardware') return;
    teachingRecording = false;
    updateTeachingStatus();
  }

  function rosStampToNs(stamp) {
    const sec = Number(stamp && stamp.sec);
    const nanosec = Number(stamp && stamp.nanosec);
    if (!Number.isInteger(sec) || !Number.isInteger(nanosec) || sec < 0 || nanosec < 0 || nanosec > 999999999) return null;
    return BigInt(sec) * 1000000000n + BigInt(nanosec);
  }

  function nsToRosStamp(ns) {
    const sec = ns / 1000000000n;
    const nanosec = ns % 1000000000n;
    return { sec: Number(sec), nanosec: Number(nanosec) };
  }

  function nanosecondsToMilliseconds(ns) {
    const wholeMilliseconds = ns / 1000000n;
    const fractionalNanoseconds = ns % 1000000n;
    return Number(wholeMilliseconds) + Number(fractionalNanoseconds) / 1e6;
  }

  function toggleTeachingRecord() {
    if (teachingPlayback) {
      updateTeachingStatus('回放中，请先停止或等待完成');
      return;
    }
    if (teachingRecording && teachingSource === 'hardware') {
      // Both visible stop-recording buttons must finish the hardware session
      // through the ROS controller, which stops gravity compensation and homes.
      window.dispatchEvent(new CustomEvent('rebot-hardware-teach-finish'));
      return;
    }
    if (teachingRecording) {
      // Capture the release/final pose while recording is still active.
      recordTeachingWaypoint(true);
      teachingRecording = false;
    } else {
      teachingWaypoints = [];
      teachingSource = 'web';
      teachingMode = selectedTeachingMode();
      hardwareTeachOriginNs = null;
      teachingStart = performance.now();
      teachingLastSample = 0;
      teachingPlayback = null;
      teachingRecording = true;
      if (!dragMode) toggleDragMode();
      recordTeachingWaypoint(true);
      if (els.teachExportText) els.teachExportText.value = '';
    }
    updateTeachingStatus();
  }

  function recordTeachingWaypoint(force) {
    if (!teachingRecording || teachingSource === 'hardware' || !robot) return;
    const now = performance.now();
    if (!force && now - teachingLastSample < TEACH_SAMPLE_INTERVAL_MS) return;

    const tcp = getTcpPosition(robot);
    if (!tcp) return;
    const last = teachingWaypoints[teachingWaypoints.length - 1];
    // A rotation can keep the TCP in place. Preserve the turn in the same
    // joint waypoint format, including intermediate samples and reversals.
    if (!force && last?.tcp && new THREE.Vector3(last.tcp.x, last.tcp.y, last.tcp.z).distanceTo(tcp) < TEACH_MIN_TCP_STEP &&
        !armNames.some(name => Math.abs(currentAngles[name] - last.joints[name]) >= DEG)) {
      return;
    }

    teachingLastSample = now;
    const ros = threeToRos(tcp);
    const point = {
      t: teachingMode === 'endpoint' ? 0 : Math.max(0, now - teachingStart),
      joints: { ...currentAngles },
      source: 'web',
      tcp: { x: tcp.x, y: tcp.y, z: tcp.z },
      tcp_ros: { x: ros.x, y: ros.y, z: ros.z }
    };
    if (teachingMode === 'endpoint') teachingWaypoints[0] = point;
    else teachingWaypoints.push(point);
    updateTeachingStatus();
  }

  function replayTeaching() {
    if (teachingPlayback) {
      updateTeachingStatus('回放中，请先停止或等待完成');
      return;
    }
    if (teachingRecording) {
      updateTeachingStatus('录制中不能回放，请先停止录制');
      return;
    }
    if (!teachingWaypoints.length || !robot) {
      updateTeachingStatus('没有可回放的 waypoint');
      return;
    }
    const endpointOnly = teachingMode === 'endpoint';
    if (!endpointOnly && teachingWaypoints.length < 2) return updateTeachingStatus(t('teach.onlyEndpoint'));
    const measured = endpointOnly ? readTeachingPose() : currentAngles;
    if (!measured) return updateTeachingStatus(t('adv.planFeedback'));
    const startAngles = { ...currentAngles, ...measured };
    cancelTcpDrag();
    teachingRecording = false;
    stopPath();
    moveStart = 0;
    gripperMotion = null;
    const replayPoints = prepareTeachingReplay(teachingWaypoints, startAngles);
    // A web TCP recording often starts playback at its own endpoint. Keep
    // the layer preference, but don't overlay that endpoint on a moving arm.
    const showTarget = teachingSource !== 'web';
    if (!showTarget) setGhostDisplay(false);
    const playback = {
      points: replayPoints,
      showTarget,
      index: 0,
      startedAt: performance.now(),
      startAngles,
      rosControlled: false,
      feedbackDriven: false,
      endpointOnly,
      returning: endpointOnly && replayPoints.length > 1
    };
    teachingPlayback = playback;
    emitCommand({
      type: 'teaching-replay',
      mode: teachingMode,
      startAngles,
      showTarget,
      waypoints: replayPoints,
      claim(options) {
        playback.rosControlled = true;
        playback.progressMs = 0;
        playback.feedbackDriven = Boolean(options && options.feedbackDriven);
      },
      isActive() {
        return teachingPlayback === playback;
      },
      progress(ms, approaching) {
        if (teachingPlayback !== playback) return;
        playback.progressMs = ms;
        if (!approaching) updateTeachingPhase(playback, ms);
      },
      complete(success, message) {
        if (teachingPlayback !== playback) return;
        playback.complete = true;
        if (playback.feedbackDriven || !success) teachingPlayback = null;
        updateTeachingStatus(
          message || (success ? t('sim.replayDone') : '示教回放失败')
        );
      },
      stamp: performance.now()
    });
    if (teachingPlayback !== playback) return;
    if (endpointOnly && hardwareFeedbackDriven && !playback.rosControlled) {
      teachingPlayback = null;
      return updateTeachingStatus(t('adv.planBusy'));
    }
    if (showTarget && !playback.rosControlled && !hardwareFeedbackDriven && replayPoints.length) {
      window.reBotSim.setFeedbackTarget((playback.returning ? replayPoints[0] : replayPoints.at(-1)).joints);
    }
    updateTeachingStatus();
  }

  function updateTeachingPhase(playback, elapsed) {
    if (!playback.returning || elapsed < playback.points[0].t) return;
    playback.returning = false;
    if (!playback.rosControlled && playback.showTarget) {
      window.reBotSim.setFeedbackTarget(playback.points.at(-1).joints);
    }
    updateTeachingStatus();
  }

  function stopTeachingReplay() {
    if (!teachingPlayback) return;
    teachingPlayback = null;
    setGhostDisplay(false);
    updateTeachingStatus('示教回放已停止');
  }

  function prepareTeachingReplay(sourcePoints, startAngles = currentAngles) {
    if (teachingMode === 'endpoint') {
      const endpoint = sourcePoints.at(-1);
      if (!endpoint?.joints) return [];
      // The approach belongs to this replay only. Keep one recorded endpoint
      // and leave J7 untouched while positioning the six arm joints.
      const points = [];
      if (maxArmJointDelta(startAngles, teachingInitialJoints) > 0.0025 &&
          maxArmJointDelta(teachingInitialJoints, endpoint.joints) > 1e-6) {
        points.push({ t: TEACH_ENDPOINT_DURATION_MS, joints: { ...teachingInitialJoints } });
      }
      points.push({ t: (points.length + 1) * TEACH_ENDPOINT_DURATION_MS, joints: { ...endpoint.joints } });
      return points;
    }
    const source = sourcePoints
      .filter((point) => point && point.joints)
      .map((point) => ({
        t: Number(point.t) || 0,
        joints: { ...point.joints },
        tcp: point.tcp ? { ...point.tcp } : null,
        tcp_ros: point.tcp_ros ? { ...point.tcp_ros } : null,
        raw: Boolean(point.raw),
        source: point.source,
        stamp: point.stamp ? { ...point.stamp } : null,
        time_from_start: point.time_from_start ? { ...point.time_from_start } : null
      }));
    if (source.length < 2) return source;

    const hasRecordedGripper = source.some((point) =>
      Number.isFinite(Number(point.joints.gripper))
    );
    if (hasRecordedGripper) {
      const firstGripper = source.find((point) =>
        Number.isFinite(Number(point.joints.gripper))
      ).joints.gripper;
      let heldGripper = Number(firstGripper);
      source.forEach((point) => {
        const value = Number(point.joints.gripper);
        if (Number.isFinite(value)) heldGripper = value;
        point.joints.gripper = heldGripper;
      });
    }
    const names = [
      ...armNames,
      ...(hasRecordedGripper ? ['gripper'] : [])
    ];

    const raw = source.every(point => point.raw || point.source === 'hardware');
    const firstTime = source[0].t;
    source.forEach((point, index) => {
      const earliest = index ? source[index - 1].t + (raw ? 0 : 1) : 0;
      point.t = Math.max(earliest, point.t - firstTime);
    });

    // Smooth sparse web waypoints before cubic interpolation. Encoder data
    // needs uniform time spacing before the same symmetric filter is applied.
    const points = raw ? source : smoothTeachingPoints(source, names);
    const sample = raw ? interpolateTeachingPoint : sampleTeachingSegment;
    const duration = Math.max(1, points[points.length - 1].t);
    const intervals = Math.min(
      TEACH_REPLAY_MAX_POINTS - 1,
      Math.ceil(duration * TEACH_REPLAY_SAMPLE_HZ / 1000)
    );
    const resampled = [];
    let segment = 0;
    // Integer indices avoid near-duplicate final points from floating-point
    // accumulation. Divide the recording into equal intervals including both ends.
    for (let i = 0; i < intervals; i += 1) {
      const t = duration * i / intervals;
      while (segment < points.length - 2 && points[segment + 1].t < t) segment += 1;
      resampled.push(sample(points, segment, t, names));
    }
    const last = points[points.length - 1];
    resampled.push({ ...last, joints: { ...last.joints }, t: duration,
      raw: false, stamp: null, time_from_start: null });

    const lead = 1000 * Math.max(
      0.15,
      maxArmJointDelta(currentAngles, resampled[0].joints) / TEACH_REPLAY_RETURN_SPEED_RAD_S
    );
    const replay = raw ? smoothTeachingPoints(resampled, names) : resampled;
    for (const point of replay) point.t += lead;
    return replay;
  }

  function smoothTeachingPoints(points, names) {
    return points.map((point, index) => {
      if (index === 0 || index === points.length - 1) return point;
      const joints = {};
      for (const name of names) {
        let weighted = 0;
        let totalWeight = 0;
        for (let offset = -2; offset <= 2; offset += 1) {
          const sampleIndex = clamp(index + offset, 0, points.length - 1);
          const value = Number(points[sampleIndex].joints[name]);
          if (!Number.isFinite(value)) continue;
          const weight = 3 - Math.abs(offset);
          weighted += value * weight;
          totalWeight += weight;
        }
        joints[name] = totalWeight ? weighted / totalWeight : Number(point.joints[name]) || 0;
      }
      return { ...point, joints };
    });
  }

  function interpolateTeachingPoint(points, index, sampleTime, names) {
    const left = points[index];
    const right = points[Math.min(points.length - 1, index + 1)];
    const span = Math.max(1, right.t - left.t);
    const ratio = clamp((sampleTime - left.t) / span, 0, 1);
    const joints = {};
    names.forEach((name) => {
      const start = Number(left.joints[name]);
      const end = Number(right.joints[name]);
      const safeStart = Number.isFinite(start) ? start : (Number.isFinite(end) ? end : 0);
      const safeEnd = Number.isFinite(end) ? end : safeStart;
      joints[name] = safeStart + (safeEnd - safeStart) * ratio;
    });
    return {
      t: sampleTime,
      joints,
      raw: false,
      stamp: null,
      time_from_start: null
    };
  }

  function sampleTeachingSegment(points, index, sampleTime, names) {
    const p0 = points[Math.max(0, index - 1)];
    const p1 = points[index];
    const p2 = points[Math.min(points.length - 1, index + 1)];
    const p3 = points[Math.min(points.length - 1, index + 2)];
    const span = Math.max(1, p2.t - p1.t);
    const u = clamp((sampleTime - p1.t) / span, 0, 1);
    const joints = {};
    names.forEach((name) => {
      const v0 = Number(p0.joints[name]) || 0;
      const v1 = Number(p1.joints[name]) || 0;
      const v2 = Number(p2.joints[name]) || 0;
      const v3 = Number(p3.joints[name]) || 0;
      const u2 = u * u;
      const u3 = u2 * u;
      const value = 0.5 * (
        2 * v1 +
        (-v0 + v2) * u +
        (2 * v0 - 5 * v1 + 4 * v2 - v3) * u2 +
        (-v0 + 3 * v1 - 3 * v2 + v3) * u3
      );
      joints[name] = clamp(value, Math.min(v1, v2), Math.max(v1, v2));
    });
    return { t: sampleTime, joints };
  }

  function maxArmJointDelta(left, right) {
    let maximum = 0;
    jointDefs.forEach((joint) => {
      if (joint.name === 'gripper') return;
      const a = Number(left && left[joint.name]);
      const b = Number(right && right[joint.name]);
      if (Number.isFinite(a) && Number.isFinite(b)) {
        maximum = Math.max(maximum, Math.abs(b - a));
      }
    });
    return maximum;
  }

  function updateTeachingPlayback(now) {
    if (!teachingPlayback) return;
    const playback = teachingPlayback;
    // A mirrored replay tracks progress but draws only the measured pose.
    if (playback.feedbackDriven) return;
    const points = playback.points;
    if (!points.length) {
      teachingPlayback = null;
      updateTeachingStatus('回放完成');
      return;
    }

    // For a ROS action follow the recording time returned by the controller.
    let elapsed = playback.rosControlled ? playback.progressMs : Math.max(0, now - playback.startedAt);
    if (!playback.rosControlled && playback.returning && elapsed >= points[0].t) {
      // Even a slow render must show the exact start pose once before moving on.
      elapsed = points[0].t;
      playback.startedAt = now - elapsed;
      updateTeachingPhase(playback, elapsed);
    }
    while (playback.index < points.length && elapsed >= Number(points[playback.index].t || 0)) {
      playback.index += 1;
    }

    if (playback.index >= points.length) {
      if (playback.rosControlled && !playback.complete) return;
      const finalPoint = points[points.length - 1];
      jointDefs.forEach((joint) => {
        const value = finalPoint.joints[joint.name];
        if (Number.isFinite(Number(value))) {
          setJoint(joint.name, Number(value), false, { source: 'teach-replay', emit: false });
        }
      });
      teachingPlayback = null;
      syncGhostToRobot();
      setGhostDisplay(false);
      updateTeachingStatus(t('sim.replayDone'));
      return;
    }

    const right = points[playback.index];
    const left = playback.index > 0
      ? points[playback.index - 1]
      : { t: 0, joints: playback.startAngles };
    const leftTime = Math.max(0, Number(left.t) || 0);
    const rightTime = Math.max(leftTime + 1, Number(right.t) || leftTime + 1);
    const ratio = clamp((elapsed - leftTime) / (rightTime - leftTime), 0, 1);
    const eased = playback.endpointOnly ? ratio * ratio * (3 - 2 * ratio) : ratio;
    jointDefs.forEach((joint) => {
      const start = left.joints[joint.name] ?? playback.startAngles[joint.name] ?? 0;
      const end = right.joints[joint.name] ?? start;
      setJoint(joint.name, start + (end - start) * eased, false, {
        source: 'teach-replay',
        emit: false
      });
    });
  }

  function exportTeachingWaypoints() {
    if (teachingRecording || teachingPlayback) {
      updateTeachingStatus('录制或回放中不能导出，请先停止');
      return;
    }
    if (!teachingWaypoints.length) {
      updateTeachingStatus('没有可导出的 waypoint');
      return;
    }
    const endpointOnly = teachingMode === 'endpoint';
    if (!endpointOnly && teachingWaypoints.length < 2) return updateTeachingStatus(t('teach.onlyEndpoint'));
    // Switching a recorded path to endpoint mode must not discard the path in memory.
    const points = endpointOnly ? teachingWaypoints.slice(-1) : teachingWaypoints;
    const raw = points.every((point) => point.raw || point.source === 'hardware');
    const firstStampNs = raw && points[0].stamp
      ? rosStampToNs(points[0].stamp)
      : null;
    const gripperRecorded = points.some((point) =>
      Number.isFinite(Number(point.joints && point.joints.gripper))
    );
    const jointNames = raw || !gripperRecorded ? armNames : jointDefs.map((joint) => joint.name);

    const payload = {
      format: 'rebotarm_rs_teach_v1',
      frame_id: 'base_link',
      joint_names: jointNames,
      count: points.length,
      source: raw ? 'hardware' : 'web',
      sample: raw ? 'raw' : 'web',
      mode: teachingMode,
      ...(raw ? { gripper_recorded: gripperRecorded } : {}),
      ...(endpointOnly ? { duration_sec: TEACH_ENDPOINT_DURATION_MS / 1000, initial_joints: teachingInitialJoints } : {}),
      waypoints: points.map((point) => ({
        time_from_start: endpointOnly ? { sec: 0, nanosec: 0 } : waypointRosTime(point, firstStampNs),
        positions: jointNames.map((name) => point.joints[name] ?? 0),
        ...(Number.isFinite(Number(point.joints.gripper))
          ? { gripper_position: Number(point.joints.gripper) }
          : {}),
        ...(point.stamp ? { ros_stamp: point.stamp } : {}),
        ...(point.tcp_ros ? { tcp_ros: point.tcp_ros } : {})
      }))
    };
    const text = JSON.stringify(payload, null, 2);
    if (els.teachExportText) {
      els.teachExportText.value = text;
      els.teachExportText.focus();
      els.teachExportText.select();
    }
    if (navigator.clipboard && navigator.clipboard.writeText) {
      navigator.clipboard.writeText(text).catch(() => {});
    }
    downloadTeachJson(text);
    updateTeachingStatus(t('sim.exported', { n: points.length }));
  }

  function waypointRosTime(point, firstStampNs) {
    if (point.time_from_start && validRosStamp(point.time_from_start)) {
      return { ...point.time_from_start };
    }
    const stampNs = point.stamp ? rosStampToNs(point.stamp) : null;
    if (stampNs !== null && firstStampNs !== null) {
      const relativeNs = stampNs - firstStampNs;
      return nsToRosStamp(relativeNs);
    }
    const ms = Math.max(0, Number(point.t) || 0);
    return {
      sec: Math.floor(ms / 1000),
      nanosec: Math.round((ms % 1000) * 1e6)
    };
  }

  function downloadTeachJson(text) {
    const blob = new Blob([text], { type: 'application/json' });
    const url = URL.createObjectURL(blob);
    const link = document.createElement('a');
    const now = new Date();
    const pad = (value) => String(value).padStart(2, '0');
    link.href = url;
    link.download = `rebotarm-teach-${now.getFullYear()}${pad(now.getMonth() + 1)}${pad(now.getDate())}-${pad(now.getHours())}${pad(now.getMinutes())}${pad(now.getSeconds())}.json`;
    document.body.appendChild(link);
    link.click();
    link.remove();
    window.setTimeout(() => URL.revokeObjectURL(url), 1000);
  }

  async function importTeachingFile(file) {
    try {
      if (teachingRecording || teachingPlayback) {
        updateTeachingStatus('录制中不能导入，请先停止录制');
        return;
      }
      importTeachingText(await file.text());
    } catch (error) {
      updateTeachingStatus(t('sim.importFailed', { error: error.message || error }));
    }
  }

  function importTeachingText(text) {
    if (teachingRecording || teachingPlayback) {
      throw new Error('录制中不能导入，请先停止录制');
    }
    let payload;
    try {
      payload = JSON.parse(text);
    } catch (error) {
      throw new Error('JSON 解析失败');
    }
    if (!payload || typeof payload !== 'object' || Array.isArray(payload)) {
      throw new Error('示教 JSON 必须是对象');
    }

    const format = String(payload.format || '');
    if (format !== 'rebotarm_rs_teach_v1' && format !== 'rebotarm_ros_waypoints_v1') {
      throw new Error('不支持的示教格式');
    }
    const jointNames = Array.isArray(payload.joint_names) ? payload.joint_names.map(String) : [];
    const uniqueNames = new Set(jointNames);
    const knownNames = new Set(jointDefs.map((joint) => joint.name));
    if (
      !jointNames.length ||
      uniqueNames.size !== jointNames.length ||
      jointNames.some((name) => !knownNames.has(name)) ||
      armNames.some((name) => !uniqueNames.has(name))
    ) {
      throw new Error('joint_names 不完整或不匹配');
    }

    const sourcePoints = Array.isArray(payload.waypoints) ? payload.waypoints : [];
    const importedMode = payload.mode === 'endpoint' ? 'endpoint' : 'path';
    let initialJoints = teachingZero;
    if (importedMode === 'endpoint' && Object.hasOwn(payload, 'initial_joints')) {
      if (!validTeachingStart(payload.initial_joints) || Object.keys(payload.initial_joints).length !== armNames.length) {
        throw new Error('initial_joints 必须包含限位内的 J1–J6 关节角');
      }
      initialJoints = payload.initial_joints;
    }
    const minimumPoints = importedMode === 'endpoint' ? 1 : 2;
    if (
      (Number.isInteger(payload.count) && payload.count !== sourcePoints.length) ||
      sourcePoints.length < minimumPoints
    ) {
      throw new Error('waypoint 数量不足或 count 不匹配');
    }

    const raw = payload.sample === 'raw' || payload.source === 'hardware';
    const points = [];
    const stampsSupplied = sourcePoints.map((point) => Boolean(point && point.ros_stamp != null));
    if (stampsSupplied.some(Boolean) && !stampsSupplied.every(Boolean)) {
      throw new Error('ros_stamp 必须在所有 waypoint 中成对出现');
    }
    let firstStampNs = null;
    let previousStampNs = null;
    sourcePoints.forEach((sourcePoint, index) => {
      const positions = Array.isArray(sourcePoint.positions) ? sourcePoint.positions : [];
      if (positions.length !== jointNames.length) {
        throw new Error(`第 ${index + 1} 点 positions 长度不匹配`);
      }
      const joints = {};
      jointNames.forEach((name, jointIndex) => {
        const value = positions[jointIndex];
        if (typeof value !== 'number' || !Number.isFinite(value)) {
          throw new Error(`第 ${index + 1} 点存在非数值`);
        }
        joints[name] = value;
      });
      if (sourcePoint.gripper_position != null) {
        const gripperPosition = sourcePoint.gripper_position;
        if (
          typeof gripperPosition !== 'number'
          || !Number.isFinite(gripperPosition)
          || gripperPosition < 0
          || gripperPosition > GRIPPER_COMMAND_MAX
        ) {
          throw new Error(`第 ${index + 1} 点夹爪位置无效`);
        }
        joints.gripper = gripperPosition;
      }

      if (sourcePoint.ros_stamp != null && !validRosStamp(sourcePoint.ros_stamp)) {
        throw new Error(`第 ${index + 1} 点 ros_stamp 无效`);
      }
      const stamp = sourcePoint.ros_stamp != null ? sourcePoint.ros_stamp : null;
      const time = validRosStamp(sourcePoint.time_from_start)
        ? sourcePoint.time_from_start
        : null;
      if (!time) throw new Error(`第 ${index + 1} 点 time_from_start 无效`);
      const timeNs = rosStampToNs(time);
      const stampNs = stamp ? rosStampToNs(stamp) : null;
      if (stampNs !== null) {
        if (previousStampNs !== null && stampNs <= previousStampNs) {
          throw new Error('ros_stamp 必须严格递增');
        }
        if (firstStampNs === null) firstStampNs = stampNs;
        const relativeNs = stampNs - firstStampNs;
        if (relativeNs !== timeNs) {
          throw new Error(`第 ${index + 1} 点 time_from_start 与 ros_stamp 不一致`);
        }
        previousStampNs = stampNs;
      }
      const elapsedMs = rosStampToMs(time);
      if (index && elapsedMs <= points[index - 1].t) {
        throw new Error('waypoint 时间必须严格递增');
      }
      points.push({
        t: elapsedMs,
        joints,
        source: raw ? 'hardware' : 'import',
        raw,
        stamp,
        time_from_start: { ...time }
      });
    });

    teachingRecording = false;
    teachingPlayback = null;
    teachingWaypoints = importedMode === 'endpoint' ? points.slice(-1) : points;
    teachingSource = raw ? 'hardware' : payload.source === 'web' ? 'web' : 'import';
    teachingMode = importedMode;
    teachingInitialJoints = initialJoints;
    renderTeachingStart();
    if (els.teachHardwareMode) els.teachHardwareMode.value = teachingMode;
    hardwareTeachOriginNs = null;
    if (els.teachExportText) els.teachExportText.value = text;
    updateTeachingStatus(t('sim.imported', { n: teachingWaypoints.length }));
  }

  function validRosStamp(stamp) {
    return Boolean(stamp) && rosStampToNs(stamp) !== null;
  }

  function rosStampToMs(stamp) {
    const ns = rosStampToNs(stamp);
    if (ns === null) throw new Error('ROS 时间戳无效');
    return Number(ns / 1000n) / 1000;
  }

  function clearTeaching() {
    if (teachingRecording || teachingPlayback) {
      updateTeachingStatus('录制中不能清空，请先停止录制');
      return;
    }
    teachingRecording = false;
    teachingPlayback = null;
    teachingWaypoints = [];
    teachingSource = 'web';
    teachingMode = selectedTeachingMode();
    teachingInitialJoints = teachingZero;
    renderTeachingStart();
    hardwareTeachOriginNs = null;
    if (els.teachExportText) els.teachExportText.value = '';
    updateTeachingStatus();
  }

  function updateTeachingStatus(message) {
    if (els.teachRecord) {
      els.teachRecord.textContent = teachingRecording ? t('sim.stopRecord') : t('teach.record');
      els.teachRecord.classList.toggle('active', teachingRecording);
    }
    if (els.teachHardwareRecord) {
      els.teachHardwareRecord.textContent = teachingRecording && teachingSource === 'hardware'
        ? t('sim.stopHardwareRecord')
        : t('teach.hardwareRecord');
      els.teachHardwareRecord.classList.toggle('active', teachingRecording && teachingSource === 'hardware');
    }
    const playing = Boolean(teachingPlayback);
    if (els.teachHardwareMode) els.teachHardwareMode.disabled = teachingRecording || playing;
    if (els.teachReplay) els.teachReplay.disabled = teachingRecording || playing;
    if (els.teachStartRow) els.teachStartRow.hidden = teachingMode !== 'endpoint';
    if (els.teachStartPose) els.teachStartPose.disabled = playing;
    if (els.teachStartCapture) els.teachStartCapture.disabled = playing;
    if (!els.teachStatus) return;
    if (message) {
      els.teachStatus.textContent = message;
    } else if (teachingRecording) {
      els.teachStatus.textContent = teachingMode === 'endpoint'
        ? t('sim.endpointRecording')
        : teachingSource === 'hardware'
        ? t('sim.hardwareRecording', {
          n: teachingWaypoints.length,
          sec: (teachingWaypoints.length ? teachingWaypoints[teachingWaypoints.length - 1].t / 1000 : 0).toFixed(3)
        })
        : t('sim.recording', { n: teachingWaypoints.length });
    } else if (teachingPlayback) {
      els.teachStatus.textContent = teachingPlayback.endpointOnly
        ? t(teachingPlayback.returning ? 'teach.toStart' : 'teach.toEndpoint')
        : t('sim.replaying');
    } else if (teachingWaypoints.length) {
      if (teachingMode === 'endpoint' || teachingWaypoints.length < 2) {
        els.teachStatus.textContent = t(teachingMode === 'endpoint' ? 'sim.endpointRecorded' : 'teach.onlyEndpoint');
        return;
      }
      const duration = teachingWaypoints[teachingWaypoints.length - 1].t / 1000;
      const raw = teachingWaypoints.every((point) => point.raw || point.source === 'hardware');
      els.teachStatus.textContent = raw
        ? t('sim.hardwareRecorded', { n: teachingWaypoints.length, sec: duration.toFixed(3) })
        : t('sim.recorded', { n: teachingWaypoints.length, sec: duration.toFixed(1) });
    } else {
      els.teachStatus.textContent = t('teach.status');
    }
  }

 function emitCommand(command) {
   commandListeners.forEach((listener) => {
     try {
       listener({ ...command });
     } catch (error) {
       console.warn('Command listener failed:', error);
     }
   });
 }

  function emitJointBatch(angles, source, label, options) {
    const joints = {};
    jointDefs.forEach((joint) => {
      if (typeof angles[joint.name] === 'number') {
        joints[joint.name] = angles[joint.name];
      }
    });
    if (!Object.keys(joints).length) return;
    emitCommand({
      type: 'joint-batch',
      joints,
      source,
      label,
      handoffToFeedback: Boolean(options && options.handoffToFeedback),
      duration_ms: options && Number.isFinite(Number(options.durationMs))
        ? Math.max(1, Number(options.durationMs))
        : 0,
      stamp: performance.now()
    });
  }

  function playPath() {
    if (hasActiveMotion() || teachingRecording || window.reBotLeaderActive) return;
    cancelTcpDrag();
    // Choose the owner once. Connecting ROS during an offline preview must
    // never turn the next local segment into a robot command.
    const path = { sequence: ['ready', 'left', 'inspect', 'forward', 'right'], index: 0 };
    emitCommand({ type: 'preset-path', claim(runStep) { path.runStep = runStep; } });
    if (!path.runStep && (hardwareFeedbackDriven || simulationFeedbackDriven)) return;
    animation = path;
    updateStopButton();
  }

  function stopPath() {
    if (!animation) return;
    animation = null;
    moveStart = 0;
    setGhostDisplay(false);
  }

  function isTaskSource(source) {
    return source !== 'init' && source !== 'ros' && source !== 'motorbridge';
  }

  function hasActiveMotion() {
    // Manual dragging has its own exit button. Mirroring feedback isn't a task.
    return Boolean(rosMotionActive || animation || teachingPlayback ||
      (moveStart && isTaskSource(moveSource)) ||
      (gripperMotion && isTaskSource(gripperMotion.source)));
  }

  function updateStopButton() {
    const active = hasActiveMotion();
    if (els.playPath && els.playPath.disabled !== active) els.playPath.disabled = active;
    if (els.planTrajectory && els.planTrajectory.disabled !== active) els.planTrajectory.disabled = active;
    // Keep the Stop control reachable while a task runs.
    if (els.customPoses && els.customPoses.disabled !== active) els.customPoses.disabled = active;
    const hidden = !active;
    if (els.stopPath.hidden === hidden) return;
    if (hidden && document.activeElement === els.stopPath) {
      els.toggleDrag?.focus({ preventScroll: true });
    }
    els.stopPath.hidden = hidden;
  }

  function stopActiveMotion() {
    stopPath();
    teachingPlayback = null;
    moveStart = 0;
    gripperMotion = null;
    cancelTcpDrag();
    setGhostDisplay(false);
    if (dragMode) toggleDragMode();
    updateTeachingStatus();
    updateStopButton();
  }

  function updatePath() {
    const path = animation;
    if (!path || path.waiting || moveStart || rosMotionActive) return;
    const preset = presets[path.sequence[path.index]];
    const joints = presetAngles(preset);
    const duration = presetTransitionDurationMs(joints);
    if (path.runStep) {
      path.waiting = true;
      void runPathStep(path, { joints, label: t(preset.label), duration_ms: duration });
    } else {
      moveToAngles(joints, duration, { source: 'preset' });
      path.index = (path.index + 1) % path.sequence.length;
    }
  }

  async function runPathStep(path, command) {
    let success = false;
    try {
      const result = path.runStep(command);
      // With simulation mirroring off, preview the accepted step locally.
      // The ROS result and measured arrival still own the sequence.
      if (result && !hardwareFeedbackDriven && !simulationFeedbackDriven) {
        moveToAngles(command.joints, command.duration_ms, { source: 'preset' });
      }
      success = await result;
    } catch (error) {
      console.warn('Preset path stopped:', error);
    }
    // Stop, a new run or a different input may have superseded this result.
    if (animation !== path) return;
    if (!success) return stopPath();
    path.index = (path.index + 1) % path.sequence.length;
    path.waiting = false;
  }

  function updateTcpHud() {
    const pos = getTcpPosition(robot);
    if (!pos) return;
    tcpMarker.position.copy(pos);
    if (dragMode) {
      tcpLink(robot).getWorldQuaternion(tcpOrientation);
      // Fixed-axis ROS roll, pitch, yaw relative to the base. The inverse
      // solver uses quaternions, never these display-only Euler angles.
      tcpRpy.setFromQuaternion(THREE_TO_ROS_FRAME.clone().multiply(tcpOrientation), 'ZYX');
      els.tcpRpy.forEach((el, i) => {
        const angle = tcpRpy['xyz'[i]] * RAD;
        const next = (Math.abs(angle) < 0.05 ? 0 : angle).toFixed(1) + '°';
        if (el.textContent !== next) el.textContent = next;
      });
    }

    const ros = threeToRos(pos);
    const planar = Math.sqrt(ros.x * ros.x + ros.y * ros.y);
    const spatial = Math.sqrt(ros.x * ros.x + ros.y * ros.y + ros.z * ros.z);
    const coords = [ros.x, ros.y, ros.z];
    els.tcp.forEach((el, index) => {
      const next = String(Math.round(coords[index] * 1000));
      if (next !== el.textContent) el.textContent = next;
    });
    const reach = t('sim.reachText', { planar: Math.round(planar * 1000), workspace: Math.round(workspacePlanarReach * 1000), spatial: Math.round(spatial * 1000) });
    if (reach !== els.reach.textContent) els.reach.textContent = reach;
    els.reach.classList.toggle('out-of-reach', planar > workspacePlanarReach);
  }

  function tcpLink(root) {
    return root.getObjectByName('gripper_end') || root.getObjectByName('end_link') || root.getObjectByName('link6') || root;
  }

  function getTcpPosition(root) {
    return root ? tcpLink(root).getWorldPosition(new THREE.Vector3()) : null;
  }

  function threeToRos(v) {
    return { x: v.x, y: -v.z, z: v.y };
  }

  function getEndLink(root) {
    if (!root) return null;
    return root.getObjectByName('end_link') || root.getObjectByName('link6') || root;
  }

  function getFakeGraspPosition(root) {
    const link = getEndLink(root);
    if (!link) return null;
    link.updateWorldMatrix(true, false);
    return link.localToWorld(FAKE_GRASP_LOCAL_OFFSET.clone());
  }

  function updateCarriedObject() {
    if (!carriedObject || !carriedObject.mesh || !robot) return;
    if (physicalObjects || hasFreshMujocoObjectFeedback()) return;
    const grip = getFakeGraspPosition(robot) || getTcpPosition(robot);
    if (!grip) return;
    if (carriedObject.mesh.position.distanceToSquared(grip) < 1e-14) return;
    carriedObject.mesh.position.lerp(grip, 0.55);
    invalidateScene(true);
  }

  function hasFreshMujocoObjectFeedback() {
    return mujocoObjectFeedbackAt > 0 && performance.now() - mujocoObjectFeedbackAt < 500;
  }

  function attachObject(color) {
    const key = String(color || '').toLowerCase();
    const mesh = taskObjects.get(key);
    if (!mesh) return false;
    // A visual attachment cannot override physics, even during a ROS gap.
    if (physicalObjects) return hasFreshMujocoObjectFeedback() && measuredGrasp === key;
    if (carriedObject && carriedObject.mesh !== mesh) {
      releaseObject({ settleOnTable: true });
    }
    carriedObject = { color: key, mesh };
    mesh.userData.fakeCarried = true;
    updateCarriedObject();
    return true;
  }

  function releaseObject(options) {
    if (!carriedObject || !carriedObject.mesh) {
      carriedObject = null;
      return false;
    }
    const mesh = carriedObject.mesh;
    mesh.userData.fakeCarried = false;
    if (!options || options.settleOnTable !== false) {
      if (!hasFreshMujocoObjectFeedback()) {
        mesh.position.y = Number(mesh.userData.tableY) || mesh.position.y;
        invalidateScene(true);
      }
    }
    carriedObject = null;
    return true;
  }

  function applyMujocoObjectStates(objects) {
    if (!Array.isArray(objects)) return;
    let updated = false;
    measuredGrasp = null;
    objects.forEach((state) => {
      const color = MUJOCO_OBJECT_COLORS[String(state && state.name || '')];
      const mesh = color ? taskObjects.get(color) : null;
      const position = state && state.position;
      if (!mesh || !Array.isArray(position) || position.length !== 3) return;
      const [rosX, rosY, rosZ] = position;
      if (![rosX, rosY, rosZ].every(Number.isFinite)) return;
      if (physicalObjects && state.grasped === true) measuredGrasp = color;
      if (mesh.position.x !== rosX || mesh.position.y !== rosZ || mesh.position.z !== -rosY) {
        invalidateScene(true);
      }
      mesh.position.set(rosX, rosZ, -rosY);

      const quat = state.quat_wxyz || state.quaternion;
      if (Array.isArray(quat) && quat.length === 4 && quat.every(Number.isFinite)) {
        const rosQuat = new THREE.Quaternion(quat[1], quat[2], quat[3], quat[0]);
        if (rosQuat.lengthSq() > 1e-16) {
          rosQuat.normalize().premultiply(ROS_TO_THREE_FRAME).multiply(THREE_TO_ROS_FRAME);
          if (!mesh.quaternion.equals(rosQuat)) invalidateScene(true);
          mesh.quaternion.copy(rosQuat);
        }
      }
      mesh.userData.restPosition.copy(mesh.position);
      updated = true;
    });
    mujocoObjectFeedbackAt = updated ? performance.now() : 0;
  }

  function animate(now) {
    requestAnimationFrame(animate);
    if (!robot) return;
    const frameNow = now || performance.now();
    const contactLifetime = objectContact?.landing ? LANDING_MARKER_MS : 500;
    if ((tableContactMarker?.visible || objectContact) && frameNow - contactAt > contactLifetime) updateContacts(null);
    updateMotion(frameNow);
    updateGripperMotion(frameNow);
    updatePath();
    updateTeachingPlayback(frameNow);
    updateDragSettling(frameNow);
    updateStopButton();
    if (teachingRecording && teachingSource !== 'hardware') recordTeachingWaypoint(false);
    updateCarriedObject();
    updateGhostVisibility();
    if (els.cameraDialog?.open) return;

    // Keep the motion clock running independently of how often WebGL paints.
    if (sceneDirty) {
      updateTcpHud();
      updateDragErrorLine();
      controls.update(tcpMarker.position.y);
      renderer.render(scene, camera);
      updateDragMarker();
      sceneDirty = false;
    }
    jointControls.layout(camera);
  }

  function resize() {
    dragBounds = null;
    holdDragView = false;
    camera.aspect = getAspect();
    // The bottom controls take vertical space on wide screens. Keep the same
    // horizontal clearance for the joint readouts in narrow views.
    camera.fov = 2 * Math.atan(Math.tan(23 * DEG) * Math.max(0.90, 1.22 / camera.aspect)) * RAD;
    camera.updateProjectionMatrix();
    renderer.setSize(els.host.clientWidth, els.host.clientHeight);
    invalidateScene();
  }

  function resetCamera() {
    if (!camera) return;
    holdDragView = false;
    invalidateScene();
    // Look across the bins toward the base, with the gripper facing the viewer.
    camera.position.set(1.30, 0.635, -0.524);
    camera.lookAt(viewCenter);
    if (controls) {
      controls.target.copy(viewCenter);
      controls.sync();
    }
  }

  function getAspect() {
    return Math.max(1, els.host.clientWidth) / Math.max(1, els.host.clientHeight);
  }

  function clamp(value, min, max) {
    return Math.max(min, Math.min(max, value));
  }

  function setGripperWidth(widthM, options) {
    const target = clamp(widthM, 0, GRIPPER_COMMAND_MAX);
    const source = options && options.source ? options.source : 'gripper';
    const immediate = options && options.immediate;
    const emit = !(options && options.emit === false);

    gripperMotion = null;
    if (immediate) {
      setJoint('gripper', target, false, { source, emit });
      syncGhostToRobot();
      return;
    }

    gripperMotion = {
      start: currentAngles.gripper || 0,
      target,
      startedAt: performance.now(),
      duration: options && options.duration ? Math.max(Number(options.duration), 1) : GRIPPER_ANIMATION_MS,
      source,
      emit
    };
  }

  function updateGripperMotion(now) {
    if (!gripperMotion) return;

    const t = clamp((now - gripperMotion.startedAt) / gripperMotion.duration, 0, 1);
    const eased = t < 0.5 ? 2 * t * t : 1 - Math.pow(-2 * t + 2, 2) / 2;
    const value = gripperMotion.start + (gripperMotion.target - gripperMotion.start) * eased;
    setJoint('gripper', value, false, {
      source: gripperMotion.source,
      emit: gripperMotion.emit && t >= 1
    });
    syncGhostToRobot();

    if (t >= 1) gripperMotion = null;
  }

  function localMotionOwnsPose() {
    return (teachingPlayback && !teachingPlayback.feedbackDriven) ||
      moveStart || (animation && !animation.runStep) ||
      (!simulationFeedbackDriven && (draggingTcp || dragSettling)) || gripperMotion;
  }

  window.reBotSim = {
    getAngles() {
      return { ...currentAngles };
    },
    getJointDefs() {
      return jointDefs.map((joint) => ({ ...joint }));
    },
    // The assistant plans on the same loaded URDF as the TCP gizmo. Trial
    // poses never go through setAngles, slider events or the command stream.
    getAssistantModel() {
      if (!kinematics || !ghostRobot) return null;
      return {
        kinematics, base: ROS_TO_THREE_FRAME.clone(), joints: this.getJointDefs(),
        presets: Object.fromEntries(Object.entries(presets).map(([key, preset]) => [key, presetAngles(preset)])),
        library: poseLibrary
      };
    },
    assistantBusy() {
      return Boolean(teachingRecording || draggingTcp || dragSettling || hasActiveMotion() ||
        wristSnapshot?.userData.plan);
    },
    getTeachingWaypoints() {
      return teachingWaypoints.map((point) => ({
        ...point,
        joints: { ...point.joints },
        stamp: point.stamp ? { ...point.stamp } : null,
        time_from_start: point.time_from_start ? { ...point.time_from_start } : null,
        tcp_ros: point.tcp_ros ? { ...point.tcp_ros } : null
      }));
    },
    setTeachingFeedbackReader(read) {
      readTeachingPose = read;
    },
    beginHardwareTeaching,
    appendHardwareTeachingSample,
    endHardwareTeaching,
    isTeachingReplayActive() {
      return Boolean(teachingPlayback);
    },
    stopTeachingReplay,
    stopPresetPath: stopPath,
    importTeachingText,
    setAngles(angles, options) {
      if (!angles || typeof angles !== 'object') return;
      const source = options && options.source ? options.source : 'api';
      if (source === 'ros' && !options?.forceFeedback && localMotionOwnsPose()) return;
      if (options && options.animate) {
        if (source !== 'ros') {
          stopPath();
        }
        // Keep targets already in flight so feedback arriving joint-by-joint
        // converges as one transition instead of cancelling earlier joints.
        const nextAngles = { ...(moveStart ? targetAngles : currentAngles) };
        Object.entries(angles).forEach(([name, value]) => {
          if (Number.isFinite(Number(value))) nextAngles[name] = Number(value);
        });
        moveToAngles(nextAngles, Number(options.duration) || 420, {
          source,
          emitBatch: false
        });
        return;
      }
      if (source !== 'ros') {
        stopPath();
        stopTeachingReplay();
        moveStart = 0;
      }
      Object.entries(angles).forEach(([name, value]) => {
        setJoint(name, value, Boolean(options && options.preserveControls), options || {});
      });
      if (!(options && options.preserveGhost)) syncGhostToRobot();
    },
    setGripperWidth(widthM, options) {
      const source = options && options.source ? options.source : 'api';
      if (source === 'ros' && !options?.forceFeedback && localMotionOwnsPose()) return;
      if (source !== 'ros') {
        stopPath();
        stopTeachingReplay();
        moveStart = 0;
      }
      if (options && options.animate) {
        setGripperWidth(widthM, options);
      } else {
        setJoint(
          'gripper',
          clamp(widthM, 0, GRIPPER_COMMAND_MAX),
          Boolean(options && options.preserveControls),
          options || {}
        );
        if (!(options && options.preserveGhost)) syncGhostToRobot();
      }
    },
    previewWristObservation,
    setDepthPoints,
    previewWristStorage,
    setAssistantTarget(angles) {
      if (!angles && !assistantPreview) return;
      assistantPreview = Boolean(angles);
      if (angles) updateGhostTarget(angles);
      setGhostDisplay(assistantPreview);
    },
    setFeedbackTarget(angles) {
      if (assistantPreview || wristSnapshot?.userData.plan || teachingPlayback?.showTarget === false) return;
      if (!angles || typeof angles !== 'object') return;
      const target = { ...currentAngles };
      Object.entries(angles).forEach(([name, value]) => {
        if (Number.isFinite(Number(value))) target[name] = Number(value);
      });
      updateGhostTarget(target);
      setGhostDisplay(true);
    },
    setGhostVisible(visible) {
      if (!assistantPreview && !wristSnapshot?.userData.plan) setGhostDisplay(visible);
    },
    setHardwareFeedbackDriven(enabled) {
      if (!enabled && hardwareFeedbackDriven) previewWristObservation(null);
      hardwareFeedbackDriven = Boolean(enabled);
      if (hardwareFeedbackDriven) {
        setGhostDisplay(false);
        // The simulation table and bins have no measured hardware location.
        const toggle = document.getElementById('toggle-mujoco-scene');
        if (toggle) toggle.checked = false;
        if (mujocoSceneGroup) mujocoSceneGroup.visible = false;
        invalidateScene(true);
      }
    },
    setSimulationPresetFeedbackDriven(enabled) {
      simulationFeedbackDriven = Boolean(enabled);
      if (simulationFeedbackDriven && animation?.runStep && moveSource === 'preset') moveStart = 0;
      if (!simulationFeedbackDriven) updateContacts(null);
      if (!hardwareFeedbackDriven && teachingPlayback?.rosControlled && !teachingPlayback.complete) {
        teachingPlayback.feedbackDriven = simulationFeedbackDriven;
      }
    },
    setRosMotionActive(active) {
      rosMotionActive = Boolean(active);
    },
    isGhostVisible() {
      return Boolean(ghostRobot && ghostRobot.visible);
    },
    getVisualDiagnostics() {
      const left = getJoint(robot, 'gripper_joint1');
      const right = getJoint(robot, 'gripper_joint2');
      const readJoint = (joint) => {
        const value = joint?.jointValue?.[0];
        return Number.isFinite(Number(value)) ? Number(value) : NaN;
      };
      return {
        wristCamera: wristCamera.getDiagnostics(),
        mujocoSceneVisible: Boolean(mujocoSceneGroup && mujocoSceneGroup.visible),
        wristStorage: wristSnapshot?.userData.storage || null,
        depthScene: depthSnapshot?.userData || null,
        wristObservation: wristSnapshot && !wristSnapshot.userData.storage ? { x: wristSnapshot.position.x, y: -wristSnapshot.position.z,
          z: wristSnapshot.position.y, yaw: wristSnapshot.rotation.y, plan: wristSnapshot.userData.plan } : null,
        table: {
          centerX: TABLE_CENTER_X,
          width: TABLE_WIDTH,
          depth: TABLE_DEPTH,
          surfaceY: TABLE_SURFACE_Y,
          thickness: TABLE_THICKNESS
        },
        taskObjects: Object.fromEntries(
          Array.from(taskObjects.entries()).map(([key, mesh]) => [key, {
            x: mesh.position.x,
            y: mesh.position.y,
            z: mesh.position.z
          }])
        ),
        gripper: {
          pinionRad: readJoint(getJoint(robot, 'pinion_joint')),
          commandWidth: currentAngles.gripper,
          leftTravel: readJoint(left),
          rightTravel: readJoint(right)
        }
      };
    },
    generateTrajectory,
    setDragMode(enabled) {
      if (Boolean(enabled) !== dragMode) toggleDragMode();
    },
    attachObject(color) {
      return attachObject(color);
    },
    releaseObject(options) {
      return releaseObject(options || {});
    },
    getCarriedObject() {
      if (physicalObjects) return hasFreshMujocoObjectFeedback() ? measuredGrasp : null;
      return carriedObject ? carriedObject.color : null;
    },
    syncMujocoObjectStates(objects, tableContact, objectContacts, physics, wristModel = '') {
      wristCamera?.setSimulationModel(wristModel);
      physicalObjects = Boolean(physics);
      if (physicalObjects && carriedObject) releaseObject({ settleOnTable: false });
      applyMujocoObjectStates(objects);
      updateContacts(tableContact, objectContacts, objects);
    },
    getTcpPosition() {
      if (!robot) return null;
      const pos = getTcpPosition(robot);
      if (!pos) return null;
      return threeToRos(pos);
    },
    getGraspTcpPosition(feedbackAngles) {
      if (!robot) return null;
      const link = robot.getObjectByName('gripper_end');
      if (!link) return null;
      const useFeedback = feedbackAngles && armNames.every(
        (name) => Number.isFinite(Number(feedbackAngles[name]))
      );
      // Match the MuJoCo task server's tcp_offset in gripper_end coordinates.
      const offset = new THREE.Vector3(-0.04, 0, 0);
      return threeToRos(kinematics.forward(useFeedback ? feedbackAngles : currentAngles, offset));
    },
    stopMotion() {
      stopActiveMotion();
    },
    onCommand(listener) {
      if (typeof listener !== 'function') return () => {};
      commandListeners.add(listener);
      return () => commandListeners.delete(listener);
    }
  };
  window.dispatchEvent(new Event('rebot-sim-api'));
  if (window.rebotI18n) {
    window.rebotI18n.onLangChange(() => {
      renderTeachingStart();
      Object.entries(presets).forEach(([key, preset], index) => {
        const btn = els.presets && els.presets.children[index];
        if (btn) btn.textContent = t(preset.label);
      });
      if (typeof updateTeachingStatus === 'function') updateTeachingStatus();
      if (!draggingTcp && !dragSettling) {
        setDragStatus(dragMode ? t('sim.dragHint') : t('app.dragDisabled'));
      }
      if (robot && typeof updateTcpHud === 'function') updateTcpHud();
    });
  }



  function createOrbit(cam, dom, initialTarget) {
    let rotating = false;
    let panning = false;
    let lastX = 0;
    let lastY = 0;
    const target = initialTarget.clone();
    const spherical = new THREE.Spherical();
    const offset = new THREE.Vector3();
    const up = new THREE.Vector3();
    const toolOffset = new THREE.Vector3();
    let defaultDistance;
    let frameArm;

    function sync() {
      offset.copy(cam.position).sub(target);
      spherical.setFromVector3(offset);
      defaultDistance = spherical.radius;
      frameArm = true;
    }
    sync();

    // Fit the full handle above the TCP and the foot of the arm below it.
    // Only the default camera is framed. The projection stays fixed for the
    // entire gesture, and an explicit orbit, pan or zoom always takes priority.
    function frameTcp() {
      renderer.getSize(viewSize);
      const { x: width, y: height } = viewSize;
      if (!height || !width) return;
      // Still recover an off-screen handle, and refit for the next motion.
      if (holdDragView && !rosMotionActive && !teachingPlayback && !moveStart &&
          toolOffset.copy(tcpMarker.position).project(cam).y < 1 - 26 / height) return;
      holdDragView = false;
      // View tools live in the app bar. Only the narrow drag hint sits above the TCP.
      const toolbar = width <= 534 ? 52 : 8;
      const focal = height * 0.5 * cam.projectionMatrix.elements[5];
      const top = Math.max(0, height / 2 - tcpGizmo.extent(viewSize) - toolbar) / focal;
      const bottom = (height / 2 - Math.min(70, height * 0.18)) / focal;
      const direction = offset.setFromSpherical(spherical).normalize();
      up.set(0, 1, 0).addScaledVector(direction, -direction.y).normalize();
      toolOffset.subVectors(tcpMarker.position, initialTarget);
      const upper = toolOffset.dot(up) + top * toolOffset.dot(direction);
      const lower = -initialTarget.dot(up) + bottom * initialTarget.dot(direction);
      spherical.radius = Math.max(defaultDistance, (upper - lower) / (top + bottom));
      target.copy(initialTarget).addScaledVector(up, Math.max(0, upper - top * spherical.radius));
    }

    function beginOrbit(event) {
      if (draggingTcp || (event.currentTarget === els.dragMarker && event.button !== 2)) return;
      dom.setPointerCapture(event.pointerId);
      rotating = event.button === 0;
      panning = event.button === 2;
      lastX = event.clientX;
      lastY = event.clientY;
    }

    dom.addEventListener('pointermove', (event) => {
      const dx = event.clientX - lastX;
      const dy = event.clientY - lastY;
      lastX = event.clientX;
      lastY = event.clientY;

      if ((!rotating && !panning) || (!dx && !dy)) return;
      frameArm = false;
      invalidateScene();
      if (rotating) {
        spherical.theta -= dx * 0.006;
        spherical.phi = clamp(spherical.phi - dy * 0.006, 0.12, Math.PI - 0.08);
      }

      if (panning) {
        const distance = cam.position.distanceTo(target);
        const right = new THREE.Vector3();
        const up = new THREE.Vector3(0, 1, 0);
        cam.getWorldDirection(right).cross(up).normalize();
        target.add(right.multiplyScalar(-dx * distance * 0.0015));
        target.y += dy * distance * 0.0015;
      }
    });

    dom.addEventListener('lostpointercapture', () => {
      rotating = false;
      panning = false;
    });

    function zoom(event) {
      event.preventDefault();
      if (draggingTcp) return;
      frameArm = false;
      spherical.radius = clamp(spherical.radius * (event.deltaY > 0 ? 1.08 : 0.92), 0.24, 4);
      invalidateScene();
    }

    for (const surface of [dom, els.dragMarker]) {
      surface.addEventListener('pointerdown', beginOrbit);
      surface.addEventListener('wheel', zoom, { passive: false });
      surface.addEventListener('contextmenu', (event) => event.preventDefault());
    }

    return {
      target,
      sync,
      update(toolHeight) {
        if (frameArm && dragMode && !draggingTcp && !dragSettling) {
          frameTcp();
        } else if (frameArm && !dragMode) {
          const lift = THREE.MathUtils.smoothstep(toolHeight, 0.52, 0.81);
          target.copy(initialTarget);
          target.y = initialTarget.y + lift * 0.15;
          spherical.radius = defaultDistance * (1 + lift * 0.15);
        }
        offset.setFromSpherical(spherical);
        cam.position.copy(target).add(offset);
        cam.lookAt(target);
      }
    };
  }
})();
