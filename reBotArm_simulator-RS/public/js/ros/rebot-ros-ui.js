(function () {
  const TARGET_STORAGE_KEY = 'rebotarm.rs.ros.target';
  const t = window.rebotI18n ? window.rebotI18n.t : (k) => k;
  const ROS_TARGETS = {
    hardware: { namespace: 'rebot_arm_rs', label: 'RS 真机' },
    simulation: { namespace: 'rebot_arm_rs_sim', label: 'RS 仿真' }
  };
  function loadTargetKey() {
    try {
      const value = localStorage.getItem(TARGET_STORAGE_KEY);
      return Object.hasOwn(ROS_TARGETS, value) ? value : 'simulation';
    } catch (_) {
      return 'simulation';
    }
  }
  const openCameras = window.location.search === '?view=cameras';
  const openTabletop = window.location.search === '?view=tabletop';
  const cameraPage = openCameras || openTabletop;
  const TARGET_KEY = cameraPage ? 'hardware' : loadTargetKey();
  const TARGET = ROS_TARGETS[TARGET_KEY];
  const NS = TARGET.namespace;
  const URL_STORAGE_KEY = 'rebotarm.ros.url';
  const SWITCH_URL_KEY = 'rebotarm.rs.ros.switchUrl';
  function loadSavedUrl() { try { return localStorage.getItem(URL_STORAGE_KEY) || ''; } catch (_) { return ''; } }
  function saveUrl(url) { try { localStorage.setItem(URL_STORAGE_KEY, url); } catch (_) {} }
  const OPEN_GRIPPER_M = 0.10;
  const CLOSE_GRIPPER_M = 0;
  const OPEN_GRIPPER_MOTOR_RAD = 5.0;
  const CLOSE_GRIPPER_MOTOR_RAD = 0;
  // ROS reports single-finger travel, while commands use the total opening.
  const GRIPPER_BASE_GAP_M = 0;
  const GRIPPER_FINGER_TRAVEL_M = OPEN_GRIPPER_M / 2;
  const GRIPPER_PHYSICAL_TRAVEL_M = OPEN_GRIPPER_M;
  const GRIPPER_EFFECTIVE_GAP_M = 0.098;
  const GRASP_SQUEEZE_M = 0.004;
  const MIN_OBJECT_GRASP_M = 0.018;
  const DEFAULT_JOINT_VLIM_RAD_S = 1.20;
  const MAX_JOINT_VLIM_RAD_S = 1.50;
  const DEFAULT_SLIDER_DAMPING_MS = 30;
  const DEFAULT_TRAJECTORY_DURATION_S = 2;
  const GRIPPER_VLIM_RAD_S = 5.0;
  const SAFE_HOME_GRIPPER_VLIM_RAD_S = 3.0;
  const SAFE_HOME_GRIPPER_TOLERANCE_RAD = 0.12;
  const MUJOCO_OBJECT_NAMES = { red: 'red_cube', blue: 'blue_block', yellow: 'yellow_cylinder' };
  const STORAGE_ZONES = {
    red: { x: 0.49, y: -0.16, z: 0.1225 },
    blue: { x: 0.49, y: 0.00, z: 0.119 },
    yellow: { x: 0.49, y: 0.16, z: 0.126 }
  };
  const VISION_APPROACH_CLEARANCE_M = 0.10;
  const VISION_FRAME_MAX_MS = TARGET_KEY === 'simulation' ? 1500 : 1000;
  const VISION_DESCENT_MAX_MS = 4000;
  const YOLO_APPROACH_PITCH_RAD = 70 * Math.PI / 180;
  const YOLO_LIFT_PITCH_RAD = 60 * Math.PI / 180;
  const VISION_LIFT_CLEARANCE_M = 0.13;
  const VISION_PLACE_PRESS_DEPTH_M = 0.0005;
  const VISION_RETREAT_CLEARANCE_M = 0.11;
  const STORAGE_TOOL_PITCH_RAD = 50 * Math.PI / 180;
  const STORAGE_REPICK_PITCH_RAD = 65 * Math.PI / 180;
  const STORAGE_PLACE_PITCH_RAD = 72 * Math.PI / 180;
  const STORAGE_CLEAR_PITCH_RAD = 60 * Math.PI / 180;
  const STORAGE_ALIGN_TOLERANCE_M = 0.006;
  const VISION_FIRST_LIFT_CLEARANCE_M = 0.040;
  const VISION_FIRST_LIFT_MIN_M = 0.180;
  const VISION_POSE_SKIP_M = 0.006;
  const VISION_VERTICAL_ALIGN_CLEARANCE_M = 0.035;
  const VISION_PREGRASP_CLEARANCE_M = 0.020;
  const VISION_MIN_VERTICAL_ALIGN_Z_M = 0.170;
  const VISION_FIRST_LIFT_MIN_BY_COLOR_M = {};
  const JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6'];
  const REQUIRED_TOPICS = {
    jointStates: `/${NS}/joint_states`,
    mujocoJointStates: `/${NS}/mujoco/joint_states`,
    armStatus: `/${NS}/arm_status`,
    gripper: `/${NS}/gripper/state`,
    cameraImage: TARGET_KEY === 'hardware'
      ? `/${NS}/camera/image_raw/compressed`
      : `/${NS}/mujoco/overhead_rgb/image_raw`,
    objectStates: `/${NS}/mujoco/object_states`,
    visionDetections: `/${NS}/vision/color_blocks/detections`,
    simAnimation: `/${NS}/sim/animation_event`
  };
  const REQUIRED_SERVICES = {
    gravityStart: `/${NS}/gravity_compensation/start`,
    gravityStop: `/${NS}/gravity_compensation/stop`,
    gravityStatus: `/${NS}/gravity_compensation/status`,
    gripperAssistStatus: `/${NS}/gripper/assist/status`,
    recordStart: `/${NS}/mujoco/record/start`,
    recordStop: `/${NS}/mujoco/record/stop`,
    recordReplay: `/${NS}/mujoco/record/replay`,
    recordClear: `/${NS}/mujoco/record/clear`
  };

  const els = {
    target: document.getElementById('ros-target'),
    url: document.getElementById('ros-url'),
    urlError: document.getElementById('ros-url-error'),
    connect: document.getElementById('ros-connect'),
    disconnect: document.getElementById('ros-disconnect'),
    safeDisconnect: document.getElementById('ros-safe-disconnect'),
    safeHomeCloseFirstRow: document.getElementById('ros-safe-home-close-first-row'),
    safeHomeCloseFirst: document.getElementById('ros-safe-home-close-first'),
    mirror: document.getElementById('ros-mirror'),
    mirrorLabel: document.getElementById('ros-mirror-label'),
    control: document.getElementById('ros-control-enable'),
    controlLabel: document.getElementById('ros-control-label'),
    status: document.getElementById('ros-status'),
    message: document.getElementById('ros-message'),
    feedbackError: document.getElementById('ros-feedback-error'),
    enable: document.getElementById('ros-enable'),
    disable: document.getElementById('ros-disable'),
    safeHome: document.getElementById('ros-safe-home'),
    gravityStatus: document.getElementById('ros-gravity-status'),
    gripperMode: document.getElementById('ros-gripper-mode'),
    gravityStart: document.getElementById('ros-gravity-start'),
    gravityStop: document.getElementById('ros-gravity-stop'),
    gravityQuery: document.getElementById('ros-gravity-status-query'),
   rosOpenGripper: document.getElementById('ros-open-gripper'),
   closeGripper: document.getElementById('ros-close-gripper'),
   clearLog: document.getElementById('ros-clear-log'),
   log: document.getElementById('ros-log'),
    visionStatus: document.getElementById('ros-vision-status'),
    visionOverlay: document.getElementById('ros-vision-overlay'),
    visionObserve: document.getElementById('ros-vision-observe'),
    visionMessage: document.getElementById('ros-vision-message'),
    visionTarget: document.getElementById('ros-vision-target'),
    visionColor: document.getElementById('ros-vision-color'),
    visionApproachZ: document.getElementById('ros-vision-approach-z'),
    visionGraspZ: document.getElementById('ros-vision-grasp-z'),
    visionFillPose: document.getElementById('ros-vision-fill-pose'),
    visionMoveAbove: document.getElementById('ros-vision-move-above'),
    visionPickDemo: document.getElementById('ros-vision-pick-demo'),
    visionPlaceDemo: document.getElementById('ros-vision-place-demo'),
    safetySection: document.getElementById('ros-safety-section'),
    vlim: document.getElementById('ros-vlim'),
    sliderDamping: document.getElementById('ros-slider-damping'),
    trajectoryDuration: document.getElementById('ros-trajectory-duration'),
    planStatus: document.getElementById('plan-status'),
    poseX: document.getElementById('ros-pose-x'),
    poseY: document.getElementById('ros-pose-y'),
    poseZ: document.getElementById('ros-pose-z'),
    poseDuration: document.getElementById('ros-pose-duration'),
   checkIk: document.getElementById('ros-check-ik'),
   stopPath: document.getElementById('stop-path'),
   teachHardwareRecord: document.getElementById('teach-hardware-record'),
   teachHomeGripperRow: document.getElementById('teach-home-gripper-row'),
   teachHomeGripperMode: document.getElementById('teach-home-gripper-mode')
  };

 if (!window.reBotRosClient || !els.connect) return;

  if (els.target) {
    function showActiveTarget() {
      for (const radio of els.target.querySelectorAll('input')) radio.checked = radio.value === TARGET_KEY;
    }
    showActiveTarget();
    els.target.addEventListener('change', event => {
      const next = event.target.value;
      if (!Object.hasOwn(ROS_TARGETS, next) || next === TARGET_KEY) return;
      if (client.connected || (client.socket && client.socket.readyState === WebSocket.CONNECTING)) {
        showActiveTarget();
        setMessage(t('msg.switchTargetFirst'));
        writeLog('连接期间禁止切换真机/仿真目标', 'warn');
        return;
      }
      try {
        localStorage.setItem(TARGET_STORAGE_KEY, next);
      } catch {
        showActiveTarget();
        setMessage(t('ros.targetStorage'));
        return;
      }
      // The client, topic names and subscriptions are bound to one target per page.
      // Keep an unsent edit in this tab only, separate from the saved endpoint.
      if (!cameraPage) {
        try { sessionStorage.setItem(SWITCH_URL_KEY, els.url.value); } catch {}
      }
      els.target.disabled = true;
      els.connect.disabled = true;
      if (cameraPage) window.history.replaceState(null, '', window.location.pathname);
      window.location.reload();
    });
  }
  function setTranslatedLabel(element, key) {
    if (!element) return;
    element.dataset.i18n = key;
    element.textContent = t(key);
  }
  if (els.safeHomeCloseFirstRow) els.safeHomeCloseFirstRow.hidden = TARGET_KEY !== 'hardware';
  if (els.safetySection) els.safetySection.hidden = TARGET_KEY !== 'hardware';
  if (els.teachHardwareRecord) els.teachHardwareRecord.hidden = TARGET_KEY !== 'hardware';
  if (els.teachHomeGripperRow) els.teachHomeGripperRow.hidden = TARGET_KEY !== 'hardware';
  setTranslatedLabel(els.mirrorLabel, TARGET_KEY === 'simulation' ? 'ros.mirrorSim' : 'ros.mirrorHardware');
  if (TARGET_KEY === 'simulation' && els.mirror) els.mirror.checked = true;
  setTranslatedLabel(els.controlLabel, TARGET_KEY === 'hardware' ? 'ros.controlEnable' : 'ros.waitDriver');

  if (els.url && (cameraPage || !els.url.value)) {
    const scheme = window.location.protocol === 'https:' ? 'wss' : 'ws';
    const sameHost = `${scheme}://${window.location.hostname || 'localhost'}:9090`;
    els.url.value = cameraPage ? sameHost : (loadSavedUrl() || sameHost);
    if (!cameraPage) {
      try {
        els.url.value = sessionStorage.getItem(SWITCH_URL_KEY) ?? els.url.value;
        sessionStorage.removeItem(SWITCH_URL_KEY);
      } catch {}
    }
    els.url.placeholder = sameHost;
  }
  const client = new window.reBotRosClient({ namespace: NS, url: els.url ? els.url.value : '' });
 window.reBotRos = client;

  const lastSent = new Map();
  const lastPublishedCommandValues = new Map();
  const dampedSliderCommands = new Map();
  const lastObservedSimCommand = new Map();
  const simTargetAngles = new Map();
  const mirrorHoldUntil = new Map();
  const hardwareSliderJoints = new Set();
  const sliderFeedbackTransitions = new Map();
  // Match a typical browser render cadence.  This caps each joint stream at
  // 60 Hz while the controller continues to run its 125 Hz MIT loop.
  const COMMAND_INTERVAL_MS = 1000 / 60;
 const SLIDER_INPUT_DEADBAND_RAD = Math.PI / 180;
 const FEEDBACK_RENDER_MIN_MS = 32;
 const FEEDBACK_RENDER_MAX_MS = 120;
 const JOINT_FEEDBACK_DEADBAND_RAD = 0.0025;
 const GRIPPER_FEEDBACK_DEADBAND_M = 0.00025;
 const HARDWARE_FEEDBACK_MIN_CUTOFF_HZ = 3.0;
 const HARDWARE_FEEDBACK_SPEED_BETA = 4.0;
 const HARDWARE_FEEDBACK_DERIVATIVE_CUTOFF_HZ = 1.0;
 const MIRROR_HOLD_MS = 1800;
 let latestJointPositions = null;
 let latestRosFingerState = null;
 let rosBackend = 'unknown';
 let latestArmEnabled = false;
  let wristStatusOK = false;
  let wristArmState = '';
  let wristArmHealthy = false;
  let wristStatusSequence = 0;
  let wristArmMoving = false;
  let wristJointTime = -Infinity;
  let assistantMotion = null;
  let hardwareJointSample = null;
  let assistantGripperOK = false;
  let assistantStatusOK = false;
 let armStatusSeen = false;
 let armStatusRequested = false;
 let rosTargetReady = false;
 let rosConnectionState = 'closed';
 let rosStatusMessage = '';
  let latestJointStateAt = 0;
  let completeJointStateAt = -Infinity;
  let latestMujocoStateAt = 0;
  let latestGripperPosition = null;
  let latestGripperVelocity = null;
  let latestMujocoGripperPosition = null;
  let latestMujocoGripperVelocity = null;
  let latestMujocoGripperAt = 0;
  let latestGripperAt = 0;
  let pendingGripperSliderWidth = null;
  let gripperSliderPublishFrame = 0;
  let listedTopics = new Set();
  let listedServices = new Set();
  let lowLevelPlayback = null;
  let playbackGeneration = 0;
  const pendingWebMotions = new Set();
  let lastTargetPoseSent = 0;
  let latestVisionPayload = null;
  let visionClockOffset = Infinity;
  let visionCapturedAt = -Infinity;
  let visionSequenceGeneration = 0;
  let latestMujocoObjects = [];
  let latestMujocoObjectsAt = 0;
  let latestMujocoSimulationMode = '';
  let selectedVisionTarget = null;
  let lastVisionTarget = null;
  let heldVisionTarget = null;
  let autoVisionTargetColor = '';
  let visionSequenceBusy = false;
  let activeVisionOperation = '';
  let queuedVisionOperation = null;
  let safeDisconnectBusy = false;
  let hardwareTeachActive = false;
  let hardwareTeachBusy = false;
  let hardwareTeachGravityStarted = false;
  let hardwareTeachModeConfirmed = false;
  let gravityCompensationActive = false;
  let gravityStatusSource = 'initial';
  let gravityStatusPollInFlight = false;
  let gripperAssistPollInFlight = false;
  let gripperAssistActive = false;
  let gripperHoldConfirmedAt = -Infinity;
  let sweepGripperAngle = NaN;
  let sweepMonitor = null;
  let activeTeachingReplay = null;
  let activePresetTransition = null;
  let simulationGoal = null;
  let activePosePlan = null;
  window.addEventListener('rebot-leader-starting', () => {
    stopWebPlayback();
  });
  // Multi-joint hardware motions use one shared requestAnimationFrame
  // renderer.  Keeping all links on the same feedback timeline prevents a
  // preset/replay from looking like seven independent, stepped animations.
  let hardwareBatchFeedbackActive = false;
  let hardwareBatchFinishTimer = 0;
  const hardwareFeedbackFilters = new Map();
  let feedbackRenderFrame = 0;
  let feedbackRenderCurrent = null;
  let feedbackRenderStart = null;
  let feedbackRenderTarget = null;
  let feedbackRenderStartedAt = 0;
  let feedbackRenderDuration = 1;
  let feedbackLastSampleAt = 0;
  let gripperFeedbackFrame = 0;
  let gripperFeedbackCurrent = null;
  let gripperFeedbackStart = null;
  let gripperFeedbackTarget = null;
  let gripperFeedbackStartedAt = 0;
  let gripperFeedbackDuration = 1;
  let gripperFeedbackLastSampleAt = 0;
  let sliderDampingFrame = 0;
  let sliderFeedbackFrame = 0;
  let gripperRepublishTimer = 0;

  const isHardware = TARGET_KEY === 'hardware';
  // Hardware teaching needs the full driver publication rate; throttling here
  // would silently discard encoder samples.
  client.subscribe(REQUIRED_TOPICS.jointStates, 'sensor_msgs/msg/JointState', handleJointStates, { throttleRate: 0 });
  if (TARGET_KEY === 'simulation') {
    client.subscribe(REQUIRED_TOPICS.mujocoJointStates, 'sensor_msgs/msg/JointState', handleMujocoJointStates, { throttleRate: 16, queueLength: 1 });
  }
  client.subscribe(REQUIRED_TOPICS.gripper, 'rebotarm_msgs/msg/JointMotorState', handleGripperState, { throttleRate: 80 });
  // Hardware status is event-driven. Never drop a brief change of ownership,
  // a disable, or the final transition from TRAJ_RUNNING back to IDLE.
  client.subscribe(REQUIRED_TOPICS.armStatus, 'rebotarm_msgs/msg/ArmStatus', handleArmStatus, { throttleRate: isHardware ? 0 : 200 });
  client.subscribe(REQUIRED_TOPICS.visionDetections, 'std_msgs/msg/String', handleVisionDetections, { throttleRate: 0, queueLength: 1 });
  client.subscribe(REQUIRED_TOPICS.simAnimation, 'std_msgs/msg/String', handleSimAnimationEvent, { throttleRate: 0 });
  client.subscribe(REQUIRED_TOPICS.objectStates, 'std_msgs/msg/String', handleMujocoObjectStates, { throttleRate: 0, queueLength: 1 });
  const cameraTitle = document.getElementById('ros-camera-title');
  const cameraDialog = document.getElementById('camera-dialog');
  const cameraWindow = document.getElementById('camera-window');
  const showCameraWindow = document.getElementById('camera-window-visible');
  const cameraWindowKey = 'rebotarm.rs.camera.windowVisible';
  try { showCameraWindow.checked = localStorage.getItem(cameraWindowKey) !== 'false'; } catch (_) {}
  if (openTabletop) showCameraWindow.checked = true;

  function syncCameraWindow() {
    cameraWindow.hidden = !showCameraWindow.checked || !client.connected || cameraDialog.open;
  }
  showCameraWindow.addEventListener('change', () => {
    syncCameraWindow();
    syncCameraPreview();
    try { localStorage.setItem(cameraWindowKey, String(showCameraWindow.checked)); } catch (_) {}
  });

  const cameraGrid = document.getElementById('camera-grid');
  const secondaryFeed = document.getElementById('camera-secondary');
  document.getElementById('ros-hardware-flag').hidden = !isHardware;
  if (isHardware && cameraTitle) {
    cameraTitle.dataset.i18n = 'camera.hardware';
    cameraTitle.textContent = t('camera.hardware');
  }

  // Move the live canvases into the dialog, keeping one subscription per feed.
  function expandCameras() {
    cameraDialog.append(cameraGrid);
    cameraDialog.showModal();
    syncCameraWindow();
    syncCameraPreview();
  }
  document.getElementById('camera-expand')?.addEventListener('click', expandCameras);
  document.getElementById('camera-popout')?.addEventListener('click', expandCameras);
  cameraDialog?.addEventListener('close', () => {
    syncCameraWindow();
    document.getElementById('camera-dock').append(cameraGrid);
    syncCameraPreview();
  });

  const rawType = 'sensor_msgs/msg/Image';
  const compressedType = 'sensor_msgs/msg/CompressedImage';
  const wristTopic = `/${NS}/mujoco/wrist_rgb/image_raw`;
  const showWrist = document.getElementById('ros-wrist-visible');
  const wristSourceRow = document.getElementById('wrist-source-row');
  const wristSource = document.getElementById('wrist-source');
  const wristKey = 'rebotarm.rs.camera.showWrist';
  const wristModels = { none: '', d405: 'D405', d435i: 'D435i', gemini2: 'Gemini 2', uvc32: 'UVC 32' };
  let wristModel = '';
  let wristCompressed = false;
  const devicePrefix = `/${NS}/cameras/usb_`;
  const previewTopics = new Set();
  const localViewer = ['localhost', '127.0.0.1', '[::1]'].includes(window.location.hostname);
  let cameraDevices = null;
  const isD435i = device => device?.internal === false && device.rgbd === true && /435i/i.test(device.name);
  let rosImages = new Map();
  const primaryPreview = createCameraPreview('ros-camera', REQUIRED_TOPICS.cameraImage);
  const previews = [primaryPreview];
  const wristVision = isHardware ? window.createWristVision?.({
    client, canMove: canStartWristPick, move: runWristPick, store: runWristStorage,
    canSweep: canStartWristSweep, sweep: runWristSweep,
    gravity: { state: wristGravityState, change: changeWristGravity },
    stop: stopWebPlayback, syncFeed: primaryPreview.sync, openTabletop
  }) : null;
  if (isHardware) {
    document.getElementById('ros-legacy-vision').hidden = true;
    window.reBotWristStorage = wristVision?.storage;
  }
  const refreshCameras = document.getElementById('camera-refresh');
  if (!isHardware) {
    document.getElementById('ros-wrist-row').hidden = false;
    try { showWrist.checked = localStorage.getItem(wristKey) !== 'false'; } catch (_) {}
    const wrist = createCameraPreview('ros-camera2', wristTopic, secondaryFeed);
    previews.push(wrist);
    showWrist.addEventListener('change', () => {
      wrist.sync();
      try { localStorage.setItem(wristKey, String(showWrist.checked)); } catch (_) {}
    });
    window.rebotI18n?.onLangChange(updateWristLabel);
    setTranslatedLabel(document.getElementById('ros-vision-title'), 'camera.yolo');
    setTranslatedLabel(document.getElementById('ros-vision-pose-label'), 'camera.measured');
    els.visionObserve.hidden = false;
    els.visionObserve.addEventListener('click', returnToObservationPose);
    document.getElementById('ros-vision-overlay-row').hidden = false;
    els.visionOverlay.addEventListener('change', primaryPreview.sync);
  }
  if (isHardware) {
    const secondary = createCameraPreview('ros-camera2', `/${NS}/camera2/image_raw/compressed`, secondaryFeed);
    previews.push(secondary);
    client.subscribe(`/${NS}/cameras`, 'std_msgs/msg/String', ({ data }) => {
      let devices;
      try { devices = JSON.parse(data); } catch (_) { return; }
      if (!Array.isArray(devices) || !devices.every(d =>
        typeof d?.name === 'string' && typeof d.device === 'string' &&
        typeof d.topic === 'string' && d.topic.startsWith(devicePrefix) &&
        d.topic.endsWith('/image_raw/compressed'))) return;
      if (JSON.stringify(devices) === JSON.stringify(cameraDevices)) return;
      cameraDevices = devices;
      refreshSources();
    });
    window.rebotI18n?.onLangChange(refreshSources);
    client.subscribe(`/${NS}/camera/device`, 'std_msgs/msg/String', primaryPreview.announce);
    client.subscribe(`/${NS}/camera2/device`, 'std_msgs/msg/String', secondary.announce);
    if (refreshCameras) {
      refreshCameras.hidden = false;
      refreshCameras.addEventListener('click', runDiagnostics);
    }
  }
  window.addEventListener('visibilitychange', syncCameraPreview);

  function updateWristLabel() {
    const name = document.getElementById('ros-camera2-name');
    delete name.dataset.i18n;
    if (wristModel === 'none') {
      name.textContent = name.title = t('wrist.none');
      return;
    }
    const model = wristModels[wristModel] || 'RGB';
    name.textContent = name.title = `${t('camera.wrist')} · ${model}`;
  }

  function discoverCameraTopics({ topics = [], types = [] }) {
    if (!isHardware) {
      // Older simulators expose raw RGB only. Use JPEG when advertised.
      wristCompressed = topics.some((topic, i) =>
        topic === wristTopic + '/compressed' && types[i] === compressedType);
      syncCameraPreview();
      return;
    }
    rosImages = new Map();
    previewTopics.clear();
    topics.forEach((topic, i) => {
      if (topic.startsWith('/rebot_arm_rs_sim/')) return;
      if (types[i] === compressedType && topic.startsWith(`/${NS}/`) && topic.endsWith('/image_preview/compressed')) {
        previewTopics.add(topic);
        return;
      }
      if (topic.startsWith(devicePrefix)) return; // Supplied by the live device list.
      if ([rawType, compressedType].includes(types[i])) rosImages.set(topic, types[i]);
    });
    refreshSources();
  }

  function refreshSources() {
    const cameras = new Set([...rosImages.keys()].map(topic => topic.replace(/\/compressed$/, '')));
    const multiple = cameras.size > 1 || cameraDevices?.length > 1;
    previews.forEach(preview => preview.setSources(rosImages, multiple));
    if (wristVision) {
      const device = primaryPreview.usbDevice();
      wristVision.source(device?.internal === false ? device.topic : '', device?.rgbd === true,
        typeof device?.depth_error === 'string' ? device.depth_error : '', isD435i(device));
    }
  }

  function syncCameraPreview() {
    previews.forEach(preview => preview.sync());
  }

  function stopCameraPreview() {
    cameraDevices = null;
    wristSourceRow.hidden = true;
    wristModel = '';
    showWrist.disabled = false;
    wristCompressed = false;
    rosImages.clear();
    previewTopics.clear();
    previews.forEach(preview => preview.reset());
  }

  // rosbridge uses one send queue per socket. Each feed owns its connection,
  // latency estimate and pending decode, independent of the control channel.
  function createCameraPreview(id, defaultTopic, optionalFeed) {
    const wrist = !isHardware && defaultTopic === wristTopic;
    const usbWrist = isHardware && !optionalFeed;
    let preferD435i = usbWrist && openTabletop;
    const field = key => document.getElementById(`${id}-${key}`);
    const canvas = field('canvas');
    const status = field('status');
    const name = field('name');
    const enabled = field('enabled');
    const topicLabel = field('topic');
    const selector = field('source');
    const selectors = usbWrist ? [selector, wristSource] : [selector];
    const quality = field('quality');
    const full = field('full');
    let streamTopic = '';
    if (full) {
      full.checked = localViewer;
      full.addEventListener('change', sync);
    }
    let topic = defaultTopic;
    let type = isHardware ? compressedType : rawType;
    let deviceName = '';
    const slot = optionalFeed ? 'camera2' : 'camera';
    const selectedDevice = () => cameraDevices?.find(d => d.topic === topic);
    function defaultDevice() {
      const assigned = cameraDevices?.find(d => d.slot === slot);
      // If the second USB device is pinned as the wrist, use the other
      // external input in the automatic second pane. Explicit choices win.
      if (optionalFeed && assigned && [assigned.topic, defaultTopic].includes(primaryPreview.selectedTopic())) {
        return cameraDevices.find(d => d.slot === 'camera' && d.internal === false);
      }
      return assigned;
    }
    const missingDevice = () => topic.startsWith(devicePrefix) && !selectedDevice();
    const needsChoice = () => cameraDevices && topic === defaultTopic && !defaultDevice();
    const fallback = usbWrist ? 'camera.wristFeed' : optionalFeed ? 'camera.second' : 'camera.first';
    if (topicLabel) topicLabel.textContent = topicLabel.title = topic;
    let stream = null;
    let decoding = null;
    let visible = !window.IntersectionObserver;
    const normalThrottleMs = wrist ? 70 : 120;
    let throttleMs = normalThrottleMs;
    let hasFrame = false;
    let decodedAt = 0;
    if (optionalFeed) optionalFeed.hidden = !wrist || !showWrist.checked || !wristModel || wristModel === 'none';
    if (enabled) {
      enabled.checked = true;
      enabled.addEventListener('change', sync);
    }
    if (canvas && window.IntersectionObserver) {
      const observer = new window.IntersectionObserver(entries => {
        visible = entries[entries.length - 1].isIntersecting;
        sync();
      });
      observer.observe(canvas);
    }

    function showFeed() {
      if (optionalFeed?.hidden) {
        optionalFeed.hidden = false;
        sync();
      }
    }

    function updateName() {
      if (!name) return;
      const ownDevice = topic === defaultTopic || topic + '/compressed' === defaultTopic;
      const label = selectedDevice()?.name || (ownDevice && (cameraDevices ? defaultDevice()?.name : deviceName));
      if (label) {
        delete name.dataset.i18n;
        const rgbd = selectedDevice()?.rgbd || (ownDevice && defaultDevice()?.rgbd);
        name.textContent = name.title = rgbd ? 'RGB-D · ' + label :
          usbWrist ? `${t('camera.wrist')} · ${label}` : label;
      } else {
        name.dataset.i18n = fallback;
        name.textContent = t(fallback);
        name.title = topic;
      }
    }

    function announce(msg) {
      if (deviceName !== msg.data) {
        deviceName = msg.data;
        updateName();
      }
      showFeed();
    }

    function setSources(sources, multiple) {
      if (multiple || sources.has(defaultTopic)) showFeed();
      if (!selector || (!cameraDevices && !sources.size)) return;
      // A tabletop link can outlive a USB port change. Choose a single
      // external D435i for this tab only, never overwrite the saved source.
      if (preferD435i && cameraDevices) {
        const matches = cameraDevices.filter(isD435i);
        if (matches.length === 1) {
          topic = matches[0].topic;
          type = compressedType;
          preferD435i = false;
        }
      }
      const choices = new Map([[defaultTopic, compressedType]]);
      const labels = new Map();
      if (cameraDevices) {
        const assigned = defaultDevice();
        labels.set(defaultTopic, assigned ? `${t('camera.default')} · ${assigned.name}` : t('camera.choose'));
        for (const device of cameraDevices) {
          choices.set(device.topic, compressedType);
          labels.set(device.topic, `${device.name}${device.rgbd ? ' · RGB-D' : ''} · ${device.device}`);
        }
        if (missingDevice()) labels.set(topic, t('camera.removed'));
      }
      for (const [path, format] of sources) choices.set(path, format);
      choices.set(topic, type);
      for (const picker of selectors) {
        const options = Array.from(choices, ([path, format]) => {
          const option = document.createElement('option');
          option.value = path;
          option.textContent = labels.get(path) || path;
          option.dataset.type = format;
          return option;
        });
        // Preserve the native selected-content button across camera discovery.
        if (picker.firstElementChild?.localName === 'button') options.unshift(picker.firstElementChild);
        picker.replaceChildren(...options);
        picker.value = picker.title = topic;
        picker.hidden = false;
      }
      if (usbWrist) wristSourceRow.hidden = false;
      topicLabel.hidden = true;
      updateName();
      sync();
    }

    // Pin a manually selected external USB device to this ROS host. Never
    // reopen a built-in camera or an arbitrary image topic on a later visit.
    const sourceKey = () => 'rebotarm.rs.wristUsb.' + new URL(client.url).origin;
    function restoreUsbWrist() {
      if (!usbWrist) return;
      let saved;
      try { saved = localStorage.getItem(sourceKey()); } catch (_) {}
      if (saved?.startsWith(devicePrefix) && saved.endsWith('/image_raw/compressed')) {
        topic = saved;
        type = compressedType;
      }
      updateName();
    }

    for (const picker of selectors) picker?.addEventListener('change', () => {
      preferD435i = false;
      stop();
      topic = picker.value;
      type = picker.selectedOptions[0].dataset.type;
      for (const other of selectors) other.value = other.title = topic;
      throttleMs = normalThrottleMs;
      if (usbWrist) {
        const external = selectedDevice()?.internal === false;
        try { localStorage.setItem(sourceKey(), external ? topic : ''); } catch (_) {}
        return refreshSources();
      }
      updateName();
      sync();
    });

    function setStatus(text, state) {
      if (!status) return;
      if (status.textContent !== text) status.textContent = text;
      for (const value of ['online', 'warn', 'error']) status.classList.toggle(value, state === value);
    }

    function clearFrame() {
      decoding = null;
      decodedAt = 0;
      if (usbWrist) wristVision?.drawFeed(null);
      if (hasFrame) canvas.getContext('2d').clearRect(0, 0, canvas.width, canvas.height);
      hasFrame = false;
    }

    function stop() {
      stream?.disconnect();
      stream = null;
      clearFrame();
    }

    function reset() {
      stop();
      throttleMs = normalThrottleMs;
      if (optionalFeed) optionalFeed.hidden = true;
      deviceName = '';
      topic = defaultTopic;
      type = isHardware ? compressedType : rawType;
      updateName();
      if (selector && topicLabel) {
        selector.hidden = true;
        topicLabel.hidden = false;
      }
    }

    function lastFrame() {
      if (usbWrist && wristVision) return decodedAt;
      return stream?.getLastMessageAt(streamTopic) || 0;
    }

    function update() {
      if (!client.connected) return setStatus(t('st.cameraOffline'), 'error');
      if (enabled && !enabled.checked) return setStatus(t('camera.paused'), 'warn');
      if (missingDevice()) return setStatus(t('camera.removed'), 'warn');
      if (needsChoice()) return setStatus(t(cameraDevices.length ? 'camera.choose' : 'st.cameraWaitUsb'), 'warn');
      const last = lastFrame();
      if ((isHardware || wrist || type === compressedType) && (!last || Date.now() - last > 3000)) {
        clearFrame();
        return setStatus(t(last ? 'st.cameraInterrupted' : isHardware ? 'st.cameraWaitUsb' : 'st.cameraWaitFrame'), 'warn');
      }
      if (!last) return setStatus(t(listedTopics.has(topic) ? 'st.cameraWaitFrame' : 'st.cameraWaitTopic'), 'warn');
      const age = (Date.now() - last) / 1000;
      if (age > 3) setStatus(`${age.toFixed(1)}s`, 'warn');
    }

    async function drawCompressed(msg) {
      if (decoding || !msg?.data) return;
      const image = new window.Image();
      decoding = image;
      try {
        const mime = /png/i.test(msg.format) ? 'image/png' : 'image/jpeg';
        image.src = 'data:' + mime + ';base64,' + msg.data;
        await image.decode();
        if (decoding !== image) return;
        if (canvas.width !== image.naturalWidth) canvas.width = image.naturalWidth;
        if (canvas.height !== image.naturalHeight) canvas.height = image.naturalHeight;
        canvas.getContext('2d').drawImage(image, 0, 0);
        hasFrame = true;
        decodedAt = Date.now();
        if (usbWrist) wristVision?.drawFeed(canvas);
        setStatus(`${canvas.width}x${canvas.height}`, 'online');
      } catch (_) {
        if (decoding !== image) return;
        clearFrame();
        setStatus(t('st.cameraDataError'), 'error');
      } finally {
        if (decoding === image) decoding = null;
      }
    }

    function sync() {
      if (wrist) {
        optionalFeed.hidden = !showWrist.checked || !wristModel || wristModel === 'none';
        topic = wristCompressed ? defaultTopic + '/compressed' : defaultTopic;
        type = wristCompressed ? compressedType : rawType;
        if (topicLabel) topicLabel.textContent = topicLabel.title = topic;
        updateWristLabel();
      } else if (!isHardware) {
        const annotated = els.visionOverlay.checked && !els.visionOverlay.disabled;
        topic = annotated ? `/${NS}/vision/color_blocks/image/compressed` : defaultTopic;
        type = annotated ? compressedType : rawType;
        if (topicLabel) topicLabel.textContent = topicLabel.title = topic;
        setTranslatedLabel(name, annotated ? 'camera.annotated' : 'camera.raw');
      }
      optionalFeed?.classList.toggle('unassigned', !!needsChoice());
      const device = topic === defaultTopic ? defaultDevice() : selectedDevice();
      const source = device && topic === defaultTopic && device.slot !== slot ? device.topic : topic;
      const preview = source.replace(/\/image_raw\/compressed$/, '/image_preview/compressed');
      const canPreview = isHardware && preview !== source && type === compressedType &&
        (previewTopics.has(preview) || device?.preview === true);
      if (quality) quality.hidden = !canPreview;
      const desired = canPreview && !full?.checked ? preview : source;
      if (streamTopic !== desired) {
        if (stream) stop();
        streamTopic = desired;
        throttleMs = normalThrottleMs;
      }
      const wristInUse = usbWrist && wristVision?.needsFeed();
      if (!client.connected || !canvas || (!visible && !wristInUse) || document.hidden || optionalFeed?.hidden ||
          (cameraWindow.hidden && !cameraDialog.open) ||
          missingDevice() || needsChoice() || (enabled && !enabled.checked)) {
        stop();
        throttleMs = normalThrottleMs;
        update();
        return;
      }
      if (stream) return;
      const connection = new window.reBotRosClient({ namespace: NS, url: client.url });
      stream = connection;
      let minOffset = Infinity;
      let stableSince = null;
      let lastArrival = null;
      stream.addEventListener('status', ({ detail }) => {
        if (connection === stream && detail.state === 'closed') {
          clearFrame();
          minOffset = Infinity;
          stableSince = lastArrival = null;
        }
      });

      function receiveFrame(msg) {
        if (stream !== connection) return;
        // Compare elapsed times, since ROS and browser clocks may differ.
        const stamp = msg?.header?.stamp;
        const now = performance.now();
        const capturedAt = stamp?.sec * 1000 + stamp?.nanosec / 1e6;
        // Generic image publishers may leave the ROS header stamp unset.
        if (Number.isFinite(capturedAt) && capturedAt > 0) {
          const offset = now - capturedAt;
          minOffset = Math.min(minOffset, offset);
          const lag = offset - minOffset;
          if (lag > 700) {
            // Inference latency varies while the arm occludes a part. This
            // small, single-frame JPEG stream can catch up without reconnecting.
            if (!isHardware && !wrist && type === compressedType) {
              if (now - (capturedAt + visionClockOffset) < VISION_FRAME_MAX_MS) drawCompressed(msg);
              return;
            }
            // Discard the TCP backlog only on this feed, never the control socket.
            throttleMs = Math.min(1000, Math.max(throttleMs * 2, Math.ceil(now - lastArrival)));
            stop();
            sync();
            return;
          }
          if (lag > 180 || (lastArrival !== null && now - lastArrival > throttleMs + 400)) {
            stableSince = null;
          } else {
            stableSince ??= now;
            if (throttleMs > normalThrottleMs && now - stableSince >= 3500) {
              // Increase gradually on the existing socket without blanking the canvas.
              throttleMs = Math.max(normalThrottleMs, Math.floor(throttleMs / 2));
              stableSince = now;
              stream.unsubscribe(streamTopic);
              subscribeFrames();
            }
          }
        }
        lastArrival = now;
        if (type === compressedType) drawCompressed(msg);
        else if (handleCameraImage(msg, canvas, setStatus)) hasFrame = true;
      }
      function subscribeFrames() {
        stream.subscribe(streamTopic, type, receiveFrame, { throttleRate: throttleMs, queueLength: 1 });
      }
      subscribeFrames();
      stream.connect();
      update();
    }

    return { announce, sync, reset, update, lastFrame, setSources, restoreUsbWrist, selectedTopic: () => topic,
      usbDevice: () => topic === defaultTopic ? defaultDevice() : selectedDevice() };
  }

  function updateConnectionControls(state) {
    const online = state === 'open' || client.connected;
    const busy = online || state === 'connecting';
    els.target.disabled = busy;
    els.url.readOnly = busy;
    els.connect.hidden = online;
    els.connect.disabled = busy;
    els.disconnect.hidden = !online;
    els.disconnect.disabled = !online;
  }

  client.addEventListener('status', (event) => {
    const detail = event.detail || {};
    if (detail.state === 'closed') {
      stopCameraPreview();
      resetRosTargetState();
      resetWebControlState();
    }
    syncCameraWindow();
    if (detail.state === 'open') {
      primaryPreview.restoreUsbWrist();
      syncCameraPreview();
    }
   setStatus(detail.state, detail.message);
    updateSimulationPresetFeedbackMode();
    updateConnectionControls(detail.state);
   if (detail.state !== 'connecting') {
      writeLog(detail.message || detail.state, detail.state === 'error' ? 'error' : detail.state === 'open' ? 'ok' : 'info');
    }
    updateDiagnostics();
   if (detail.state === 'closed' || detail.state === 'error') {
     stopWebPlayback();
     finishHardwareTeachLocal(detail.state === 'error' ? 'ROS 连接异常，真机示教已停止' : 'ROS 连接断开，真机示教已停止');
     resetFeedbackRenderer();
     updateGravityStatus(false, t('msg.rosNotConnected'), 'connection');
   }
  if (detail.state === 'open') {
    resetRosTargetState();
    setStatus('open', t('msg.rosBridgeConnected'));
    window.setTimeout(() => {
      runDiagnostics();
    }, 250);
   }
  });

  function addressError(key) {
    setTranslatedLabel(els.urlError, key);
    els.urlError.hidden = false;
    els.url.setAttribute('aria-invalid', 'true');
    els.url.focus();
  }
  function clearAddressError() {
    els.urlError.hidden = true;
    els.urlError.textContent = '';
    delete els.urlError.dataset.i18n;
    els.url.removeAttribute('aria-invalid');
  }
  els.url.addEventListener('input', clearAddressError);
  els.url.addEventListener('keydown', event => {
    if (event.key === 'Enter' && !event.isComposing && !els.url.readOnly) {
      event.preventDefault();
      els.connect.click();
    }
  });
  // The two actions share a location. Never treat the second click of a
  // double-click as a request to perform the opposite action.
  els.connect.addEventListener('click', event => {
    if (event.detail > 1) return;
    const nextUrl = els.url.value.trim();
    if (!canConnectWebSocketUrl(nextUrl)) return;
    clearAddressError();
    try {
      client.autoReconnect = true;
      client.connect(nextUrl);
      saveUrl(nextUrl);
    } catch {
      // The browser may reject a socket synchronously after "connecting".
      client.autoReconnect = false;
      updateConnectionControls('error');
      setStatus('error', t('msg.wsOpenFailed'));
      addressError('msg.wsOpenFailed');
    }
  });
  els.disconnect.addEventListener('click', event => {
    if (event.detail <= 1) return disconnectRos();
  });
 window.addEventListener('pagehide', () => {
   stopAssistant();
   stopCameraPreview();
   client.autoReconnect = false;
   if (client.socket) client.socket.close();
 });
 els.teachHardwareRecord?.addEventListener('click', toggleHardwareTeaching);
 window.addEventListener('rebot-hardware-teach-finish', () => {
   if (hardwareTeachActive) void toggleHardwareTeaching();
 });
 els.enable.addEventListener('click', () => guardedCall(() => client.enable(), t('msg.reqEnable')));
 els.disable.addEventListener('click', () => {
   void stopHardwareTeaching(true).finally(() => {
   stopWebPlayback();
   resetWebControlState();
   void guardedCall(() => client.disable(), t('msg.reqDisable'), true)
     .finally(resetWebControlState);
   });
 });
  els.safeHome.addEventListener('click', async () => {
    if (els.safeHome.disabled) return;
    els.safeHome.disabled = true;
    const closeFirst = TARGET_KEY === 'hardware' && els.safeHomeCloseFirst?.checked;
    const socket = client.socket;
    const canContinue = () => client.socket === socket && !safeDisconnectBusy &&
      !window.reBotControlMode?.is('motorbridge') && controlAllowed(false);
    try {
      await stopHardwareTeaching(true);
      stopWebPlayback();
      resetWebControlState();
      if (closeFirst) {
        if (!controlAllowed(true) || !canContinue()) return;
        const stopped = await guardedCall(
          () => client.stopGravityCompensation(), t('msg.reqGravityStop')
        );
        if (stopped?.success !== true || !canContinue()) return;
        const closed = await commandGripperAndWait(CLOSE_GRIPPER_M, t('msg.safeHomeClosingGripper'), {
          timeoutMs: 3000,
          tolerance: gripperMotorToWidth(CLOSE_GRIPPER_MOTOR_RAD + SAFE_HOME_GRIPPER_TOLERANCE_RAD) - CLOSE_GRIPPER_M,
          requireReached: true,
          vlim: SAFE_HOME_GRIPPER_VLIM_RAD_S,
          canContinue
        });
        if (!closed || !canContinue()) return;
      }
      await guardedCall(() => client.safeHome(), t('msg.reqSafeHome'));
    } catch (error) {
      setMessage(error.message);
    } finally {
      resetWebControlState();
      els.safeHome.disabled = false;
    }
  });
 els.gravityStart.addEventListener('click', () => {
   stopWebPlayback();
   guardedOptionalService(
     REQUIRED_SERVICES.gravityStart,
     () => client.startGravityCompensation(),
     t('msg.reqGravityStart')
   );
 });
 els.gravityStop.addEventListener('click', () => {
    cancelLowLevelPlayback();
    if (hardwareTeachActive) void stopHardwareTeaching(false);
    guardedOptionalService(
      REQUIRED_SERVICES.gravityStop,
      () => client.stopGravityCompensation(),
      t('msg.reqGravityStop'),
      true
    );
  });
  els.gravityQuery.addEventListener('click', queryGravityCompensation);
 els.rosOpenGripper.addEventListener('click', () => sendGripper(OPEN_GRIPPER_M, { requireControl: true }));
 els.closeGripper.addEventListener('click', () => sendGripper(CLOSE_GRIPPER_M, { requireControl: true }));
 els.clearLog.addEventListener('click', () => { els.log.innerHTML = ''; });
  els.checkIk.addEventListener('click', checkIk);
  document.getElementById('ros-help-top')?.addEventListener('click', () => document.getElementById('ros-help-dialog')?.showModal());
  document.getElementById('ros-help-close')?.addEventListener('click', () => document.getElementById('ros-help-dialog')?.close());
 if (els.visionColor) els.visionColor.addEventListener('change', () => {
    if (els.visionColor.value === 'auto') autoVisionTargetColor = '';
    updateSelectedVisionTarget();
  });
  if (!isHardware && els.visionFillPose) els.visionFillPose.addEventListener('click', fillPoseFromVisionTarget);
  if (!isHardware && els.visionMoveAbove) els.visionMoveAbove.addEventListener('click', moveAboveVisionTarget);
  if (!isHardware && els.visionPickDemo) els.visionPickDemo.addEventListener('click', requestVisionPick);
  if (!isHardware && els.visionPlaceDemo) els.visionPlaceDemo.addEventListener('click', requestVisionPlace);
  if (els.stopPath) {
    els.stopPath.addEventListener('click', () => {
      stopWebPlayback();
      if (
        window.reBotSim
        && typeof window.reBotSim.isTeachingReplayActive === 'function'
        && window.reBotSim.isTeachingReplayActive()
        && typeof window.reBotSim.stopTeachingReplay === 'function'
      ) {
        window.reBotSim.stopTeachingReplay();
      }
      writeLog('已请求停止轨迹回放', 'warn');
    });
  }

  els.control.addEventListener('change', () => {
    if (els.control.checked) {
      writeLog('控制锁已打开', 'info');
    } else {
      stopWebPlayback();
      if (hardwareTeachActive) void stopHardwareTeaching(true);
    }
    wristVision?.refreshGravity?.();
  });
  els.mirror.addEventListener('change', () => {
    resetFeedbackRenderer();
    if (TARGET_KEY === 'simulation' && els.mirror.checked) clearArmMirrorHolds();
    updateSimulationPresetFeedbackMode();
    updateSimulationGoal();
    if (
      els.mirror.checked &&
      TARGET_KEY === 'hardware' &&
      hardwareBatchFeedbackActive &&
      latestJointPositions
    ) {
      queueHardwareFeedbackFrame(latestJointPositions);
    }
  });

  waitForSimApi((sim) => {
    sim.setRosMotionActive?.(pendingWebMotions.size > 0 || visionSequenceBusy);
    if (typeof sim.setHardwareFeedbackDriven === 'function') {
      sim.setHardwareFeedbackDriven(TARGET_KEY === 'hardware');
    }
    // Capturing a start pose is read-only. Never use a filtered display,
    // a pending slider target, or joints assembled from different frames.
    sim.setTeachingFeedbackReader?.(() => {
      if (!isHardware && !client.connected && rosConnectionState === 'closed') return sim.getAngles();
      if (!client.connected || performance.now() - completeJointStateAt >= 500) return null;
      return isHardware ? hardwareJointSample : latestJointPositions;
    });
    updateSimulationPresetFeedbackMode();
    sim.onCommand((command) => forwardSimCommand(command));
    bindJointSliderFallback();
  });

  setStatus('closed', t('msg.rosNotConnected'));
  updateDiagnostics();
  window.setInterval(updateDiagnostics, 1000);
  window.setInterval(pollGravityCompensationStatus, 500);
  window.setInterval(pollGripperAssistStatus, 750);
  if (cameraPage) {
    window.reBotControlMode?.set('ros');
    els.control.checked = false;
    if (openTabletop) document.getElementById('tab-vision').click();
    client.connect();
    if (openCameras) expandCameras();
  }

  function updateSimulationPresetFeedbackMode() {
    const sim = window.reBotSim;
    if (sim && typeof sim.setSimulationPresetFeedbackDriven === 'function') {
      sim.setSimulationPresetFeedbackDriven(TARGET_KEY === 'simulation' && client.connected && els.mirror.checked);
    }
  }

  function handleJointStates(msg) {
    if (isHardware) hardwareJointSample = null;
    if (!window.reBotSim || !Array.isArray(msg.name) || !Array.isArray(msg.position)) {
      if (isHardware) window.llmUI?.revokeHardware?.();
      sweepMonitor?.();
      return;
    }
    const next = jointAnglesFromState(msg);
    if (isHardware) {
      // Never retain the previous good timestamp for incomplete or invalid feedback.
      const complete = JOINT_NAMES.every(name => Number.isFinite(msg.position[msg.name.indexOf(name)]));
      wristJointTime = complete ? performance.now() : -Infinity;
      if (complete && JOINT_NAMES.every(name => msg.name.indexOf(name) === msg.name.lastIndexOf(name))) {
        hardwareJointSample = Object.fromEntries(JOINT_NAMES.map(name => [name, msg.position[msg.name.indexOf(name)]]));
      }
      if (!hardwareJointSample) window.llmUI?.revokeHardware?.();
      sweepMonitor?.();
    }
    const useDriverState = TARGET_KEY !== 'simulation' || !mujocoStateIsFresh();
    if (useDriverState) {
      const finger = msg.name.findIndex((name) => String(name).toLowerCase().endsWith('gripper_joint1'));
      const position = finger >= 0 ? Number(msg.position[finger]) : NaN;
      if (Number.isFinite(position)) {
        latestRosFingerState = { position, stamp: performance.now() };
      }
    }

    if (hardwareTeachActive && typeof window.reBotSim.appendHardwareTeachingSample === 'function') {
      window.reBotSim.appendHardwareTeachingSample(
        next,
        msg.header && msg.header.stamp,
        latestGripperPosition
      );
    }

    if (useDriverState) {
      if (Object.keys(next).length) {
        latestJointPositions = { ...(latestJointPositions || {}), ...next };
        latestJointStateAt = performance.now();
      }
      completeJointStateAt = JOINT_NAMES.every(name => Number.isFinite(next[name]))
        ? latestJointStateAt : -Infinity;
      updateFeedbackError(next);
      const displayAngles = TARGET_KEY === 'hardware'
        ? filterHardwareJointAngles(next, performance.now())
        : next;
      mirrorJointAngles(displayAngles);
    }
    updateDiagnostics();
  }

  function lowPassAlpha(cutoffHz, dtSeconds) {
    const cutoff = Math.max(0.01, Number(cutoffHz) || 0.01);
    const dt = Math.max(0.001, Number(dtSeconds) || 0.001);
    return 1 - Math.exp(-2 * Math.PI * cutoff * dt);
  }

  function filterHardwareJointAngles(next, timestamp) {
    const filtered = {};
    Object.entries(next || {}).forEach(([name, rawValue]) => {
      const raw = Number(rawValue);
      if (!Number.isFinite(raw)) return;
      let state = hardwareFeedbackFilters.get(name);
      if (!state) {
        state = { raw, value: raw, derivative: 0, at: timestamp };
        hardwareFeedbackFilters.set(name, state);
        filtered[name] = raw;
        return;
      }

      const dt = Math.max(0.005, Math.min(0.2, (timestamp - state.at) / 1000));
      const rawDerivative = (raw - state.raw) / dt;
      const derivativeAlpha = lowPassAlpha(
        HARDWARE_FEEDBACK_DERIVATIVE_CUTOFF_HZ,
        dt
      );
      state.derivative += derivativeAlpha * (rawDerivative - state.derivative);
      const cutoff = HARDWARE_FEEDBACK_MIN_CUTOFF_HZ +
        HARDWARE_FEEDBACK_SPEED_BETA * Math.abs(state.derivative);
      const valueAlpha = lowPassAlpha(cutoff, dt);
      state.value += valueAlpha * (raw - state.value);
      state.raw = raw;
      state.at = timestamp;
      filtered[name] = state.value;
    });
    return filtered;
  }

  function handleMujocoJointStates(msg) {
    if (!window.reBotSim || !Array.isArray(msg.name) || !Array.isArray(msg.position)) return;
    const next = jointAnglesFromState(msg);
    latestMujocoStateAt = performance.now();
    completeJointStateAt = JOINT_NAMES.every(name => Number.isFinite(next[name]))
      ? latestMujocoStateAt : -Infinity;
    if (Object.keys(next).length) {
      latestJointPositions = { ...(latestJointPositions || {}), ...next };
      latestJointStateAt = latestMujocoStateAt;
      updateFeedbackError(next);
      mirrorJointAngles(next);
    }

    const gripperIndex = msg.name.findIndex((name) => String(name).toLowerCase().endsWith('gripper_joint1'));
    const fingerPosition = gripperIndex >= 0 ? msg.position[gripperIndex] : NaN;
    if (Number.isFinite(fingerPosition)) {
      const width = mujocoFingerToWidth(fingerPosition);
      const fingerVelocity = Array.isArray(msg.velocity)
        ? Number(msg.velocity[gripperIndex])
        : NaN;
      const widthVelocity = Number.isFinite(fingerVelocity)
        ? Math.abs(fingerVelocity) * OPEN_GRIPPER_M / GRIPPER_FINGER_TRAVEL_M
        : null;
      // Keep an independent physics-feedback channel.  The fake driver also
      // publishes gripper/state and must not overwrite the MuJoCo contact
      // samples used by the grasp completion state machine.
      latestMujocoGripperPosition = width;
      latestMujocoGripperVelocity = widthVelocity;
      latestMujocoGripperAt = latestMujocoStateAt;
      latestGripperPosition = width;
      latestGripperAt = latestMujocoStateAt;
      latestGripperVelocity = widthVelocity;
      if (els.mirror.checked) {
        const now = performance.now();
        const holdUntil = mirrorHoldUntil.get('gripper') || 0;
        const target = simTargetAngles.get('gripper');
        const reachedTarget = typeof target === 'number' && Math.abs(target - width) < 0.003;
        const targetExpired = typeof target === 'number' && holdUntil > 0 && now > holdUntil;
        if (reachedTarget || targetExpired) {
          simTargetAngles.delete('gripper');
          mirrorHoldUntil.delete('gripper');
        }
        // The command target is retained for status, but the solid fingers
        // must follow every physical sample while opening or closing.
        window.reBotSim.setGripperWidth(width, {
          source: 'ros', animate: false, forceFeedback: true, preserveGhost: Boolean(simulationGoal)
        });
        hideGhostWhenTargetsRetired();
      }
    } else latestGripperAt = -Infinity;
    updateDiagnostics();
  }

  function jointAnglesFromState(msg) {
    const next = {};
    msg.name.forEach((name, index) => {
      const simName = normalizeJointName(name);
      const value = msg.position[index];
      if (!simName || !Number.isFinite(value)) return;
      next[simName] = value;
    });
    return next;
  }

  function mirrorJointAngles(next) {
    if (!els.mirror.checked || !Object.keys(next).length) return;
    if (TARGET_KEY === 'hardware' && hardwareBatchFeedbackActive) {
      Object.entries(next).forEach(([name, value]) => {
        const target = simTargetAngles.get(name);
        if (typeof target === 'number' && Math.abs(target - value) < 0.025) {
          simTargetAngles.delete(name);
          mirrorHoldUntil.delete(name);
        }
      });
      queueHardwareFeedbackFrame(next);
      scheduleHardwareBatchFeedbackFinish();
      return;
    }
    const mirrored = {};
    const now = performance.now();
    Object.entries(next).forEach(([name, value]) => {
      const holdUntil = mirrorHoldUntil.get(name) || 0;
      const target = simTargetAngles.get(name);
      const reachedTarget = typeof target === 'number' && Math.abs(target - value) < 0.025;
      const targetExpired = typeof target === 'number' && holdUntil > 0 && now > holdUntil;
      const targetRetired = reachedTarget || targetExpired;
      if (targetRetired) {
        simTargetAngles.delete(name);
        mirrorHoldUntil.delete(name);
      }
      if (TARGET_KEY === 'hardware') {
        queueHardwareSliderFeedback(name, value);
        if (targetRetired) {
          if (hardwareSliderJoints.has(name)) hardwareSliderJoints.delete(name);
        }
        return;
      }
      if (targetRetired || typeof target !== 'number' || now > holdUntil) {
        mirrored[name] = value;
      }
    });
    if (Object.keys(mirrored).length) {
      window.reBotSim.setAngles(mirrored, { source: 'ros', preserveGhost: Boolean(simulationGoal) });
    }
    hideGhostWhenTargetsRetired();
  }

  function queueHardwareSliderFeedback(name, value) {
    if (!window.reBotSim || TARGET_KEY !== 'hardware' || !Number.isFinite(Number(value))) return;
    const now = performance.now();
    const numeric = Number(value);
    let state = sliderFeedbackTransitions.get(name);
    if (!state) {
      const current = typeof window.reBotSim.getAngles === 'function'
        ? Number(window.reBotSim.getAngles()[name])
        : numeric;
      if (
        !hardwareSliderJoints.has(name) &&
        Number.isFinite(current) &&
        Math.abs(numeric - current) <= JOINT_FEEDBACK_DEADBAND_RAD
      ) return;
      state = {
        current: Number.isFinite(current) ? current : numeric,
        start: Number.isFinite(current) ? current : numeric,
        target: numeric,
        startedAt: now,
        duration: FEEDBACK_RENDER_MIN_MS,
        lastSampleAt: now
      };
      sliderFeedbackTransitions.set(name, state);
    } else {
      const ratio = Math.max(0, Math.min(1, (now - state.startedAt) / Math.max(state.duration, 1)));
      state.current = state.start + (state.target - state.start) * ratio;
      if (
        !hardwareSliderJoints.has(name) &&
        Math.abs(numeric - state.target) <= JOINT_FEEDBACK_DEADBAND_RAD
      ) {
        return;
      }
      state.start = state.current;
      state.target = numeric;
      state.duration = Math.max(
        FEEDBACK_RENDER_MIN_MS,
        Math.min(FEEDBACK_RENDER_MAX_MS, now - state.lastSampleAt || 80)
      );
      state.startedAt = now;
      state.lastSampleAt = now;
    }
    if (!sliderFeedbackFrame) {
      sliderFeedbackFrame = window.requestAnimationFrame(renderHardwareSliderFeedback);
    }
  }

  function renderHardwareSliderFeedback(timestamp) {
    sliderFeedbackFrame = 0;
    if (!client.connected || !els.mirror.checked || TARGET_KEY !== 'hardware') {
      sliderFeedbackTransitions.clear();
      return;
    }
    const controlled = {};
    const observed = {};
    const preserveTarget = simTargetAngles.size > 0;
    let animating = false;
    sliderFeedbackTransitions.forEach((state, name) => {
      const ratio = Math.max(0, Math.min(1, (timestamp - state.startedAt) / Math.max(state.duration, 1)));
      state.current = state.start + (state.target - state.start) * ratio;
      if (hardwareSliderJoints.has(name)) controlled[name] = state.current;
      else observed[name] = state.current;
      if (ratio < 1) animating = true;
    });
    if (Object.keys(observed).length && window.reBotSim) {
      window.reBotSim.setAngles(observed, {
        source: 'ros',
        preserveControls: false,
        preserveGhost: preserveTarget
      });
    }
    if (Object.keys(controlled).length && window.reBotSim) {
      window.reBotSim.setAngles(controlled, {
        source: 'ros',
        preserveControls: true,
        preserveGhost: preserveTarget
      });
    }
    if (
      preserveTarget &&
      typeof window.reBotSim.setFeedbackTarget === 'function'
    ) {
      window.reBotSim.setFeedbackTarget(Object.fromEntries(simTargetAngles));
    }
    if (animating) {
      sliderFeedbackFrame = window.requestAnimationFrame(renderHardwareSliderFeedback);
    }
  }

  function cancelHardwareSliderFeedback(name) {
    if (name) {
      hardwareSliderJoints.delete(name);
      sliderFeedbackTransitions.delete(name);
    } else {
      hardwareSliderJoints.clear();
      sliderFeedbackTransitions.clear();
    }
    if (!sliderFeedbackTransitions.size && sliderFeedbackFrame) {
      window.cancelAnimationFrame(sliderFeedbackFrame);
      sliderFeedbackFrame = 0;
    }
  }

  function queueHardwareFeedbackFrame(next) {
    if (!window.reBotSim || TARGET_KEY !== 'hardware') return;
    const sample = {};
    Object.entries(next || {}).forEach(([name, value]) => {
      const numeric = Number(value);
      if (Number.isFinite(numeric)) sample[name] = numeric;
    });
    if (!Object.keys(sample).length) return;

    const now = performance.now();
    if (!feedbackRenderCurrent) {
      const current = typeof window.reBotSim.getAngles === 'function'
        ? window.reBotSim.getAngles()
        : {};
      feedbackRenderCurrent = { ...current, ...sample };
      feedbackRenderStart = { ...feedbackRenderCurrent };
      feedbackRenderTarget = { ...feedbackRenderCurrent };
      feedbackLastSampleAt = now;
      applyHardwareFeedbackFrame(feedbackRenderCurrent);
      feedbackRenderFrame = window.requestAnimationFrame(renderHardwareFeedbackFrame);
      return;
    }

    feedbackRenderStart = { ...feedbackRenderCurrent };
    feedbackRenderTarget = { ...feedbackRenderTarget, ...sample };
    feedbackRenderDuration = Math.max(
      FEEDBACK_RENDER_MIN_MS,
      Math.min(FEEDBACK_RENDER_MAX_MS, feedbackLastSampleAt ? now - feedbackLastSampleAt : 80)
    );
    feedbackRenderStartedAt = now;
    feedbackLastSampleAt = now;
    if (!feedbackRenderFrame) {
      feedbackRenderFrame = window.requestAnimationFrame(renderHardwareFeedbackFrame);
    }
  }

  function renderHardwareFeedbackFrame(timestamp) {
    feedbackRenderFrame = 0;
    if (
      !client.connected ||
      !els.mirror.checked ||
      TARGET_KEY !== 'hardware' ||
      !feedbackRenderStart ||
      !feedbackRenderTarget
    ) return;

    const ratio = Math.max(
      0,
      Math.min(1, (timestamp - feedbackRenderStartedAt) / Math.max(feedbackRenderDuration, 1))
    );
    const rendered = {};
    Object.entries(feedbackRenderTarget).forEach(([name, target]) => {
      const start = Number(feedbackRenderStart[name]);
      rendered[name] = Number.isFinite(start)
        ? start + (target - start) * ratio
        : target;
    });
    feedbackRenderCurrent = rendered;
    applyHardwareFeedbackFrame(rendered);
    // Keep rendering at display cadence even after reaching the latest
    // sample. Local slider/IK animations also run per frame; continuously
    // reapplying actual feedback guarantees the solid robot remains physical.
    feedbackRenderFrame = window.requestAnimationFrame(renderHardwareFeedbackFrame);
  }

  function applyHardwareFeedbackFrame(angles) {
    if (!window.reBotSim || typeof window.reBotSim.setAngles !== 'function') return;
    const preserveTarget = simTargetAngles.size > 0;
    window.reBotSim.setAngles(angles, {
      source: 'ros',
      forceFeedback: true,
      preserveGhost: preserveTarget,
      preserveControls: preserveTarget
    });
    if (preserveTarget && typeof window.reBotSim.setFeedbackTarget === 'function') {
      window.reBotSim.setFeedbackTarget(Object.fromEntries(simTargetAngles));
    }
  }

  function resetFeedbackRenderer() {
    cancelHardwareSliderFeedback();
    if (feedbackRenderFrame) window.cancelAnimationFrame(feedbackRenderFrame);
    feedbackRenderFrame = 0;
    feedbackRenderCurrent = null;
    feedbackRenderStart = null;
    feedbackRenderTarget = null;
    feedbackRenderStartedAt = 0;
    feedbackRenderDuration = 1;
    feedbackLastSampleAt = 0;
    if (gripperFeedbackFrame) window.cancelAnimationFrame(gripperFeedbackFrame);
    gripperFeedbackFrame = 0;
    gripperFeedbackCurrent = null;
    gripperFeedbackStart = null;
    gripperFeedbackTarget = null;
    gripperFeedbackStartedAt = 0;
    gripperFeedbackDuration = 1;
    gripperFeedbackLastSampleAt = 0;
  }

  function scheduleHardwareBatchFeedbackFinish() {
    // TCP replay has no display target. Keep all axes on the same feedback
    // clock until the action completes, even when the target map is empty.
    if (activeTeachingReplay || activePresetTransition || simTargetAngles.size > 0 ||
        !hardwareBatchFeedbackActive || hardwareBatchFinishTimer) return;
    hardwareBatchFinishTimer = window.setTimeout(() => {
      hardwareBatchFinishTimer = 0;
      if (activeTeachingReplay || activePresetTransition || simTargetAngles.size > 0) return;
      hardwareBatchFeedbackActive = false;
      resetFeedbackRenderer();
      if (window.reBotSim && typeof window.reBotSim.setGhostVisible === 'function') {
        window.reBotSim.setGhostVisible(false);
      }
    }, FEEDBACK_RENDER_MAX_MS + 20);
  }

  function queueHardwareGripperFeedback(width) {
    if (
      TARGET_KEY !== 'hardware' ||
      !window.reBotSim ||
      !Number.isFinite(Number(width))
    ) return;

    const target = Number(width);
    const now = performance.now();
    if (!Number.isFinite(gripperFeedbackCurrent)) {
      const current = typeof window.reBotSim.getAngles === 'function'
        ? Number(window.reBotSim.getAngles().gripper)
        : NaN;
      gripperFeedbackCurrent = Number.isFinite(current) ? current : target;
    }

    if (
      Number.isFinite(gripperFeedbackStart) &&
      Number.isFinite(gripperFeedbackTarget)
    ) {
      const ratio = Math.max(
        0,
        Math.min(1, (now - gripperFeedbackStartedAt) / Math.max(gripperFeedbackDuration, 1))
      );
      gripperFeedbackCurrent = gripperFeedbackStart +
        (gripperFeedbackTarget - gripperFeedbackStart) * ratio;
    }

    if (
      !simTargetAngles.has('gripper') &&
      Math.abs(target - gripperFeedbackCurrent) <= GRIPPER_FEEDBACK_DEADBAND_M
    ) {
      if (gripperFeedbackFrame) window.cancelAnimationFrame(gripperFeedbackFrame);
      gripperFeedbackFrame = 0;
      gripperFeedbackStart = gripperFeedbackCurrent;
      gripperFeedbackTarget = gripperFeedbackCurrent;
      applyHardwareGripperFeedback(gripperFeedbackCurrent);
      return;
    }

    gripperFeedbackStart = gripperFeedbackCurrent;
    gripperFeedbackTarget = target;
    gripperFeedbackDuration = Math.max(
      FEEDBACK_RENDER_MIN_MS,
      Math.min(
        FEEDBACK_RENDER_MAX_MS,
        gripperFeedbackLastSampleAt ? now - gripperFeedbackLastSampleAt : 80
      )
    );
    gripperFeedbackStartedAt = now;
    gripperFeedbackLastSampleAt = now;
    if (!gripperFeedbackFrame) {
      gripperFeedbackFrame = window.requestAnimationFrame(renderHardwareGripperFeedback);
    }
  }

  function renderHardwareGripperFeedback(timestamp) {
    gripperFeedbackFrame = 0;
    if (
      !client.connected ||
      !els.mirror.checked ||
      TARGET_KEY !== 'hardware' ||
      !Number.isFinite(gripperFeedbackStart) ||
      !Number.isFinite(gripperFeedbackTarget)
    ) return;

    const ratio = Math.max(
      0,
      Math.min(1, (timestamp - gripperFeedbackStartedAt) / Math.max(gripperFeedbackDuration, 1))
    );
    gripperFeedbackCurrent = gripperFeedbackStart +
      (gripperFeedbackTarget - gripperFeedbackStart) * ratio;
    applyHardwareGripperFeedback(gripperFeedbackCurrent);
    if (ratio < 1) {
      gripperFeedbackFrame = window.requestAnimationFrame(renderHardwareGripperFeedback);
    }
  }

  function applyHardwareGripperFeedback(width) {
    if (!window.reBotSim || typeof window.reBotSim.setGripperWidth !== 'function') return;
    const armTargets = Object.fromEntries(
      Array.from(simTargetAngles.entries()).filter(([name]) => name !== 'gripper')
    );
    const preserveTarget = Object.keys(armTargets).length > 0;
    window.reBotSim.setGripperWidth(width, {
      source: 'ros',
      animate: false,
      forceFeedback: true,
      preserveGhost: preserveTarget,
      preserveControls: simTargetAngles.has('gripper')
    });
    if (
      hardwareBatchFeedbackActive &&
      preserveTarget &&
      typeof window.reBotSim.setFeedbackTarget === 'function'
    ) {
      window.reBotSim.setFeedbackTarget(armTargets);
    }
  }

  function mujocoStateIsFresh() {
    return latestMujocoStateAt > 0 && performance.now() - latestMujocoStateAt < 600;
  }

  function mujocoFingerToWidth(position) {
    const ratio = Math.max(0, Math.min(1, Number(position) / GRIPPER_FINGER_TRAVEL_M));
    return ratio * OPEN_GRIPPER_M;
  }

  function handleGripperState(msg) {
    if (isHardware) assistantGripperOK = Number.isFinite(msg.position) && msg.position >= -.075 &&
      msg.position <= OPEN_GRIPPER_MOTOR_RAD + .075 && !msg.status_code;
    // The displayed width clamps to the end stops. Retain the raw encoder
    // for scan drift checks, including a positive acknowledgement of no fault.
    sweepGripperAngle = assistantGripperOK && msg.status_code === 0 ? msg.position : NaN;
    if (isHardware && !assistantGripperOK) window.llmUI?.revokeHardware?.();
    const useDriverState = TARGET_KEY !== 'simulation' || !mujocoStateIsFresh();
    if (useDriverState && !Number.isFinite(msg.position)) latestGripperAt = -Infinity;
    if (useDriverState && Number.isFinite(msg.position)) {
      latestGripperPosition = gripperMotorToWidth(msg.position);
      latestGripperAt = performance.now();
    }
    if (useDriverState && typeof msg.velocity === 'number') {
      latestGripperVelocity = Math.abs(msg.velocity) * OPEN_GRIPPER_M / OPEN_GRIPPER_MOTOR_RAD;
    }
    sweepMonitor?.();
    updateGripperModeDisplay();
    if (
      useDriverState
      && hardwareTeachActive
      && latestJointPositions
      && typeof msg.position === 'number'
      && window.reBotSim
      && typeof window.reBotSim.appendHardwareTeachingSample === 'function'
    ) {
      window.reBotSim.appendHardwareTeachingSample(
        latestJointPositions,
        msg.header && msg.header.stamp,
        gripperMotorToWidth(msg.position)
      );
    }
    if (useDriverState && els.mirror.checked && window.reBotSim && typeof msg.position === 'number') {
      const width = gripperMotorToWidth(msg.position);
      if (TARGET_KEY === 'hardware' && hardwareBatchFeedbackActive) {
        const target = simTargetAngles.get('gripper');
        const holdUntil = mirrorHoldUntil.get('gripper') || 0;
        const targetRetired = typeof target === 'number' && (
          Math.abs(target - width) < 0.003 ||
          (holdUntil > 0 && performance.now() > holdUntil)
        );
        if (targetRetired) {
          simTargetAngles.delete('gripper');
          mirrorHoldUntil.delete('gripper');
        }
        queueHardwareFeedbackFrame({ gripper: width });
        scheduleHardwareBatchFeedbackFinish();
      } else if (TARGET_KEY === 'hardware') {
        const target = simTargetAngles.get('gripper');
        const reachedTarget = typeof target === 'number' && Math.abs(target - width) < 0.003;
        const holdUntil = mirrorHoldUntil.get('gripper') || 0;
        const targetExpired = typeof target === 'number' && holdUntil > 0 && performance.now() > holdUntil;
        if (reachedTarget || targetExpired) {
          // Once the measured gripper reaches the command, stop drawing the
          // translucent target on top of the solid gripper.  Leaving both at
          // almost the same width makes normal encoder noise look like flicker.
          simTargetAngles.delete('gripper');
          mirrorHoldUntil.delete('gripper');
          if (reachedTarget) setMessage(t('msg.gripperArrived', { mm: Math.round(width * 1000) }));
          hideGhostWhenTargetsRetired();
        }
        // The solid gripper represents measured hardware state.  Interpolate
        // only this scalar between ROS samples so TCP/arm state is untouched.
        queueHardwareGripperFeedback(width);
      } else {
        const now = performance.now();
        const holdUntil = mirrorHoldUntil.get('gripper') || 0;
        const target = simTargetAngles.get('gripper');
        const reachedTarget = typeof target === 'number' && Math.abs(target - width) < 0.003;
        const targetExpired = typeof target === 'number' && holdUntil > 0 && now > holdUntil;
        if (reachedTarget || targetExpired) {
          simTargetAngles.delete('gripper');
          mirrorHoldUntil.delete('gripper');
        }
        window.reBotSim.setGripperWidth(width, {
          source: 'ros', animate: false, forceFeedback: true, preserveGhost: Boolean(simulationGoal)
        });
        hideGhostWhenTargetsRetired();
      }
    }
    if (typeof msg.position === 'number' && simTargetAngles.has('gripper')) {
      const width = gripperMotorToWidth(msg.position);
      const target = simTargetAngles.get('gripper');
      const err = Math.abs(target - width);
      if (err < 0.003) {
        setMessage(t('msg.gripperArrived', { mm: Math.round(width * 1000) }));
      } else {
        setMessage(t('msg.gripperMoving', { cmd: Math.round(target * 1000), mm: Math.round(width * 1000) }));
      }
    }
    updateDiagnostics();
  }

  // A preset or replay has one endpoint. Keep it separate from the streamed
  // joint references, which advance on every low-level trajectory sample.
  function beginSimulationGoal(motion, joints) {
    if (TARGET_KEY !== 'simulation') return;
    clearSimulationGoal();
    simTargetAngles.clear();
    mirrorHoldUntil.clear();
    if (motion.showTarget === false) return;
    simulationGoal = { motion, joints, visible: false };
    updateSimulationGoal();
  }

  function updateSimulationGoal() {
    const goal = simulationGoal;
    if (!goal) return;
    const visible = els.mirror.checked && Object.entries(goal.joints).some(([name, target]) => {
      const gripper = name === 'gripper';
      const measured = gripper ? latestGripperPosition : latestJointPositions?.[name];
      return Number.isFinite(measured) && Math.abs(target - measured) >= (gripper ? 0.003 : 0.025);
    });
    // Replays can start and end in the same pose, or cross the endpoint en route.
    if (!visible && !goal.motion) return clearSimulationGoal();
    if (visible === goal.visible) return;
    goal.visible = visible;
    if (visible) window.reBotSim?.setFeedbackTarget?.(goal.joints);
    else window.reBotSim?.setGhostVisible?.(false);
  }

  function finishSimulationGoal(motion, success) {
    if (simulationGoal?.motion !== motion) return;
    if (!success) return clearSimulationGoal();
    // The final command may precede its physical feedback.
    simulationGoal.motion = null;
    simulationGoal.timer = window.setTimeout(clearSimulationGoal, MIRROR_HOLD_MS);
    updateSimulationGoal();
  }

  function clearSimulationGoal() {
    if (!simulationGoal) return;
    if (simulationGoal.timer) window.clearTimeout(simulationGoal.timer);
    simulationGoal = null;
    window.reBotSim?.setGhostVisible?.(false);
  }

  function hideGhostWhenTargetsRetired() {
    if (simulationGoal) return updateSimulationGoal();
    if (
      simTargetAngles.size === 0 &&
      window.reBotSim &&
      typeof window.reBotSim.setGhostVisible === 'function'
    ) {
      window.reBotSim.setGhostVisible(false);
    }
  }

  function healthyJointCodes(codes) {
    // rosbridge JSON encodes uint8[] as base64. Accept a numeric array too
    // for transports that preserve the original ROS representation.
    if (typeof codes === 'string') {
      try { return atob(codes) === '\0'.repeat(JOINT_NAMES.length); }
      catch { return false; }
    }
    return Array.isArray(codes) && codes.length === JOINT_NAMES.length &&
      codes.every(code => code === 0);
  }

  function handleArmStatus(msg) {
    armStatusSeen = true;
    latestArmEnabled = Boolean(msg.enabled);
    const enabled = msg.enabled ? t('st.enabled') : t('st.disabled');
    const mode = msg.mode || 'unknown';
    updateRosBackend(mode);
    const machine = msg.state_machine || 'unknown';
    wristArmMoving = machine === 'TRAJ_RUNNING';
    wristStatusOK = ['LOWLEVEL_STREAMING', 'IDLE', 'TRAJ_RUNNING'].includes(machine) &&
      ['mit', 'pos_vel'].includes(mode) && !msg.error_codes?.length;
    if (isHardware) {
      wristStatusSequence++;
      wristArmState = machine;
      wristArmHealthy = msg.enabled === true && msg.control_loop_active === true &&
        ['mit', 'pos_vel'].includes(mode) && Array.isArray(msg.error_codes) &&
        !msg.error_codes.length && healthyJointCodes(msg.per_joint_status_code);
      assistantStatusOK = wristStatusOK && wristArmHealthy;
      if (!assistantStatusOK) window.llmUI?.revokeHardware?.();
      sweepMonitor?.();
    }
    const errors = Array.isArray(msg.error_codes) && msg.error_codes.length ? t('fb.errors', { codes: msg.error_codes.join(', ') }) : '';
    setMessage(`${enabled}，模式 ${mode}，状态 ${machine}${errors}`, false);
    updateGravityStatus(machine === 'GRAVITY_COMP', machine, 'arm');
    if (machine === 'GRAVITY_COMP') hardwareTeachModeConfirmed = true;
    if (hardwareTeachActive && hardwareTeachModeConfirmed && machine !== 'GRAVITY_COMP') {
      void stopHardwareTeaching(false);
    }
    updateRosTargetReady();
    updateDiagnostics();
  }

  async function toggleHardwareTeaching() {
    if (hardwareTeachBusy) return;
    if (hardwareTeachActive) {
      // An explicit teaching finish owns the post-teach home. Cleanup paths
      // such as Disable and Safe Home already perform their own final action.
      await stopHardwareTeaching(true, { returnHome: true });
      return;
    }
    await startHardwareTeaching();
  }

  async function startHardwareTeaching() {
    if (TARGET_KEY !== 'hardware') {
      setMessage('重力补偿示教仅支持 RS 真机目标');
      return;
    }
    if (!client.connected) {
      setStatus('closed', t('msg.rosNotConnected'));
      return;
    }
    if (
      window.reBotSim
      && typeof window.reBotSim.isTeachingReplayActive === 'function'
      && window.reBotSim.isTeachingReplayActive()
    ) {
      setMessage('回放中，请先停止或等待完成');
      return;
    }
    if (!controlAllowed(true)) return;
    if (!latestJointPositions || performance.now() - latestJointStateAt > 500) {
      setMessage('等待 /joint_states 反馈后再开始真机示教');
      return;
    }

    hardwareTeachBusy = true;
    hardwareTeachModeConfirmed = false;
    updateHardwareTeachUi('正在进入重力补偿');
    try {
      const result = await guardedCall(
        () => client.startGravityCompensation(),
        '正在启动重力补偿示教',
        false
      );
      if (!result || result.success === false || result.accepted === false) return;
      hardwareTeachActive = true;
      hardwareTeachGravityStarted = true;
      gripperAssistActive = true;
      updateGripperModeDisplay();
      if (!els.mirror.checked) els.mirror.checked = true;
      if (!window.reBotSim.beginHardwareTeaching()) {
        window.reBotSim.stopTeachingReplay();
        await stopHardwareTeaching(true, { returnHome: false });
        return;
      }
      writeLog('重力补偿示教已开始，直接记录 /joint_states 原始位置', 'ok');
    } finally {
      hardwareTeachBusy = false;
      updateHardwareTeachUi();
    }
  }

  async function stopHardwareTeaching(stopGravity, options) {
    if (!hardwareTeachActive) return;
    hardwareTeachActive = false;
    hardwareTeachModeConfirmed = false;
    if (window.reBotSim && typeof window.reBotSim.endHardwareTeaching === 'function') {
      window.reBotSim.endHardwareTeaching();
    }
    const shouldStopGravity = Boolean(stopGravity) && hardwareTeachGravityStarted && client.connected;
    const shouldReturnHome = Boolean(options && options.returnHome) && client.connected;
    const shouldCloseGripperAfterHome = shouldReturnHome
      && els.teachHomeGripperMode
      && els.teachHomeGripperMode.value === 'close';
    hardwareTeachGravityStarted = false;
    hardwareTeachBusy = shouldStopGravity || shouldReturnHome;
    updateHardwareTeachUi(shouldReturnHome ? t('sim.hardwareTeachHoming') : undefined);
    writeLog('重力补偿示教录制已停止', 'info');
    try {
      let gravityStopped = true;
      if (shouldStopGravity) {
        const result = await guardedCall(
          () => client.stopGravityCompensation(),
          '正在退出重力补偿',
          true,
          { keepConnectionStatus: true }
        );
        gravityStopped = Boolean(
          result && result.success !== false && result.accepted !== false
        );
      }
      if (shouldReturnHome && gravityStopped && client.connected) {
        cancelLowLevelPlayback();
        resetWebControlState();
        const homeResult = await guardedCall(
          () => client.safeHome(),
          t('msg.teachSafeHome'),
          true,
          { keepConnectionStatus: true }
        );
        resetWebControlState();
        if (
          shouldCloseGripperAfterHome
          && homeResult
          && homeResult.success !== false
          && client.connected
        ) {
          await commandGripperAndWait(
            CLOSE_GRIPPER_M,
            '机械臂已回零，正在闭合夹爪',
            { minWaitMs: 350, requireReached: false }
          );
        }
      }
    } finally {
      hardwareTeachBusy = false;
      updateHardwareTeachUi();
    }
  }

  function finishHardwareTeachLocal(message) {
    if (!hardwareTeachActive) return;
    hardwareTeachActive = false;
    hardwareTeachGravityStarted = false;
    hardwareTeachModeConfirmed = false;
    if (window.reBotSim && typeof window.reBotSim.endHardwareTeaching === 'function') {
      window.reBotSim.endHardwareTeaching();
    }
    updateHardwareTeachUi();
    writeLog(message || '重力补偿示教已停止', 'warn');
  }

  function updateHardwareTeachUi(busyText) {
    if (!els.teachHardwareRecord) return;
    els.teachHardwareRecord.disabled = hardwareTeachBusy;
    els.teachHardwareRecord.classList.toggle('active', hardwareTeachActive);
    els.teachHardwareRecord.textContent = hardwareTeachActive
      ? t('sim.stopHardwareRecord')
      : (busyText || t('teach.hardwareRecord'));
  }

 function forwardSimCommand(command) {
   if (assistantMotion) return;
   if (isHardware) window.llmUI?.cancelPreview?.('changed');
   if (command?.type === 'preset-path') {
     if (!isHardware && !client.connected && rosConnectionState === 'closed') return;
     const generation = playbackGeneration;
     const socket = client.socket;
     command.claim(step => {
       if (generation !== playbackGeneration || socket !== client.socket || !controlAllowed(true) ||
           hardwareTeachActive || hardwareTeachBusy || visionSequenceBusy || pendingWebMotions.size ||
           window.reBotControlMode?.is('motorbridge')) return false;
       const now = performance.now();
       if (now - completeJointStateAt >= 1000 || !latestGripperAt || now - latestGripperAt >= 1000) {
         setMessage(t('adv.pathFeedback'));
         writeLog(t('adv.pathFeedback'), 'warn');
         return false;
       }
       return forwardJointBatch({ ...step, source: 'preset', loop: true });
     });
     return;
   }
   if (isHardware && (visionSequenceBusy || wristVision?.active())) return;
   if (command?.type === 'execute-current-pose') {
     void executeCurrentPoseCommand(command);
     return;
   }
   if (lowLevelPlayback?.previewOnly) cancelLowLevelPlayback();
   if (!activePosePlan && els.planStatus && !els.planStatus.hidden) els.planStatus.hidden = true;
   if (hardwareTeachActive) {
     writeLog('重力补偿示教中，已忽略网页控制指令', 'warn');
     return;
   }
   if (command && command.type === 'teaching-replay') {
     forwardTeachingReplay(command);
     return;
   }
   if (command && command.type === 'tcp-drag-start') {
     beginTcpDragHandoff();
     return;
   }
   if (command && command.type === 'tcp-target') {
     forwardTcpTarget(command);
     return;
   }
   if (command && command.type === 'joint-batch') {
     forwardJointBatch(command);
     return;
   }
   if (!command || command.type !== 'joint') return;
   lastObservedSimCommand.set(command.name, {
     value: command.value,
     phase: command.phase || 'commit',
     at: performance.now()
   });
   // A mirrored TCP drag continuously displays the physical arm, including
   // deflection and sliding at contacts. Do not mask any of its six joints.
   const mirroredDrag = TARGET_KEY === 'simulation' && els.mirror.checked &&
     (command.source === 'drag' || command.source === 'drag-settle');
   if (!mirroredDrag) {
     simTargetAngles.set(command.name, command.value);
     mirrorHoldUntil.set(command.name, performance.now() + MIRROR_HOLD_MS);
   }

   if (els.mirror.checked && !els.control.checked && command.source === 'slider') {
     els.mirror.checked = false;
     updateSimulationPresetFeedbackMode();
     writeLog('已暂停 ROS 镜像，避免旧反馈把滑块拉回', 'warn');
   }

  if (!controlAllowed(false)) {
    return;
  }

   if (String(command.source || '').startsWith('slider')) {
     if (command.name === 'gripper') {
       forwardGripperSliderCommand(command);
       if (command.phase === 'commit') {
         writeLog(`gripper 直接目标 ${(command.value * 1000).toFixed(0)} mm`, 'info');
       }
       return;
     }
     if (TARGET_KEY === 'hardware' && command.name !== 'gripper') {
       hardwareSliderJoints.add(command.name);
     }
     queueDampedSliderCommand(command);
     if (command.phase === 'commit') {
       const value = command.name === 'gripper'
         ? `${(command.value * 1000).toFixed(0)} mm`
         : `${(command.value * 180 / Math.PI).toFixed(1)}°`;
       writeLog(`${command.name} 阻尼目标 ${value}`, 'info');
     }
     return;
   }
   cancelHardwareSliderFeedback(command.name);
   dampedSliderCommands.delete(command.name);

   // Use one timestamp for an entire IK step so a throttle boundary cannot
   // split it into two different poses while writing the six ROS topics.
   const now = mirroredDrag && Number.isFinite(command.stamp) ? command.stamp : performance.now();
   const last = lastSent.get(command.name) || 0;
   // The change event is the final slider value and must never be throttled.
   // Otherwise ROS can stop at the penultimate input event's position.
   if (command.phase !== 'commit' && now - last < COMMAND_INTERVAL_MS) return;
   lastSent.set(command.name, now);

   if (command.name === 'gripper') {
     publishGripperWidthCommand(command.value);
     lastPublishedCommandValues.set(command.name, command.value);
     writeLog(t('log.gripperCmdShort', { mm: (command.value * 1000).toFixed(0) }), 'info');
     return;
   }
   client.publishJointCommand(command.name, command.value, { vlim: getVlim() });
   lastPublishedCommandValues.set(command.name, command.value);
   if (command.phase === 'commit') {
     writeLog(`${command.name} 指令 ${(command.value * 180 / Math.PI).toFixed(1)} 度`, 'info');
   }
 }

  function showPlanStatus(key, reveal = false) {
    const status = els.planStatus;
    if (!status) return;
    status.hidden = false;
    setTranslatedLabel(status, key);
    // On phones the sticky connection footer covers the bottom of the panel.
    if (reveal) status.scrollIntoView?.({ block: 'center' });
  }

  async function executeCurrentPoseCommand(command) {
    if (activePosePlan || pendingWebMotions.size) return;
    if (hardwareTeachActive || hardwareTeachBusy || window.reBotLeaderActive || window.reBotControlMode?.is('motorbridge')) {
      return showPlanStatus('adv.planBusy', true);
    }
    // An offline preview belongs only to the simulation target. Never turn a
    // rejected hardware command into a local animation suggesting it ran.
    const previewOnly = TARGET_KEY === 'simulation' && !client.connected && rosConnectionState === 'closed';
    if (!previewOnly && !controlAllowed(true)) {
      const key = !client.connected ? 'msg.rosNotConnected' : !rosTargetReady ? 'msg.targetNotReady' : 'msg.controlLockClosed';
      return showPlanStatus(key, true);
    }
    const goal = JOINT_NAMES.map(name => command.joints?.[name]);
    const start = previewOnly ? goal : JOINT_NAMES.map(name => latestJointPositions?.[name]);
    if (!goal.every(Number.isFinite) || !start.every(Number.isFinite) ||
        (!previewOnly && performance.now() - latestJointStateAt >= 1000)) {
      return showPlanStatus('adv.planFeedback', true);
    }
    const duration = getTrajectoryDuration();
    const points = buildZeroToCurrentPosePoints(start, goal, duration);
    if (!points.length) return showPlanStatus('adv.atZero', true);

    cancelPendingWebMotionCommands();
    activePosePlan = command;
    let returning = !atZero(start);
    const showPhase = reveal => showPlanStatus(returning
      ? (previewOnly ? 'adv.previewZero' : 'adv.runZero')
      : (previewOnly ? 'adv.previewReturn' : 'adv.runReturn'), reveal);
    showPhase(true);
    if (previewOnly) document.getElementById('viewport')?.scrollIntoView?.({ block: 'center' });
    function onProgress(ms) {
      if (activePosePlan !== command || !returning || ms < duration * 1000 || atZero(goal)) return;
      returning = false;
      showPhase(false);
    }
    try {
      const result = previewOnly
        ? await trackWebMotion(replayTrajectoryLowLevel(points, onProgress, { previewOnly: true }))
        : await sendTrajectory(points, command.label || t('adv.plan'), { onProgress });
      if (activePosePlan !== command) return;
      if (previewOnly) showPlanStatus(result ? 'adv.previewDone' : 'adv.planStopped');
      else showPlanStatus(movementSucceeded(result) ? 'adv.planDone' : 'adv.planFailed');
    } catch (error) {
      if (activePosePlan !== command) return;
      showPlanStatus('adv.planFailed');
      writeLog(error.message, 'error');
    } finally {
      if (activePosePlan === command) activePosePlan = null;
    }
  }

  function atZero(angles) {
    return angles.every(value => Math.abs(value) < 1e-6);
  }

  function buildZeroToCurrentPosePoints(start, goal, segmentDuration) {
    const duration = clamp(Number(segmentDuration) || 2, 1, 30);
    if (atZero(start) && atZero(goal)) return [];
    if (atZero(start) || atZero(goal)) return buildSmoothJointMovePoints(start, goal, duration);
    const zero = JOINT_NAMES.map(() => 0);
    const toZero = buildSmoothJointMovePoints(start, zero, duration);
    const fromZero = buildSmoothJointMovePoints(zero, goal, duration)
      .slice(1)
      .map((point) => ({
        ...point,
        time_from_start: secondsToRosTime(
          duration + rosTimeToSeconds(point.time_from_start)
        )
      }));
    return [...toZero, ...fromZero];
  }

  function clearArmMirrorHolds() {
    JOINT_NAMES.forEach(name => {
      simTargetAngles.delete(name);
      mirrorHoldUntil.delete(name);
    });
  }

  function beginTcpDragHandoff() {
    if (TARGET_KEY === 'simulation' && els.mirror.checked) {
      cancelDampedSliderCommands();
      clearArmMirrorHolds();
      JOINT_NAMES.forEach(name => lastSent.delete(name));
      return;
    }
    if (TARGET_KEY !== 'hardware') return;
    // A preset and a teaching replay use the shared batch renderer, whose
    // forceFeedback frames intentionally bypass the normal "dragging" guard.
    // Stop that owner before TCP IK takes control, otherwise every display
    // frame can overwrite the solver's newly calculated joint angles.
    hardwareBatchFeedbackActive = false;
    if (hardwareBatchFinishTimer) window.clearTimeout(hardwareBatchFinishTimer);
    hardwareBatchFinishTimer = 0;
    resetFeedbackRenderer();
    cancelDampedSliderCommands();
    simTargetAngles.clear();
    mirrorHoldUntil.clear();
    // The command event is synchronous.  Apply the newest measured pose now,
    // before rebot-sim captures currentAngles and creates the new drag plane.
    // This matters when TCP mode stayed enabled across a preset motion.
    if (
      latestJointPositions &&
      window.reBotSim &&
      typeof window.reBotSim.setAngles === 'function'
    ) {
      window.reBotSim.setAngles(latestJointPositions, {
        source: 'ros',
        forceFeedback: true,
        preserveGhost: false,
        preserveControls: false
      });
    }
    // Do not let a low-pass state from before the preset pull the second drag
    // back toward the old pose when the next hardware sample arrives.
    hardwareFeedbackFilters.clear();
    if (window.reBotSim && typeof window.reBotSim.setGhostVisible === 'function') {
      window.reBotSim.setGhostVisible(false);
    }
  }

  function forwardGripperSliderCommand(command) {
    const width = clamp(Number(command && command.value), CLOSE_GRIPPER_M, OPEN_GRIPPER_M);
    if (!Number.isFinite(width)) return;
    pendingGripperSliderWidth = width;

    // Pointer events may arrive much faster than ROS/CAN can consume them.
    // Keep only the newest J7 width and publish at most once per display
    // frame.  There is no value deadband or millimetre quantisation, and the
    // final change event is always sent immediately.
    if ((command.phase || 'input') === 'commit') {
      flushGripperSliderCommand();
      return;
    }
    if (!gripperSliderPublishFrame) {
      gripperSliderPublishFrame = window.requestAnimationFrame(() => {
        gripperSliderPublishFrame = 0;
        flushGripperSliderCommand();
      });
    }
  }

  function flushGripperSliderCommand() {
    if (gripperSliderPublishFrame) {
      window.cancelAnimationFrame(gripperSliderPublishFrame);
      gripperSliderPublishFrame = 0;
    }
    const width = pendingGripperSliderWidth;
    pendingGripperSliderWidth = null;
    if (!Number.isFinite(width) || !client.connected || !controlAllowed(false)) return;
    const now = performance.now();
    publishGripperWidthCommand(width);
    lastSent.set('gripper', now);
    lastPublishedCommandValues.set('gripper', width);
  }

  function forwardTeachingReplay(command) {
    const waypoints = Array.isArray(command && command.waypoints)
      ? command.waypoints.filter((point) => point && point.joints)
      : [];
    const endpointOnly = command && command.mode === 'endpoint';
    if (waypoints.length < (endpointOnly ? 1 : 2)) return;
    if (endpointOnly && (hardwareTeachBusy || pendingWebMotions.size || window.reBotLeaderActive ||
        window.reBotControlMode?.is('motorbridge'))) {
      return command.complete?.(false, t('adv.planBusy'));
    }
    if (!controlAllowed(false)) {
      // Only a disconnected simulation can own a local endpoint preview.
      if (endpointOnly && (isHardware || client.connected)) {
        command.complete?.(false, t(!client.connected ? 'msg.rosNotConnected' :
          !rosTargetReady ? 'msg.targetNotReady' : 'msg.controlLockClosed'));
      }
      return;
    }
    if (hardwareBatchFinishTimer) window.clearTimeout(hardwareBatchFinishTimer);
    hardwareBatchFinishTimer = 0;
    hardwareBatchFeedbackActive = TARGET_KEY === 'hardware' && els.mirror.checked;
    if (endpointOnly || !hardwareBatchFeedbackActive || command.showTarget === false) resetFeedbackRenderer();
    if (typeof command.claim === 'function') {
      // The simulation already falls back to driver feedback when MuJoCo
      // samples are late. A single delayed sample must not change renderers.
      command.claim({ feedbackDriven: els.mirror.checked });
    }
    void runTeachingReplayOnRos(command, waypoints);
  }

  function showTeachingTarget(replay, joints) {
    if (!isHardware) return beginSimulationGoal(replay, joints);
    simTargetAngles.clear();
    mirrorHoldUntil.clear();
    if (replay.showTarget === false) return;
    for (const name of JOINT_NAMES) {
      if (Number.isFinite(joints[name])) simTargetAngles.set(name, joints[name]);
    }
    window.reBotSim?.setFeedbackTarget?.(joints);
  }

  async function playEndpointMoves(command, waypoints, replay, onProgress) {
    let start = JOINT_NAMES.map(name => command.startAngles[name]);
    // Each move has its own action result. A failed or cancelled approach
    // must not start the taught move. Progress stays on one replay clock.
    for (const [index, point] of waypoints.entries()) {
      const goal = JOINT_NAMES.map(name => point.joints[name]);
      const offset = index ? waypoints[index - 1].t : 0;
      const approaching = index < waypoints.length - 1;
      showTeachingTarget(replay, point.joints);
      const result = await sendTrajectory(
        buildSmoothJointMovePoints(start, goal, (point.t - offset) / 1000),
        t(approaching ? 'teach.toStart' : 'teach.toEndpoint'),
        {
          noRetry: true,
          onProgress(ms) { onProgress(Math.min(point.t, offset + ms), approaching); }
        }
      );
      if (!movementSucceeded(result) || replay.cancelled || command.isActive?.() === false || !controlAllowed(false)) return false;
      if (approaching) onProgress(point.t);
      start = goal;
    }
    return true;
  }

  async function runTeachingReplayOnRos(command, waypoints) {
    cancelLowLevelPlayback();
    cancelPendingWebMotionCommands();
    const endpointOnly = command && command.mode === 'endpoint';
    const lastTime = Number(waypoints[waypoints.length - 1].t) || 0;
    let success = false;
    let message = '示教回放失败，请查看 ROS 日志';
    if (activeTeachingReplay) activeTeachingReplay.cancelled = true;
    const replay = { cancelled: false, showTarget: command.showTarget };
    activeTeachingReplay = replay;
    const events = buildTeachingGripperEvents(waypoints, endpointOnly);
    let next = 0;
    function onProgress(ms, approaching = false) {
      if (replay.cancelled || command.isActive?.() === false) return;
      command.progress?.(ms, approaching);
      if (approaching || next >= events.length || events[next].t > ms) return;
      // One late feedback message must not replay every obsolete finger pose.
      while (next + 1 < events.length && events[next + 1].t <= ms) next += 1;
      publishTeachingReplayGripper(events[next++].position);
    }
    try {
      if (endpointOnly) {
        success = await playEndpointMoves(command, waypoints, replay, onProgress);
      } else {
        showTeachingTarget(replay, waypoints.at(-1).joints);
        const duration = Math.max(0.4, lastTime / 1000);
        const label = `机械臂示教回放（${waypoints.length} 点 / ${duration.toFixed(1)} 秒）`;
        const result = await sendTrajectory(buildTeachingTrajectoryPoints(waypoints), label, {
          profile: 'teaching-replay', onProgress
        });
        success = movementSucceeded(result) && !replay.cancelled;
      }
      if (success) onProgress(lastTime);
      if (success) message = t('sim.replayDone');
    } catch (error) {
      writeLog(`示教回放失败：${error && error.message ? error.message : error}`, 'error');
    } finally {
      replay.cancelled = true;
      if (activeTeachingReplay === replay) {
        activeTeachingReplay = null;
        hardwareBatchFeedbackActive = false;
        if (hardwareBatchFinishTimer) window.clearTimeout(hardwareBatchFinishTimer);
        hardwareBatchFinishTimer = 0;
        resetFeedbackRenderer();
        if (TARGET_KEY === 'simulation') finishSimulationGoal(replay, success);
        else window.reBotSim?.setGhostVisible?.(false);
      }
    }
    if (typeof command.complete === 'function') command.complete(success, message);
  }

  function buildTeachingGripperEvents(waypoints, endpointOnly) {
    const samples = waypoints
      .map((point) => ({
        t: Math.max(0, Number(point.t) || 0),
        position: Number(point.joints && point.joints.gripper)
      }))
      .filter((point) => Number.isFinite(point.position))
      .map((point) => ({
        ...point,
        position: clamp(point.position, CLOSE_GRIPPER_M, OPEN_GRIPPER_M)
      }));
    if (!samples.length) return [];
    if (endpointOnly) return [samples[samples.length - 1]];

    const events = [{ ...samples[0], t: 0 }];
    let last = events[0];
    samples.slice(1, -1).forEach((sample) => {
      if (Math.abs(sample.position - last.position) >= 0.0015 || sample.t - last.t >= 180) {
        events.push(sample);
        last = sample;
      }
    });
    const finalSample = samples[samples.length - 1];
    if (finalSample.t > last.t || Math.abs(finalSample.position - last.position) >= 0.0005) {
      events.push(finalSample);
    }
    return events;
  }

  function simulationRendersTrajectory() {
    // Teaching renders from feedback or the controller clock. An extra
    // waypoint write would cancel it, even during a brief gap in feedback.
    return TARGET_KEY === 'simulation' && (activeTeachingReplay || activePresetTransition?.loop ||
      (els.mirror.checked && (activePresetTransition || mujocoStateIsFresh())));
  }

  function publishTeachingReplayGripper(position) {
    publishGripperWidthCommand(position);
    if (simulationRendersTrajectory() || activeTeachingReplay?.showTarget === false || activePresetTransition?.loop) return;
    simTargetAngles.set('gripper', position);
    mirrorHoldUntil.set('gripper', performance.now() + 500);
    syncSimGripper(position);
  }

  function queueDampedSliderCommand(command) {
    const name = command.name;
    const desired = Number(command.value);
    if (!Number.isFinite(desired)) return;
    const now = performance.now();
    let state = dampedSliderCommands.get(name);
    if (
      command.phase !== 'commit' &&
      name !== 'gripper' &&
      state &&
      Math.abs(desired - state.desired) < SLIDER_INPUT_DEADBAND_RAD
    ) return;
    if (!state) {
      const feedback = name === 'gripper'
        ? latestGripperPosition
        : latestJointPositions && latestJointPositions[name];
      const lastPublished = lastPublishedCommandValues.get(name);
      const initial = Number.isFinite(lastPublished)
        ? lastPublished
        : Number.isFinite(feedback)
        ? feedback
        : desired;
      state = {
        current: initial,
        desired,
        lastTick: now,
        lastPublish: 0,
        committedAt: command.phase === 'commit' ? now : 0
      };
      dampedSliderCommands.set(name, state);
    } else {
      state.desired = desired;
      if (command.phase === 'commit') state.committedAt = now;
    }
    if (!sliderDampingFrame) {
      sliderDampingFrame = window.requestAnimationFrame(runSliderDampingFrame);
    }
  }

  function runSliderDampingFrame(timestamp) {
    sliderDampingFrame = 0;
    if (!client.connected || !controlAllowed(false)) {
      cancelDampedSliderCommands();
      return;
    }

    const dampingMs = getSliderDampingMs();
    dampedSliderCommands.forEach((state, name) => {
      const dtMs = Math.max(1, Math.min(50, timestamp - state.lastTick));
      state.lastTick = timestamp;
      const alpha = dampingMs <= 0 ? 1 : 1 - Math.exp(-dtMs / dampingMs);
      state.current += (state.desired - state.current) * alpha;
      const epsilon = name === 'gripper' ? 0.0002 : 0.0015;
      const commitDeadlineReached = state.committedAt > 0 &&
        timestamp - state.committedAt >= Math.max(120, dampingMs * 4);
      const settled = Math.abs(state.desired - state.current) <= epsilon || commitDeadlineReached;
      if (settled) state.current = state.desired;

      if (timestamp - state.lastPublish >= COMMAND_INTERVAL_MS || settled) {
        if (name === 'gripper') {
          publishGripperWidthCommand(state.current);
        } else {
          client.publishJointCommand(name, state.current, { vlim: getVlim() });
        }
        state.lastPublish = timestamp;
        lastSent.set(name, timestamp);
        lastPublishedCommandValues.set(name, state.current);
      }
      if (settled) dampedSliderCommands.delete(name);
    });

    if (dampedSliderCommands.size) {
      sliderDampingFrame = window.requestAnimationFrame(runSliderDampingFrame);
    }
  }

  function cancelDampedSliderCommands() {
    dampedSliderCommands.clear();
    if (sliderDampingFrame) {
      window.cancelAnimationFrame(sliderDampingFrame);
      sliderDampingFrame = 0;
    }
  }

  function cancelPendingWebMotionCommands() {
    cancelDampedSliderCommands();
    pendingGripperSliderWidth = null;
    if (gripperSliderPublishFrame) {
      window.cancelAnimationFrame(gripperSliderPublishFrame);
      gripperSliderPublishFrame = 0;
    }
    if (gripperRepublishTimer) {
      window.clearTimeout(gripperRepublishTimer);
      gripperRepublishTimer = 0;
    }
  }

  function resetWebControlState() {
    cancelPendingWebMotionCommands();
    resetFeedbackRenderer();
    simTargetAngles.clear();
    mirrorHoldUntil.clear();
    lastPublishedCommandValues.clear();
    lastObservedSimCommand.clear();
    lastSent.clear();
    hardwareBatchFeedbackActive = false;
    if (hardwareBatchFinishTimer) window.clearTimeout(hardwareBatchFinishTimer);
    hardwareBatchFinishTimer = 0;
    hardwareFeedbackFilters.clear();
    if (window.reBotSim && typeof window.reBotSim.setGhostVisible === 'function') {
      window.reBotSim.setGhostVisible(false);
    }
  }

  function bindJointSliderFallback() {
    const names = [...JOINT_NAMES, 'gripper'];
    const sliders = names.map((name) => document.getElementById(name));
    if (sliders.some((slider) => !slider)) {
      window.setTimeout(bindJointSliderFallback, 50);
      return;
    }

    names.forEach((name, index) => {
      const slider = sliders[index];
      if (slider.dataset.rosFallbackBound === '1') return;
      slider.dataset.rosFallbackBound = '1';

      const forward = (phase) => {
        const raw = Number(slider.value);
        if (!Number.isFinite(raw)) return;
        const value = name === 'gripper' ? raw / 1000 : raw * Math.PI / 180;
        const observed = lastObservedSimCommand.get(name);
        const alreadyForwarded = observed &&
          performance.now() - observed.at < 20 &&
          observed.phase === phase &&
          Math.abs(observed.value - value) < 1e-9;
        if (alreadyForwarded) return;

        forwardSimCommand({
          type: 'joint',
          name,
          value,
          source: 'slider-dom-fallback',
          phase,
          stamp: performance.now()
        });
      };

      slider.addEventListener('input', () => forward('input'));
      slider.addEventListener('change', () => forward('commit'));
    });

    writeLog('关节滑块 ROS 发布通道已就绪', 'ok');
  }

  function forwardTcpTarget(command) {
    if (!command || !command.target_ros || !controlAllowed(false)) return;
    cancelHardwareSliderFeedback();
    cancelDampedSliderCommands();
    const now = performance.now();
    if (now - lastTargetPoseSent < COMMAND_INTERVAL_MS) return;
    lastTargetPoseSent = now;
    client.publishTargetPose({
      position: command.target_ros,
      orientation: { x: 0, y: 0, z: 0, w: 1 }
    });
  }

  function forwardJointBatch(command) {
    if (command?.source === 'preset' && activePresetTransition) {
      const message = '姿态预设正在平滑切换，请等待当前动作完成';
      setMessage(message);
      writeLog(message, 'warn');
      return false;
    }
    cancelDampedSliderCommands();
    const joints = command && command.joints && typeof command.joints === 'object' ? command.joints : {};
    const names = [...JOINT_NAMES, 'gripper'].filter((name) => typeof joints[name] === 'number' && Number.isFinite(joints[name]));
    if (!names.length) return;

    const handoffToFeedback = Boolean(
      command.handoffToFeedback && (TARGET_KEY === 'hardware' || els.mirror.checked)
    );
    const simulationFeedbackPreset = TARGET_KEY === 'simulation' && els.mirror.checked &&
      client.connected && command.source === 'preset';
    if (!handoffToFeedback && !simulationFeedbackPreset) {
      const holdUntil = performance.now() + MIRROR_HOLD_MS;
      names.forEach((name) => {
        simTargetAngles.set(name, joints[name]);
        mirrorHoldUntil.set(name, holdUntil);
      });
    }

    if (!controlAllowed(false)) return false;
    if (command.source === 'preset' && isHardware) {
      window.reBotSim?.setFeedbackTarget?.(joints);
    }
    if (isHardware && els.mirror.checked && command.source === 'preset') {
      if (hardwareBatchFinishTimer) window.clearTimeout(hardwareBatchFinishTimer);
      hardwareBatchFinishTimer = 0;
      resetFeedbackRenderer();
      hardwareBatchFeedbackActive = true;
      if (latestJointPositions) queueHardwareFeedbackFrame(latestJointPositions);
    }

    if (command.source === 'preset') {
      return runSmoothPresetTransition(command, joints);
    }

    names.forEach((name) => {
      lastSent.set(name, 0);
      if (name === 'gripper') {
        publishGripperWidthCommand(joints[name]);
      } else {
        client.publishJointCommand(name, joints[name], { vlim: getVlim() });
      }
    });
    if (handoffToFeedback) {
      // Retire all per-joint holds together. A drag has a single endpoint.
      names.forEach((name) => {
        simTargetAngles.delete(name);
        mirrorHoldUntil.delete(name);
      });
      // Feedback received while the pointer was down describes older physical
      // positions.  Discard those transitions so they cannot replay once the
      // drag guard is removed; the next ROS sample starts a fresh transition.
      cancelHardwareSliderFeedback();
      if (window.reBotSim && typeof window.reBotSim.setGhostVisible === 'function') {
        window.reBotSim.setGhostVisible(false);
      }
    }
    writeLog(t('log.jointBatch', { label: command.label || command.source || t('log.batchDefault'), n: names.length }), 'ok');
  }

  async function runSmoothPresetTransition(command, joints) {
    const start = getCurrentRosPositions();
    const goal = JOINT_NAMES.map((name, index) => {
      const value = Number(joints[name]);
      return Number.isFinite(value) ? value : start[index];
    });
    const maxDelta = goal.reduce(
      (largest, value, index) => Math.max(largest, Math.abs(value - start[index])),
      0
    );
    const requestedDuration = clamp(Number(command.duration_ms) / 1000 || getTrajectoryDuration(), 1, 30);
    // Smoothstep peaks at 1.5 times its average speed. Keep a little margin
    // below the controller's 0.60 rad/s general action limit so it does not
    // need to retime a preset differently from the synchronized gripper.
    const duration = clamp(
      Math.max(requestedDuration, 1.5 * maxDelta / 0.55),
      1,
      30
    );
    const playback = { cancelled: false, loop: command.loop };
    activePresetTransition = playback;
    beginSimulationGoal(playback, joints);
    let success = false;
    const gripperGoal = Number(joints.gripper);
    const gripperStart = readGripperFeedbackPosition(gripperGoal);
    const points = buildSmoothJointMovePoints(start, goal, duration);
    const label = `${command.label || '姿态预设'}（平滑 ${duration.toFixed(1)} 秒）`;

    try {
      let lastMs = -Infinity;
      function onProgress(ms) {
        if (!Number.isFinite(gripperGoal) || playback.cancelled || ms <= lastMs) return;
        const ratio = clamp(ms / (duration * 1000), 0, 1);
        if (ratio < 1 && ms - lastMs < 50) return;
        lastMs = ms;
        const eased = ratio * ratio * (3 - 2 * ratio);
        publishTeachingReplayGripper(gripperStart + (gripperGoal - gripperStart) * eased);
      }
      const result = await sendTrajectory(points, label, { onProgress, noRetry: command.loop });
      if (movementSucceeded(result) && !playback.cancelled && controlAllowed(false)) {
        onProgress(duration * 1000);
        success = !command.loop || await waitForPresetFeedback(playback, joints);
        if (success) writeLog(`${command.label || '姿态预设'}平滑切换完成`, 'ok');
      }
    } catch (error) {
      const message = `${command.label || '姿态预设'}切换失败：${error && error.message ? error.message : error}`;
      setMessage(message);
      writeLog(message, 'error');
    } finally {
      playback.cancelled = true;
      finishSimulationGoal(playback, success);
      if (activePresetTransition === playback) {
        activePresetTransition = null;
        if (!success || command.loop) resetWebControlState();
        else scheduleHardwareBatchFeedbackFinish();
      }
    }
    return success;
  }

  async function waitForPresetFeedback(playback, joints) {
    // A low-level stream can finish before the robot arrives. Even a
    // successful arm action does not include the separately commanded J7.
    const started = performance.now();
    while (performance.now() - started < 2000) {
      await sleep(40);
      if (playback.cancelled || !controlAllowed(false)) return false;
      const now = performance.now();
      if (now - started >= 2000) break;
      if (completeJointStateAt > started && latestGripperAt > started &&
          now - completeJointStateAt < 350 && now - latestGripperAt < 350 &&
          JOINT_NAMES.every(name => Math.abs(latestJointPositions[name] - joints[name]) <= 0.025) &&
          Math.abs(latestGripperPosition - joints.gripper) <= 0.003) return true;
    }
    setMessage(t('adv.pathTimeout'));
    writeLog(t('adv.pathTimeout'), 'warn');
    return false;
  }

 async function checkIk() {
   if (!controlAllowed(true)) return;
   cancelDampedSliderCommands();
   const pose = readPose();
    const duration = getPoseDuration();
    client.publishTargetPose(pose);
    await sendVisionMoveGoal(
      pose,
      duration,
      t('msg.reqIkMove', { sec: duration.toFixed(1) })
    );
  }

  async function disconnectRos() {
    if (safeDisconnectBusy) return;
    stopWebPlayback();
    await stopHardwareTeaching(true);
    resetWebControlState();

    if (!els.safeDisconnect || !els.safeDisconnect.checked || !client.connected) {
      client.disconnect();
      return;
    }
    if (!rosTargetReady) {
      client.disconnect();
      return;
    }

    safeDisconnectBusy = true;
    els.disconnect.disabled = true;
    try {
      setMessage(t('msg.disconnectHome'));
      writeLog(t('log.disconnectHomeStart'), 'info');
      // The controller's disable service performs a fresh six-joint zero-pose
      // check, safe-homes only when needed, and aborts disable on home failure.
      const disableResult = await client.disable();
      if (!disableResult || disableResult.success === false) {
        throw new Error(disableResult && disableResult.message
          ? disableResult.message
          : t('msg.disableFail'));
      }
      writeLog(disableResult.message || t('log.disconnectDisableDone'), 'ok');
      setMessage(t('msg.disconnecting'));
      client.disconnect();
    } catch (error) {
      const message = t('msg.disconnectGuardFail', {
        err: error && error.message ? error.message : error
      });
      setMessage(message);
      writeLog(message, 'error');
    } finally {
      safeDisconnectBusy = false;
      if (client.connected) els.disconnect.disabled = false;
    }
  }

  async function queryGravityCompensation(options) {
    const result = await guardedOptionalService(
      REQUIRED_SERVICES.gravityStatus,
      () => client.gravityCompensationStatus(),
      t('msg.reqGravityQuery'),
      true,
      options
    );
    if (result) updateGravityStatus(Boolean(result.success), result.message || '', 'service');
  }

  async function pollGravityCompensationStatus() {
    if (
      !client.connected ||
      !gravityCompensationActive ||
      visionSequenceBusy ||
      gravityStatusPollInFlight
    ) return;

    gravityStatusPollInFlight = true;
    try {
      await queryGravityCompensation({ silent: true });
    } finally {
      gravityStatusPollInFlight = false;
    }
  }

  async function pollGripperAssistStatus() {
    if (
      !client.connected
      || gripperAssistPollInFlight
      || !listedServices.has(REQUIRED_SERVICES.gripperAssistStatus)
    ) return;
    gripperAssistPollInFlight = true;
    const socket = client.socket;
    try {
      const result = await client.gripperAssistStatus();
      if (!client.connected || client.socket !== socket) return;
      gripperAssistActive = Boolean(result && result.success);
      gripperHoldConfirmedAt = result?.success === false ? performance.now() : -Infinity;
      sweepMonitor?.();
      updateGripperModeDisplay();
    } catch (_error) {
      // Connection diagnostics report transport failures; retain the last
      // confirmed mode here so the safety label does not flicker.
      if (client.socket === socket) {
        gripperHoldConfirmedAt = -Infinity;
        sweepMonitor?.();
      }
    } finally {
      gripperAssistPollInFlight = false;
    }
  }

  function updateGripperModeDisplay() {
    if (!els.gripperMode) return;
    els.gripperMode.textContent = gripperAssistActive
      ? t('ros.gripperModeAssist')
      : t('ros.gripperModeHolding');
    els.gripperMode.style.color = gripperAssistActive ? 'var(--amber)' : 'var(--secondary)';
  }

  async function runDiagnostics() {
    updateDiagnostics();
    if (!client.connected) {
      writeLog('rosbridge 离线，请先连接', 'warn');
      return;
    }
    try {
      const socket = client.socket;
      const topics = await client.getRosTopics();
      if (!client.connected || socket !== client.socket) return;
      discoverCameraTopics(topics);
      const services = await client.getRosServices();
      if (!client.connected || socket !== client.socket) return;
      const topicList = topics.topics || [];
      const serviceList = services.services || [];
      listedTopics = new Set(topicList);
      listedServices = new Set(serviceList);
      updateRosTargetReady();
      writeLog(`rosapi: ${topicList.length} topics, ${serviceList.length} services`, 'ok');
      if (els.visionStatus && !topicList.includes(REQUIRED_TOPICS.visionDetections)) {
        els.visionStatus.textContent = t('st.waitNode');
      }
      if (!listedServices.has(REQUIRED_SERVICES.gravityStatus)) {
        updateGravityStatus(false, t('st.serviceUnavailable'));
      }
      if (TARGET_KEY === 'simulation' && !hasActionService(`/${NS}/follow_joint_trajectory`)) {
        writeLog('已检测到仿真驱动，轨迹按钮将使用低层回放', 'info');
      }
    } catch (error) {
      writeLog(t('log.rosapiFallback', { err: error.message || error }), 'warn');
    }
  }

  function buildTeachingTrajectoryPoints(waypoints) {
    // prepareTeachingReplay already includes the safety lead-in in point.t.
    // Start from live feedback and do not add that lead-in a second time.
    const points = [makeTrajectoryPointAtNs(getCurrentRosPositions(), 0n)];
    let previousNs = 0n;
    waypoints.forEach((point) => {
      const desiredNs = millisecondsToNs(point.t);
      const timeNs = desiredNs > previousNs ? desiredNs : previousNs + 1n;
      points.push(makeTrajectoryPointAtNs(
        JOINT_NAMES.map((name) => Number(point.joints[name]) || 0),
        timeNs
      ));
      previousNs = timeNs;
    });
    return points;
  }

  // Only advertise operations that stopWebPlayback can interrupt. A stopped
  // request may finish after a new trajectory has already started.
  async function trackWebMotion(task) {
    pendingWebMotions.add(task);
    window.reBotSim?.setRosMotionActive?.(true);
    try {
      return await task;
    } finally {
      if (pendingWebMotions.delete(task) && !pendingWebMotions.size && !visionSequenceBusy) {
        window.reBotSim?.setRosMotionActive?.(false);
      }
    }
  }

  async function sendTrajectory(points, optimisticMessage, { profile, onProgress, noRetry } = {}) {
    if (!points.length) return;
    if (shouldUseLowLevelTrajectory()) {
      setMessage(t('msg.simLowLevelSuffix', { label: optimisticMessage }));
      writeLog(t('log.lowLevelSuffix', { label: optimisticMessage }), 'info');
      return trackWebMotion(replayTrajectoryLowLevel(points, onProgress));
    }
    let firstFeedbackAt;
    let progress = -1;
    let hasClock = false;
    function onFeedback(feedback) {
      if (!onProgress || !controlAllowed(false)) return;
      const source = rosTimeToSeconds(feedback.desired?.time_from_start);
      const elapsed = rosTimeToSeconds(feedback.actual?.time_from_start);
      // Older controllers emit zero timestamps. Anchor their fallback clock
      // to the first feedback, so discovery and retries cannot move J7.
      firstFeedbackAt ??= performance.now();
      if (source > 0 || elapsed > 0) hasClock = true;
      const ms = hasClock ? source * 1000 : performance.now() - firstFeedbackAt;
      if (ms > progress) {
        progress = ms;
        onProgress(ms);
      }
    }
    return trackWebMotion(guardedCall(
      () => client.followJointTrajectory(JOINT_NAMES, points, { profile, onFeedback, noRetry }),
      optimisticMessage
    ));
  }

  async function replayTrajectoryLowLevel(points, onProgress, { previewOnly = false } = {}) {
    cancelLowLevelPlayback();
    const playback = { cancelled: false, previewOnly };
    lowLevelPlayback = playback;
    const started = performance.now();
    if (!previewOnly) writeLog(t('log.lowLevelStart', { n: points.length }), 'ok');
    const deadline = point => started + rosTimeToSeconds(point.time_from_start) * 1000;
    try {
      for (let i = 0; i < points.length; i += 1) {
        const waitMs = deadline(points[i]) - performance.now();
        if (waitMs > 0) {
          await new Promise(resolve => {
            const timer = window.setTimeout(resolve, waitMs);
            playback.wake = () => { window.clearTimeout(timer); resolve(); };
          });
          playback.wake = null;
        }
        const allowed = previewOnly
          ? !client.connected && !window.reBotControlMode?.is('motorbridge')
          : controlAllowed(false);
        if (playback.cancelled || !allowed) {
          playback.cancelled = true;
          break;
        }
        // A throttled tab can miss many points. Send only the newest due pose.
        const now = performance.now();
        while (i + 1 < points.length && deadline(points[i + 1]) <= now) i += 1;
        const point = points[i];
        if (!previewOnly) {
          JOINT_NAMES.forEach((name, index) => {
            const pos = Number(point.positions[index]);
            if (Number.isFinite(pos)) {
              simTargetAngles.set(name, pos);
              client.publishJointCommand(name, pos, { vlim: getVlim() });
            }
          });
        }
        syncSimArmFromTrajectoryPoint(point);
        onProgress?.(rosTimeToSeconds(point.time_from_start) * 1000);
      }
    } finally {
      if (lowLevelPlayback === playback) lowLevelPlayback = null;
    }
    if (!previewOnly) writeLog(playback.cancelled ? t('log.lowLevelCancelled') : t('log.lowLevelDone'), playback.cancelled ? 'warn' : 'ok');
    return !playback.cancelled;
  }

  function syncSimArmFromTrajectoryPoint(point) {
    if (!window.reBotSim || typeof window.reBotSim.setAngles !== 'function') return;
    if (simulationRendersTrajectory()) return;
    const angles = {};
    JOINT_NAMES.forEach((name, index) => {
      const pos = Number(point.positions[index]);
      if (Number.isFinite(pos)) angles[name] = pos;
    });
    if (Object.keys(angles).length) {
      // Rendering a waypoint must never send it back through the joint listener.
      window.reBotSim.setAngles(angles, { source: 'trajectory-playback', emit: false });
    }
  }

  function cancelLowLevelPlayback() {
    if (!lowLevelPlayback) return;
    lowLevelPlayback.cancelled = true;
    lowLevelPlayback.wake?.();
  }

  function stopWebPlayback() {
    stopAssistant();
    window.llmUI?.revokeHardware?.();
    if (wristVision) wristVision.cancel(false);
    playbackGeneration += 1;
    queuedVisionOperation = null;
    clearSimulationGoal();
    window.reBotSim?.stopPresetPath?.();
    if (activePosePlan) {
      activePosePlan = null;
      if (lowLevelPlayback?.previewOnly) showPlanStatus('adv.planStopped');
      else showPlanStatus(client.connected ? 'adv.planStopRequested' : 'msg.rosNotConnected');
    }
    pendingWebMotions.clear();
    window.reBotSim?.setRosMotionActive?.(false);
    resetWebControlState();
    cancelLowLevelPlayback();
    if (activeTeachingReplay) activeTeachingReplay.cancelled = true;
    if (activePresetTransition) activePresetTransition.cancelled = true;
    activePresetTransition = null;
    client.cancelTrajectories();
  }

  function shouldUseLowLevelTrajectory() {
    // rosapi/services may omit ROS 2 hidden action services.  The real RS
    // controller exposes FollowJointTrajectory even when rosapi omits it.
    if (TARGET_KEY === 'hardware') return false;
    return !hasActionService(`/${NS}/follow_joint_trajectory`);
  }

  function hasActionService(actionName) {
    return listedServices.has(`${actionName}/_action/send_goal`);
  }

  function makeTrajectoryPoint(positions, seconds) {
    return makeTrajectoryPointAtNs(positions, secondsToNs(seconds));
  }

  function makeTrajectoryPointAtNs(positions, timeNs) {
    return {
      positions,
      velocities: JOINT_NAMES.map(() => 0),
      accelerations: [],
      effort: [],
      time_from_start: nsToRosStamp(timeNs)
    };
  }

  function validRosStamp(stamp) {
    return rosStampToNs(stamp) !== null;
  }

  function rosStampToNs(stamp) {
    const sec = Number(stamp && stamp.sec);
    const nanosec = Number(stamp && stamp.nanosec);
    if (!Number.isInteger(sec) || !Number.isInteger(nanosec) || sec < 0 || nanosec < 0 || nanosec > 999999999) {
      return null;
    }
    return BigInt(sec) * 1000000000n + BigInt(nanosec);
  }

  function nsToRosStamp(ns) {
    const normalized = ns < 0n ? 0n : ns;
    return {
      sec: Number(normalized / 1000000000n),
      nanosec: Number(normalized % 1000000000n)
    };
  }

  function millisecondsToNs(milliseconds) {
    const value = Math.max(0, Number(milliseconds) || 0);
    return BigInt(Math.round(value * 1e6));
  }

  function getCurrentRosPositions() {
    const source = latestJointPositions || (window.reBotSim && window.reBotSim.getAngles ? window.reBotSim.getAngles() : {});
    return JOINT_NAMES.map((name) => Number(source[name] || 0));
  }

  function getTeachWaypoints() {
    if (!window.reBotSim || typeof window.reBotSim.getTeachingWaypoints !== 'function') return [];
    return window.reBotSim.getTeachingWaypoints().filter((point) => point && point.joints);
  }

  function readPose() {
    return {
      position: {
        x: Number(els.poseX.value) || 0,
        y: Number(els.poseY.value) || 0,
        z: Number(els.poseZ.value) || 0
      },
      orientation: { x: 0, y: 0, z: 0, w: 1 }
    };
  }

 function controlAllowed(interactive) {
   if (assistantMotion) return false;
   if (isHardware && (visionSequenceBusy || wristVision?.active())) return false;
   if (window.reBotLeaderActive) {
     if (interactive) setMessage('主臂正在占用控制，请先停止 Leader 遥操作');
     return false;
   }
   if (!client.connected) {
     if (interactive) setStatus('closed', t('msg.rosNotConnected'));
     return false;
   }
   if (!rosTargetReady) {
     if (interactive) setMessage(t('msg.targetNotReady'));
     return false;
   }
   // RS Fake Driver is auto-allowed in simulation mode.
   if (TARGET_KEY === 'simulation' && rosBackend === 'fake-rs') return true;
    if (!els.control.checked) {
      if (interactive) setMessage(t('msg.controlLockClosed'));
      return false;
    }
    return true;
  }

  function updateRosBackend(mode) {
    const text = String(mode || '').toLowerCase();
    let nextBackend = 'real-or-unknown';
    if (text.startsWith('fake_rs_')) {
      nextBackend = TARGET_KEY === 'simulation' ? 'fake-rs' : 'fake-other';
    } else if (text.startsWith('fake_') || TARGET_KEY === 'simulation') {
      nextBackend = 'fake-other';
    }
    if (nextBackend === rosBackend) return;

    rosBackend = nextBackend;
    if (nextBackend === 'fake-rs') {
      els.control.checked = true;
      els.control.disabled = true;
      setTranslatedLabel(els.controlLabel, 'ros.simAuto');
      writeLog('已识别 RS Fake Driver，滑块控制已自动解锁', 'ok');
      return;
    }

    // For hardware mode, respect the user's manual choice — never auto-uncheck.
    // Only disable control if the target/driver is mismatched (fake-other).
    els.control.disabled = nextBackend === 'fake-other';
    setTranslatedLabel(els.controlLabel, nextBackend === 'fake-other' ? 'ros.mismatch' : 'ros.controlEnable');
    if (nextBackend === 'fake-other') {
      writeLog('控制目标与 ROS 驱动不匹配，已阻止滑块命令', 'error');
    }
  }

  function updateRosTargetReady() {
    if (!client.connected) {
      if (rosTargetReady) {
        rosTargetReady = false;
        renderConnectionStatus();
      }
      return;
    }

    const now = Date.now();
    const topics = TARGET_KEY === 'simulation'
      ? [REQUIRED_TOPICS.jointStates, REQUIRED_TOPICS.mujocoJointStates]
      : [REQUIRED_TOPICS.jointStates];
    const jointFeedbackFresh = topics.some((topic) => now - client.getLastMessageAt(topic) < 1000);
    // A late rosbridge subscriber can miss the driver's startup ArmStatus.
    // This read-only service republishes it. Its response alone never grants readiness.
    if (isHardware && jointFeedbackFresh && !armStatusSeen && !armStatusRequested &&
        listedServices.has(REQUIRED_SERVICES.gravityStatus)) {
      armStatusRequested = true;
      const socket = client.socket;
      client.callService(REQUIRED_SERVICES.gravityStatus, 'std_srvs/srv/Trigger', {}, {
        retryOnTimeout: false
      }).catch(error => {
        if (client.connected && client.socket === socket && !armStatusSeen) writeLog(error.message, 'warn');
      });
    }
    const nextReady = armStatusSeen && jointFeedbackFresh;
    if (nextReady === rosTargetReady) return;

    rosTargetReady = nextReady;
    rosStatusMessage = t(nextReady ? 'msg.targetReady' : 'msg.targetNotReady');
    renderConnectionStatus();
  }

  function resetRosTargetState() {
    hardwareJointSample = null;
    assistantGripperOK = false;
    gripperHoldConfirmedAt = -Infinity;
    sweepGripperAngle = NaN;
    assistantStatusOK = false;
    latestJointPositions = null;
    latestJointStateAt = latestMujocoStateAt = 0;
    completeJointStateAt = -Infinity;
    latestGripperPosition = latestGripperVelocity = null;
    latestMujocoGripperPosition = latestMujocoGripperVelocity = null;
    latestGripperAt = latestMujocoGripperAt = 0;
    latestVisionPayload = selectedVisionTarget = lastVisionTarget = null;
    latestMujocoObjectsAt = 0;
    visionClockOffset = Infinity;
    visionCapturedAt = -Infinity;
    if (!isHardware) els.visionOverlay.disabled = true;
    if (els.visionMessage) els.visionMessage.hidden = true;
    updateSelectedVisionTarget();
    latestMujocoObjects = [];
    latestMujocoSimulationMode = '';
    if (!isHardware) {
      heldVisionTarget = null;
      window.reBotSim?.syncMujocoObjectStates?.([], null, [], false);
    }
    queuedVisionOperation = null;
    armStatusSeen = false;
    armStatusRequested = false;
    rosTargetReady = false;
    latestRosFingerState = null;
    rosBackend = 'unknown';
    if (!isHardware) setTranslatedLabel(els.controlLabel, 'ros.waitDriver');
    latestArmEnabled = false;
    wristStatusOK = false;
    wristArmState = '';
    wristArmHealthy = false;
    wristJointTime = -Infinity;
    listedTopics.clear();
    listedServices.clear();
  }

  function canConnectWebSocketUrl(url) {
    let endpoint;
    try { endpoint = new URL(url); } catch {}
    if (!endpoint || !['ws:', 'wss:', 'http:', 'https:'].includes(endpoint.protocol) || url.includes('#')) {
      addressError('msg.invalidWsUrl');
      return false;
    }
    if (window.location.protocol === 'https:' && ['ws:', 'http:'].includes(endpoint.protocol)) {
      addressError('msg.httpsWsBlocked');
      return false;
    }
    return true;
  }

  async function guardedOptionalService(serviceName, call, optimisticMessage, allowWithoutControl, options) {
    if (listedServices.size && !listedServices.has(serviceName)) {
      const message = t('msg.serviceNotFound', { name: serviceName });
      updateGravityStatus(false, t('st.serviceUnavailable'));
      setMessage(message);
      if (!(options && (options.auto || options.silent))) writeLog(message, 'warn');
      return null;
    }
    return guardedCall(call, optimisticMessage, allowWithoutControl, {
      keepConnectionStatus: true,
      silent: Boolean(options && options.silent)
    });
  }

 async function guardedCall(call, optimisticMessage, allowWithoutControl, options) {
   if (!client.connected) {
     setStatus('closed', t('msg.rosNotConnected'));
     return null;
   }
   if (!rosTargetReady) {
     setMessage(t('msg.targetNotReady'));
     return null;
   }
    if (!allowWithoutControl && !controlAllowed(false)) {
      setMessage(t('msg.controlLockClosed'));
      return null;
    }
    try {
      if (!(options && options.silent)) {
        setMessage(optimisticMessage);
        writeLog(optimisticMessage, 'info');
      }
      const result = await call();
      const message = formatServiceResult(result);
      if (!(options && options.silent)) {
        setMessage(message);
        const failed = result && (result.accepted === false || result.success === false);
        writeLog(message, failed ? 'error' : 'ok');
      }
      return result;
    } catch (error) {
      const message = error && error.message ? error.message : t('log.rosCallFail');
      if (options && options.silent) return null;
      if (options && options.keepConnectionStatus && client.connected) {
        setMessage(message);
      } else {
        setStatus('error', message);
      }
      writeLog(message, 'error');
      return null;
    }
  }

  function formatServiceResult(result) {
    if (!result) return t('log.rosCallDone');
    if (typeof result.accepted === 'boolean') return result.accepted ? t('msg.goalAccepted') : t('msg.goalRejected');
    if (typeof result.message === 'string' && result.message) return result.message;
    if (typeof result.reached_position === 'number') return t('msg.gripperReached', { mm: Math.round(result.reached_position * 1000) });
    if (Array.isArray(result.q_solution)) return t('log.ikResult', { result: result.success ? '成功' : '失败', q: result.q_solution.map((v) => Number(v).toFixed(3)).join(', ') });
    if (typeof result.success === 'boolean') return result.success ? t('log.rosCallSuccess') : t('log.rosCallFail');
    return t('log.rosCallDone');
  }

  function updateDiagnostics() {
    updateRosTargetReady();
    wristVision?.refreshGravity?.();
    if (latestVisionPayload && !visionIsFresh()) updateSelectedVisionTarget();
    previews.forEach(preview => preview.update());
  }

  function markTopicDiag(el, topic) {
    const last = topic === REQUIRED_TOPICS.cameraImage ? primaryPreview.lastFrame() : client.getLastMessageAt(topic);
    if (!client.connected) {
      markDiag(el, false, '--');
      return;
    }
    if (!last) {
      markDiag(el, null, listedTopics.has(topic) ? (topic === REQUIRED_TOPICS.armStatus ? t('st.diagFound') : t('st.diagFoundWait')) : '等待');
      return;
    }
    const age = (Date.now() - last) / 1000;
    const liveLimit = topic === REQUIRED_TOPICS.armStatus ? 90 : topic === REQUIRED_TOPICS.cameraImage ? 3.0 : 2.5;
    markDiag(el, age < liveLimit, `${age.toFixed(1)}s`);
  }

  function markDiag(el, ok, text) {
    if (!el) return;
    const box = el.closest('.diag-item');
    if (box) {
      box.classList.toggle('ok', ok === true);
      box.classList.toggle('warn', ok === null);
      box.classList.toggle('bad', ok === false);
    }
    el.textContent = text;
  }

  function normalizeJointName(name) {
    const text = String(name || '').toLowerCase();
    if (text.endsWith('finger_left') || text.endsWith('/finger_left')) return 'finger_left';
    if (text.endsWith('finger_right') || text.endsWith('/finger_right')) return 'finger_right';
    // These are gripper fingers, not arm joint1/joint2. Check them before the
    // generic arm-joint suffix matcher below.
    if (text.endsWith('gripper_joint1') || text.endsWith('gripper_joint2')) return null;
    const match = text.match(/joint[_-]?([1-6])$/) || text.match(/j([1-6])$/);
    return match ? `joint${match[1]}` : null;
  }

  function handleCameraImage(msg, canvas, setCameraStatus) {
    if (!canvas || !msg) return;
    const width = Number(msg.width) || 0;
    const height = Number(msg.height) || 0;
    if (width <= 0 || height <= 0) {
      setCameraStatus('错误', 'error');
      return;
    }

    const bytes = rosImageBytes(msg.data);
    if (!bytes) {
      setCameraStatus('数据异常', 'error');
      return;
    }

    const encoding = String(msg.encoding || 'rgb8').toLowerCase();
    const channels = encoding === 'mono8' ? 1 : (encoding === 'rgba8' || encoding === 'bgra8' ? 4 : 3);
    const supported = channels === 1 || encoding === 'rgb8' || encoding === 'bgr8' || encoding === 'rgba8' || encoding === 'bgra8';
    if (!supported) {
      setCameraStatus(encoding || t('st.encodingUnsupported'), 'warn');
      return;
    }

    if (canvas.width !== width) canvas.width = width;
    if (canvas.height !== height) canvas.height = height;
    const ctx = canvas.getContext('2d');
    const frame = ctx.createImageData(width, height);
    const dst = frame.data;
    const step = Number(msg.step) || width * channels;
    const bgr = encoding === 'bgr8' || encoding === 'bgra8';

    for (let y = 0; y < height; y += 1) {
      const row = y * step;
      for (let x = 0; x < width; x += 1) {
        const src = row + x * channels;
        const out = (y * width + x) * 4;
        dst[out] = bgr ? bytes[src + 2] : bytes[src];
        dst[out + 1] = channels === 1 ? bytes[src] : bytes[src + 1];
        dst[out + 2] = bgr || channels === 1 ? bytes[src] : bytes[src + 2];
        dst[out + 3] = channels === 4 ? bytes[src + 3] : 255;
      }
    }

    ctx.putImageData(frame, 0, 0);
    setCameraStatus(`${width}x${height}`, 'online');
    return true;
  }

  function rosImageBytes(data) {
    if (!data) return null;
    if (Array.isArray(data)) return data;
    if (data instanceof Uint8Array) return data;
    if (typeof data === 'string') {
      try {
        const binary = window.atob(data);
        const bytes = new Uint8Array(binary.length);
        for (let i = 0; i < binary.length; i += 1) bytes[i] = binary.charCodeAt(i);
        return bytes;
      } catch (error) {
        return null;
      }
    }
    if (data.buffer instanceof ArrayBuffer) return new Uint8Array(data.buffer);
    return null;
  }

  // Hardware chat uses raw, complete feedback even when the user has turned
  // mirroring off. Never plan relative moves from a rendered/interpolated pose.
  function assistantState() {
    const now = performance.now();
    const online = isHardware && client.namespace === NS && client.connected && rosTargetReady &&
      rosBackend === 'real-or-unknown';
    const fresh = online && hardwareJointSample && now - wristJointTime < 350 &&
      assistantGripperOK && latestGripperAt > 0 && now - latestGripperAt < 350;
    const feedback = fresh ? { ...hardwareJointSample, gripper: latestGripperPosition } : null;
    const busy = window.reBotLeaderActive || window.reBotControlMode?.is('motorbridge') ||
      hardwareTeachBusy || hardwareTeachActive || gravityCompensationActive || gripperAssistActive ||
      safeDisconnectBusy || els.safeHome.disabled || document.hidden;
    const occupied = !assistantMotion && (wristArmMoving || visionSequenceBusy || wristVision?.active() ||
      activePosePlan || activePresetTransition || activeTeachingReplay || pendingWebMotions.size ||
      dampedSliderCommands.size || gripperSliderPublishFrame || gripperRepublishTimer ||
      window.reBotSim?.assistantBusy?.());
    const blocked = !online ? 'offline' : !els.control.checked || els.control.disabled ? 'lock' :
      !latestArmEnabled ? 'disabled' : !assistantStatusOK ? 'fault' : !fresh ? 'stale' :
      busy || occupied ? 'busy' : '';
    return { blocked, feedback, vlim: getVlim() };
  }

  function stopAssistant() {
    if (!assistantMotion || assistantMotion.cancelled) return;
    assistantMotion.cancelled = true;
    client.cancelTrajectories(true);
  }

  async function executeAssistant(plan, authorized, progress) {
    const state = assistantState();
    if (state.blocked || assistantMotion || !authorized()) throw new Error(state.blocked || 'busy');
    if (window.reBotArmPlan.maxDelta(state.feedback, plan.start) > .008 ||
        Math.abs(state.feedback.gripper - plan.start.gripper) > .0015 ||
        (plan.arm && state.vlim < plan.speed)) throw new Error('changed');
    const names = plan.arm ? [...JOINT_NAMES] : [];
    if (plan.grip) names.push('gripper');
    const points = plan.path.map((q, i) => ({
      ...makeTrajectoryPoint(names.map(name => name === 'gripper' ? gripperWidthToMotor(q[name]) : q[name]), plan.times[i]),
      velocities: names.map(() => 0)
    }));
    const motion = { socket: client.socket, cancelled: false };
    assistantMotion = motion;
    const allowed = () => !motion.cancelled && motion === assistantMotion && client.socket === motion.socket &&
      authorized() && !assistantState().blocked && (!plan.arm || getVlim() >= plan.speed);
    const heartbeat = '/' + NS + '/assistant/heartbeat';
    function onFeedback(msg) {
      if (!allowed()) return stopAssistant();
      const data = msg.header?.frame_id;
      if (typeof data !== 'string' || !/^[0-9a-f]{24}$/.test(data)) return stopAssistant();
      client.publish(heartbeat, { data });
      progress(rosTimeToSeconds(msg.actual?.time_from_start) / plan.duration);
    }
    const watch = window.setInterval(() => { if (!allowed()) stopAssistant(); }, 60);
    try {
      client.advertise(heartbeat, 'std_msgs/msg/String');
      writeLog(t('armChat.run'), 'info');
      const result = await client.followJointTrajectory(names, points, { profile: 'assistant', onFeedback });
      if (!allowed()) throw new Error('stopped');
      if (!result?.completed || result.status !== 4 || result.error_code !== 0 || result.success === false) {
        throw new Error(result?.error_string || 'failed');
      }
      const after = performance.now();
      // Even a successful action needs independently received, post-result
      // encoder samples before reporting completion in the chat.
      while (performance.now() - after < 1500) {
        await sleep(40);
        if (!allowed()) throw new Error('stopped');
        const { feedback } = assistantState();
        if (wristJointTime > after && latestGripperAt > after &&
            (!plan.arm || window.reBotArmPlan.maxDelta(feedback, plan.goal) <= .012) &&
            (!plan.grip || Math.abs(feedback.gripper - plan.goal.gripper) <= .0015)) {
          writeLog(t('armChat.done'), 'ok');
          return feedback;
        }
      }
      throw new Error('unsettled');
    } catch (error) {
      writeLog(t('armChat.failed') + ' ' + error.message, 'warn');
      throw error;
    } finally {
      window.clearInterval(watch);
      assistantMotion = null;
    }
  }

  if (isHardware) window.reBotAssistantArm = {
    state: assistantState, stop: stopAssistant,
    showMeasured(feedback) {
      // A disabled mirror can leave the solid robot at a completely different
      // pose. Display the measured start alongside the ghost without changing
      // the user's mirror preference or emitting any slider commands.
      if (!els.mirror.checked) window.reBotSim?.setAngles(feedback, {
        source: 'ros', forceFeedback: true, preserveGhost: true
      });
    },
    execute: (plan, authorized, progress) => trackWebMotion(executeAssistant(plan, authorized, progress))
  };

  // Only these user-confirmed paths can send wrist motions. The camera node
  // has no motor interface, and the real MoveToPoseIK service sets a target.
  function wristSensorsReady() {
    const now = performance.now();
    return isHardware && client.connected && rosTargetReady && els.control.checked &&
      latestArmEnabled && rosBackend === 'real-or-unknown' &&
      !window.reBotLeaderActive && !window.reBotControlMode?.is('motorbridge') &&
      !hardwareTeachActive && !hardwareTeachBusy &&
      !safeDisconnectBusy && !els.safeHome.disabled && !document.hidden &&
      now - wristJointTime < 350 && latestGripperAt > 0 && now - latestGripperAt < 350 &&
      Number.isFinite(latestGripperPosition) &&
      Date.now() - primaryPreview.lastFrame() < 1000;
  }

  function wristFeedbackReady() {
    return wristStatusOK && !gravityCompensationActive && wristSensorsReady();
  }

  function wristMotionsIdle() {
    return !assistantMotion && !wristArmMoving && !visionSequenceBusy && !activePosePlan &&
      !pendingWebMotions.size && !activeTeachingReplay && !activePresetTransition;
  }

  function wristGravityState() {
    const active = wristArmState === 'GRAVITY_COMP' || gravityCompensationActive;
    const occupied = hardwareTeachActive || hardwareTeachBusy || window.reBotLeaderActive ||
      window.reBotControlMode?.is('motorbridge') || safeDisconnectBusy;
    const locked = !latestArmEnabled || !els.control.checked || els.control.disabled;
    // Gravity compensation also puts J7 in low-resistance follow mode.
    const ready = !locked && wristArmHealthy && assistantGripperOK && !lowLevelPlayback &&
      wristMotionsIdle() && wristSensorsReady();
    return {
      active, occupied, locked, enabled: latestArmEnabled,
      start: !active && ready && wristStatusOK,
      // Stopping remains available after a USB dropout or closing the control lock.
      stop: active && !occupied && client.connected && rosTargetReady && rosBackend === 'real-or-unknown',
      // Only active compensation gets the existing 500 ms status poll. IDLE is event-driven.
      capture: ready && wristArmState === 'GRAVITY_COMP' && gravityCompensationActive &&
        Date.now() - client.getLastMessageAt(REQUIRED_TOPICS.armStatus) < 2500
    };
  }

  // Calibration never enters trajectory teaching or its post-teaching home.
  async function changeWristGravity(start) {
    const state = wristGravityState();
    if (!(start ? state.start : state.stop)) return false;
    const socket = client.socket;
    const before = wristStatusSequence;
    if (start) cancelPendingWebMotionCommands();
    const options = { retryOnTimeout: false };
    const result = await guardedOptionalService(
      start ? REQUIRED_SERVICES.gravityStart : REQUIRED_SERVICES.gravityStop,
      () => start ? client.startGravityCompensation(options) : client.stopGravityCompensation(options),
      t(start ? 'msg.reqGravityStart' : 'msg.reqGravityStop'), !start
    );
    if (result?.success !== true || client.socket !== socket || !client.connected) return false;
    // ArmStatus and the service reply may arrive in either order.
    const deadline = performance.now() + 1800;
    while (client.connected && client.socket === socket && performance.now() < deadline) {
      if (wristStatusSequence > before && wristArmHealthy &&
          wristArmState === (start ? 'GRAVITY_COMP' : 'IDLE')) return true;
      await sleep(35);
    }
    return false;
  }

  function canStartWristPick() {
    return wristMotionsIdle() && wristFeedbackReady();
  }

  function sweepFeedbackReady() {
    // ArmStatus is event-driven. Joint angles, the gripper encoder and the
    // separate low-resistance mode poll must all be live throughout a sweep.
    return client.namespace === NS && !els.control.disabled && wristArmHealthy &&
      !!hardwareJointSample && Number.isFinite(sweepGripperAngle) && !gripperAssistActive &&
      performance.now() - gripperHoldConfirmedAt < 3000 && !lowLevelPlayback &&
      !dampedSliderCommands.size && !gripperSliderPublishFrame && !gripperRepublishTimer;
  }

  function canStartWristSweep() {
    return canStartWristPick() && sweepFeedbackReady() && wristArmState === 'IDLE' &&
      !window.reBotSim?.assistantBusy?.();
  }

  const wristDelta = (a, b) => Math.max(...a.map((v, i) => Math.abs(v - b[i])));

  function checkWristPath(path, maxStep = .12, limit = 60) {
    const limits = [[-2.8, 2.8], [0, 3.14], [0, 3.14], [-1.57, 1.57], [-1.57, 1.57], [-3.14, 3.14]];
    if (!Array.isArray(path) || path.length < 2 || path.length > limit ||
        path.some((q, j) => !Array.isArray(q) || q.length !== 6 ||
          q.some((v, i) => !Number.isFinite(v) || v < limits[i][0] || v > limits[i][1]) ||
          (j && wristDelta(q, path[j-1]) > maxStep))) throw new Error('unreachable');
  }

  function checkWristPlan(plan, destination) {
    const { start, down, width_m: width, open_m: gap, lift_index: index, transfer, place } = plan || {};
    checkWristPath(down);
    checkWristPath([start, down[0]], 1.8);
    if (down.length < 3 || !Number.isInteger(index) || index < 0 || index >= down.length - 1 ||
        !Number.isFinite(width) || width < .016 || width > .078 ||
        !Number.isFinite(gap) || Math.abs(gap - width - .018) > 1e-6) throw new Error('unreachable');
    if (destination) {
      checkWristPath(transfer, .12, 128);
      checkWristPath(place);
      if (index !== 0 || place.length < 3 || wristDelta(down[0], transfer[0]) > 1e-6 ||
          wristDelta(transfer.at(-1), place[0]) > 1e-6 ||
          !Number.isFinite(destination.width_mm) || Math.abs(width*1000 - destination.width_mm) > .01) {
        throw new Error('unreachable');
      }
    }
  }

  // Hold a single ownership lock from the first measurement to the last
  // verification. Never issue a recovery move or open on failure/cancel.
  async function withWristMotion(valid, progress, text, run, sweepSpeed = 0) {
    if (!canStartWristPick() || !valid()) throw new Error('locked');
    const generation = playbackGeneration;
    const allowed = () => valid() && generation === playbackGeneration && wristFeedbackReady();
    const at = (q, tolerance = .006) => wristDelta(getCurrentRosPositions(), q) <= tolerance;
    let carrying = false, width, gap;
    const gripOK = () => {
      const opening = readGripperFeedbackPosition(NaN);
      return opening > width - .0025 && opening < width + .0045;
    };
    function check() {
      if (!allowed()) throw new Error('stopped');
      if (carrying && !gripOK()) throw new Error('contact');
    }
    function phase(key) {
      check();
      progress(key);
      writeLog(text(key), 'info');
    }
    async function segment(path, key, clearanceMove = false) {
      phase(key);
      if (!at(path[0])) throw new Error('position');
      const speed = Math.min(getVlim(), sweepSpeed || (clearanceMove ? .25 : .18));
      // For each two-pose sweep leg let the controller insert the measured
      // start. Avoid a zero-time correction to the previewed start and
      // budget for the full .006 rad start tolerance in the cubic duration.
      const points = sweepSpeed ? [] : [makeTrajectoryPoint(path[0], 0)];
      let elapsed = sweepSpeed ? 1.6 * .006 / speed : 0;
      for (let i = 1; i < path.length; ++i) {
        elapsed += Math.max(clearanceMove ? 1 : .16, 1.6 * wristDelta(path[i], path[i-1]) / speed);
        points.push(makeTrajectoryPoint(path[i], elapsed));
      }
      const result = await trackWebMotion(client.followJointTrajectory(JOINT_NAMES, points, { noRetry: true }));
      check();
      if (!result?.completed || !movementSucceeded(result) || result.error_code !== 0) throw new Error('position');
      const goal = path.at(-1);
      const until = performance.now() + 1500;
      let since = 0;
      const before = wristJointTime;
      while (performance.now() < until) {
        await sleep(40);
        check();
        if (wristJointTime > before && at(goal)) {
          since ||= wristJointTime;
          if (wristJointTime - since > 150) return;
        } else since = 0;
      }
      throw new Error('position');
    }
    async function fingers(open, key = open ? 'opening' : 'closing') {
      phase(key);
      try {
        const done = await commandGripperAndWait(open ? gap : width - .004, text(key), {
          canContinue: allowed, requireReached: open, requireSettled: true,
          allowContactStop: !open, requireContactStop: !open, tolerance: .0015,
          contactTolerance: .0015, vlim: 1.25, timeoutMs: 6000, settleMs: 300
        });
        if (!done) throw new Error('stopped');
      } catch {
        check();
        throw new Error(open ? 'position' : 'contact');
      }
      check();
      if (open && !(Math.abs(readGripperFeedbackPosition(NaN) - gap) <= .002)) throw new Error('position');
      if (!open && !gripOK()) throw new Error('contact');
    }

    async function pick(plan, aboveOnly, recheck) {
      const { start, down, lift_index: index } = plan;
      width = plan.width_m;
      gap = plan.open_m;
      if (!at(start, .005)) throw new Error('moved');
      await fingers(true);
      phase('confirm');
      await recheck();
      check();
      if (!at(start, .005)) throw new Error('moved');
      await segment([start, down[0]], 'approaching', true);
      if (aboveOnly) return;
      if (!(Math.abs(readGripperFeedbackPosition(NaN) - gap) <= .0025)) throw new Error('position');
      await segment(down, 'descending');
      await fingers(false);
      carrying = true;
      await segment(down.slice(index).reverse(), 'lifting');
      check();
    }

    async function place(plan, verifyPose) {
      await segment(plan.transfer, 'transferring');
      await segment(plan.place, 'placing');
      phase('checking_drop');
      await verifyPose();
      check();
      if (!at(plan.place.at(-1), .005)) throw new Error('position');
      carrying = false;
      await fingers(true, 'releasing');
      await segment(plan.place.slice().reverse(), 'withdrawing');
      await segment(plan.transfer.slice().reverse(), 'returning');
      await segment([plan.down[0], plan.start], 'returning', true);
    }

    cancelPendingWebMotionCommands();
    setVisionBusy(true, sweepSpeed ? 'sweep' : 'pick');
    const monitor = () => {
      if (generation === playbackGeneration && (!allowed() || (carrying && !gripOK()))) stopWebPlayback();
    };
    // Also catch a brief fault or loss of ownership between watchdog ticks.
    if (sweepSpeed) sweepMonitor = monitor;
    const watchdog = window.setInterval(monitor, 60);
    try {
      return await run({ check, phase, at, segment, pick, place });
    } finally {
      window.clearInterval(watchdog);
      if (sweepSpeed) sweepMonitor = null;
      finishVisionSequence();
    }
  }

  async function runWristSweep(route, valid, progress, text, capture) {
    if (!canStartWristSweep() || !valid()) throw new Error('locked');
    if (!Array.isArray(route) || route.length !== 5) throw new Error('sweepRoute');
    // Snapshot all five verified poses before the first asynchronous step.
    const views = Array.from(route, q => Array.isArray(q) ? [...q] : null);
    const centre = views[0];
    for (let i = 1; i < views.length; ++i) {
      try { checkWristPath([centre, views[i]], .30, 2); }
      catch { throw new Error('sweepRoute'); }
      if (views.slice(0, i).some(q => wristDelta(q, views[i]) <= .012)) throw new Error('sweepRoute');
    }

    const socket = client.socket;
    const opening = sweepGripperAngle;
    const gripTolerance = .0015 * OPEN_GRIPPER_MOTOR_RAD / OPEN_GRIPPER_M;
    const speed = Math.min(.12, getVlim());
    const atPose = q => wristDelta(JOINT_NAMES.map(name => hardwareJointSample?.[name]), q) <= .006;
    if (!atPose(centre)) throw new Error('moved');
    let held = centre, index = 0;
    const allowed = () => valid() && client.socket === socket && sweepFeedbackReady() &&
      getVlim() >= speed && Math.abs(sweepGripperAngle - opening) <= gripTolerance &&
      (held ? wristArmState === 'IDLE' && atPose(held) :
        wristArmState === 'IDLE' || wristArmState === 'TRAJ_RUNNING');

    return withWristMotion(allowed, key => progress(key, index), text, async motion => {
      async function travel(to, key) {
        motion.check();
        const from = held;
        held = null;
        await motion.segment([from, to], key, true);
        held = to;
        motion.check();
      }
      async function settle() {
        const start = performance.now();
        await sleep(600);
        motion.check();
        if (wristJointTime <= start || latestGripperAt <= start) throw new Error('position');
      }
      for (; index < views.length; ++index) {
        if (index) await travel(views[index], 'sweepTravel');
        motion.phase('sweepSettle');
        await settle();
        await capture(index);
        motion.check();
        // A failed capture or cancellation must never trigger a return move.
        if (index) {
          await travel(centre, 'sweepReturn');
          await settle();
        }
      }
    }, speed);
  }

  async function runWristPick(plan, aboveOnly, valid, progress, text, recheck) {
    checkWristPlan(plan);
    return withWristMotion(valid, progress, text, ({ pick }) => pick(plan, aboveOnly, recheck));
  }

  async function runWristStorage(slots, valid, progress, text, request, viewOnly = false) {
    if (!Array.isArray(slots) || !slots.length || slots.length > 8) throw new Error('no_slot');
    let item = null;
    return withWristMotion(valid, key => progress(key, item), text, async motion => {
      // Allow time for a completely stationary image/joint window after travel.
      async function step(op, delay = 0) {
        if (delay) await sleep(delay);
        motion.check();
        const data = await request(op);
        motion.check();
        return data;
      }
      motion.phase('preparing');
      const opening = readGripperFeedbackPosition(NaN);
      const widest = Math.max(...slots.map(slot => slot.width_mm / 1000));
      if (!(opening >= 0 && (opening < .005 || opening >= widest + .006))) throw new Error('not_empty');
      const { transit } = await step(viewOnly ? 'view' : 'begin');
      checkWristPath(transit, 1.8, 2);
      if (!motion.at(transit[0], .005)) throw new Error('moved');
      if (!motion.at(transit[1], .005)) await motion.segment(transit, 'observing', true);
      if (viewOnly) {
        motion.phase('scanning');
        return step('preview', 600);
      }
      let total;
      for (let completed = 0; completed < slots.length; completed++) {
        motion.phase('scanning');
        const scan = await step('scan', completed ? 220 : 600);
        total ??= scan.jobs.length;
        if (total > slots.length || scan.completed !== completed || scan.jobs.length !== total - completed) {
          throw new Error('shift');
        }
        if (!total) return scan;
        const job = scan.jobs[0], slot = slots[job.slot];
        if (!slot || scan.targets[job.target]?.color !== slot.color) throw new Error('layout_changed');
        item = { number: completed+1, total, color: slot.color, slot: job.slot+1 };
        checkWristPlan(scan.plan, slot);
        if (wristDelta(transit[1], scan.plan.start) > .008) throw new Error('moved');
        motion.phase('confirm');
        await step('confirm', 220);
        await motion.pick(scan.plan, false, () => step('recheck'));
        await motion.place(scan.plan, () => step('release', 600));
        motion.phase('verifying');
        const verified = await step('verify', 600);
        if (verified.completed !== completed+1 || verified.jobs.length !== total - verified.completed ||
            verified.placed !== scan.placed+1) throw new Error('release_failed');
        if (verified.completed === total) return verified;
        item = null;
      }
      throw new Error('release_failed');
    });
  }

  function handleVisionDetections(msg) {
    let payload;
    try {
      payload = JSON.parse(msg.data);
      if (!Array.isArray(payload.detections)) throw new Error('Invalid detections');
    } catch {
      payload = { source: 'yolo-rgbd', status: 'inference_error', detections: [] };
    }
    visionCapturedAt = performance.now() - (payload.age_sec || 0) * 1000;
    if (!isHardware) {
      if (payload.source !== 'yolo-rgbd') {
        payload = { status: 'legacy', detections: [] };
      } else if (payload.status === 'ok') {
        // ROS and the browser may use different clocks. Include inference time
        // and additional WebSocket delay when checking the capture deadline.
        if (!Number.isFinite(payload.age_sec) || payload.age_sec < 0 ||
            !Number.isFinite(payload.stamp_ms) || payload.stamp_ms <= 0) {
          payload = { status: 'stale_frame', detections: [] };
        } else {
          visionClockOffset = Math.min(visionClockOffset, visionCapturedAt - payload.stamp_ms);
          visionCapturedAt = payload.stamp_ms + visionClockOffset;
          payload.detections = payload.detections.filter(d => d?.source === 'yolo-rgbd' &&
            Object.hasOwn(STORAGE_ZONES, d.color) && d.confidence > 0 && d.confidence <= 1 &&
            [d.x, d.y, d.z, d.grasp_yaw_rad, d.confidence, d.width_m, d.height_m].every(Number.isFinite));
        }
      }
    }
    latestVisionPayload = payload;
    updateSelectedVisionTarget();
  }

  function visionIsFresh() {
    return latestVisionPayload && (isHardware || latestVisionPayload.status === 'ok') &&
      performance.now() - visionCapturedAt < VISION_FRAME_MAX_MS;
  }

  function handleMujocoObjectStates(msg) {
    let payload = null;
    try {
      payload = JSON.parse(msg && msg.data ? msg.data : '{}');
    } catch (error) {
      return;
    }
    if (!payload || !Array.isArray(payload.objects)) return;
    if (!isHardware && Object.hasOwn(wristModels, payload.wrist_camera_model) &&
        wristModel !== payload.wrist_camera_model) {
      wristModel = payload.wrist_camera_model;
      showWrist.disabled = wristModel === 'none';
      updateWristLabel();
      syncCameraPreview();
    }
    latestMujocoSimulationMode = String(payload.simulation_mode || '').toLowerCase();
    latestMujocoObjects = payload.objects;
    latestMujocoObjectsAt = performance.now();
    const physics = !isHardware && latestMujocoSimulationMode === 'physics';
    if (physics && heldVisionTarget && !visionSequenceBusy) {
      const name = MUJOCO_OBJECT_NAMES[heldVisionTarget.color];
      if (name && latestMujocoObjects.some(item => item?.name === name && item.grasped === false)) heldVisionTarget = null;
    }
    if (window.reBotSim && typeof window.reBotSim.syncMujocoObjectStates === 'function') {
      window.reBotSim.syncMujocoObjectStates(latestMujocoObjects,
        physics ? payload.arm_table_contact : null, physics ? payload.object_contacts : null, physics, wristModel);
    }
  }

  function handleSimAnimationEvent(msg) {
    let payload = null;
    try {
      payload = JSON.parse(msg && msg.data ? msg.data : '{}');
    } catch (error) {
      writeLog('MCP 动画事件解析失败', 'warn');
      return;
    }

    const event = String(payload.event || payload.action || '').toLowerCase();
    if (event === 'attach_object') {
      const target = payload.target && typeof payload.target === 'object'
        ? payload.target
        : { color: payload.color };
      attachSimCarriedObject(target);
    } else if (event === 'release_object') {
      releaseSimCarriedObject();
    }
  }

  function updateSelectedVisionTarget() {
    const mode = els.visionColor ? String(els.visionColor.value || 'auto') : 'auto';
    const target = mode === 'auto'
      ? (chooseVisionTarget(autoVisionTargetColor) || chooseRandomVisionTarget())
      : chooseVisionTarget(mode);
    selectedVisionTarget = target;
    renderVisionTarget(target);
    const fresh = Boolean(visionIsFresh());
    const count = fresh ? latestVisionPayload.detections.length : 0;
    // Keep the same preview socket across momentary frame drops.
    const canAnnotate = latestVisionPayload?.source === 'yolo-rgbd' &&
      latestVisionPayload.status !== 'model_error' && (fresh || !els.visionOverlay.disabled);
    if (!isHardware && els.visionOverlay.disabled !== !canAnnotate) {
      els.visionOverlay.disabled = !canAnnotate;
      primaryPreview.sync();
    }
    if (!els.visionStatus) return;
    const errors = {
      legacy: 'camera.yoloOld', waiting_for_frame: 'camera.yoloWait', model_error: 'camera.yoloModelError',
      stale_frame: 'camera.yoloStale', inference_error: 'camera.yoloError'
    };
    // A held part can disappear behind the fingers. Explain the two readings
    // without introducing a physics pose into the detector's target list.
    const held = !isHardware && fresh && !target && mode !== 'auto' &&
      window.reBotSim?.getCarriedObject?.() === mode;
    if (!latestVisionPayload) els.visionStatus.textContent = t('camera.visionWait');
    else if (!fresh) els.visionStatus.textContent = t(errors[latestVisionPayload.status] || 'camera.yoloStale');
    else if (held) els.visionStatus.textContent = t('camera.heldMissing');
    else if (!target) els.visionStatus.textContent = t(count ? 'camera.yoloMissing' : 'st.visionNone');
    else els.visionStatus.textContent = isHardware
      ? t('fb.visionCount', { count, color: target.color })
      : t('camera.yoloCount', { count, score: Math.round(target.confidence * 100) });
    els.visionStatus.classList.toggle('online', Boolean(target));
    els.visionStatus.classList.toggle('warn', Boolean(latestVisionPayload && !target && !held));
  }

  function renderVisionTarget(target) {
    if (!els.visionTarget) return;
    if (!target) {
      els.visionTarget.textContent = '--';
      return;
    }
    const graspPlan = estimateVisionGraspPlan(target);
    const format = value => isHardware ? Number(value).toFixed(3) : Math.round(value * 1000);
    els.visionTarget.textContent = t(isHardware ? 'fb.visionTarget' : 'fb.yoloTarget', {
      color: isHardware ? target.color : t('camera.' + target.color),
      x: format(target.x), y: format(target.y), z: format(isHardware ? getVisionApproachZ(target) : target.z),
      mm: Math.round(graspPlan.physicalGap * 1000), yaw: Math.round(graspPlan.yawRad * 180 / Math.PI)
    });
  }

  function chooseRandomVisionTarget() {
    const detections = visionIsFresh() ? latestVisionPayload.detections : [];
    const colors = [...new Set(
      detections
        .filter((item) => item && item.color)
        .map((item) => String(item.color))
    )];
    if (!colors.length) return null;
    const alternatives = colors.filter((color) => color !== autoVisionTargetColor);
    const pool = alternatives.length ? alternatives : colors;
    autoVisionTargetColor = pool[Math.floor(Math.random() * pool.length)];
    return chooseVisionTarget(autoVisionTargetColor);
  }

  function chooseVisionTarget(preferredColor) {
    const detections = visionIsFresh() ? latestVisionPayload.detections : [];
    if (!detections.length) return null;
    const color = preferredColor || (els.visionColor ? String(els.visionColor.value || 'auto') : 'auto');
    if (color && color !== 'auto') {
      return detections.find((item) => item && item.color === color) || null;
    }
    return detections.find(item => item?.color === latestVisionPayload.target?.color) || detections[0];
  }

  async function waitForFreshVisionTarget(preferredColor, timeoutMs, after = -Infinity) {
    const start = performance.now();
    while (performance.now() - start < timeoutMs) {
      if (playbackGeneration !== visionSequenceGeneration) return null;
      const target = chooseVisionTarget(preferredColor);
      if (target && visionCapturedAt > after) return cloneVisionTarget(target);
      await sleep(50);
    }
    return null;
  }

  // Pull the RS wrist clear of the overhead camera before taking the second
  // exposure. Directly above a part, the gripper hides its entire top face.
  function visionObservationPose() {
    const halfPitch = 25 * Math.PI / 180;
    return {
      position: { x: 0.18, y: 0, z: 0.30 },
      orientation: { x: 0, y: Math.sin(halfPitch), z: 0, w: Math.cos(halfPitch) }
    };
  }

  function sameYoloObservation(first, second) {
    if (!first || !second || first.color !== second.color ||
        first.source !== 'yolo-rgbd' || second.source !== 'yolo-rgbd') return false;
    const period = first.color === 'red' ? Math.PI / 2 : Math.PI;
    const yaw = second.grasp_yaw_rad - first.grasp_yaw_rad;
    const angle = Math.abs(yaw - period * Math.round(yaw / period));
    return Math.hypot(second.x - first.x, second.y - first.y) <= 0.025 &&
      Math.abs(second.z - first.z) <= 0.006 &&
      (first.color === 'yellow' || angle <= 20 * Math.PI / 180);
  }

  async function returnToObservationPose() {
    if (isHardware || visionSequenceBusy || !controlAllowed(true)) return;
    setVisionBusy(true, 'move');
    try {
      await runVisionMoveStep(visionObservationPose(), getPoseDuration(), t('msg.yoloReturn'), { strictIk: true });
      setMessage(t('msg.yoloReady'));
    } catch (error) {
      setMessage(error.message || t('msg.visionMoveAbort'));
      writeLog(error.message || t('msg.visionMoveAbort'), 'warn');
    } finally {
      finishVisionSequence();
    }
  }

  async function confirmPlacedObject(color, expected, duration) {
    await runVisionMoveStep(visionObservationPose(), Math.max(1, duration * 0.6), t('msg.yoloReturn'), { strictIk: true });
    const observed = await waitForFreshVisionTarget(color, 4000, performance.now());
    checkVisionSequence();
    // The detector only accepts a sufficiently visible, level top at table height.
    if (!observed || Math.hypot(observed.x - expected.x, observed.y - expected.y) > 0.020 ||
        Math.abs(observed.z - expected.z) > 0.003) {
      throw new Error(t('msg.yoloPlaceLost'));
    }
    writeLog(t('msg.yoloVerified', { score: Math.round(observed.confidence * 100) }), 'ok');
  }

  function checkVisionSequence(deadline = Infinity) {
    if (visionSequenceBusy && playbackGeneration !== visionSequenceGeneration) {
      throw new Error(t('msg.yoloStopped'));
    }
    if (performance.now() >= deadline) throw new Error(t('msg.yoloExpired'));
  }

  function fillPoseFromVisionTarget() {
    const target = visionIsFresh() && (selectedVisionTarget || chooseVisionTarget());
    if (!target) return setMessage(t('msg.noVisionTarget'));
    const pose = poseFromVisionTarget(getVisionApproachZ(target), target);
    if (!pose) return;
    writePoseInputs(pose);
    if (client.connected && controlAllowed(false)) client.publishTargetPose(pose);
    setMessage(t('msg.visionFillPose'));
    writeLog('视觉目标 -> Pose 输入框', 'ok');
  }

  async function moveAboveVisionTarget() {
    if (!controlAllowed(true)) return;
    if (!visionIsFresh()) return setMessage(t('msg.noVisionTarget'));
    const mode = els.visionColor ? String(els.visionColor.value || 'auto') : 'auto';
    const target = mode === 'auto'
      ? (chooseRandomVisionTarget() || selectedVisionTarget || chooseVisionTarget())
      : (selectedVisionTarget || chooseVisionTarget(mode));
    if (!target) return setMessage(t('msg.noVisionTarget'));
    const pose = buildVisionPickPlan(target)?.approachPose;
    if (!pose) return;
    if (mode === 'auto') {
      selectedVisionTarget = target;
      renderVisionTarget(target);
      writeLog(`自动模式已选择目标：${target.color}`, 'info');
    }
    const duration = getPoseDuration();
    setVisionBusy(true, 'move');
    try {
      const route = isHardware ? buildVisionTransitRoute(target) : [];
      for (const waypoint of route) {
        await runVisionMoveStep(waypoint.pose, Math.max(1.1, duration * 0.60), waypoint.label);
      }
      await runVisionMoveStep(pose, duration, t('msg.moveAboveTarget', { color: target.color }), { strictIk: !isHardware });
      lastVisionTarget = cloneVisionTarget(target);
    } catch (error) {
      const message = error && error.message ? error.message : t('msg.visionMoveAbort');
      setMessage(message);
      writeLog(message, 'warn');
    } finally {
      finishVisionSequence();
    }
  }

  function requestedVisionPickColor() {
    const mode = els.visionColor ? String(els.visionColor.value || 'auto') : 'auto';
    if (mode !== 'auto') return mode;
    const target = chooseRandomVisionTarget() || selectedVisionTarget || chooseVisionTarget();
    if (!target) return 'auto';
    selectedVisionTarget = target;
    renderVisionTarget(target);
    return String(target.color || 'auto');
  }

  function queueVisionOperation(operation) {
    queuedVisionOperation = operation;
    const color = operation.type === 'pick' && operation.color && operation.color !== 'auto'
      ? ` ${operation.color}`
      : '';
    const nextLabel = operation.type === 'pick' ? `抓取${color}` : '放置';
    const currentLabel = activeVisionOperation === 'place' ? '放置' : (activeVisionOperation === 'move' ? '移动' : '抓取');
    const message = `当前正在${currentLabel}，已排队下一步：${nextLabel}`;
    setMessage(message);
    writeLog(message, 'info');
    const activeButton = activeVisionOperation === 'place' ? els.visionPlaceDemo : els.visionPickDemo;
    if (activeButton) {
      activeButton.textContent = `${currentLabel}中 · 已排队${nextLabel}`;
      activeButton.title = message;
    }
  }

  function requestVisionPick() {
    const color = requestedVisionPickColor();
    if (visionSequenceBusy) {
      queueVisionOperation({ type: 'pick', color });
      return;
    }
    runVisionPickDemo(color);
  }

  function requestVisionPlace() {
    if (visionSequenceBusy) {
      queueVisionOperation({ type: 'place' });
      return;
    }
    runVisionPlaceDemo();
  }

  function runQueuedVisionOperation() {
    if (visionSequenceBusy || !queuedVisionOperation) return;
    const operation = queuedVisionOperation;
    queuedVisionOperation = null;
    if (operation.type === 'pick') {
      runVisionPickDemo(operation.color);
    } else {
      runVisionPlaceDemo();
    }
  }

  async function runVisionPickDemo(requestedColor) {
    if (visionSequenceBusy) {
      queueVisionOperation({ type: 'pick', color: requestedColor || requestedVisionPickColor() });
      return;
    }
    if (!controlAllowed(true)) return;
    // Claim the sequence before waiting for a frame so repeated clicks queue.
    setVisionBusy(true, 'pick');
    if (!isHardware && heldVisionTarget?.source === 'yolo-rgbd') {
      setMessage(t('msg.yoloHolding', { color: t('camera.' + heldVisionTarget.color) }));
      finishVisionSequence();
      return;
    }
    if (TARGET_KEY === 'simulation' && latestMujocoSimulationMode === 'kinematic') {
      const message = '当前 MuJoCo 为 kinematic 模式，物体没有接触动力学，无法执行物理抓取；请使用 physics 模式重启仿真。';
      setMessage(message);
      writeLog(message, 'warn');
      finishVisionSequence();
      return;
    }
    const preferredColor = requestedColor || (els.visionColor ? String(els.visionColor.value || 'auto') : 'auto');
    if (!isHardware) setMessage(t('msg.yoloWaiting'));
    let target = await waitForFreshVisionTarget(preferredColor, isHardware ? 700 : 4000);
    if (preferredColor === 'auto' && target) {
      target = chooseRandomVisionTarget() || target;
      if (target) {
        selectedVisionTarget = target;
        renderVisionTarget(target);
        writeLog(`自动模式已选择目标：${target.color}`, 'info');
      }
    }
    if (!target || visionSequenceGeneration !== playbackGeneration) {
      const message = t(visionSequenceGeneration !== playbackGeneration ? 'msg.yoloStopped'
        : isHardware ? 'msg.noVisionTarget' : 'msg.yoloLost');
      setMessage(message);
      writeLog(message, 'warn');
      finishVisionSequence();
      return;
    }

    let plan = buildVisionPickPlan(target);
    if (!plan) {
      finishVisionSequence();
      return;
    }
    writeLog(
      t('log.visionGraspPose', { color: target.color, mm: Math.round(plan.graspPlan.physicalGap * 1000), yaw: Math.round(plan.graspPlan.yawRad * 180 / Math.PI), lift: plan.firstLiftPose.position.z.toFixed(3), transit: plan.transitPose.position.z.toFixed(3) }),
      'info'
    );

    const duration = getPoseDuration();
    let lastPose = null;
    const runIfNeeded = async (pose, moveDuration, label, deadline) => {
      checkVisionSequence(deadline);
      if (lastPose && poseDistance(lastPose, pose) < VISION_POSE_SKIP_M) {
        writeLog(`${label}：已在目标附近，跳过重复移动`, 'info');
        return { success: true, skipped: true };
      }
      const result = await runVisionMoveStep(pose, moveDuration, label, { strictIk: !isHardware, deadline });
      lastPose = pose;
      return result;
    };

    try {
      const carriedColor = window.reBotSim && typeof window.reBotSim.getCarriedObject === 'function'
        ? window.reBotSim.getCarriedObject()
        : '';
      const carriedTarget = heldVisionTarget
        || (carriedColor && lastVisionTarget && String(lastVisionTarget.color) === String(carriedColor)
          ? lastVisionTarget
          : null);
      if (carriedTarget && sameVisionTarget(carriedTarget, target)) {
        const message = `当前已经夹持 ${target.color}，如需放下请点击“放置物体”`;
        setMessage(message);
        writeLog(message, 'info');
        return;
      }
      const openGripper = async () => {
        const settings = {
          timeoutMs: 4500,
          minWaitMs: 500,
          tolerance: 0.0035,
          requireReached: true,
          afterMs: 100
        };
        try {
          await commandGripperAndWait(OPEN_GRIPPER_M, t('msg.pickOpenGripper'), settings);
        } catch (error) {
          checkVisionSequence();
          const measured = readGripperFeedbackPosition(NaN);
          if (Number.isFinite(measured) && Math.abs(measured - OPEN_GRIPPER_M) <= 0.005) {
            writeLog('视觉抓取：夹爪实际已打开，忽略丢失的到位反馈并继续', 'warn');
            return;
          }
          writeLog('视觉抓取：夹爪未打开，当前序列自动重试一次', 'warn');
          await commandGripperAndWait(OPEN_GRIPPER_M, t('msg.pickOpenGripper'), {
            ...settings,
            timeoutMs: 3000,
            minWaitMs: 500
          });
        }
      };

      const route = isHardware ? buildVisionTransitRoute(target, plan)
        : [{ pose: visionObservationPose(), label: t('msg.yoloObserve') }];
      const moveHighRoute = async () => {
        for (const waypoint of route) {
          await runIfNeeded(waypoint.pose, Math.max(0.9, duration * 0.45), waypoint.label);
        }
      };

      if (carriedTarget) {
        // Match the DM hand-off flow: release the previous object at the
        // current safe height, then travel directly to the next target. The
        // explicit Place button remains responsible for descend-and-place.
        writeLog(`准备抓取 ${target.color}：先在当前位置释放 ${carriedTarget.color}，再直接切换目标`, 'info');
        await openGripper();
        releaseSimCarriedObject();
        await moveHighRoute();
      } else {
        // On a normal pick, start opening and moving to the safe high waypoint
        // together. Both must complete before any descent toward the object.
        writeLog('视觉抓取：夹爪打开与高位关节运动并行开始', 'info');
        const operations = await Promise.allSettled([openGripper(), moveHighRoute()]);
        const failure = operations.find(result => result.status === 'rejected');
        if (failure) throw failure.reason;
      }

      checkVisionSequence();
      if (!isHardware) setMessage(t('msg.yoloObserve'));
      const refinedTarget = isHardware
        ? await waitForFreshVisionTarget(target.color, 420)
        : await waitForFreshVisionTarget(target.color, 4000, performance.now());
      checkVisionSequence();
      const deadline = isHardware ? Infinity : visionCapturedAt + VISION_DESCENT_MAX_MS;
      if (!isHardware) {
        if (!refinedTarget) throw new Error(t('msg.yoloOccluded'));
        if (!sameYoloObservation(target, refinedTarget)) throw new Error(t('msg.yoloMoved'));
        writeLog(t('msg.yoloVerified', { score: Math.round(refinedTarget.confidence * 100) }), 'ok');
      }
      if (refinedTarget && (!isHardware || visionTargetShifted(refinedTarget, target, 0.008))) {
        if (visionTargetShifted(refinedTarget, target, 0.008)) {
          writeLog(t('log.visionRelocate', { color: target.color }), 'info');
        }
        target = refinedTarget;
        plan = buildVisionPickPlan(target);
        if (!plan) return;
        writeLog(
          t('log.visionGraspPose', { color: target.color, mm: Math.round(plan.graspPlan.physicalGap * 1000), yaw: Math.round(plan.graspPlan.yawRad * 180 / Math.PI), lift: plan.firstLiftPose.position.z.toFixed(3), transit: plan.transitPose.position.z.toFixed(3) }),
          'info'
        );
      }

      writePoseInputs(plan.approachPose);
      await runIfNeeded(plan.approachPose, Math.max(0.8, duration * 0.45), t('msg.pickMoveAbove', { color: target.color }), deadline);

      const descendDuration = Math.max(0.7, duration * 0.4);
      await runIfNeeded(plan.graspPose, descendDuration, t('msg.pickDescend', { color: target.color }), deadline);

      await commandGripperAndWait(plan.graspPlan.command, t('msg.pickSqueeze', { color: target.color }), {
        // The physics gripper closes under actuator force instead of jumping
        // directly to qpos.  A full-open grasp can take more than 4.5 s once
        // the finger collision pieces begin touching the object, so keep the
        // sequence alive until the measured fingers have actually settled.
        timeoutMs: 4500,
        minWaitMs: 500,
        tolerance: 0.006,
        allowContactStop: true,
        // The requested width already includes GRASP_SQUEEZE_M.  Requiring the
        // measured width to stop another 2.5 mm above that target rejects a
        // valid grasp that settles near the requested squeeze.  Physical pick
        // success is verified immediately after the first lift by checking the
        // detected object's real z displacement.
        requireContactStop: false,
        contactTolerance: 0.0025,
        requireSettled: true,
        settleMs: 250,
        // Contact introduces sub-millimetre MuJoCo oscillation even though the
        // object is already firmly pinched. 1.5 mm is still well below the
        // per-sample travel while the 5 rad/s gripper is actually closing.
        positionStableTolerance: 0.0015,
        afterMs: 120
      });
      writeLog(`夹爪已稳定夹紧 ${target.color}，开始离桌抬升`, 'ok');
      const firstLiftDuration = Math.max(0.8, duration * 0.5);
      if (String(target.color || '') === 'blue') {
        await runVisionMoveStep(plan.firstLiftPose, firstLiftDuration, t('msg.pickBlueLift', { z: plan.firstLiftPose.position.z.toFixed(3) }), { strictIk: !isHardware });
        lastPose = plan.firstLiftPose;
      } else {
        await runIfNeeded(plan.firstLiftPose, firstLiftDuration, t('msg.pickLift', { color: target.color }));
      }

      // A busy browser can spend over 600 ms rendering the two camera views
      // and WebGL. Wait for a new scene after the lift, never a cached pose.
      const liftFeedbackMs = isHardware ? 600 : 1200;
      const liftedTarget = await waitForPostGraspFeedback(target.color, liftFeedbackMs);
      const liftCheck = verifyVisionLift(target, liftedTarget);
      if (!liftCheck.ok) {
        throw new Error(`视觉抓取失败：物体没有随夹爪抬起（${liftCheck.message}）`);
      }
      attachSimCarriedObject(isHardware ? { ...target, ...liftedTarget } : target);
      writeLog(`物理抓取验证通过：物体抬升 ${(liftCheck.deltaZ * 1000).toFixed(0)}mm`, 'ok');

      if (String(target.color || '') === 'blue') {
        await runIfNeeded(plan.transitPose, Math.max(0.8, duration * 0.5), t('msg.pickBlueTransit', { z: plan.transitPose.position.z.toFixed(3) }));
        lastPose = plan.transitPose;
      }
      const currentLiftedTarget = String(target.color || '') === 'blue'
        ? await waitForPostGraspFeedback(target.color, liftFeedbackMs)
        : liftedTarget;
      const actualTcp = getVisionGraspTcpPosition();
      const carryOffset = buildVisionCarryOffset(plan, currentLiftedTarget || liftedTarget, actualTcp);
      const storageTarget = buildStorageVisionTarget(target, carryOffset) || target;
      const simulation = TARGET_KEY === 'simulation';
      const placePitch = plan.tiltedGrasp ? STORAGE_REPICK_PITCH_RAD : STORAGE_PLACE_PITCH_RAD;
      await safelyPlaceVisionTarget(storageTarget, duration, '视觉入仓', {
        transferPose: simulation ? buildStorageRoutePose(storageTarget, VISION_LIFT_CLEARANCE_M)
          : poseFromVisionTarget(Number(storageTarget.storageObjectZ) + VISION_LIFT_CLEARANCE_M, storageTarget),
        placePose: simulation ? poseFromStorageTarget(Number(storageTarget.z), storageTarget, placePitch)
          : poseFromVisionTarget(Number(storageTarget.z), storageTarget),
        // Use the reachable high-transfer pitch once the pads have cleared the object.
        retreatPose: simulation ? buildStorageRoutePose(storageTarget, VISION_RETREAT_CLEARANCE_M)
          : poseFromVisionTarget(Number(storageTarget.storageObjectZ) + VISION_RETREAT_CLEARANCE_M, storageTarget),
        storageZone: STORAGE_ZONES[String(target.color || '').toLowerCase()],
        placePitch,
        placementTolerance: plan.storagePick ? 0.012 : STORAGE_ALIGN_TOLERANCE_M
      });
      lastVisionTarget = cloneVisionTarget(storageTarget);
      if (!isHardware) {
        await confirmPlacedObject(target.color, STORAGE_ZONES[target.color], duration);
      }
      const message = t('msg.pickStoreDone', { color: isHardware ? target.color : t('camera.' + target.color) });
      setMessage(message);
      writeLog(message, 'ok');
    } catch (error) {
      const message = error && error.message ? error.message : t('msg.visionPickAbort');
      setMessage(message);
      writeLog(message, 'warn');
    } finally {
      finishVisionSequence();
    }
  }

  async function safelyPlaceVisionTarget(target, duration, reason, route = {}) {
    const plan = buildVisionPickPlan(target);
    if (!plan) throw new Error(`${reason || '视觉放置'}：目标位姿无效`);
    const storage = TARGET_KEY === 'simulation' && route.storageZone;
    const placePitch = Number.isFinite(route.placePitch) ? route.placePitch : STORAGE_PLACE_PITCH_RAD;
    const placementTolerance = Number.isFinite(route.placementTolerance) ? route.placementTolerance : STORAGE_ALIGN_TOLERANCE_M;
    let beforeRelease = null;
    await runVisionMoveStep(
      route.transferPose || plan.approachPose,
      Math.max(0.8, duration * 0.45),
      `${reason || '视觉放置'}：高位转移到 ${target.color}`,
      { strictIk: !isHardware }
    );
    let placePose = route.placePose || plan.graspPose;
    if (storage) {
      const zone = route.storageZone;
      let observed;
      let tcp;
      for (let attempt = 0; attempt < 3; attempt += 1) {
        observed = await waitForPostGraspFeedback(target.color, 900);
        tcp = getVisionGraspTcpPosition();
        if (!observed || !tcp) throw new Error('视觉入仓：缺少实时物体或抓取点反馈，已停止放置');
        const dx = zone.x - Number(observed.x);
        const dy = zone.y - Number(observed.y);
        if (!Number.isFinite(dx) || !Number.isFinite(dy) || Number(observed.z) < zone.z + 0.025) {
          throw new Error('视觉入仓：物体未在夹爪中，已停止放置');
        }
        if (Math.hypot(dx, dy) <= STORAGE_ALIGN_TOLERANCE_M) break;
        if (attempt === 2) throw new Error(`视觉入仓：物体偏离收纳区 ${(Math.hypot(dx, dy) * 1000).toFixed(0)}mm，已停止放置`);
        const corrected = poseFromStorageTarget(tcp.z, { ...target, x: tcp.x + dx, y: tcp.y + dy });
        await runVisionMoveStep(corrected, Math.max(0.8, duration * 0.45), '视觉入仓：按物体位置对准收纳区', { strictIk: true });
      }
      const currentOffset = buildVisionCarryOffset(null, observed, tcp);
      const alignedTarget = buildStorageVisionTarget(target, currentOffset);
      placePose = poseFromStorageTarget(Number(alignedTarget.z), alignedTarget, placePitch);
    }
    await runVisionMoveStep(
      placePose,
      Math.max(0.7, duration * 0.4),
      `${reason || '视觉放置'}：下探 ${target.color}`,
      { strictIk: !isHardware }
    );
    if (storage) {
      for (let attempt = 0; attempt < 3; attempt += 1) {
        const observed = await waitForPostGraspFeedback(target.color, 900);
        const tcp = getVisionGraspTcpPosition();
        if (!observed || !tcp) throw new Error('视觉入仓：缺少放置位置反馈，已停止松开夹爪');
        const dx = route.storageZone.x - Number(observed.x);
        const dy = route.storageZone.y - Number(observed.y);
        const error = Math.hypot(dx, dy);
        if (!Number.isFinite(error) || Number(observed.z) > route.storageZone.z + 0.025) {
          throw new Error('视觉入仓：物体未到达桌面，已停止松开夹爪');
        }
        if (error <= placementTolerance) {
          beforeRelease = observed;
          break;
        }
        if (attempt === 2 || error > 0.040) {
          throw new Error(`视觉入仓：放置偏差 ${(error * 1000).toFixed(0)}mm，已停止松开夹爪`);
        }
        const corrected = poseFromStorageTarget(tcp.z, { ...target, x: tcp.x + dx, y: tcp.y + dy }, placePitch);
        await runVisionMoveStep(corrected, Math.max(0.8, duration * 0.45), '视觉入仓：下探后微调位置', { strictIk: true });
      }
    }
    if (storage) {
      let supported = await waitForStableTableSupport(target, 700);
      for (let attempt = 0; !supported && attempt < 4; attempt += 1) {
        const tcp = getVisionGraspTcpPosition();
        if (!tcp) throw new Error('视觉入仓：缺少抓取点反馈，已停止下探');
        const lower = poseFromStorageTarget(tcp.z - 0.003, { ...target, x: tcp.x, y: tcp.y }, placePitch);
        await runVisionMoveStep(lower, Math.max(0.8, duration * 0.45), '视觉入仓：缓慢落到桌面', { strictIk: true });
        supported = await waitForStableTableSupport(target, 700);
      }
      if (!supported) throw new Error('视觉入仓：未确认物体接触桌面，已停止松开夹爪');
      const supportedTarget = await waitForPostGraspFeedback(target.color, 900);
      const supportedError = supportedTarget ? Math.hypot(Number(supportedTarget.x) - route.storageZone.x, Number(supportedTarget.y) - route.storageZone.y) : Infinity;
      if (!Number.isFinite(supportedError) || supportedError > 0.012) {
        throw new Error('视觉入仓：物体落桌后偏离收纳区，已停止松开夹爪');
      }
      beforeRelease = supportedTarget;
      const currentWidth = readGripperFeedbackPosition(NaN);
      if (!Number.isFinite(currentWidth)) throw new Error('视觉入仓：缺少夹爪反馈，已停止松开');
      // Open incrementally while the object is still between the pads; once
      // they are clear, the remaining travel no longer pushes the object.
      for (const increment of [0.004, 0.008, 0.012]) {
        const releaseWidth = Math.min(OPEN_GRIPPER_M, currentWidth + increment);
        if (releaseWidth >= OPEN_GRIPPER_M - 0.003) break;
        await commandGripperAndWait(releaseWidth, '视觉入仓：轻缓松开物体', {
          timeoutMs: 4500, minWaitMs: 250, tolerance: 0.002,
          requireReached: true, requireSettled: true, settleMs: 150, afterMs: 100
        });
      }
    }
    await commandGripperAndWait(OPEN_GRIPPER_M, `${reason || '视觉放置'}：松开 ${target.color}`, {
      // MuJoCo's force-driven fingers need the same physical travel time when
      // opening as when closing.  The previous 4.5 s timeout expired while the
      // fingers were still moving and prevented release/retreat.
      timeoutMs: 4500,
      minWaitMs: 500,
      tolerance: 0.006,
      requireReached: true,
      requireSettled: true,
      settleMs: 200,
      afterMs: 120
    });
    releaseSimCarriedObject();
    if (storage) {
      const afterRelease = await waitForPostGraspFeedback(target.color, 900);
      if (!afterRelease) throw new Error('视觉入仓：松开后缺少物体反馈');
      if (beforeRelease) {
        const shift = Math.hypot(Number(afterRelease.x) - Number(beforeRelease.x), Number(afterRelease.y) - Number(beforeRelease.y));
        writeLog(`视觉入仓：松开期间物体位移 ${(shift * 1000).toFixed(0)}mm`, 'info');
      }
      const tcp = getVisionGraspTcpPosition();
      if (!tcp) throw new Error('视觉入仓：缺少抓取点反馈，已停止抬升');
      // Move straight up from the measured release position before travelling
      // to the high waypoint, so the opening fingers do not sweep the object.
      const clearPose = poseFromStorageTarget(tcp.z + 0.050, { ...target, x: tcp.x, y: tcp.y }, STORAGE_CLEAR_PITCH_RAD);
      await runVisionMoveStep(clearPose, Math.max(0.8, duration * 0.45), '视觉入仓：竖直抬起夹爪', { strictIk: true });
    }
    await runVisionMoveStep(
      route.retreatPose || plan.approachPose,
      Math.max(0.8, duration * 0.45),
      `${reason || '视觉放置'}：竖直抬升离开 ${target.color}`,
      { strictIk: !isHardware }
    );
    if (storage) {
      const observed = await waitForPostGraspFeedback(target.color, 900);
      const error = observed ? Math.hypot(Number(observed.x) - route.storageZone.x, Number(observed.y) - route.storageZone.y) : Infinity;
      if (!observed || !Number.isFinite(error) || error > 0.018 || Number(observed.z) > route.storageZone.z + 0.025) {
        throw new Error(`视觉入仓：松开后物体未稳定落在收纳区（偏差 ${Number.isFinite(error) ? `${(error * 1000).toFixed(0)}mm` : '未知'}）`);
      }
      writeLog(`视觉入仓：物体落点偏差 ${(error * 1000).toFixed(0)}mm`, 'ok');
    }
    lastVisionTarget = cloneVisionTarget(target);
  }

  async function runVisionPlaceDemo() {
    if (visionSequenceBusy) {
      queueVisionOperation({ type: 'place' });
      return;
    }
    if (!controlAllowed(true)) return;

    const simCarriedColor = window.reBotSim && typeof window.reBotSim.getCarriedObject === 'function'
      ? window.reBotSim.getCarriedObject()
      : '';
    const target = heldVisionTarget
      || (simCarriedColor && lastVisionTarget && String(lastVisionTarget.color) === String(simCarriedColor)
        ? lastVisionTarget
        : null);
    if (!target) {
      setMessage(t('msg.noCarriedObject'));
      writeLog('放置被忽略：没有已抓取的物体', 'warn');
      return;
    }

    const plan = buildVisionPickPlan(target);
    if (!plan) return;
    const duration = getPoseDuration();
    setVisionBusy(true, 'place');
    try {
      await safelyPlaceVisionTarget(target, duration, '视觉放置');
      if (!isHardware && target.source === 'yolo-rgbd') {
        if (!await waitForStableTableSupport(target, 1200)) throw new Error(t('msg.yoloPlaceUnverified'));
        await confirmPlacedObject(target.color, target, duration);
      }
      const message = t('msg.yoloPlaced', { color: t('camera.' + target.color) });
      setMessage(message);
      writeLog(message, 'ok');
    } catch (error) {
      const message = error && error.message ? error.message : t('msg.visionPlaceAbort');
      setMessage(message);
      writeLog(message, 'warn');
    } finally {
      finishVisionSequence();
    }
  }

  async function runVisionMoveStep(pose, duration, label, options = {}) {
    checkVisionSequence(options.deadline);
    writePoseInputs(pose);
    const result = await sendVisionMoveGoal(pose, duration, label, options);
    checkVisionSequence();
    if (!movementSucceeded(result)) {
      throw new Error(`${label}失败，已停止后续动作`);
    }
    if (!(result && (result.localPlayback || result.completed))) {
      await sleep(duration * 1000 + 300);
    }
    await waitForArmMotionSettled(label, result && result.jointGoal);
    checkVisionSequence();
    return result;
  }

  async function waitForArmMotionSettled(label, jointGoal) {
    if (TARGET_KEY !== 'simulation' || !mujocoStateIsFresh()) return;
    const timeoutMs = 1200;
    const started = performance.now();
    let previousStamp = latestJointStateAt;
    let previous = getCurrentRosPositions();
    let stableSince = 0;
    let sawFreshFeedback = false;

    while (performance.now() - started < timeoutMs) {
      await sleep(80);
      if (latestJointStateAt === previousStamp) continue;
      previousStamp = latestJointStateAt;
      sawFreshFeedback = true;
      const current = getCurrentRosPositions();
      const sampleDelta = current.reduce((largest, value, index) => (
        Math.max(largest, Math.abs(value - previous[index]))
      ), 0);
      const goalError = Array.isArray(jointGoal) && jointGoal.length === current.length
        ? current.reduce((largest, value, index) => (
          Math.max(largest, Math.abs(value - Number(jointGoal[index])))
        ), 0)
        : 0;
      const stable = sampleDelta < 0.0012 && goalError < 0.025;
      if (stable) {
        if (!stableSince) stableSince = performance.now();
        if (performance.now() - stableSince >= 120) {
          writeLog(`${label}：MuJoCo 实际反馈已到位`, 'ok');
          return;
        }
      } else {
        stableSince = 0;
      }
      previous = current;
    }

    if (sawFreshFeedback) {
      // The fake driver and MuJoCo physics loop can retain a small steady-state
      // joint error under gravity. This settling check is a sequencing delay,
      // not a motion result; the ROS action result above remains authoritative.
      // Do not abort a valid pick at the safe high waypoint.
      writeLog(`${label}：MuJoCo 反馈仍有微小跟随误差，继续下一步`, 'warn');
    }
  }

  function movementSucceeded(result) {
    if (!result) return false;
    if (result.success === false || result.accepted === false) return false;
    if (result.completed && Number(result.status) !== 4) return false;
    return true;
  }

  function buildVisionPickPlan(target) {
    const approachZ = getVisionApproachZ(target);
    const graspZ = getVisionGraspZ(target);
    const zone = STORAGE_ZONES[String(target && target.color || '').toLowerCase()];
    const storagePick = Boolean(TARGET_KEY === 'simulation' && zone &&
      Math.hypot(Number(target.x) - zone.x, Number(target.y) - zone.y) <= 0.055 &&
      Math.abs(Number(target.z) - zone.z) <= 0.035);
    // A vertical wrist would exceed J4 at clearance height on the RS arm.
    const yolo = !isHardware && target.source === 'yolo-rgbd';
    const approachPose = storagePick || yolo
      ? poseFromStorageTarget(approachZ, target, storagePick ? STORAGE_TOOL_PITCH_RAD : YOLO_APPROACH_PITCH_RAD)
      : poseFromVisionTarget(approachZ, target);
    // Use the same pitch to pick and release the cylinder so it lands upright.
    const tiltedGrasp = storagePick || (yolo && target.color === 'yellow');
    const graspPose = tiltedGrasp ? poseFromStorageTarget(graspZ, target, STORAGE_REPICK_PITCH_RAD) : poseFromVisionTarget(graspZ, target);
    const firstLiftZ = Math.max(
      graspZ + VISION_FIRST_LIFT_CLEARANCE_M,
      getVisionFirstLiftMinZ(target),
      visionObjectZ(target) + VISION_LIFT_CLEARANCE_M
    );
    const firstLiftPose = storagePick || yolo
      ? poseFromStorageTarget(firstLiftZ, target, storagePick ? STORAGE_TOOL_PITCH_RAD : YOLO_LIFT_PITCH_RAD)
      : poseFromVisionTarget(firstLiftZ, target);
    const transitPose = firstLiftPose;
    if (!transitPose || !approachPose || !graspPose || !firstLiftPose) return null;
    return {
      target,
      storagePick,
      tiltedGrasp,
      approachZ,
      graspZ,
      transitPose,
      approachPose,
      graspPose,
      firstLiftPose,
      graspPlan: estimateVisionGraspPlan(target)
    };
  }

  function buildStorageVisionTarget(target, carryOffset = defaultVisionCarryOffset(target)) {
    const color = target && target.color ? String(target.color).toLowerCase() : '';
    const zone = STORAGE_ZONES[color];
    if (!zone) return null;
    const clone = cloneVisionTarget(target) || { color };
    // Once clear of the table, align the held part with the storage outlines.
    if (!isHardware && clone.source === 'yolo-rgbd') clone.grasp_yaw_rad = 0;
    clone.x = zone.x - Number(carryOffset.x || 0);
    clone.y = zone.y - Number(carryOffset.y || 0);
    clone.z = zone.z - Number(carryOffset.z || 0) - VISION_PLACE_PRESS_DEPTH_M;
    clone.storageObjectZ = zone.z;
    return clone;
  }

  function buildVisionCarryOffset(plan, liftedTarget, actualTcp) {
    if (liftedTarget && actualTcp && Number.isFinite(actualTcp.x) && Number.isFinite(actualTcp.y) && Number.isFinite(actualTcp.z)) {
      const x = Number(liftedTarget.x) - Number(actualTcp.x);
      const y = Number(liftedTarget.y) - Number(actualTcp.y);
      const z = Number(liftedTarget.z) - Number(actualTcp.z);
      if ([x, y, z].every(Number.isFinite)) return { x, y, z };
    }
    if (!plan || !liftedTarget) return defaultVisionCarryOffset(plan && plan.target);
    const x = Number(liftedTarget.x) - Number(plan.firstLiftPose.position.x);
    const y = Number(liftedTarget.y) - Number(plan.firstLiftPose.position.y);
    const z = Number(liftedTarget.z) - Number(plan.firstLiftPose.position.z);
    if (![x, y, z].every(Number.isFinite)) return defaultVisionCarryOffset(plan.target);
    return { x, y, z };
  }

  function defaultVisionCarryOffset(target) {
    return {
      x: 0,
      y: 0,
      z: TARGET_KEY === 'simulation'
        ? visionObjectZ(target) - getVisionGraspZ(target)
        : getVisionGraspZ(target) - visionObjectZ(target)
    };
  }

  function buildStorageRoutePose(target, clearance, pitch = STORAGE_TOOL_PITCH_RAD) {
    const objectZ = Number(target && target.storageObjectZ);
    const z = Number.isFinite(objectZ)
      ? objectZ + clearance
      : visionObjectZ(target) + clearance;
    return poseFromStorageTarget(z, target, pitch);
  }

  function getVisionGraspTcpPosition() {
    if (!window.reBotSim) return null;
    if (TARGET_KEY === 'simulation') {
      if (!mujocoStateIsFresh() || !latestJointPositions ||
          !JOINT_NAMES.every((name) => Number.isFinite(latestJointPositions[name])) ||
          typeof window.reBotSim.getGraspTcpPosition !== 'function') return null;
      return window.reBotSim.getGraspTcpPosition(latestJointPositions);
    }
    return typeof window.reBotSim.getTcpPosition === 'function' ? window.reBotSim.getTcpPosition() : null;
  }

  // After closure the part is occluded and no longer on the table. Use
  // physics feedback only to verify lift and placement, never for targeting.
  async function waitForPostGraspFeedback(color, timeoutMs) {
    if (isHardware) return waitForFreshVisionTarget(color, timeoutMs);
    const name = MUJOCO_OBJECT_NAMES[color];
    const start = performance.now();
    while (performance.now() - start < timeoutMs) {
      checkVisionSequence();
      if (latestMujocoObjectsAt > start && performance.now() - latestMujocoObjectsAt < 500) {
        const object = latestMujocoObjects.find(item => item?.name === name);
        const position = object?.position;
        if (Array.isArray(position) && position.length === 3 && position.every(Number.isFinite)) {
          const [x, y, z] = position;
          return { name, color, source: 'mujoco_feedback', x, y, z,
            grasped: object.grasped, table_contact: object.table_contact };
        }
      }
      await sleep(50);
    }
    return null;
  }

  async function waitForStableTableSupport(target, timeoutMs) {
    const name = target && (target.name || MUJOCO_OBJECT_NAMES[String(target.color || '').toLowerCase()]);
    const start = performance.now();
    let stableSince = 0;
    while (performance.now() - start < timeoutMs) {
      checkVisionSequence();
      const now = performance.now();
      const object = latestMujocoObjects.find((item) => item && item.name === name);
      const stable = now - latestMujocoObjectsAt < 500 && object && object.table_contact === true &&
        Number.isFinite(object.linear_speed_mps) && object.linear_speed_mps < 0.025;
      if (stable) {
        if (!stableSince) stableSince = now;
        if (now - stableSince >= 120) return true;
      } else stableSince = 0;
      await sleep(50);
    }
    return false;
  }

  function poseFromStorageTarget(z, target, pitch = STORAGE_TOOL_PITCH_RAD) {
    const pose = poseFromVisionTarget(z, target);
    if (!pose) return null;
    const yaw = estimateVisionGraspPlan(target).yawRad;
    const sy = Math.sin(yaw / 2);
    const cy = Math.cos(yaw / 2);
    const sp = Math.sin(pitch / 2);
    const cp = Math.cos(pitch / 2);
    // Ry(pitch) Rx(-yaw) turns the jaws around the tool axis while keeping
    // the wrist approach direction reachable. At 90° it is the same top grasp.
    pose.orientation = { x: -sy * cp, y: cy * sp, z: sy * sp, w: cy * cp };
    return pose;
  }

  function buildVisionTransitRoute(target, plan = null) {
    const route = [];
    appendVisionRoutePose(
      route,
      plan && plan.storagePick ? plan.approachPose : poseFromVisionTarget(getVisionApproachZ(target), target),
      t('msg.avoidMove', { color: target.color })
    );
    return route;
  }

  function appendVisionRoutePose(route, pose, label) {
    if (!pose) return;
    const last = route.length ? route[route.length - 1].pose : null;
    if (last && poseDistance(last, pose) < 0.025) return;
    route.push({ pose, label });
  }

  function poseDistance(left, right) {
    const values = [
      left && left.position && left.position.x,
      left && left.position && left.position.y,
      left && left.position && left.position.z,
      right && right.position && right.position.x,
      right && right.position && right.position.y,
      right && right.position && right.position.z
    ].map(Number);
    if (!values.every(Number.isFinite)) return Infinity;
    return Math.hypot(values[0] - values[3], values[1] - values[4], values[2] - values[5]);
  }

  function poseFromVisionTarget(zOverride, targetOverride) {
    const target = targetOverride || selectedVisionTarget || chooseVisionTarget();
    if (!target) {
      setMessage(t('msg.noVisionTarget'));
      return null;
    }
    const x = Number(target.x);
    const y = Number(target.y);
    const z = Number(zOverride);
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) {
      setMessage(t('msg.visionPoseInvalid'));
      return null;
    }
    const graspPlan = estimateVisionGraspPlan(target);
    return {
      position: { x, y, z },
      orientation: topDownOrientationWithYaw(graspPlan.yawRad)
    };
  }

  async function sendVisionMoveGoal(pose, duration, optimisticMessage, options = {}) {
    // rosapi may hide ROS 2 action services. The hardware controller always
    // exposes MoveToPose, so only use the IK/trajectory fallback in simulation.
    if (TARGET_KEY !== 'hardware' && !hasActionService(`/${NS}/move_to_pose`)) {
      return moveToPoseViaIkTrajectory(pose, duration, optimisticMessage, options);
    }

    try {
      setMessage(optimisticMessage);
      writeLog(optimisticMessage, 'info');
      const result = await client.moveToPose(pose, duration);
      const message = formatServiceResult(result);
      setMessage(message);
      writeLog(message, movementSucceeded(result) ? 'ok' : 'warn');
      return { ...(result || {}), localPlayback: false };
    } catch (error) {
      const message = error && error.message ? error.message : t('msg.visionMoveFail');
      setStatus('error', message);
      writeLog(message, 'error');
      return { success: false, localPlayback: false };
    }
  }

  async function moveToPoseViaIkTrajectory(pose, duration, optimisticMessage, options = {}) {
    setMessage(t('msg.ikSolving', { label: optimisticMessage }));
    writeLog(t('msg.ikSolving', { label: optimisticMessage }), 'info');
    const generation = playbackGeneration;
    const ik = await trackWebMotion(guardedCall(
      () => client.solveMoveToPoseIK(pose),
      t('msg.ikSolving', { label: optimisticMessage }),
      true,
      { keepConnectionStatus: true }
    ));
    if (generation !== playbackGeneration) return { success: false, localPlayback: true };
    if (!ik || !Array.isArray(ik.q_solution) || !ik.q_solution.length) {
      setMessage(t('msg.ikNoSolution'));
      return { success: false, localPlayback: true };
    }
    const ikBestEffort = ik.success === false;
    if (ikBestEffort) {
      const message = ik.message || t('msg.ikApproxFallback');
      if (options.strictIk) {
        writeLog(`${message}，目标不可达，已停止。`, 'warn');
        return { success: false, localPlayback: true };
      }
      setMessage(`${message}，继续执行近似解。`);
      writeLog(`${message}，继续执行近似解。`, 'warn');
    }

    const start = getCurrentRosPositions();
    const goal = JOINT_NAMES.map((name, index) => {
      const value = Number(ik.q_solution[index]);
      return Number.isFinite(value) ? value : start[index];
    });
    const points = buildSmoothJointMovePoints(start, goal, duration);
    checkVisionSequence(options.deadline);
    const result = await sendTrajectory(points, t('msg.ikLowLevelSuffix', { label: optimisticMessage }));
    return {
      success: generation === playbackGeneration && movementSucceeded(result),
      localPlayback: true,
      bestEffort: ikBestEffort,
      jointGoal: goal
    };
  }

  function buildSmoothJointMovePoints(start, goal, duration) {
    const seconds = clamp(Number(duration) || 2, 0.35, 30);
    const count = Math.max(10, Math.ceil(seconds * 30));
    const points = [makeTrajectoryPoint(start, 0)];
    for (let index = 1; index <= count; index += 1) {
      const ratio = index / count;
      const eased = ratio * ratio * (3 - 2 * ratio);
      const positions = goal.map((value, jointIndex) => {
        const from = Number(start[jointIndex]) || 0;
        return from + (value - from) * eased;
      });
      points.push(makeTrajectoryPoint(positions, seconds * ratio));
    }
    return points;
  }

  function writePoseInputs(pose) {
    if (els.poseX) els.poseX.value = Number(pose.position.x).toFixed(3);
    if (els.poseY) els.poseY.value = Number(pose.position.y).toFixed(3);
    if (els.poseZ) els.poseZ.value = Number(pose.position.z).toFixed(3);
  }

  function getVisionApproachZ(target) {
    const detected = visionObjectZ(target);
    const requested = Number(els.visionApproachZ && els.visionApproachZ.value);
    const value = Number.isFinite(requested) ? requested : detected;
    return clamp(
      Math.max(value, visionObjectZ(target) + VISION_APPROACH_CLEARANCE_M),
      0.08,
      0.42
    );
  }

  function visionObjectZ(target) {
    const z = Number(target && target.z);
    return Number.isFinite(z) ? z : 0.12;
  }

  function getVisionGraspZ(target) {
    const safe = estimateVisionGraspZ(target);
    const requested = Number(els.visionGraspZ && els.visionGraspZ.value);
    const value = Number.isFinite(requested) ? Math.max(requested, safe) : safe;
    return clamp(value, 0.06, 0.25);
  }

  function estimateVisionGraspZ(target) {
    // The TCP is at the centre of the 79 mm-long finger pads, not at the
    // object's centre. z=0.140 keeps the pad tips just above the 0.100 m table.
    return visionObjectZ(target) + 0.003;
  }

  function getVisionFirstLiftMinZ(target) {
    const color = target && target.color ? String(target.color) : '';
    const value = VISION_FIRST_LIFT_MIN_BY_COLOR_M[color];
    return Number.isFinite(value) ? value : VISION_FIRST_LIFT_MIN_M;
  }

  function sameVisionTarget(left, right) {
    if (!left || !right) return false;
    if (String(left.color || '') !== String(right.color || '')) return false;
    const dx = Number(left.x) - Number(right.x);
    const dy = Number(left.y) - Number(right.y);
    return Number.isFinite(dx) && Number.isFinite(dy) && Math.hypot(dx, dy) < 0.035;
  }

  function visionTargetShifted(left, right, threshold) {
    if (!left || !right) return false;
    if (String(left.color || '') !== String(right.color || '')) return false;
    const dx = Number(left.x) - Number(right.x);
    const dy = Number(left.y) - Number(right.y);
    const dz = Number(left.z || 0) - Number(right.z || 0);
    if (![dx, dy, dz].every(Number.isFinite)) return false;
    return Math.hypot(dx, dy, dz) > threshold;
  }

  function verifyVisionLift(before, after) {
    if (!before || !after || String(before.color || '') !== String(after.color || '')) {
      return { ok: false, deltaZ: 0, xyError: Infinity, message: '没有收到同一物体的最新位置' };
    }
    const x0 = Number(before.x);
    const y0 = Number(before.y);
    const z0 = Number(before.z);
    const x1 = Number(after.x);
    const y1 = Number(after.y);
    const z1 = Number(after.z);
    if (![x0, y0, z0, x1, y1, z1].every(Number.isFinite)) {
      return { ok: false, deltaZ: 0, xyError: Infinity, message: '物体坐标无效' };
    }
    const deltaZ = z1 - z0;
    const xyError = Math.hypot(x1 - x0, y1 - y0);
    // The commanded first lift is 40 mm at the TCP. A pinched object's centre
    // can lag by roughly 10 mm while the pads settle, so 20 mm is a clear
    // lift-off from the table without rejecting a valid physical grasp.
    if (!isHardware && (after.source !== 'mujoco_feedback' || after.grasped !== true || after.table_contact !== false)) {
      return { ok: false, deltaZ, xyError, message: '未确认两指夹紧且物体离开桌面' };
    }
    const ok = deltaZ >= 0.020 && xyError <= 0.03;
    const message = `抬升 ${(deltaZ * 1000).toFixed(0)}mm，水平偏移 ${(xyError * 1000).toFixed(0)}mm`;
    return { ok, deltaZ, xyError, message };
  }

  function cloneVisionTarget(target) {
    if (!target || typeof target !== 'object') return null;
    return { ...target };
  }

  function attachSimCarriedObject(target) {
    const color = target && target.color ? String(target.color) : '';
    if (!color) return;
    heldVisionTarget = cloneVisionTarget(target);
    if (!window.reBotSim || typeof window.reBotSim.attachObject !== 'function') return;
    if (window.reBotSim.attachObject(color)) {
      writeLog(target.source === 'yolo-rgbd'
        ? `MuJoCo 已确认${t('camera.' + color)}抬升，夹爪保持夹持`
        : `网页动画：${color} 已绑定到夹爪跟随`, 'ok');
    }
  }

  function releaseSimCarriedObject() {
    heldVisionTarget = null;
    if (!window.reBotSim || typeof window.reBotSim.releaseObject !== 'function') return;
    if (window.reBotSim.releaseObject({ settleOnTable: true })) {
      writeLog('网页动画：已释放上一件跟随物体', 'info');
    }
  }

  function estimateVisionGraspPlan(target) {
    const fallbackByColor = {
      red: 0.05,
      yellow: 0.044,
      blue: 0.044
    };
    const width = Number(target && target.width_m);
    const height = Number(target && target.height_m);
    let crossSection = Number(target && target.shortest_m);
    const reportedYaw = Number(target && target.grasp_yaw_rad);
    const objectYaw = Number.isFinite(reportedYaw) ? reportedYaw : 0;
    let yawRad = objectYaw;

    const color = target && target.color ? String(target.color) : '';
    if (Number.isFinite(width) && Number.isFinite(height) && width > 0 && height > 0) {
      const candidates = [
        { crossSection: height, yawRad: objectYaw },
        { crossSection: width, yawRad: objectYaw - Math.PI / 2 }
      ].sort((left, right) => {
        const leftFits = left.crossSection <= GRIPPER_EFFECTIVE_GAP_M;
        const rightFits = right.crossSection <= GRIPPER_EFFECTIVE_GAP_M;
        if (leftFits !== rightFits) return leftFits ? -1 : 1;
        return left.crossSection - right.crossSection;
      });
      crossSection = candidates[0].crossSection;
      yawRad = candidates[0].yawRad;
    } else {
      if (!Number.isFinite(crossSection) || crossSection <= 0) {
        crossSection = fallbackByColor[color] || 0.05;
      }
      if (Number.isFinite(reportedYaw)) {
        yawRad = reportedYaw;
      }
    }

    const physicalGap = clamp(
      crossSection - GRASP_SQUEEZE_M,
      MIN_OBJECT_GRASP_M,
      GRIPPER_EFFECTIVE_GAP_M
    );
    return {
      command: physicalGapToGripperCommand(physicalGap),
      physicalGap,
      yawRad
    };
  }

  function physicalGapToGripperCommand(physicalGap) {
    const travel = Math.max(GRIPPER_PHYSICAL_TRAVEL_M, 0.001);
    return clamp(((physicalGap - GRIPPER_BASE_GAP_M) / travel) * OPEN_GRIPPER_M, CLOSE_GRIPPER_M, OPEN_GRIPPER_M);
  }

  function topDownOrientationWithYaw(yawRad) {
    const yaw = Number.isFinite(yawRad) ? yawRad : 0;
    const sy = Math.sin(yaw / 2);
    const cy = Math.cos(yaw / 2);
    const s90 = Math.SQRT1_2;
    return {
      x: -sy * s90,
      y: cy * s90,
      z: sy * s90,
      w: cy * s90
    };
  }

  function getPoseDuration() {
    return clamp(Number(els.poseDuration && els.poseDuration.value) || 2, 0.4, 8);
  }

  function setVisionBusy(busy, operation) {
    visionSequenceBusy = busy;
    if (busy) visionSequenceGeneration = playbackGeneration;
    window.reBotSim?.setRosMotionActive?.(busy || pendingWebMotions.size > 0);
    activeVisionOperation = busy ? String(operation || '') : '';
    if (els.visionPickDemo) {
      // Keep the action buttons clickable while a sequence is running. Their
      // handlers serialize the latest requested action instead of silently
      // discarding it or starting concurrent ROS service calls.
      els.visionPickDemo.disabled = false;
      els.visionPickDemo.setAttribute('aria-busy', busy && operation === 'pick' ? 'true' : 'false');
      els.visionPickDemo.textContent = busy && operation === 'pick'
        ? t('btn.pickBusy')
        : t('camera.pick');
      if (!busy) els.visionPickDemo.removeAttribute('title');
    }
    if (els.visionPlaceDemo) {
      els.visionPlaceDemo.disabled = false;
      els.visionPlaceDemo.setAttribute('aria-busy', busy && operation === 'place' ? 'true' : 'false');
      els.visionPlaceDemo.textContent = busy && operation === 'place'
        ? t('btn.placeBusy')
        : t('camera.place');
      if (!busy) els.visionPlaceDemo.removeAttribute('title');
    }
    if (els.visionMoveAbove) els.visionMoveAbove.disabled = busy;
    if (els.visionObserve) els.visionObserve.disabled = busy;
    if (els.visionFillPose) els.visionFillPose.disabled = busy;
  }

  function finishVisionSequence() {
    setVisionBusy(false);
    // Start the queued action synchronously up to its first await so there is
    // no idle frame in which another click can strand an older queued action.
    runQueuedVisionOperation();
  }

  function updateFeedbackError(feedback) {
    if (!els.feedbackError || !window.reBotSim || !feedback || !Object.keys(feedback).length) return;
    const simAngles = typeof window.reBotSim.getAngles === 'function' ? window.reBotSim.getAngles() : {};
    let maxError = 0;
    let sumSq = 0;
    let count = 0;
    let worstJoint = '';

    Object.entries(feedback).forEach(([name, value]) => {
      const target = simTargetAngles.has(name) ? simTargetAngles.get(name) : simAngles[name];
      if (typeof target !== 'number') return;
      const error = Math.abs(target - value);
      if (error > maxError) {
        maxError = error;
        worstJoint = name;
      }
      sumSq += error * error;
      count += 1;
    });

    if (!count) return;
    const rms = Math.sqrt(sumSq / count);
    els.feedbackError.textContent = t('fb.errorMax', { max: (maxError * 180 / Math.PI).toFixed(2), joint: worstJoint || '', rms: (rms * 180 / Math.PI).toFixed(2) });
    els.feedbackError.style.color = maxError < 0.035 ? 'var(--green)' : (maxError < 0.12 ? 'var(--amber)' : 'var(--red)');
  }

  function updateGravityStatus(active, detail, source) {
    const nextActive = Boolean(active);
    const nextSource = source || 'system';
    // Keep the detailed status-service text visible instead of allowing the
    // faster ArmStatus stream to replace it with only "GRAVITY_COMP".
    if (
      nextSource === 'arm' &&
      gravityStatusSource === 'service' &&
      nextActive === gravityCompensationActive
    ) return;

    gravityCompensationActive = nextActive;
    gravityStatusSource = nextSource;
    if (!els.gravityStatus) return;
    els.gravityStatus.textContent = nextActive ? t('st.running') : t('st.notRunning');
    if (detail && detail !== 'GRAVITY_COMP') {
      els.gravityStatus.textContent += ` / ${detail}`;
    }
    els.gravityStatus.style.color = nextActive ? 'var(--green)' : 'var(--amber)';
  }

  function maybeSendGripper(position) {
    syncSimGripper(position);
    if (!client.connected) {
      setMessage(t('msg.gripperSimOnly'));
      return;
    }
    if (!controlAllowed(false)) {
      setMessage(t('msg.controlLockClosed'));
      return;
    }
    publishGripper(position);
  }

  function sendGripper(position, options) {
    if (options && options.requireControl && !controlAllowed(true)) return;
    if (!client.connected) {
      setStatus('closed', t('msg.rosNotConnected'));
      return;
    }
    publishGripper(position);
  }

  async function commandGripperAndWait(position, label, options) {
    const settings = {
      timeoutMs: 1800,
      minWaitMs: 500,
      tolerance: 0.006,
      settleMs: 260,
      afterMs: 0,
      allowContactStop: false,
      requireContactStop: false,
      contactTolerance: 0.0025,
      requireReached: false,
      requireSettled: false,
      positionStableTolerance: 0.0008,
      vlim: GRIPPER_VLIM_RAD_S,
      canContinue: () => !visionSequenceBusy || visionSequenceGeneration === playbackGeneration,
      ...(options || {})
    };
    if (!settings.canContinue()) return false;
    publishGripper(position, settings);
    setMessage(label);

    const start = performance.now();
    const initialFeedbackAt = latestGripperAt;
    const initialMujocoFeedbackAt = latestMujocoGripperAt;
    const initialJointFeedback = gripperJointFeedback();
    let lastPosition = readGripperFeedbackPosition(position);
    const initialPosition = lastPosition;
    let lastRepublishAt = start;
    let stableSince = start;
    let sawFreshFeedback = false;
    let reached = false;
    let settled = false;
    let contactStopped = false;
    let current = lastPosition;
    let source = latestGripperAt > 0 ? 'gripper/state' : '';

    while (performance.now() - start < settings.timeoutMs) {
      await sleep(80);
      if (!settings.canContinue()) return false;
      const now = performance.now();
      if (now - start >= settings.timeoutMs) break;
      if (now - lastRepublishAt > 520) {
        publishGripperWidthCommand(position, settings.vlim);
        lastRepublishAt = now;
      }

      const jointFeedback = gripperJointFeedback();
      const hasFreshMujocoState = TARGET_KEY === 'simulation' &&
        latestMujocoGripperAt > initialMujocoFeedbackAt &&
        now - latestMujocoGripperAt < 700;
      const hasFreshGripperState = latestGripperAt > initialFeedbackAt && now - latestGripperAt < 700;
      const hasFreshJointState = jointFeedback.fresh && jointFeedback.stamp !== initialJointFeedback.stamp;
      const hasFreshFeedback = hasFreshMujocoState || hasFreshJointState || hasFreshGripperState;
      if (!hasFreshFeedback) {
        if (!settings.requireReached && now - start > Math.max(settings.minWaitMs, 900)) break;
        continue;
      }

      sawFreshFeedback = true;
      current = hasFreshMujocoState
        ? Number(latestMujocoGripperPosition)
        : (hasFreshJointState ? jointFeedback.widthCommand : Number(latestGripperPosition));
      source = hasFreshMujocoState
        ? 'mujoco/joint_states/gripper_joint1'
        : (hasFreshJointState ? 'joint_states/gripper_joint1' : 'gripper/state');
      // Number(null) is zero, which previously made simulation feedback look
      // stationary before a velocity sample had ever arrived.
      const velocitySource = hasFreshMujocoState
        ? latestMujocoGripperVelocity
        : latestGripperVelocity;
      const velocity = typeof velocitySource === 'number'
        ? velocitySource
        : NaN;
      const closeEnough = Number.isFinite(current) && Math.abs(current - position) <= settings.tolerance;
      const closingProgress = Number.isFinite(initialPosition) && Number.isFinite(current)
        ? initialPosition - current
        : 0;
      // During a closing command, a measured opening that remains above the
      // requested opening proves that the fingers were blocked by an object.
      // Reaching the command exactly is an empty grasp and must not be lifted.
      const contactBlocked = settings.allowContactStop &&
        Number.isFinite(current) &&
        closingProgress >= Math.max(settings.contactTolerance, 0.003) &&
        current - position >= settings.contactTolerance;
      // MuJoCo kinematic mode intentionally publishes qvel=0 while qpos is
      // being smoothed, so velocity alone cannot prove that the fingers have
      // stopped. Require consecutive position samples to be stable as well.
      const positionStable = Number.isFinite(current) &&
        Number.isFinite(lastPosition) &&
        Math.abs(current - lastPosition) < settings.positionStableTolerance;
      const velocityStable = !Number.isFinite(velocity) || Math.abs(velocity) < 0.0025;
      // Physics mode publishes the real MuJoCo qvel, so it must participate in
      // the stop decision.  Ignoring it made a slowly closing gripper look
      // stationary after several small position increments and allowed the arm
      // to lift before the fingers had finished squeezing.  Kinematic mode is
      // the only simulation mode whose qvel is intentionally always zero.
      const hasPhysicsVelocity = TARGET_KEY === 'simulation' &&
        latestMujocoSimulationMode === 'physics' &&
        hasFreshMujocoState &&
        Number.isFinite(velocity);
      const barelyMoving = positionStable && (
        hasPhysicsVelocity ? (velocityStable || (contactBlocked && Math.abs(velocity) < 0.004)) : (
          TARGET_KEY === 'simulation' || velocityStable
        )
      );
      reached = reached || closeEnough;

      if (barelyMoving) {
        if (now - stableSince >= settings.settleMs && now - start >= settings.minWaitMs) {
          if (closeEnough || (
            !settings.requireReached && settings.allowContactStop && contactBlocked
          )) {
            settled = true;
            contactStopped = contactStopped || contactBlocked;
            break;
          }
        }
      } else {
        stableSince = now;
      }

      if (
        closeEnough &&
        now - start >= settings.minWaitMs &&
        (!settings.requireSettled || (
          barelyMoving && now - stableSince >= settings.settleMs
        ))
      ) break;
      lastPosition = current;
    }

    if (settings.afterMs > 0) await sleep(settings.afterMs);
    if (settings.requireReached && !reached) {
      const message = `${label}未确认到位，已停止本轮动作`;
      setMessage(message);
      writeLog(message, 'warn');
      throw new Error(message);
    }
    if (settings.requireSettled && !settled) {
      const message = `${label}未确认稳定停止，已停止本轮动作`;
      setMessage(message);
      writeLog(message, 'warn');
      throw new Error(message);
    }
    if (settings.requireContactStop && !contactStopped) {
      const message = `${label}未检测到物体接触，夹爪为空，已停止抬升`;
      setMessage(message);
      writeLog(message, 'warn');
      throw new Error(message);
    }
    const feedback = sawFreshFeedback && Number.isFinite(Number(current))
      ? t('fb.gripperSrcFb', { src: source, mm: Math.round(current * 1000) })
      : '';
    writeLog(`${label}完成${feedback}`, 'ok');
    return true;
  }

  function readGripperFeedbackPosition(commandPosition) {
    if (
      TARGET_KEY === 'simulation' &&
      latestMujocoGripperAt > 0 &&
      Number.isFinite(Number(latestMujocoGripperPosition))
    ) {
      return Number(latestMujocoGripperPosition);
    }
    const jointFeedback = gripperJointFeedback();
    if (jointFeedback.fresh && Number.isFinite(jointFeedback.widthCommand)) {
      return jointFeedback.widthCommand;
    }
    if (Number.isFinite(latestGripperPosition)) {
      return latestGripperPosition;
    }
    return Number(commandPosition);
  }

  function gripperJointFeedback() {
    if (latestRosFingerState) {
      const { position, stamp } = latestRosFingerState;
      return {
        fresh: performance.now() - stamp < 700,
        widthCommand: fingerOpeningToGripperCommand(position, GRIPPER_FINGER_TRAVEL_M),
        stamp
      };
    }
    const source = latestJointPositions || {};
    const left = Number(source.finger_left);
    if (!Number.isFinite(left)) {
      return { fresh: false, widthCommand: NaN, stamp: 0 };
    }
    return {
      fresh: true,
      widthCommand: fingerOpeningToGripperCommand(left, 0.0285),
      stamp: latestJointStateAt || 0
    };
  }

  function fingerOpeningToGripperCommand(opening, visualOpen) {
    return clamp((Number(opening) / visualOpen) * OPEN_GRIPPER_M, CLOSE_GRIPPER_M, OPEN_GRIPPER_M);
  }

  function gripperWidthToMotor(width) {
    const ratio = clamp(
      (Number(width) - CLOSE_GRIPPER_M) / (OPEN_GRIPPER_M - CLOSE_GRIPPER_M),
      0,
      1
    );
    return CLOSE_GRIPPER_MOTOR_RAD + ratio * (OPEN_GRIPPER_MOTOR_RAD - CLOSE_GRIPPER_MOTOR_RAD);
  }

  function gripperMotorToWidth(position) {
    const ratio = clamp(
      (Number(position) - CLOSE_GRIPPER_MOTOR_RAD) /
        (OPEN_GRIPPER_MOTOR_RAD - CLOSE_GRIPPER_MOTOR_RAD),
      0,
      1
    );
    return CLOSE_GRIPPER_M + ratio * (OPEN_GRIPPER_M - CLOSE_GRIPPER_M);
  }

  function publishGripperWidthCommand(width, vlim = GRIPPER_VLIM_RAD_S) {
    gripperAssistActive = false;
    updateGripperModeDisplay();
    client.publishGripperCommand(gripperWidthToMotor(width), vlim);
  }

  function publishGripper(position, { vlim = GRIPPER_VLIM_RAD_S, canContinue = () => true } = {}) {
    dampedSliderCommands.delete('gripper');
    if (gripperRepublishTimer) window.clearTimeout(gripperRepublishTimer);
    syncSimGripper(position);
    publishGripperWidthCommand(position, vlim);
    simTargetAngles.set('gripper', position);
    mirrorHoldUntil.set('gripper', performance.now() + 1200);
    const feedback = typeof latestGripperPosition === 'number' ? t('fb.gripperFb', { mm: Math.round(latestGripperPosition * 1000) }) : '';
    setMessage(t('msg.gripperCmdPublished', { mm: Math.round(position * 1000), fb: feedback }));
    writeLog(`夹爪指令 ${Math.round(position * 1000)} 毫米 -> /${NS}/gripper/cmd/mit`, 'ok');
    gripperRepublishTimer = window.setTimeout(() => {
      gripperRepublishTimer = 0;
      if (client.connected && canContinue()) publishGripperWidthCommand(position, vlim);
    }, 120);
  }

  function syncSimGripper(position) {
    if (!window.reBotSim) return;
    if (TARGET_KEY === 'hardware') {
      // In hardware mode the gripper has no target ghost: the solid fingers
      // move only with measured feedback from /gripper/state.
      return;
    }
    if (els.mirror.checked && mujocoStateIsFresh()) return;
    if (typeof window.reBotSim.setGripperWidth !== 'function') return;
    window.reBotSim.setGripperWidth(position, { source: 'ui', animate: true });
  }

  function getVlim() {
    return clamp(Number(els.vlim && els.vlim.value) || DEFAULT_JOINT_VLIM_RAD_S, 0.05, MAX_JOINT_VLIM_RAD_S);
  }

  function getSliderDampingMs() {
    return els.sliderDamping ? clamp(Number(els.sliderDamping.value) || 0, 0, 300) : DEFAULT_SLIDER_DAMPING_MS;
  }

  function getTrajectoryDuration() {
    return clamp(Number(els.trajectoryDuration && els.trajectoryDuration.value) || DEFAULT_TRAJECTORY_DURATION_S, 1, 30);
  }

  function secondsToRosTime(seconds) {
    return nsToRosStamp(secondsToNs(seconds));
  }

  function secondsToNs(seconds) {
    const value = Math.max(0, Number(seconds) || 0);
    return BigInt(Math.round(value * 1e9));
  }

  function rosTimeToSeconds(time) {
    return Number(time && time.sec ? time.sec : 0) + Number(time && time.nanosec ? time.nanosec : 0) * 1e-9;
  }

  function clamp(value, min, max) {
    return Math.max(min, Math.min(max, value));
  }

  function sleep(ms) {
    return new Promise((resolve) => window.setTimeout(resolve, ms));
  }

 function waitForSimApi(callback) {
   if (window.reBotSim && typeof window.reBotSim.onCommand === 'function') {
     callback(window.reBotSim);
     return;
   }
   window.addEventListener('rebot-sim-api', () => callback(window.reBotSim), { once: true });
 }

  function setStatus(state, message) {
    rosConnectionState = state;
    rosStatusMessage = message;
    renderConnectionStatus();
  }

  function renderConnectionStatus() {
    els.status.className = 'mini-pill';
    if (rosConnectionState === 'open') {
      if (rosTargetReady) {
        els.status.classList.add('online');
        els.status.textContent = t('st.online');
      } else {
        els.status.classList.add('warn');
        els.status.textContent = t('st.bridgeOnline');
      }
    } else if (rosConnectionState === 'connecting') {
      els.status.classList.add('warn');
      els.status.textContent = t('st.connecting');
    } else if (rosConnectionState === 'error') {
      els.status.classList.add('error');
      els.status.textContent = t('st.error');
    } else {
      els.status.textContent = t('st.offline');
    }
    setMessage(rosStatusMessage, false);
  }

  function setMessage(message, showInVision = true) {
    if (els.message) els.message.textContent = message || '';
    if (showInVision && els.visionMessage && visionSequenceBusy) {
      els.visionMessage.hidden = !message;
      els.visionMessage.textContent = message || '';
    }
  }

  function writeLog(message, level) {
    if (!els.log || !message) return;
    const line = document.createElement('div');
    line.className = `ros-log-line ${level || 'info'}`;
    const now = new Date();
    line.innerHTML = `<time>${now.toLocaleTimeString()}</time><span></span>`;
    line.querySelector('span').textContent = String(message);
    els.log.prepend(line);
    while (els.log.children.length > 80) els.log.lastElementChild.remove();
  }

  if (window.rebotI18n) {
    window.rebotI18n.onLangChange(() => {
      updateSelectedVisionTarget();
      if (els.visionPickDemo && !visionSequenceBusy) {
        els.visionPickDemo.textContent = t('camera.pick');
      }
      if (els.visionPlaceDemo && !visionSequenceBusy) {
        els.visionPlaceDemo.textContent = t('camera.place');
      }
      if (!client.connected && rosConnectionState === 'closed') rosStatusMessage = t('msg.rosNotConnected');
      if (client.connected && rosConnectionState === 'open') {
        rosStatusMessage = t(rosTargetReady ? 'msg.targetReady' : 'msg.rosBridgeConnected');
      }
      if (els.status) renderConnectionStatus();
    });
  }

})();
