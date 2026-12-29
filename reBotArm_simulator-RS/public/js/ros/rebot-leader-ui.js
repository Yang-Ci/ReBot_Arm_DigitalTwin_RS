(function () {
  'use strict';
  const client = window.reBotRos;
  const card = document.getElementById('leader-panel');
  if (!client || !card) return;
  const $ = (id) => document.getElementById('leader-' + id);
  const controlLock = document.getElementById('ros-control-enable');
  const service = '/' + client.namespace + '/leader/control';
  const topic = '/' + client.namespace + '/leader/status';
  // RS hardware always requests bounded velocity feedforward. The simulator
  // accepts only the direct position command. Do not retry in another mode.
  const startOperation = client.namespace === 'rebot_arm_rs' ? 'start_direct_enhanced' : 'start_direct';
  const model = window.LeaderModelPreview ? new window.LeaderModelPreview(document.getElementById('leader-model')) : null;
  window.reBotLeaderModel = model;
  const deviceList = $('devices');
  const emptyDevice = deviceList.options[0];
  let scannedDevices = [];
  const words = {
    title: ['Leader 遥操作', 'Leader teleoperation'],
    scan: ['扫描主臂', 'Scan leader'], connect: ['连接', 'Connect'], disconnect: ['断开主臂', 'Disconnect leader'],
    port: ['主臂串口（ROS 主机）', 'Leader port (ROS host)'],
    device: ['扫描结果', 'Scan results'], zero: ['已摆好主臂零位并闭合夹爪', 'Leader is at reference zero with gripper closed'],
    noScan: ['请先扫描主臂', 'Scan for a leader first'],
    noDevices: ['未发现串口，可手动填写', 'No ports found. Enter a port manually.'],
    unlock: ['解锁主臂', 'Unlock leader'],
    calibrate: ['确认并设置主臂零位', 'Confirm and set leader zero'],
    directNote: ['点击「跟随模式」后，J1–J6 按 1:1 跟随，夹爪单独限速。请先缓慢小幅试动。停手后从臂仍可能继续运动，需要保持时点「暂停保持」。',
                 'Select Follow mode to start 1:1 following on J1–J6. The gripper stays speed-limited. Start slowly with small movements. The follower may keep moving after you stop. Use “Pause and hold” to hold position.'],
    gripper: ['跟随夹爪', 'Follow gripper'], absolute: ['绝对跟随（需主从对齐）', 'Absolute follow (aligned arms required)'],
    start: ['跟随模式', 'Follow mode'], pause: ['暂停保持', 'Pause and hold'], resume: ['继续跟随', 'Resume'],
    following: ['六轴跟随中，暂停可保持当前位置，停止可释放控制。',
                'Following 1:1. Pause to hold position or stop to release control.'],
    unsupported: ['当前控制器不支持直跟，请检查网页与控制器是否匹配。',
                  'Direct following is unavailable. Check that the web app and controller are compatible.'],
    requiresMit: ['真机直跟需要 RS 控制器使用 MIT 模式。', 'Hardware follow requires an RS controller in MIT mode.'],
    noSample: ['采样中断', 'Samples stalled'],
    lastFault: ['上次故障', 'Last fault'],
    stop: ['停止并释放控制', 'Stop and release control'],
    tip: ['扫描 ROS 主机的串口。连接预览后解锁主臂、摆好零位，再确认校准；默认相对跟随。',
          'Scan ports on the ROS host. Preview, unlock and align the leader, then confirm zero. Relative follow is the default.'],
    waiting: ['等待 ROS 主臂服务', 'Waiting for ROS leader service'],
    stale: ['主臂状态已过期；请检查 ROS 连接', 'Leader status is stale; check ROS connection'],
    lock: ['先打开 ROS 控制锁', 'Enable the ROS control lock first'],
    readyLock: ['主臂已校准。打开 ROS 控制锁后，点「跟随模式」开始跟随。', 'Calibrated. Enable the ROS control lock, then select Follow mode.'],
    zeroStep: ['摆好主臂零位并闭合夹爪，勾选确认后点「确认并设置主臂零位」。',
               'Align the leader at zero and close the gripper. Check the confirmation box, then set leader zero.'],
    pending: ['正在处理…', 'Working…'],
    unknown: ['操作结果待确认；已停止心跳，等待控制器超时保持',
              'Result unconfirmed; heartbeat stopped, waiting for controller hold'],
    owned: ['另一页面正在控制主臂', 'Another page owns the leader session'],
    partial: ['不完整', 'Incomplete'], full: ['完整 Leader', 'Complete leader'],
    missing: ['未发现串口；检查 USB 透传和权限，也可手动填端口',
              'No ports found; check USB passthrough/permissions, or enter a port manually'],
    error: ['操作失败：', 'Operation failed: '],
    states: {
      DISCONNECTED: ['未连接', 'Disconnected'], CONNECTING: ['连接中', 'Connecting'],
      CALIBRATING: ['处理中', 'Preparing'], PREVIEW: ['已连接 · 预览', 'Connected · Preview'],
      UNLOCKED: ['已解锁 · 待校准', 'Unlocked · Set zero'],
      READY: ['已就绪', 'Ready'], FOLLOWING: ['跟随中', 'Following'], PAUSED: ['已暂停', 'Paused'], FAULT: ['故障', 'Fault']
    }
  };
  let status = null;
  let statusAt = 0;
  let session = '';
  let busy = false;
  let heartbeatBusy = false;
  let generation = 0;
  let message = '';
  let messageUntil = 0;
  const language = () => window.rebotI18n?.getLang() === 'en' ? 1 : 0;
  const t = (key) => words[key][language()];
  const active = () => Boolean(session || status?.session_id);
  const ours = () => Boolean(session && session === status?.session_id);
  const fresh = () => client.connected && statusAt && Date.now() - statusAt < 1200;
  const inRos = () => !window.reBotControlMode || window.reBotControlMode.is('ros');
  // Retain only the first reason for the latest incident in this tab. Never
  // persist the session ID, measured angles or commands from LeaderStatus.
  let lastFault = null;
  let faultKey;
  function loadLastFault() {
    let host = '';
    try { host = new URL(client.url).host; } catch {}
    const key = 'rebotarm.leader.fault:' + host + topic;
    if (key === faultKey) return;
    faultKey = key;
    status = null;
    statusAt = 0;
    lastFault = null;
    try {
      const saved = JSON.parse(window.sessionStorage.getItem(key));
      if (typeof saved?.time === 'string' && typeof saved.reason === 'string') lastFault = saved;
    } catch {}
  }
  loadLastFault();

  const notices = new Map([
    ['Connect ROS, then scan for Arm102 leader', '连接 ROS 后扫描 Arm102 主臂。'],
    ['Scan complete; select a full leader (servo IDs 0–6)', '扫描完成，请选择舵机 ID 0–6 齐全的主臂。'],
    ['Read-only preview; confirm zero to unlock/calibrate leader before following', '正在预览。请解锁主臂，摆好零位并闭合夹爪后再校准。'],
    ['Leader unlocked; position it at reference zero, close gripper, then confirm zero', '主臂已解锁。请摆好零位，闭合夹爪后确认零位。'],
    ['Leader ready; begin with relative follow', '主臂已就绪，建议先用相对跟随。'],
    ['Paused: follower holds its current pose', '已暂停，从臂保持当前位置。'],
    ['Stopped: follower holds its current pose', '已停止跟随并释放控制，从臂保持当前位置。'],
    ['Leader disconnected', '主臂已断开。'],
    ['Speed-limited joint follow; pause to hold, stop to release control', '六轴限速跟随中，暂停可保持当前位置，停止可释放控制。'],
    ['leader sample timed out', '主臂采样超时，已停止跟随。请检查 USB 和串口，再重新校准。'],
    ['leader angle jumped >25 degrees; recheck zero and reconnect', '主臂相邻两帧的角度变化超过 25°，已停止跟随。请检查采样和零位，再重新连接。'],
    ['follower feedback timed out', '从臂反馈超时，已停止跟随。请检查从臂连接。'],
    ['direct leader target jumped; check alignment', '旧版控制器因两次发送的角度差超过 8.59° 停止直跟。'],
    ['direct follower tracking error; check arm and feedback', '主从臂偏差过大，已停止直跟。请检查从臂和反馈。'],
    ['stale or out-of-order direct leader sample', '主臂采样过期或乱序，请检查串口和采样频率。'],
    ['follower feedback is stale', '从臂反馈已过期，请检查 CAN 连接和控制器状态。'],
    ['browser heartbeat timed out', '网页心跳超时，已停止跟随。请检查连接并重新校准。'],
    ['leader is uncalibrated or its samples are stale', '请检查主臂校准和实时采样。'],
    ['absolute poses differ; align arms or use relative follow', '主从臂姿态不一致，请先对齐或改用相对跟随。']
  ]);
  const notice = text => {
    // The running controller can include a revision in its status message.
    if (/^(?:Direct|Enhanced) 1:1 joint follow(?: v[0-9]+)?; pause to hold, stop to release control$/.test(text)) {
      return t('following');
    }
    if (text === 'unsupported leader operation: ' + startOperation) return t('unsupported');
    if (text === 'enhanced follow requires an RS MIT follower') return t('requiresMit');
    if (language()) return text;
    const step = /^direct leader target jumped; check alignment \((J[1-6]): (-?[\d.]+) to (-?[\d.]+) deg, limit ([\d.]+) deg\)$/.exec(text);
    if (step) return `旧版控制器因 ${step[1]} 指令跳变停止直跟。上次发送 ${step[2]}°，新目标 ${step[3]}°，旧阈值 ${step[4]}°。`;
    if (text?.startsWith('direct follower feedback unavailable:')) {
      return '从臂电机报错或反馈无效，已停止直跟。请检查从臂和 CAN 连接。' + text.slice(text.indexOf(':') + 1);
    }
    const loss = /^servo (\d+) lost \d+ consecutive responses$/.exec(text);
    if (loss) return `主臂舵机 ID ${loss[1]} 未回包，请检查主臂供电和连接。`;
    return notices.get(text) || text;
  };

  function updateLabels() {
    card.querySelectorAll('[data-leader-text]').forEach((element) => {
      element.textContent = t(element.dataset.leaderText);
    });
    scannedDevices.forEach((device, index) => {
      deviceList.options[index].textContent = [device.port, device.description,
        t(device.complete ? 'full' : 'partial'), device.error].filter(Boolean).join(' · ');
    });
    deviceList.title = deviceList.selectedOptions[0]?.textContent || '';
    // Renaming an option in place does not refresh its selectedcontent clone.
    deviceList.querySelector('selectedcontent')?.replaceChildren(deviceList.title);
  }

  function render() {
    const unlocked = status?.state === 'PREVIEW' && status.message?.startsWith('Leader unlocked;');
    const phase = unlocked ? 'UNLOCKED' : status?.state;
    $('status').textContent = fresh()
      ? (words.states[phase]?.[language()] || phase) : t('waiting');
    $('tip').textContent = t(fresh() && unlocked ? 'zeroStep'
      : fresh() && phase === 'READY' && !controlLock?.checked ? 'readyLock' : 'tip');
    if (!busy && Date.now() > messageUntil) message = '';
    // A driver fault must immediately replace any cached start confirmation.
    const feedback = fresh() ? notice(status.message) : (statusAt ? t('stale') : t('waiting'));
    $('message').textContent = fresh() && status.state === 'FAULT' ? feedback : (notice(message) || feedback);
    const occupied = active();
    const history = $('last-fault');
    // An older cached page may not have the history row yet.
    if (history) {
      history.hidden = !lastFault || occupied || (fresh() && phase === 'FAULT');
      if (!history.hidden) {
        history.textContent = [t('lastFault'), lastFault.time, notice(lastFault.reason)].join(' · ');
      }
    }
    const connected = Boolean(status?.port) && status?.state !== 'DISCONNECTED';
    $('scan').disabled = busy || !client.connected || connected || occupied;
    $('connect').disabled = busy || !client.connected || occupied || (connected && status.state !== 'FAULT') || !inRos();
    $('calibrate').disabled = busy || !fresh() || !connected || occupied || !$('zero').checked;
    $('unlock').disabled = busy || !fresh() || !connected || occupied || unlocked;
    $('disconnect').disabled = busy || !client.connected || !connected || (occupied && !ours());
    const ready = fresh() && status.calibrated && status.sample_age >= 0 &&
      status.sample_age < 0.03 && inRos() && controlLock?.checked;
    $('start').disabled = busy || !ready || occupied;
    $('pause').disabled = busy || !fresh() || !ours() || !status.following;
    $('resume').disabled = busy || !ready || !ours() || !status.paused;
    $('stop').disabled = busy || !client.connected || !session;
    ['port', 'absolute', 'gripper', 'zero'].forEach((id) => { $(id).disabled = busy || occupied; });
    deviceList.disabled = busy || occupied || !scannedDevices.length;
    const values = status?.angles_deg || [];
    $('angles').textContent = values.length === 7 ? values.map((v, i) =>
      (i < 6 ? 'J' + (i + 1) : 'G') + ': ' + Number(v).toFixed(1) + '°').join('  ') : 'J1–J6 / G: —';
    const age = fresh() ? status.sample_age : -1;
    const rate = age >= 0.1 ? t('noSample') : `${Number(status?.sample_hz).toFixed(1)} Hz`;
    $('rate').textContent = age >= 0 ? `${rate} · ${Math.round(age * 1000)} ms` : '—';
    window.reBotLeaderActive = occupied;
    model?.update(status, fresh(), inRos());
    if (status?.session_id && !ours()) $('message').textContent = t('owned');
  }

  async function call(operation, args) {
    const result = await client.callService(service, 'rebotarm_msgs/srv/LeaderControl', {
      operation, port: $('port').value.trim(), session_id: session,
      speed: 0, follow_gripper: $('gripper').checked,
      absolute: $('absolute').checked, confirm_zero: $('zero').checked, ...args
    }, { timeoutMs: operation === 'scan' ? 35000 : 8000, retryOnTimeout: false });
    if (!result.success) throw Object.assign(new Error(notice(result.message) || operation + ' failed'), { rejected: true });
    return result;
  }

  async function perform(operation) {
    if (busy) return;
    if ((operation === 'start' || operation === 'resume') && !controlLock?.checked) {
      message = t('lock'); render(); return;
    }
    if (operation === 'calibrate' && !$('zero').checked) return;
    if (operation === 'start') {
      if (window.rebotHandFollow?.getState().mode && window.rebotHandFollow.getState().mode !== 'off') {
        message = language() ? 'Stop hand following before starting the leader' : '请先关闭手势跟随，再启动主臂';
        messageUntil = Date.now() + 8000; render(); return;
      }
      window.reBotSim?.stopMotion?.();
      window.dispatchEvent(new CustomEvent('rebot-leader-starting'));
    }
    const requestGeneration = generation;
    busy = true; message = t('pending'); render();
    try {
      const result = await call(operation === 'start' ? startOperation : operation);
      if (requestGeneration !== generation || !inRos()) {
        if (result.session_id && client.connected) {
          await call('stop', { session_id: result.session_id });
        }
        return;
      }
      if (operation === 'start' || operation === 'resume') session = result.session_id;
      if (operation === 'stop' || operation === 'disconnect') session = '';
      if (['connect', 'unlock', 'calibrate', 'disconnect'].includes(operation)) $('zero').checked = false;
      if (operation === 'scan') {
        scannedDevices = result.devices || [];
        deviceList.options.length = 0;
        if (scannedDevices.length) {
          deviceList.append(...scannedDevices.map((device) => new Option('', device.port)));
          $('port').value = deviceList.value;
        } else {
          emptyDevice.dataset.leaderText = 'noDevices';
          deviceList.append(emptyDevice);
          message = t('missing');
        }
        updateLabels();
      }
      if (!message || message === t('pending')) message = result.message;
    } catch (error) {
      message = t('error') + error.message;
      if ((operation === 'start' && !error.rejected) || ['resume', 'stop', 'disconnect'].includes(operation)) {
        session = ''; message += ' · ' + t('unknown');
      }
    } finally {
      messageUntil = Date.now() + 8000;
      busy = false; render();
    }
  }

  client.subscribe(topic, 'rebotarm_msgs/msg/LeaderStatus', (value) => {
    if (value.state === 'FAULT' && status?.state !== 'FAULT' && value.message &&
        (status || value.message !== lastFault?.reason)) {
      lastFault = { time: new Date().toLocaleTimeString([], { hour12: false }), reason: value.message };
      try { window.sessionStorage.setItem(faultKey, JSON.stringify(lastFault)); } catch {}
    }
    // A READY message queued before start can arrive just after the service
    // reply. Do not drop a new token before its first matching status.
    if (session && !value.session_id && (ours() || value.state === 'FAULT')) session = '';
    status = value; statusAt = Date.now();
    render();
  }, { throttleRate: 0, queueLength: 1 });
  client.addEventListener('status', (event) => {
    loadLastFault();
    if (event.detail?.state !== 'open') {
      generation++; session = ''; statusAt = 0;
      // The controller's heartbeat watchdog ends the previous page session.
    }
    render();
  });
  for (const operation of ['scan', 'connect', 'unlock', 'calibrate', 'disconnect', 'start', 'pause', 'resume', 'stop']) {
    $(operation).addEventListener('click', () => void perform(operation));
  }
  deviceList.addEventListener('change', () => {
    $('port').value = deviceList.value;
    deviceList.title = deviceList.selectedOptions[0]?.textContent || '';
  });
  $('zero').addEventListener('change', render);
  const endSession = () => {
    generation++;
    if (!session) { render(); return; }
    const old = session;
    session = '';
    if (client.connected) void call('stop', { session_id: old }).catch((error) => {
      message = t('error') + error.message + ' · ' + t('unknown');
      messageUntil = Date.now() + 8000; render();
    });
    render();
  };
  controlLock?.addEventListener('change', () => { if (!controlLock.checked) endSession(); render(); });
  window.addEventListener('rebot-control-mode-change', (event) => {
    if (event.detail.mode !== 'ros') endSession();
    render();
  });
  window.addEventListener('pagehide', endSession);
  window.rebotI18n?.onLangChange(() => { updateLabels(); render(); });
  updateLabels();
  window.reBotLeader = { stop: endSession, owned: active };
  setInterval(async () => {
    render();
    if (!session || !client.connected || !fresh() || !inRos() || !controlLock?.checked || heartbeatBusy) return;
    heartbeatBusy = true;
    const heartbeatSession = session;
    try { await call('heartbeat'); } catch (error) {
      if (session === heartbeatSession) {
        session = ''; message = t('error') + error.message;
        messageUntil = Date.now() + 8000;
      }
    } finally { heartbeatBusy = false; render(); }
  }, 250);
  render();
})();
