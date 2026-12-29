"""Offline integration check: source scripts/rs_env.sh, then run this file with Playwright.

All browser traffic is intercepted. The camera, joint samples, controller and
WebSocket live in memory. The page calls the real vision callback, not ROS.
"""
import argparse
from dataclasses import replace
from base64 import b64encode
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from urllib.parse import urlsplit

import cv2
import numpy as np
from playwright.sync_api import expect, sync_playwright
from rclpy.serialization import deserialize_message, serialize_message
from rebotarm_msgs.srv import WristVision
from rosbridge_library.internal.message_conversion import extract_values, populate_instance
from rebotarmcontroller.wrist.calibration import transform
from rebotarmcontroller.wrist.planning import Arm

PUBLIC = Path(__file__).resolve().parents[1] / 'public'
sys.path.insert(0, str(PUBLIC.parents[1] / 'rebotarm_ros2_RS/src/rebotarmcontroller/test'))
from test_wrist_storage import BLOCKS, DEST, Rig, START, VIEW  # noqa: E402
from test_wrist_depth import DepthRig, REFERENCE  # noqa: E402


SOCKET = """
localStorage.setItem('rebotarm.rs.ros.target', 'hardware');
localStorage.setItem('rebotarm.ros.url', 'ws://offline.test:9090');
window.rig = { q: VIEW, width: .098, grip: .035, actions: [], fingers: [], calls: [], errors: [],
  gravity: false, gravityCommands: [], placed: 0 };
window.reBotSim = {
  onCommand() {}, setHardwareFeedbackDriven() {}, getAngles() { return {}; },
  setRosMotionActive() {}, setAngles() {}, setGripperWidth() {}, setGhostVisible() {}
};
const ns = '/rebot_arm_rs/';
const topic = ns + 'cameras/usb_d1/image_raw/compressed';
const devices = [{ device: '/dev/offline', name: window.mockDepth ? 'D435i · 离线测试' : 'USB test',
  rgbd: window.mockDepth, internal: false, slot: 'camera', topic }];
window.WebSocket = class extends EventTarget {
  static OPEN = 1;
  static CONNECTING = 0;
  constructor() {
    super();
    this.readyState = 0;
    this.topics = new Set();
    this.timer = setInterval(() => this.feedback(), 40);
    queueMicrotask(() => { this.readyState = 1; this.dispatchEvent(new Event('open')); });
  }
  receive(data) {
    this.dispatchEvent(new MessageEvent('message', { data: JSON.stringify(data) }));
  }
  feedback() {
    for (const path of this.topics) {
      let msg;
      if (window.cameraOnly && path !== ns + 'cameras' && !path.endsWith('/compressed')) continue;
      if (path === ns + 'cameras') msg = { data: JSON.stringify(rig.unplugged ? [] : devices) };
      if (path === ns + 'joint_states') msg = {
        name: [...rig.q.map((_,i) => 'joint' + (i+1)), 'gripper_joint1', 'gripper_joint2'],
        position: [...rig.q, rig.width/2, rig.width/2]
      };
      if (path === ns + 'gripper/state') msg = { position: rig.width*50, velocity: 0,
        status_code: rig.gripperFault ? 1 : 0 };
      if (path === ns + 'arm_status' && !rig.pauseStatus) msg = { enabled: !!rig.enabled, mode: 'mit',
        state_machine: rig.gravity ? 'GRAVITY_COMP' : rig.travelling ? 'TRAJ_RUNNING' : 'IDLE', control_loop_active: true,
        error_codes: [], per_joint_status_code: rig.fault ? [0,0,0,0,0,1] :
          rig.base64Status ? 'AAAAAAAA' : [0,0,0,0,0,0] };
      // The real controller sends ArmStatus on changes and service calls.
      if ((window.mockGravity || window.mockSweep) && msg && path === ns + 'arm_status') {
        const status = JSON.stringify(msg);
        if (this.lastStatus === status) continue;
        this.lastStatus = status;
      }
      if (path.endsWith('/compressed')) msg = { data: rig.jpeg, format: 'jpeg' };
      if (msg) this.receive({ op: 'publish', topic: path, msg });
    }
  }
  async send(raw) {
    const v = JSON.parse(raw);
    const id = v.id;
    if (v.op === 'subscribe') this.topics.add(v.topic);
    if (v.op === 'call_service') {
      let values = {topics: [], services: []};
      if (v.service === ns + 'vision/wrist') {
        rig.calls.push(v.args.operation);
        if (rig.holdSample && v.args.operation === 'sample') {
          await new Promise(resolve => rig.finishSample = resolve);
        }
        values = await wrist(v.args, rig.q, rig.placed, window.cameraOnly);
        if (window.mockSweep && values.success) {
          if (v.args.operation === 'sweep_preview') rig.route = JSON.parse(values.data_json).route;
          if (v.args.operation === 'sweep_capture') {
            (rig.captures ??= []).push(v.args.target_index);
            if (rig.delayView === v.args.target_index) await new Promise(resolve => rig.reply = resolve);
          }
        }
        if (rig.legacy && values.success) {
          const data = JSON.parse(values.data_json);
          delete data.sample_revision;
          delete data.samples_invalid;
          values.data_json = JSON.stringify(data);
        }
        if (values.success && v.args.operation === 'storage_release') rig.release = true;
        if (values.success && v.args.operation === 'storage_scan') {
          rig.grip = JSON.parse(values.data_json).plan?.width_m;
        }
      } else if (window.mockGravity && v.service === '/rosapi/services') {
        values.services = ['start', 'status', 'stop'].map(op => ns + 'gravity_compensation/' + op);
      } else if (window.mockSweep && v.service === '/rosapi/services') {
        values.services = [ns + 'gripper/assist/status'];
      } else if (window.mockSweep && v.service === ns + 'gripper/assist/status') {
        values = { success: false, message: 'gripper position hold active' };
      } else if (v.service === ns + 'gravity_compensation/status') {
        this.lastStatus = null;
        values = { success: rig.gravity };
      } else if ([ns + 'gravity_compensation/start', ns + 'gravity_compensation/stop'].includes(v.service)) {
        const command = v.service.split('/').at(-1);
        rig.gravityCommands.push(command);
        if (!rig.rejectGravity && !rig.ignoreGravity) rig.gravity = command === 'start';
        // Cover both possible orders of status and service response.
        this.lastStatus = null;
        if (command === 'start') this.feedback();
        values = { success: !rig.rejectGravity };
      } else if (!v.service.startsWith('/rosapi/')) rig.errors.push(v.service);
      this.receive({ op: 'service_response', id, result: true, values });
    } else if (v.op === 'send_action_goal') {
      if (v.action !== ns + 'follow_joint_trajectory') rig.errors.push(v.action);
      if (rig.holdMotion) {
        rig.travelling = id;
        this.feedback();
        return;
      }
      rig.q = v.args.trajectory.points.at(-1).positions;
      rig.actions.push(rig.q);
      this.receive({ op: 'action_result', result: true, id, status: 4, values: {error_code: 0} });
    } else if (v.op === 'cancel_action_goal' && id === rig.travelling) {
      rig.cancelled = id;
      rig.travelling = null;
      this.feedback();
      this.receive({ op: 'action_result', result: false, id, status: 5, values: {error_code: -1} });
    } else if (v.op === 'publish') {
      if (v.topic !== ns + 'gripper/cmd/mit') rig.errors.push(v.topic);
      const goal = v.msg.pos / 50;
      if (rig.release && goal > rig.grip) {
        rig.release = false;
        rig.placed++;
      }
      rig.width = goal < rig.grip ? rig.grip : goal;
      rig.fingers.push(goal);
    }
  }
  close() {
    clearInterval(this.timer);
    this.readyState = 3;
    this.dispatchEvent(new Event('close'));
  }
};
"""


def check_gravity(page, rig, open_vision):
    """Actual hotkeys, mode feedback and saved samples with no external transports."""
    button = page.locator('#he-gravity')
    hint = page.locator('#he-gravity-hint')
    count = page.locator('#he-count')
    sample = page.locator('#he-sample')
    summary = page.locator('#he-calibration summary')

    def calls():
        return page.evaluate('rig.calls.filter(op => op === "sample").length')

    rig.board = True
    expect(page.locator('#he-badge')).to_have_text('已标定')
    summary.click()
    expect(button).to_be_disabled()
    expect(hint).to_contain_text('允许网页控制')
    page.click('#tab-control')
    page.check('#ros-control-enable')
    page.click('#tab-vision')
    expect(button).to_be_disabled()
    page.evaluate('rig.enabled = true; rig.fault = true')
    expect(hint).to_contain_text('等待真机')
    expect(button).to_be_disabled()
    page.evaluate('rig.fault = false; window.reBotLeaderActive = true')
    expect(hint).to_contain_text('遥操作')
    expect(button).to_be_disabled()
    page.evaluate('window.reBotLeaderActive = false; rig.gripperFault = true')
    expect(hint).to_contain_text('等待真机')
    expect(button).to_be_disabled()
    page.evaluate('rig.gripperFault = false; rig.rejectGravity = true; rig.base64Status = true')
    expect(button).to_be_enabled()
    button.click()
    expect(hint).to_contain_text('未确认')
    expect(page.locator('#he-space')).to_be_hidden()
    page.keyboard.press('Space')
    assert calls() == 0
    assert page.evaluate('rig.gravityCommands') == ['start']

    # A successful service reply without a matching ArmStatus cannot arm Space.
    page.evaluate('rig.rejectGravity = false; rig.ignoreGravity = true')
    button.press('Enter')
    expect(button).to_have_text('正在开启重力补偿…')
    expect(button).to_be_disabled()
    page.keyboard.press('Space')
    expect(hint).to_contain_text('未确认')
    expect(page.locator('#he-space')).to_be_hidden()
    assert calls() == 0
    assert page.evaluate('rig.gravityCommands') == ['start', 'start']

    page.evaluate('rig.ignoreGravity = false')
    button.click()
    expect(button).to_have_text('停止重力补偿')
    expect(button).to_have_attribute('aria-pressed', 'true')
    expect(sample).to_have_attribute('aria-keyshortcuts', 'Space')
    expect(page.locator('#he-space')).to_be_visible()
    assert page.evaluate('rig.gravityCommands') == ['start'] * 3

    # Hold the first response. Auto-repeat and another press cannot queue samples.
    page.evaluate('rig.holdSample = true')
    page.keyboard.down('Space')
    page.keyboard.down('Space')
    page.keyboard.up('Space')
    page.keyboard.press('Space')
    assert calls() == 1
    expect(button).to_be_enabled()
    page.evaluate('rig.holdSample = false; rig.finishSample()')
    expect(count).to_have_text('1 / 12')
    expect(page.locator('#he-cal-message')).to_contain_text('已自动保存')
    page.keyboard.press('Space')
    expect(page.locator('#he-cal-message')).to_contain_text('姿态重复')
    expect(count).to_have_text('1 / 12')
    page.evaluate('rig.q = [-.261, 1.216, 1.301, -1.209, .015, 1.094]')
    page.keyboard.press('Space')
    expect(count).to_have_text('2 / 12')
    for key in ['Shift+Space', 'Alt+Space', 'Control+Space', 'Meta+Space']:
        page.keyboard.press(key)
    page.evaluate("""() => {
      for (const opt of [{isComposing:true}, {repeat:true}]) {
        document.body.dispatchEvent(new KeyboardEvent('keydown', {code:'Space', bubbles:true, ...opt}));
      }
    }""")
    page.locator('#ros-help-dialog').evaluate('el => el.showModal()')
    page.evaluate("document.body.dispatchEvent(new KeyboardEvent('keydown', {code:'Space', bubbles:true}))")
    page.locator('#ros-help-dialog').evaluate('el => el.close()')
    page.evaluate('rig.fault = true')
    expect(page.locator('#he-space')).to_be_hidden()
    expect(button).to_be_enabled()
    sample.press('Space')
    page.evaluate('rig.fault = false')
    expect(page.locator('#he-space')).to_be_visible()
    # Topic dropout even though joints, image and gravity status service are still live.
    page.evaluate('rig.pauseStatus = true')
    expect(page.locator('#he-space')).to_be_hidden()
    expect(button).to_be_enabled()
    sample.press('Space')
    page.evaluate('rig.pauseStatus = false')
    expect(page.locator('#he-space')).to_be_visible()
    assert calls() == 3
    summary.click()
    summary.blur()
    page.keyboard.press('Space')
    summary.click()
    page.click('#tab-control')
    page.locator('#tab-control').blur()
    page.keyboard.press('Space')
    page.click('#tab-vision')
    assert calls() == 3
    page.click('#he-undo')
    expect(count).to_have_text('1 / 12')
    page.click('#he-undo')
    expect(count).to_have_text('0 / 12')
    page.locator('#he-square').focus()
    page.keyboard.press('Space')
    assert calls() == 3
    page.locator('#he-square').blur()
    page.keyboard.press('Space')
    expect(count).to_have_text('1 / 12')
    for width, height, lang, theme in [(320, 667, 'en', 'dark'), (390, 844, 'zh', 'light')]:
        page.set_viewport_size({'width': width, 'height': height})
        page.evaluate('([l,t]) => {rebotI18n.setLang(l);document.documentElement.dataset.theme=t}', [lang, theme])
        expect(button).to_contain_text('Stop' if lang == 'en' else '停止')
        for selector in ['#he-gravity', '#he-sample', '#he-calibration', '#pane-vision']:
            assert page.locator(selector).evaluate('el => el.scrollWidth <= el.clientWidth + 1'), selector
    page.set_viewport_size({'width': 1440, 'height': 960})
    page.evaluate('rig.unplugged = true')
    expect(page.locator('#he-badge')).to_have_text('等待重连')
    expect(page.locator('#he-space')).to_be_hidden()
    page.keyboard.press('Space')
    assert calls() == 4
    rig.camera.instance_id += 1
    page.evaluate('rig.unplugged = false')
    expect(page.locator('#he-cal-message')).to_contain_text('已恢复上次采样')
    expect(page.locator('#he-space')).to_be_visible()
    expect(count).to_have_text('1 / 12')
    assert page.evaluate('rig.gravityCommands') == ['start'] * 3
    page.evaluate('rig.unplugged = true')
    expect(page.locator('#he-space')).to_be_hidden()
    page.click('#tab-control')
    page.uncheck('#ros-control-enable')
    page.click('#tab-vision')
    expect(button).to_be_enabled()
    page.evaluate('rig.rejectGravity = true')
    button.click()
    expect(hint).to_contain_text('未确认')
    expect(button).to_have_text('停止重力补偿')
    page.keyboard.press('Space')
    assert calls() == 4
    assert page.evaluate('rig.gravityCommands') == ['start'] * 3 + ['stop']
    page.evaluate('rig.rejectGravity = false')
    button.click()
    expect(hint).to_contain_text('保持当前位置')
    expect(button).to_have_attribute('aria-pressed', 'false')
    expect(page.locator('#he-space')).to_be_hidden()
    assert page.evaluate('rig.gravityCommands') == ['start'] * 3 + ['stop'] * 2
    page.evaluate('rig.unplugged = false')
    expect(page.locator('#he-badge')).to_have_text('采集中')
    expect(count).to_have_text('1 / 12')
    assert not page.evaluate('rig.actions.length + rig.fingers.length')
    assert not page.evaluate('rig.errors')

    # A reload loses the web control grant. Re-read the controller and stored
    # samples without changing modes, then resume from a different pose.
    page.click('#tab-control')
    page.check('#ros-control-enable')
    page.click('#tab-vision')
    button.click()
    expect(page.locator('#he-space')).to_be_visible()
    assert page.evaluate('rig.gravity')
    page.reload()
    page.evaluate('rig.enabled = rig.gravity = true')
    open_vision()
    expect(button).to_have_text('停止重力补偿')
    expect(page.locator('#he-cal-message')).to_contain_text('已恢复上次采样')
    expect(count).to_have_text('1 / 12')
    expect(page.locator('#he-space')).to_be_hidden()
    sample.press('Space')
    assert calls() == 0
    page.click('#tab-control')
    page.check('#ros-control-enable')
    page.click('#tab-vision')
    expect(page.locator('#he-space')).to_be_visible()
    expect(page.locator('#tab-vision')).to_be_focused()
    page.keyboard.press('Space')
    expect(count).to_have_text('2 / 12')
    assert calls() == 1
    assert not page.evaluate('rig.gravityCommands.length + rig.actions.length + rig.fingers.length')
    page.evaluate('reBotRos.socket.close()')
    expect(hint).to_contain_text('无法确认重力补偿是否停止')
    expect(button).to_be_disabled()
    expect(page.locator('#he-space')).to_be_hidden()
    page.keyboard.press('Space')
    assert calls() == 1
    assert not page.evaluate('rig.errors')


def check_sweep(page, rig):
    """Five real ray-cast views, with only the in-memory transport moving."""
    preview = page.locator('#he-sweep-preview')
    start = page.locator('#he-sweep-start')
    stop = page.locator('#he-sweep-stop')
    ack = page.locator('#he-sweep-ack')
    progress = page.locator('#he-sweep-progress')
    views = page.locator('#he-sweep-views button')
    stats = page.locator('#he-depth-stats')

    def review():
        preview.click()
        expect(ack).to_be_visible(timeout=15000)
        expect(ack).not_to_be_checked()
        expect(start).to_be_disabled()
        expect(progress).to_contain_text('0 / 5')

    def begin():
        review()
        ack.check()
        expect(start).to_be_enabled()
        start.click()
        expect(stop).to_be_visible()
        expect(page.locator('#he-scan')).to_be_disabled()
        expect(page.locator('#he-mount')).to_be_disabled()

    # A tilted or raised scene can have a high scan route without ever
    # qualifying as a grasp observation. Preview needs no motion grant.
    rig.table = .025
    page.select_option('#he-mount', 'urdf')
    page.evaluate('rig.q = [0, .001, .008, .01, 0, -.05]')
    preview.click()
    expect(page.locator('#he-sweep-message')).to_contain_text('调整起点')
    expect(start).to_be_hidden()
    page.evaluate('q => { rig.q = q; }', VIEW.tolist())
    review()
    expect(ack).to_be_disabled()
    assert page.evaluate('rig.calls.at(-1)') == 'sweep_preview'
    assert not page.evaluate('rig.actions.length + rig.fingers.length + rig.gravityCommands.length')
    page.click('#he-clear')
    page.click('#tab-control')
    page.evaluate('rig.enabled = true')
    page.check('#ros-control-enable')
    page.click('#tab-vision')

    # Expiry after the user has reviewed the route must fail before leaving
    # the centre. No trial run or automatic retry may be sent.
    review()
    ack.check()
    expect(start).to_be_enabled()
    for session in rig.service.sessions.values():
        if session.sweep:
            session.sweep.deadline = 0.
    start.click()
    page.wait_for_function("rig.calls.includes('sweep_capture')")
    expect(stop).to_be_hidden()
    assert not page.evaluate('rig.actions.length')

    # A gripper fault in flight must cancel that exact goal. No subsequent
    # frame, motion, or jaw command should be requested after cancellation.
    page.evaluate('rig.holdMotion = true')
    begin()
    page.wait_for_function('!!rig.travelling')
    moving_id = page.evaluate('rig.travelling')
    page.evaluate('rig.gripperFault = true')
    expect(stop).to_be_hidden()
    assert page.evaluate('rig.cancelled') == moving_id
    assert page.evaluate('rig.captures') == [0]
    assert not page.evaluate('rig.actions.length + rig.fingers.length')
    page.evaluate('rig.gripperFault = rig.holdMotion = false; rig.captures = []')

    # Hold the first side view's successful response. A late response after
    # Stop must not send even a single return-to-centre command.
    page.evaluate('rig.delayView = 1')
    begin()
    page.wait_for_function('typeof rig.reply === "function"', timeout=15000)
    expect(progress).to_contain_text('1 / 5')
    stop.click()
    page.evaluate('rig.reply(); delete rig.delayView')
    expect(stop).to_be_hidden()
    expect(preview).to_be_enabled()
    assert page.evaluate('rig.actions') == [page.evaluate('rig.route[1]')]
    assert page.evaluate('rig.captures') == [0, 1]

    # Reposition the simulated arm by hand and start an entirely new sweep.
    page.evaluate('q => { rig.q = q; rig.actions = []; rig.captures = []; }', VIEW.tolist())
    begin()
    expect(progress).to_contain_text('5 / 5', timeout=32000)
    expect(stop).to_be_hidden(timeout=12000)
    route = page.evaluate('rig.route')
    assert page.evaluate('rig.actions') == [route[i] for i in (1, 0, 2, 0, 3, 0, 4, 0)]
    assert page.evaluate('rig.captures') == list(range(5))
    expect(views).to_have_count(6)
    expect(page.locator('#he-local-cloud')).to_be_visible()
    expect(page.locator('#he-plan')).to_be_disabled()
    expect(page.locator('#he-depth-plan')).to_be_hidden()
    expect(stats).to_contain_text('仅供查看')
    combined = stats.inner_text()
    for index in range(1, 6):
        views.nth(index).click()
        expect(stats).to_contain_text('仅供查看')
        assert stats.inner_text() != combined
    views.first.click()
    expect(stats).to_have_text(combined)
    for width, height, lang, theme in [(320, 667, 'en', 'dark'), (1440, 960, 'zh', 'light')]:
        page.set_viewport_size({'width': width, 'height': height})
        page.evaluate('([l,t]) => {rebotI18n.setLang(l);document.documentElement.dataset.theme=t}', [lang, theme])
        views.last.click()
        assert page.locator('#he-depth').evaluate('el => el.scrollWidth <= el.clientWidth + 1')
        assert page.locator('#he-sweep-views').evaluate('el => el.scrollWidth <= el.clientWidth + 1')
    page.click('#he-clear')
    expect(page.locator('#he-sweep-views')).to_be_hidden()
    expect(page.locator('#he-local')).to_be_hidden()
    assert not page.evaluate('rig.fingers.length + rig.gravityCommands.length + rig.errors.length')
    assert not list(rig.service.profiles.root.glob('*.json'))


def check(browser, root, camera='rgb'):
    arm = Arm()
    rgbd = camera != 'rgb'
    fixed = camera == 'fixed'
    rig = DepthRig(arm, root, fixed=fixed) if rgbd else Rig(arm, root)
    if camera in ('urdf', 'sweep'):
        rig.service.profiles.path(rig.camera.device.key).unlink()
        rig.cal = replace(rig.cal, tcp_camera=arm.d435i_optical)
        rig.objects = [(BLOCKS[0], START[0])]
    if fixed:
        rig.service.profiles.path(rig.camera.device.key).unlink()
        rig.board = True
    page = browser.new_page(locale='zh-CN', viewport={'width': 1440, 'height': 960},
                            reduced_motion='reduce', service_workers='block')
    page.set_default_timeout(8000)
    errors = []
    page.on('pageerror', lambda error: errors.append(str(error)))

    def serve(route):
        path = urlsplit(route.request.url).path
        if path == '/api/llm/hardware-intent' and route.request.method == 'GET':
            return route.fulfill(json={'local_qwen': False})
        if path.startswith('/api/'):
            errors.append(path)
        assets = {'/index.html', '/css/rebot-sim.css', '/css/wrist-vision.css', '/js/i18n.js',
                  '/js/ros/rebot-ros-client.js', '/js/ros/rebot-ros-ui.js', '/js/ros/rebot-wrist-vision.js',
                  '/js/ros/rebot-table-view.js',
                  '/js/control-mode.js', '/js/rebot-llm.js', '/js/rebot-arm-commands.js',
                  '/js/rebot-arm-chat.js', '/js/rebot-arm-plan.js'}
        if path in assets:
            route.fulfill(path=PUBLIC/path.lstrip('/'))
        else:
            route.fulfill(status=204)

    def wrist(args, q, placed, camera_only):
        # Use the installed rosbridge converter and the generated ROS wire
        # types for both directions, with no ROS node or socket.
        msg = WristVision.Request()
        populate_instance(args, msg)
        req = deserialize_message(serialize_message(msg), WristVision.Request)
        if req.operation == 'storage_verify':
            for i in range(placed):
                rig.objects[i] = (BLOCKS[i], DEST[i])
        rig.capture(np.array(q))
        if camera == 'sweep':
            # Rig.capture supplies the six joints. Match each image to the
            # same two-finger opening as the browser's encoder feedback.
            rows = rig.service.feedback.rows
            for i, (stamp, angles, _) in enumerate(rows):
                rows[i] = (stamp, angles, .098)
        if camera_only:
            rig.service.feedback.rows.clear()
        out = rig.service.handle(req, WristVision.Response())
        return extract_values(deserialize_message(serialize_message(out), WristVision.Response))

    page.expose_function('wrist', wrist)
    page.route('**/*', serve)
    page.add_init_script('window.mockDepth = ' + json.dumps(rgbd) + ';' +
                         'window.mockGravity = ' + json.dumps(camera == 'gravity') + ';' +
                         'window.mockSweep = ' + json.dumps(camera == 'sweep') + ';' +
                         'window.cameraOnly = ' + json.dumps(fixed) + ';' +
                         SOCKET.replace('VIEW', json.dumps(VIEW.tolist())))

    def open_vision():
        for script in ['rebot-arm-commands', 'rebot-arm-plan', 'rebot-arm-chat', 'rebot-llm']:
            page.add_script_tag(url='/js/' + script + '.js')
        page.evaluate("document.getElementById('control-panel').inert = false")
        page.evaluate('jpeg => rig.jpeg = jpeg', b64encode(cv2.imencode('.jpg', rig.render(VIEW))[1]).decode())
        page.click('#ros-connect')
        page.wait_for_function('reBotRos.connected')
        expect(page.locator('#ros-control-enable')).not_to_be_checked()
        page.click('#tab-vision')

    page.goto('http://offline.test/index.html')
    open_vision()
    if camera == 'sweep':
        check_sweep(page, rig)
        assert not errors, errors
        page.close()
        return
    if camera == 'urdf':
        page.select_option('#he-mount', 'urdf')
        expect(page.locator('#he-calibration')).to_be_hidden()
        expect(page.locator('#he-storage')).to_be_hidden()
        page.evaluate('window.cameraOnly = true')
        page.click('#he-scan')
        expect(page.locator('#he-local')).to_be_visible()
        expect(page.locator('#he-depth-message')).to_contain_text('局部点云')
        expect(page.locator('#he-plan')).to_be_disabled()
        page.click('#he-top')
        canvas = page.locator('#he-local-cloud')
        def painted():
            return canvas.evaluate('''async el => {
                await new Promise(requestAnimationFrame);
                return el.toDataURL().length;
            }''')
        top = painted()
        page.click('#he-side')
        assert top > 2000 and top != painted()
        small = canvas.bounding_box()['width']
        page.click('#he-enlarge')
        expect(page.locator('#he-local-dialog')).to_be_visible()
        expect(canvas).to_be_focused()
        assert canvas.bounding_box()['width'] > small
        enlarged = painted()
        page.keyboard.press('ArrowRight')
        assert painted() != enlarged
        rotated = painted()
        canvas.hover()
        page.mouse.wheel(0, -120)
        page.wait_for_function('n => document.getElementById("he-local-cloud").toDataURL().length !== n',
                               arg=rotated)
        page.keyboard.press('Escape')
        expect(page.locator('#he-local-dialog')).to_be_hidden()
        expect(page.locator('#he-enlarge')).to_be_focused()
        for width, height, lang, theme in [(320, 667, 'en', 'dark'), (390, 844, 'zh', 'light')]:
            page.set_viewport_size({'width': width, 'height': height})
            page.evaluate('([l,t]) => {rebotI18n.setLang(l);document.documentElement.dataset.theme=t}', [lang, theme])
            page.click('#he-angle')
            assert page.locator('#he-depth').evaluate('el => el.scrollWidth <= el.clientWidth + 1')
            page.click('#he-enlarge')
            assert page.locator('#he-local-dialog').evaluate('el => el.scrollWidth <= el.clientWidth + 1')
            page.click('#he-local-close')
        page.set_viewport_size({'width': 1440, 'height': 960})
        page.click('#he-clear')
        expect(page.locator('#he-local')).to_be_hidden()
        rig.modify = lambda rgb, pair: pair.metres.fill(1.1)
        page.click('#he-scan')
        expect(page.locator('#he-depth-message')).to_contain_text('相机点云')
        expect(page.locator('#he-local')).to_be_visible()
        expect(page.locator('#he-plan')).to_be_disabled()
        assert painted() > 2000
        rig.modify = None
        page.evaluate('window.cameraOnly = false')
        rig.table = .025
        page.click('#he-scan')
        expect(page.locator('#he-depth-stats')).to_contain_text('仅供查看')
        expect(page.locator('#he-plan')).to_be_disabled()
        rig.table = 0.
        page.click('#he-scan')
        expect(page.locator('#he-depth-plan')).to_be_enabled()
        page.click('#he-depth-plan')
        expect(page.locator('#he-reference')).to_be_visible(timeout=20000)
        page.check('#he-ack')
        expect(page.locator('#he-pick')).to_be_disabled()
        page.fill('#he-ref-x', '213')
        page.fill('#he-ref-y', '-120')
        expect(page.locator('#he-ack')).not_to_be_checked()
        page.check('#he-ack')
        expect(page.locator('#he-pick')).to_be_enabled()
        page.click('#he-pick')
        expect(page.locator('#he-message')).to_contain_text('控制')
        page.select_option('#he-mount', 'wrist')
        expect(page.locator('#he-review')).to_be_hidden()
        expect(page.locator('#he-scan')).to_be_disabled()
        assert not page.evaluate('rig.actions.length + rig.fingers.length + rig.gravityCommands.length')
        # Enable only the in-memory feedback simulator above. A bad reference
        # must stop before even the first simulated jaw command.
        page.click('#tab-control')
        page.evaluate('rig.enabled = true')
        page.check('#ros-control-enable')
        page.click('#tab-vision')
        page.select_option('#he-mount', 'urdf')
        for x in ('230', '213'):
            page.click('#he-scan')
            page.click('#he-depth-plan')
            expect(page.locator('#he-review')).to_be_visible(timeout=15000)
            expect(page.locator('#he-ref-x')).to_have_value('')
            page.fill('#he-ref-x', x)
            page.fill('#he-ref-y', '-120')
            page.check('#he-ack')
            page.click('#he-pick')
            if x == '230':
                expect(page.locator('#he-message')).to_contain_text('实测位置与估计值不符')
                assert not page.evaluate('rig.actions.length + rig.fingers.length')
            else:
                expect(page.locator('#he-message')).to_contain_text('已完成抬升', timeout=15000)
                assert page.evaluate('rig.calls.slice(-2)') == ['confirm', 'recheck']
                assert page.evaluate('rig.actions.length') == 3
                assert not page.evaluate('rig.errors.length + rig.gravityCommands.length')
        assert not list(rig.service.profiles.root.glob('*.json'))
        assert not errors, errors
        page.close()
        return
    if camera == 'gravity':
        check_gravity(page, rig, open_vision)
        assert not errors, errors
        page.close()
        return
    if camera == 'wrist':
        # Keep the existing verified profile throughout a new, unfinished run.
        expect(page.locator('#he-badge')).to_have_text('已标定')
        page.click('#he-calibration summary')
        rig.board = True
        # A new web bundle may be served before the camera process is restarted.
        page.evaluate('rig.legacy = true')
        page.click('#he-status')
        expect(page.locator('#he-cal-message')).to_contain_text('旧版相机节点只临时保存样本')
        page.click('#he-sample')
        expect(page.locator('#he-cal-message')).to_contain_text('只保存在旧版相机节点的内存中')
        page.evaluate('rig.legacy = false')
        page.click('#he-reset')
        expect(page.locator('#he-count')).to_have_text('0 / 12')
        page.fill('#he-square', '19.75')
        page.fill('#he-backing', '2.5')
        page.click('#he-sample')
        expect(page.locator('#he-cal-message')).to_contain_text('已自动保存')
        expect(page.locator('#he-count')).to_have_text('1 / 12')
        expect(page.locator('#he-scan')).to_be_disabled()
        assert not page.evaluate('rig.actions.length + rig.fingers.length')
        page.reload()
        open_vision()
        expect(page.locator('#he-cal-message')).to_contain_text('已恢复上次采样')
        expect(page.locator('#he-count')).to_have_text('1 / 12')
        expect(page.locator('#he-square')).to_have_value('19.75')
        expect(page.locator('#he-backing')).to_have_value('2.5')
        expect(page.locator('#he-square')).to_be_disabled()
        page.click('#he-sample')
        expect(page.locator('#he-cal-message')).to_contain_text('姿态重复')
        page.evaluate('rig.q = [-.261, 1.216, 1.301, -1.209, .015, 1.094]')
        page.click('#he-sample')
        expect(page.locator('#he-count')).to_have_text('2 / 12')
        page.evaluate('rig.unplugged = true')
        expect(page.locator('#he-cal-message')).to_contain_text('采样已保存在 ROS 主机')
        expect(page.locator('#he-badge')).to_have_text('等待重连')
        expect(page.locator('#he-count')).to_have_text('2 / 12')
        expect(page.locator('#he-sample')).to_be_disabled()
        expect(page.locator('#he-reset')).to_be_disabled()
        rig.camera.instance_id += 1
        page.evaluate('rig.unplugged = false')
        expect(page.locator('#he-badge')).to_have_text('采集中')
        expect(page.locator('#he-count')).to_have_text('2 / 12')
        page.evaluate("rebotI18n.setLang('en')")
        expect(page.locator('#he-cal-message')).to_contain_text('Samples restored')
        page.evaluate("rebotI18n.setLang('zh')")
        page.click('#he-undo')
        expect(page.locator('#he-count')).to_have_text('1 / 12')
        page.click('#he-status')
        expect(page.locator('#he-cal-message')).to_contain_text('已恢复上次采样')
        page.click('#he-reset')
        expect(page.locator('#he-badge')).to_have_text('已标定')
        expect(page.locator('#he-square')).to_be_enabled()
        expect(page.locator('#he-reset')).to_be_disabled()
        assert not page.evaluate('rig.actions.length + rig.fingers.length')
        rig.board = False
        page.evaluate('q => rig.q = q', VIEW.tolist())
        page.click('#he-calibration summary')
    if fixed:
        page.select_option('#he-mount', 'fixed')
        expect(page.locator('#he-gravity-row')).to_be_hidden()
        expect(page.locator('#he-title')).to_have_text('固定相机标定')
        page.click('#he-check')
        expect(page.locator('#he-board-image')).to_be_visible()
        page.click('#he-read-a')
        expect(page.locator('#he-cal-message')).to_contain_text('需要实时关节反馈')
        expect(page.locator('#he-ax')).to_have_value('')
        page.fill('#he-table-z', '0')
        for key, value in zip(['ax', 'ay', 'bx', 'by', 'cx', 'cy'], REFERENCE):
            page.fill('#he-' + key, str(value))
        page.fill('#he-cx', '255')
        page.click('#he-solve')
        expect(page.locator('#he-cal-message')).to_contain_text('C 点复核')
        page.fill('#he-cx', str(REFERENCE[-2]))
        page.click('#he-solve')
        expect(page.locator('#he-badge')).to_have_text('待复核')
        page.click('#he-verify')
        expect(page.locator('#he-cal-message')).to_contain_text('已复核并保存')
        rig.board = False
        page.click('#he-calibration summary')
    expect(page.locator('#he-badge')).to_have_text('已标定')
    if rgbd:
        rig.objects = list(zip(BLOCKS, START))
        page.evaluate('jpeg => rig.jpeg = jpeg', b64encode(cv2.imencode('.jpg', rig.render(VIEW))[1]).decode())
        page.click('#he-scan')
        items = page.locator('#he-depth-parts button')
        expect(items).to_have_count(3)
        expect(page.locator('#he-depth-stats')).to_contain_text('桌面拟合误差')
        if fixed:
            # Fixed registration and the first scan work without a controller.
            # Path planning and reading the TCP still require measured joints.
            page.locator('#he-depth-plan').click()
            expect(page.locator('#he-depth-message')).to_contain_text('需要实时关节反馈')
            expect(page.locator('#he-review')).to_be_hidden()
            page.evaluate('window.cameraOnly = false')
            page.click('#he-calibration summary')
            page.locator('#he-read-a').click()
            expect(page.locator('#he-ax')).to_have_value('240.0')
            page.click('#he-calibration summary')
            page.click('#he-scan')
            expect(items).to_have_count(3)
        page.select_option('#he-depth-style', 'points')
        page.select_option('#he-depth-style', 'surface')
        assert page.evaluate('rig.calls.at(-1)') == 'depth_scene'
        page.locator('#he-depth-parts [data-color="yellow"]').click()
        expect(page.locator('#he-shape')).to_have_value('cylinder')
        assert 34 < float(page.input_value('#he-width')) < 38
        page.locator('#he-depth-parts [data-color="red"]').click()
        expect(page.locator('#he-color')).to_have_value('red')
        expect(page.locator('#he-shape')).to_have_value('box')
        page.click('#he-depth-plan')
        expect(page.locator('#he-review')).to_be_visible()
        assert page.evaluate('rig.actions.length + rig.fingers.length') == 0
        page.click('#he-clear')
        expect(page.locator('#he-review')).to_be_hidden()
        expect(items).to_have_count(0)
        rig.table = .02
        page.click('#he-scan')
        expect(page.locator('#he-depth-message')).to_contain_text('实测桌面与标定不符')
        expect(page.locator('#he-plan')).to_be_disabled()
        rig.table = 0.
        # A chat scan works before observation/slot teaching, with motion locked.
        scan = page.evaluate('reBotWristStorage.scan()')
        assert scan['ok'] and '识别到 3 件' in scan['text'], scan
        page.locator('#he-depth-parts [data-color="red"]').click()
        page.locator('#he-depth-plan').click()
        expect(page.locator('#he-review')).to_be_visible()
        page.select_option('#he-mount', 'wrist' if fixed else 'fixed')
        expect(page.locator('#he-review')).to_be_hidden()
        expect(items).to_have_count(0)
        expect(page.locator('#he-scan')).to_be_disabled()
        expect(page.locator('#he-cal-message')).to_contain_text('另一种安装方式')
        page.select_option('#he-mount', camera)
        expect(page.locator('#he-badge')).to_have_text('已标定')
        page.click('#he-scan')
        expect(items).to_have_count(3)
        for width, height, lang in [(320, 667, 'en'), (390, 844, 'zh')]:
            page.set_viewport_size({'width': width, 'height': height})
            page.evaluate('lang => rebotI18n.setLang(lang)', lang)
            for selector in ['#he-depth', '#he-depth-parts', '#he-mount-row', '#pane-vision']:
                assert page.locator(selector).evaluate('el => el.scrollWidth <= el.clientWidth+1'), selector
        page.set_viewport_size({'width': 1440, 'height': 960})
    else:
        expect(page.locator('#he-depth')).to_be_hidden()
        expect(page.locator('#he-mount-row')).to_be_hidden()
    page.click('#he-record-view')
    expect(page.locator('#he-view-pose')).to_contain_text('240.0')
    for i, block in enumerate(BLOCKS):
        pose = transform([0., np.pi/2, 0.], [*DEST[i], .058])
        page.evaluate('q => rig.q = q', arm.inverse(VIEW, pose).tolist())
        page.select_option('#he-color', block.color)
        page.select_option('#he-shape', block.shape)
        for key in ['length', 'width', 'height']:
            if key != 'length' or block.shape == 'box':
                page.fill('#he-' + key, str(round(getattr(block, key)*1000)))
        page.click('#he-add-slot')
        expect(page.locator('#he-slots li')).to_have_count(i+1)
    rig.objects = list(zip(BLOCKS, START))
    page.evaluate('jpeg => rig.jpeg = jpeg', b64encode(cv2.imencode('.jpg', rig.render(VIEW))[1]).decode())
    page.evaluate('q => rig.q = q', VIEW.tolist())
    page.click('#he-store-preview')
    expect(page.locator('#he-store-result')).to_contain_text('待收纳 3 件')
    assert page.evaluate('rig.actions.length + rig.fingers.length') == 0
    # Removing a slot takes two clicks. Blurring the first click must cancel.
    remove = page.locator('#he-slots button').last
    remove.click()
    expect(remove).to_have_text('确认移除')
    remove.press('Tab')
    expect(remove).to_have_text('移除')
    for width, height, lang, theme in [(320, 667, 'en', 'dark'), (390, 844, 'zh', 'light')]:
        page.set_viewport_size({'width': width, 'height': height})
        page.evaluate('([lang, theme]) => {rebotI18n.setLang(lang);document.documentElement.dataset.theme=theme}',
                      [lang, theme])
        page.locator('#he-store-preview').scroll_into_view_if_needed()
        expect(page.locator('#he-view-live')).to_be_visible()
        for selector in ['body', '#he-storage', '#he-slots', '#pane-vision']:
            assert page.locator(selector).evaluate('el => el.scrollWidth <= el.clientWidth+1')
    page.set_viewport_size({'width': 1440, 'height': 960})
    # Scanning, teaching and previewing did not need a motion grant.
    expect(page.locator('#ros-control-enable')).not_to_be_checked()
    assert page.evaluate('rig.actions.length + rig.fingers.length') == 0
    page.click('#tab-control')
    page.evaluate('rig.enabled = true')
    page.check('#ros-control-enable')
    page.click('#tab-vision')
    # A supervised return from a different measured posture previews only.
    page.evaluate('rig.q[0] = .16')
    page.check('#he-store-arm')
    page.click('#he-return-view')
    expect(page.locator('#he-store-message')).to_contain_text('预检通过')
    expect(page.locator('#he-store-arm')).not_to_be_checked()
    assert page.evaluate('rig.calls.slice(-2)') == ['storage_view', 'storage_preview']
    assert page.evaluate('rig.actions') == [VIEW.tolist()]
    assert page.evaluate('rig.fingers') == []
    page.check('#he-store-arm')
    expect(page.locator('#he-chat')).to_be_enabled()
    page.click('#he-chat')
    expect(page.locator('#llm-title')).to_have_text('真机助手')
    field = page.locator('#llm-input')
    log = page.locator('#llm-chat-messages')

    def send(text):
        field.fill(text)
        field.press('Enter')

    if rgbd:
        send('扫描桌面')
        expect(log.locator('.llm-message-assistant').last).to_contain_text('视野内识别到 3 件物块')
        expect(log.locator('.llm-message-assistant').last).to_contain_text('XYZ')
        assert page.evaluate('rig.calls.at(-1)') == 'depth_scene'
        assert page.evaluate('rig.actions.length + rig.fingers.length') == 1
    for phrase in ['能不能全部收纳？', '不要把物块都收纳起来', '把红色物块收纳起来', '全部收纳然后回零']:
        send(phrase)
        expect(log.locator('.llm-message-assistant').last).to_contain_text('没有执行动作')
    assert 'storage_begin' not in page.evaluate('rig.calls')
    grant = page.locator('#llm-hardware-enable')
    expect(grant).not_to_be_checked()
    send('全部收纳')
    expect(log.locator('.llm-message-error').last).to_contain_text('允许控制真机')
    assert 'storage_begin' not in page.evaluate('rig.calls')
    grant.check()
    send('帮我把桌子上的物块都收纳起来')
    expect(page.locator('#llm-stop')).to_have_text('停止收纳')
    send('全部收纳')
    expect(field).to_have_value('全部收纳')
    expect(log.locator('.llm-message-loading')).to_have_count(0, timeout=45000)
    assert '已收纳并复核 3 件' in log.locator('.llm-bubble').last.inner_text(), (
        log.locator('.llm-bubble').last.inner_text(), page.evaluate('({...rig, jpeg: null})'), errors)
    assert page.evaluate('rig.actions.length') == 25
    field.press('Enter')
    expect(log.locator('.llm-message-error').last).to_contain_text('本轮真机授权')
    assert page.evaluate('rig.calls.filter(op => op === "storage_begin").length') == 1

    # On a small screen the live feed and Stop must survive switching tabs.
    rig.objects = list(zip(BLOCKS, START))
    page.set_viewport_size({'width': 390, 'height': 844})
    page.click('#tab-vision')
    expect(page.locator('#he-view-live')).to_be_visible()
    page.check('#he-store-arm')
    page.click('#he-chat')
    expect(page.locator('#he-chat-live')).to_be_visible()
    grant.check()
    send('全部收纳')
    expect(page.locator('#llm-stop')).to_be_enabled()
    expect(page.locator('#llm-stop')).to_have_text('停止收纳')
    expect(log.locator('.llm-message-loading')).to_contain_text('1/3')
    page.click('#llm-stop')
    expect(log.locator('.llm-message-error').last).to_contain_text('已停止')
    expect(page.locator('#llm-stop')).to_have_text('结束对话')
    assert page.evaluate('rig.actions.length') == 25
    page.click('#tab-vision')
    page.check('#he-store-arm')
    page.click('#he-chat')
    grant.check()
    send('请帮我把桌面上所有的物块收纳起来。')
    expect(page.locator('#llm-stop')).to_have_text('停止收纳')
    send('停止收纳')
    expect(page.locator('#llm-stop')).to_have_text('结束对话')
    expect(log.locator('.llm-message-user').last).to_have_text('停止收纳')
    assert page.evaluate('rig.actions.length') == 25
    page.click('#tab-vision')
    page.check('#he-store-arm')
    page.click('#he-chat')
    grant.check()
    send('/store all')
    expect(page.locator('#llm-stop')).to_have_text('停止收纳')
    page.evaluate('rig.unplugged = true')
    expect(page.locator('#llm-stop')).to_have_text('结束对话')
    assert page.evaluate('rig.actions.length') == 25
    page.click('#tab-vision')
    expect(page.locator('#he-store-arm')).not_to_be_checked()
    expect(page.locator('#he-store-arm')).to_be_disabled()
    assert not page.evaluate('rig.errors') and not errors, errors
    page.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--camera', choices=['rgb', 'wrist', 'fixed', 'gravity', 'urdf', 'sweep'], default='rgb')
    args = parser.parse_args()
    with sync_playwright() as playwright, TemporaryDirectory() as folder:
        chromium = playwright.chromium.launch()
        check(chromium, Path(folder), args.camera)
        chromium.close()
        if args.camera == 'sweep':
            print('Offline five-view sweep, expiry, cancellation and read-only cloud comparison passed.')
        elif args.camera == 'urdf':
            print('Offline URDF scan, camera-only view, reference gates and simulated pick passed.')
        elif args.camera == 'gravity':
            print('Offline gravity compensation, Space capture and sample recovery passed.')
        else:
            print(f'{args.camera}: Offline teaching, preview, command and verified placements passed.')
