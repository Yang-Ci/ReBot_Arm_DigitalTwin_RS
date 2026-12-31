"""Offline RS hardware chat check with a real browser, URDF and simulated ROS.

Run with Python after sourcing scripts/rs_env.sh. No ROS node is started.
Every HTTP request is served in memory and the page has no real WebSocket.
"""
import argparse
import gzip
import math
from pathlib import Path
import subprocess
from urllib.parse import urlsplit

from playwright.sync_api import expect, sync_playwright

WEB = Path(__file__).resolve().parents[1]
PUBLIC = WEB / 'public'
RS = WEB.parent / 'reBot_Arm_description/RS'
SOCKET = """
localStorage.setItem('rebotarm.rs.ros.target', 'hardware');
localStorage.setItem('rebotarm.ros.url', 'ws://offline.test:9090');
const ns = '/rebot_arm_rs/';
const token = '0123456789abcdef01234567';
window.rig = { q: [0,45,60,-40,0,0].map(d => d*Math.PI/180), width:.04,
  enabled:false, actions:[], cancels:[], pulses:0, errors:[] };
window.WebSocket = class extends EventTarget {
  static OPEN = 1;
  static CONNECTING = 0;
  constructor() {
    super();
    this.readyState = 0;
    this.topics = new Set();
    this.timer = setInterval(() => this.feedback(), 40);
    queueMicrotask(() => {this.readyState = 1; this.dispatchEvent(new Event('open'));});
  }
  receive(data) {
    this.dispatchEvent(new MessageEvent('message', { data: JSON.stringify(data) }));
  }
  feedback() {
    const sample = (topic, msg) => {
      if (this.topics.has(ns + topic)) this.receive({op:'publish',topic:ns + topic,msg});
    };
    if (!rig.stale) {
      const q = rig.partial ? rig.q.slice(0,5) : rig.q;
      sample('joint_states', {name:q.map((_, i) => 'joint'+(i+1)), position:q});
      sample('gripper/state', {position:rig.width*50, velocity:0, status_code:0});
    }
    sample('arm_status', {enabled:rig.enabled, mode:rig.mode || 'mit',
      state_machine:rig.moving ? 'TRAJ_RUNNING' : 'IDLE',
      control_loop_active:!rig.loopOff, error_codes:rig.fault ? ['fault'] : [],
      per_joint_status_code:rig.motorFault ? 'AAEAAAAA' : 'AAAAAAAA'});
    if (this.goal && !rig.silent) {
      this.receive({op:'action_feedback', id:this.goal.id, values:{
        header:{frame_id:token}, actual:{time_from_start:{sec:0,nanosec:100000000}}}});
    }
  }
  send(raw) {
    const v = JSON.parse(raw), id = v.id;
    if (v.op === 'subscribe') this.topics.add(v.topic);
    if (v.op === 'unsubscribe') this.topics.delete(v.topic);
    if (v.op === 'call_service') {
      if (!v.service.startsWith('/rosapi/')) rig.errors.push(v.service);
      this.receive({op:'service_response', id, result:true, values:{topics:[],services:[]}});
    }
    if (v.op === 'send_action_goal') {
      if (v.action !== ns+'assistant/follow_joint_trajectory' || this.goal || !v.feedback)
        rig.errors.push(v.action);
      rig.actions.push(v.args.trajectory);
      if (rig.reject) return this.receive({op:'action_result',id,result:false,
        values:'No action server available'});
      this.goal = v;
    }
    if (v.op === 'publish') {
      if (v.topic !== ns+'assistant/heartbeat' || v.msg.data !== token || !this.goal)
        return rig.errors.push(v.topic);
      rig.pulses++;
      if (rig.moving) return;
      rig.moving = true;
      if (rig.hold) return;
      const goal = this.goal;
      setTimeout(() => {
        if (this.goal !== goal) return;
        const {joint_names,points} = goal.args.trajectory;
        if (!rig.miss) joint_names.forEach((name,i) => {
          const dest = points.at(-1).positions[i];
          if (name === 'gripper') rig.width = dest/50;
          else rig.q[Number(name.at(-1))-1] = dest;
        });
        this.goal = null;
        rig.moving = false;
        this.feedback();
        this.receive({op:'action_result',id:goal.id,status:4,result:true,values:{error_code:0}});
      }, 160);
    }
    if (v.op === 'cancel_action_goal') {
      if (this.goal?.id !== id || v.action !== this.goal.action) rig.errors.push('cancel');
      rig.cancels.push(id);
      this.goal = null;
      rig.moving = false;
      if (!rig.silent) this.receive({op:'action_result',id,status:5,result:true,values:{error_code:-4}});
    }
  }
  close() {
    clearInterval(this.timer);
    this.readyState = 3;
    this.dispatchEvent(new Event('close'));
  }
};
"""


def check(browser, screenshots):
    urdf = RS / 'urdf/reBot_Arm_RS.urdf'
    xml = urdf.read_text().replace('../meshes/', 'package://rebotarm_description/RS/meshes/')
    bundle = gzip.decompress(subprocess.check_output([
        'node', '-e', "require('./mesh-bundle').createBundle(...process.argv.slice(1))()"
        ".then(r=>process.stdout.write(r.data))", str(urdf), str(RS/'meshes/visual')], cwd=WEB))
    page = browser.new_page(locale='zh-CN', viewport={'width': 1440, 'height': 960},
                            reduced_motion='reduce', service_workers='block')
    page.set_default_timeout(8000)
    errors, intents, chats, held = [], [], [], []
    page.on('pageerror', lambda error: errors.append(str(error)))

    def serve(route):
        url = urlsplit(route.request.url)
        path = url.path
        if url.hostname != 'offline.test':
            errors.append(url.hostname)
        elif path == '/api/urdf':
            return route.fulfill(body=xml, content_type='application/xml')
        elif path == '/api/visuals-v1':
            return route.fulfill(body=bundle, content_type='application/octet-stream')
        elif path == '/api/config':
            return route.fulfill(json={'motorbridge': {'defaultUrl': 'ws://offline.test:9002'}})
        elif path == '/api/llm/hardware-chat':
            chats.append(route.request.post_data_json)
            if chats[-1]['text'] == '等一会':
                held.append(route)
                return
            # Even if a model writes a command and returns extra fields,
            # the only permitted response in the UI is inert plain text.
            return route.fulfill(json={'ok': True, 'text': '打开夹爪', 'preview': {'goal': {}},
                                      'events': [{'type': 'tool', 'name': 'move_joints'}]})
        elif path == '/api/llm/hardware-intent':
            if route.request.method == 'GET':
                return route.fulfill(json={'local_qwen': True})
            intents.append(route.request.post_data_json)
            return route.fulfill(json={'ok': True, 'category': 'shift'})
        elif path.startswith('/api/'):
            errors.append(path)
        elif (PUBLIC / path.lstrip('/')).is_file():
            return route.fulfill(path=PUBLIC / path.lstrip('/'))
        route.fulfill(status=204)

    page.route('**/*', serve)
    page.add_init_script(SOCKET)
    page.goto('http://offline.test/index.html')
    try:
        run_checks(page, screenshots, intents, chats, held)
    except Exception as error:
        print('Page errors', errors, error, flush=True)
        print(page.evaluate("""() => [window.reBotAssistantArm?.state(), window.rig.errors,
          document.querySelector('#llm-chat-messages')?.innerText.slice(-280)]"""))
        if screenshots:
            page.screenshot(path=screenshots/'failure.png', timeout=30000)
        raise
    assert not errors and not page.evaluate('rig.errors.length'), (errors, page.evaluate('rig.errors'))
    print('Offline arm chat passed', page.evaluate(
        '({goals:rig.actions.length, cancels:rig.cancels.length, heartbeats:rig.pulses})'))
    page.close()


def run_checks(page, screenshots, intents, chats, held):
    page.wait_for_function("window.reBotSim?.getAssistantModel?.() && window.llmUI", timeout=30000)
    grant = page.locator('#llm-hardware-enable')
    state = page.locator('#llm-hardware-state')
    last = page.locator('#llm-chat-messages > div').last
    confirm = page.locator('.llm-motion-options .primary-btn')

    def send(text):
        page.fill('#llm-input', text)
        page.press('#llm-input', 'Enter')
        page.wait_for_function('!llmUI.busy')

    def snapshot(name):
        if screenshots:
            page.screenshot(path=screenshots / (name + '.png'), timeout=30000)

    page.click('#tab-tools')
    page.click('#llm-start')
    expect(grant).to_be_disabled()
    expect(grant).not_to_be_checked()
    expect(state).to_contain_text('连接 RS 真机')
    send('你好，我是小林')
    expect(last).to_contain_text('打开夹爪')
    expect(last).to_contain_text('仅聊天')
    expect(confirm).to_have_count(0)
    send('我叫什么？')
    assert chats[-1]['history'] == [{'user': '你好，我是小林', 'assistant': '打开夹爪'}]
    assert not page.evaluate('rig.actions.length')
    page.click('#llm-stop')
    page.click('#llm-start')
    send('刚才说了什么？')
    assert chats[-1]['history'] == []
    page.fill('#llm-input', '等一会')
    page.press('#llm-input', 'Enter')
    expect(page.locator('#llm-stop')).to_have_text('停止回复')
    page.click('#llm-stop')
    expect(last).to_contain_text('取消等待')
    held.pop().fulfill(json={'ok': True, 'text': '不会显示'})
    expect(page.locator('#llm-chat-messages')).not_to_contain_text('不会显示')
    page.click('#tab-control')
    page.click('#ros-connect')
    page.wait_for_function('reBotAssistantArm.state().feedback')
    expect(page.locator('#ros-control-enable')).not_to_be_checked()
    page.check('#ros-control-enable')
    page.click('#tab-tools')
    expect(state).to_contain_text('使能')
    page.evaluate('rig.enabled = true')
    expect(grant).to_be_enabled()
    send('机械臂状态')
    expect(last).to_contain_text('40 mm')
    send('J2 转到 50 度')
    expect(last).to_contain_text('尚未授权')
    grant.press('Space')
    expect(grant).to_be_checked()
    expect(page.locator('#llm-hardware-source')).to_contain_text('Qwen')
    send('你能给我讲讲关节角吗？')
    expect(last).to_contain_text('仅聊天')
    expect(confirm).to_have_count(0)
    assert chats[-1]['history'] == [{'user': '刚才说了什么？', 'assistant': '打开夹爪'}]
    assert not page.evaluate('rig.actions.length')
    send('末端向左移动 2 厘米，保持当前朝向')
    expect(confirm).to_be_visible()
    assert not page.evaluate('rig.actions.length')
    snapshot('desktop')
    page.press('#llm-input', 'Escape')
    expect(confirm).to_have_count(0)
    send('J2 转到 50 度')
    expect(last).to_contain_text('45° → 50°')
    confirm.click()
    page.wait_for_function('!llmUI.busy')
    expect(last).to_contain_text('确认到位')
    assert math.isclose(page.evaluate('rig.q[1]'), math.radians(50))
    snapshot('done')
    expect(grant).to_be_checked()
    assert not page.evaluate('reBotSim.isGhostVisible()')
    assert math.isclose(page.evaluate('reBotSim.getAngles().joint2'), math.radians(50))
    assert not page.is_checked('#ros-mirror')

    def execute(text, axes=6):
        count = page.evaluate('rig.actions.length')
        send(text)
        expect(confirm).to_be_visible()
        assert page.evaluate('reBotSim.isGhostVisible()')
        assert page.evaluate('rig.actions.length') == count
        confirm.click()
        page.wait_for_function('!llmUI.busy')
        expect(last).to_contain_text('确认到位')
        expect(grant).to_be_checked()
        assert page.evaluate('rig.actions.length') == count + 1
        path = page.evaluate('rig.actions.at(-1)')
        assert len(path['joint_names']) == axes
        assert len(path['points']) >= 2
        return path

    send('记住当前姿态，命名为拍照位')
    expect(last).to_contain_text('已保存')
    send('姿态列表')
    expect(last).to_contain_text('拍照位')
    path = execute('夹爪再闭合 10 毫米', 1)
    assert path['joint_names'] == ['gripper']
    assert math.isclose(path['points'][-1]['positions'][0], 1.5)
    assert math.isclose(page.evaluate('rig.width'), .03)
    path = execute('回到中位就绪', 7)
    assert path['joint_names'][-1] == 'gripper'
    assert math.isclose(page.evaluate('rig.width'), 0.)
    path = execute('末端向左移动 2 厘米，保持当前朝向')
    assert len(path['points']) > 2
    path = execute('末端绕 Z 轴旋转 5 度')
    assert len(path['points']) > 2
    execute('回到拍照位', 7)
    assert math.isclose(page.evaluate('rig.width'), .04)
    assert math.isclose(page.evaluate('rig.q[1]'), math.radians(50))
    assert not intents
    count = page.evaluate('rig.actions.length')
    page.evaluate('rig.q[0] = .02; reBotRos.socket.feedback()')
    send('回到拍照位')
    expect(confirm).to_be_visible()
    page.evaluate("localStorage.removeItem('rebotarm.rs.customPoses.v1')")
    confirm.click()
    expect(last).to_contain_text('起点')
    assert page.evaluate('rig.actions.length') == count
    page.evaluate('rig.q[0] = 0; reBotRos.socket.feedback()')
    send('请你把末端往上方挪动2厘米吧')
    expect(last).to_contain_text('Qwen')
    page.click('.llm-motion-options button:first-child')
    send('我想让夹爪的开口调成30毫米')  # Wrong classifier response.
    expect(last).to_contain_text('没有执行动作')
    assert intents == [{'text': '请你把末端往上方挪动2厘米吧'}, {'text': '我想让夹爪的开口调成30毫米'}]
    for text in ['不要回零', 'J6 转到 999 度', '末端向前移动200mm', '夹爪张开120毫米', '打开夹爪然后回零']:
        page.evaluate('text => llmUI.handleSend(text)', text)
        expect(confirm).to_have_count(0)
    assert len(intents) == 2
    send('J1 增加 5 度')
    send('确认执行')
    expect(confirm).to_have_count(0)
    send('J1 增加 5 度')
    page.evaluate("""() => {
        const now = performance.now();
        performance.now = () => now + 31000;
        reBotRos.socket.feedback();
        llmUI.armChat.refresh();
        delete performance.now;
        reBotRos.socket.feedback();
    }""")
    expect(confirm).to_have_count(0)
    expect(last).to_contain_text('超过 30 秒')
    send('J1 增加 5 度')
    page.evaluate('rig.q[0] += .025')
    expect(confirm).to_have_count(0)
    expect(last).to_contain_text('起点')
    send('夹爪再闭合5毫米')
    page.evaluate('rig.width += .002')
    expect(confirm).to_have_count(0)
    assert page.evaluate('rig.actions.length') == count

    for width, height, lang, theme in [(320, 667, 'en', 'dark'), (390, 844, 'zh', 'light'),
                                        (1280, 720, 'zh', 'dark')]:
        page.set_viewport_size({'width': width, 'height': height})
        page.evaluate('([lang, theme]) => {rebotI18n.setLang(lang);document.documentElement.dataset.theme=theme}',
                      [lang, theme])
        page.evaluate('() => new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(() => resolve())) )')
        expect(grant).to_be_enabled()
        if not grant.is_checked():
            grant.check()
        send('TCP left 1 cm')
        expect(confirm).to_be_visible()
        expect(confirm).to_have_text('Confirm move' if lang == 'en' else '确认执行')
        confirm.scroll_into_view_if_needed()
        snapshot('preview-' + str(width))
        for selector in ['#llm-section', '#llm-hardware', '#llm-chat-messages', '.llm-motion-options']:
            assert page.locator(selector).evaluate('el => el.scrollWidth <= el.clientWidth+1'), (selector, width)
        confirm.press('Escape')
        expect(confirm).to_have_count(0)
    page.set_viewport_size({'width': 1440, 'height': 960})

    for flag in ['partial', 'motorFault', 'fault', 'loopOff', 'stale']:
        send('J1 增加 5 度')
        expect(confirm).to_be_visible()
        page.evaluate('flag => rig[flag] = true', flag)
        expect(grant).not_to_be_checked()
        expect(confirm).to_have_count(0)
        expect(grant).to_be_disabled()
        page.evaluate('flag => rig[flag] = false', flag)
        expect(grant).to_be_enabled()
        grant.check()
    send('J2 增加 5 度')
    page.click('#tab-control')
    expect(grant).not_to_be_checked()
    expect(confirm).to_have_count(0)
    page.click('#tab-tools')
    grant.check()
    assert page.evaluate('rig.actions.length') == count
    for flag, expected in [('reject', '找不到真机助手动作服务'), ('miss', '未在时限内')]:
        page.evaluate('flag => rig[flag] = true', flag)
        send('夹爪再闭合5毫米')
        confirm.click()
        page.wait_for_function('!llmUI.busy')
        expect(last).to_contain_text(expected)
        expect(grant).not_to_be_checked()
        page.evaluate('flag => rig[flag] = false', flag)
        grant.check()
        count += 1
        assert page.evaluate('rig.actions.length') == count

    page.evaluate('rig.hold = true')
    stops = ['switch', 'button', 'text', 'toolbar', 'silence', 'hidden', 'fault', 'stale', 'lock', 'disconnect']
    for i, method in enumerate(stops):
        send('J1 增加 5 度')
        confirm.click()
        page.wait_for_function('rig.moving')
        expect(page.locator('#llm-stop')).to_have_text('停止动作')
        if method == 'disconnect':
            page.evaluate('reBotRos.socket.close(); rig.moving=false')
        elif method == 'button':
            page.click('#llm-stop')
        elif method == 'toolbar':
            page.click('#stop-path')
        elif method == 'text':
            send('停止')
        elif method == 'hidden':
            page.evaluate("""() => {
                Object.defineProperty(document,'hidden',{configurable:true,value:true});
                document.dispatchEvent(new Event('visibilitychange'));
                delete document.hidden;
            }""")
        elif method == 'lock':
            page.evaluate("document.getElementById('ros-control-enable').click()")
        elif method in ('fault', 'stale'):
            page.evaluate('flag => rig[flag] = true', method)
        else:
            page.evaluate("silent => rig.silent = silent", method == 'silence')
            grant.uncheck()
        page.wait_for_function('!llmUI.busy')
        expect(last).to_contain_text('请求停止')
        expect(grant).not_to_be_checked()
        page.evaluate('rig.silent = rig.fault = rig.stale = false')
        if method == 'lock':
            assert not page.is_checked('#ros-control-enable')
            page.evaluate("document.getElementById('ros-control-enable').click()")
        if method == 'disconnect':
            page.wait_for_function('reBotRos.connected && reBotAssistantArm.state().feedback')
            expect(grant).not_to_be_checked()
            break
        assert page.evaluate('rig.cancels.length') == i+1
        grant.check()
    assert page.evaluate('rig.actions.length') == count + len(stops)



if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--screenshots', type=Path)
    args = parser.parse_args()
    if args.screenshots:
        args.screenshots.mkdir(parents=True, exist_ok=True)
    with sync_playwright() as pw:
        chrome = pw.chromium.launch(args=['--enable-unsafe-swiftshader', '--use-angle=swiftshader'])
        try:
            check(chrome, args.screenshots)
        finally:
            chrome.close()
