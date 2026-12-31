/* The per-tab hardware grant, pending preview and confirmation live together.
 * No provider, transcript, remembered pose or model reply can grant access. */
(function () {
  'use strict';
  const $ = id => document.getElementById('llm-' + id);
  const t = (key, params) => window.rebotI18n.t(key, params);
  const msg = (id, params) => t('armChat.' + id, params);
  const commands = window.reBotArmCommands;
  const planner = window.reBotArmPlan;
  const number = value => Number(value.toFixed(1));
  const degrees = value => number(value * 180 / Math.PI) + '°';
  const width = value => number(value * 1000) + ' mm';
  const xyz = pose => pose.xyz.map(value => number(value * 1000)).join(' / ') + ' mm';
  const rpy = pose => pose.rpy.map(degrees).join(' / ');
  const joints = q => Array.from({length: 6}, (_, i) => degrees(q['joint' + (i + 1)])).join('  ');
  const line = (label, value) => label + '  ' + value;
  const gap = (q, target) => line(t('poses.gripper'), width(q.gripper) + (target ? ' → ' + width(target.gripper) : ''));
  const tcp = pose => line('XYZ', xyz(pose)) + '\n' + line('RPY', rpy(pose));
  const error = reason => ({ ok: false, error: msg(reason) });

  // A running web server may serve updated JS but lack the new chat route.
  // Only a browser on the same machine can use the agent's text-only endpoint.
  // Never send a remote user's messages to their own localhost or to /chat.
  async function localChatEndpoint(signal) {
    const loopback = host => ['localhost', '127.0.0.1', '[::1]'].includes(host);
    if (!loopback(location.hostname)) return null;
    try {
      const response = await fetch('/api/mcp/config', { signal, redirect: 'error' });
      if (!response.ok) return null;
      const url = new URL((await response.json()).textAgentUrl);
      if (!loopback(url.hostname) || !['http:', 'https:'].includes(url.protocol) ||
          url.username || url.password) return null;
      if (url.hostname === 'localhost') url.hostname = '127.0.0.1';
      return new URL('/hardware-chat', url).href;
    } catch (e) {
      if (signal.aborted) throw e;
      return null;
    }
  }

  function summary(plan, feedback) {
    const { command, start, goal, from, to, arm, grip } = plan;
    const result = [];
    if (arm) {
      if (command.type === 'joint') {
        const k = 'joint' + (command.index + 1);
        result.push(line('J' + (command.index + 1), feedback ? degrees(feedback[k]) :
          degrees(start[k]) + ' → ' + degrees(goal[k])));
      } else if (['tcp', 'turn', 'shift'].includes(command.type)) {
        if (feedback) result.push(tcp(planner.pose(window.reBotSim.getAssistantModel(), feedback)));
        else {
          result.push(line('XYZ', xyz(from) + '\n→  ' + xyz(to)));
          result.push(line('RPY', rpy(from) + '\n→  ' + rpy(to)));
        }
      } else result.push(line('J1–J6', joints(feedback || goal)));
    }
    if (grip) result.push(feedback ? gap(feedback) : gap(start, goal));
    else if (!feedback) result.push(msg('keep'));
    return result.join('\n');
  }

  window.createArmChat = function (ui) {
    const bridge = window.reBotAssistantArm;
    const toggle = $('hardware-enable');
    const tools = document.getElementById('pane-tools');
    const panel = document.getElementById('control-panel');
    let permit = null, pending = null;
    const visible = () => !document.hidden && !tools.hidden && !panel.hidden;
    const model = () => window.reBotSim?.getAssistantModel?.();
    const permitted = (grant = permit) => Boolean(grant && grant === permit && ui.started &&
      toggle.checked && visible() && window.reBotRos.namespace === 'rebot_arm_rs' &&
      grant.socket === window.reBotRos.socket && window.reBotRos.connected);
    const state = () => bridge?.state() || { blocked: 'offline' };

    // Chat belongs to a single open conversation. Its history contains
    // only pairs of plain messages, never device data or motion requests.
    let session;
    function available(current) {
      if (!current || current !== session) return Promise.resolve(false);
      if (current.qwen) return Promise.resolve(true);
      if (!current.probe) {
        current.probe = fetch('/api/llm/hardware-intent', { signal: current.requests.signal })
          .then(r => {
            current.oldWeb = r.status === 404;
            return r.ok ? r.json() : null;
          }).catch(() => null)
          .then(data => {
            current.probe = null;
            current.qwen = current === session && data?.local_qwen === true;
            refresh();
            return current.qwen;
          });
      }
      return current.probe;
    }

    function open() {
      session = { history: [], requests: new AbortController() };
      void available(session);
    }

    function close() {
      session?.requests.abort();
      session = null;
    }

    async function talk(text) {
      if (text.length > 1000) return error('long');
      const current = session;
      if (!await available(current)) return current?.oldWeb ? error('updateWeb') : { setup: true };
      const controller = ui.talking = new AbortController();
      ui.updateComposer();
      try {
        const options = {
          method: 'POST', headers: { 'Content-Type': 'application/json' },
          redirect: 'error', credentials: 'omit', referrerPolicy: 'no-referrer',
          body: JSON.stringify({ text, history: current.history }), signal: controller.signal
        };
        let response = await fetch(current.directChat || '/api/llm/hardware-chat', options);
        // Only a missing route allows this transition. A timeout or failed
        // generation may have reached Qwen already and must not be retried.
        if (response.status === 404 && !current.directChat) {
          current.directChat = await localChatEndpoint(controller.signal);
          if (!current.directChat) return error('updateWeb');
          response = await fetch(current.directChat, options);
        }
        const data = response.ok && await response.json();
        if (controller.signal.aborted || current !== session) return { ok: true, text: msg('cancelReply') };
        if (response.status === 404 || data?.code === 'agent_outdated') return error('updateAgent');
        if (data?.local_qwen === false) {
          current.qwen = false;
          return { setup: true };
        }
        if (data?.ok !== true || typeof data.text !== 'string' || !data.text.trim()) return error('noReply');
        const short = value => Array.from(value).slice(0, 384).join('');
        current.history.push({ user: short(text), assistant: short(data.text) });
        current.history = current.history.slice(-3);
        // Never feed an answer to any command parser or pass it through as a tool response.
        return { discussion: data.text };
      } catch {
        if (controller.signal.aborted) return { ok: true, text: msg('cancelReply') };
        current.qwen = false;
        current.directChat = null;
        return error('noReply');
      } finally {
        ui.talking = null;
        refresh();
      }
    }

    function finishPreview(reason) {
      if (!pending) return;
      const { actions, note } = pending;
      const focus = actions.contains(document.activeElement);
      actions.remove();
      note.textContent = msg(reason);
      pending = null;
      if (focus && visible()) ui.input.focus({ preventScroll: true });
      if (reason !== 'run') window.reBotSim?.setAssistantTarget?.(null);
    }

    function revoke() {
      const previous = permit;
      permit = null;
      toggle.checked = false;
      previous?.requests.abort();
      finishPreview('changed');
      if (previous && ui.moving) {
        ui.stopping = true;
        ui.updateComposer();
        if (ui.moving === 'arm') bridge.stop();
        else window.reBotWristStorage?.stop();
      }
      if (previous) window.reBotWristStorage?.disarm();
    }

    function refresh() {
      const { blocked, feedback, vlim } = state();
      // Storage has its own motion lock and its own continuous checks.
      const storage = ui.moving === 'storage';
      if (permit && (!permitted() || (blocked && !storage))) revoke();
      if (pending) {
        if (performance.now() >= pending.expires) finishPreview('expired');
        else if (!feedback || planner.maxDelta(feedback, pending.plan.start) > .008 ||
            Math.abs(feedback.gripper - pending.plan.start.gripper) > .0015 ||
            (pending.plan.arm && vlim < pending.plan.speed)) finishPreview('changed');
      }
      if (feedback && ui.moving === 'arm') bridge.showMeasured(feedback);
      toggle.disabled = !permit && (!ui.started || !!blocked || !!ui.busy);
      const reason = permit ? 'on' : blocked || 'off';
      const source = session?.qwen ? 'qwen' : 'local';
      if (ui.started) {
        const status = session?.qwen ? 'armChat.connected' : 'llm.realReady';
        if ($('status').dataset.i18n !== status) {
          $('status').dataset.i18n = status;
          $('status').textContent = t(status);
        }
      }
      for (const [id, key] of [['hardware-state', reason], ['hardware-source', source]]) {
        if ($(id).dataset.i18n !== 'armChat.' + key) {
          $(id).dataset.i18n = 'armChat.' + key;
          $(id).textContent = msg(key);
        }
      }
    }

    toggle.checked = false;
    toggle.addEventListener('change', () => {
      if (!toggle.checked || !ui.started || !visible() || state().blocked || ui.busy) revoke();
      else {
        permit = { socket: window.reBotRos.socket, requests: new AbortController() };
        void available(session);
      }
      refresh();
    });
    document.addEventListener('visibilitychange', refresh);
    window.addEventListener('pagehide', revoke);
    window.addEventListener('rebot-control-mode-change', revoke);
    window.addEventListener('storage', () => {
      if (pending?.plan.command.type === 'custom') finishPreview('changed');
    });
    window.reBotRos.addEventListener('status', () => { revoke(); refresh(); });
    document.getElementById('ros-control-enable').addEventListener('change', refresh);
    const observer = new MutationObserver(refresh);
    for (const el of [tools, panel]) observer.observe(el, { attributes: true, attributeFilter: ['hidden'] });
    $('section').addEventListener('keydown', e => {
      if (e.key === 'Escape' && pending && !e.isComposing) {
        e.preventDefault();
        finishPreview('cancelled');
      }
    }, true);
    window.setInterval(() => { if (ui.started && (permit || visible())) refresh(); }, 120);
    refresh();

    async function handle(text) {
      const current = model();
      const saved = current?.library?.list() || [];
      let cmd = commands.read(text, saved);
      if (cmd?.type === 'help') return { ok: true, text: msg('examples') };
      if (cmd?.type === 'list') {
        const items = Object.keys(commands.presets).map(id => t('preset.' + id));
        if (saved.length) items.push('\n' + t('poses.custom') + ' · ' + saved.map(p => p.name).join(' / '));
        return { ok: true, text: items.join('  ') };
      }
      const grant = permit;
      let viaQwen = false;
      if (!cmd && commands.spokenCommand(text)) {
        if (!permitted(grant)) return error('locked');
        if (!await available(session)) return { setup: true };
        cmd = await commands.interpret(text, grant.requests.signal);
        if (!permitted(grant)) return error('changed');
        if (!cmd) return { ok: true, text: t('llm.realHelp') };
        viaQwen = true;
      }
      if (!cmd && /^(?:确认|确认执行|确定执行|执行|允许控制真机|confirm|confirm move)$/i.test(text)) {
        return { ok: true, text: msg('buttonOnly') };
      }
      if (!cmd) return talk(text);
      const { blocked, feedback, vlim } = state();
      if (cmd.type === 'status' || cmd.type === 'save') {
        if (!feedback) return error(blocked === 'offline' ? 'offline' : 'stale');
        if (cmd.type === 'save') {
          if (!current?.library) return error('model');
          let angles;
          try { angles = planner.measured(current, feedback); }
          catch { return error('stale'); }
          const key = current.library.remember(cmd.name, angles);
          return { ok: key === 'poses.saved', text: t(key, { name: cmd.name }) };
        }
        const lines = [line('J1–J6', joints(feedback)), gap(feedback)];
        if (current) lines.push(msg('tip'), tcp(planner.pose(current, feedback)));
        lines.push(msg(blocked || (permitted() ? 'on' : 'off')));
        return { ok: true, text: lines.join('\n') };
      }
      if (blocked || !permitted(grant)) return error(blocked || 'locked');
      if (!current) return error('model');
      try {
        const plan = planner.plan(current, feedback, cmd, vlim);
        return { ok: true, preview: { plan, grant, viaQwen } };
      } catch (e) {
        const detail = msg(e.message, e.params);
        return { ok: false, error: detail.startsWith('armChat.') ? msg('unreachable') : detail };
      }
    }

    function preview({ plan, grant, viaQwen }) {
      if (!permitted(grant) || state().blocked) return ui.addMessage('error', msg('changed'));
      const { command } = plan;
      const card = document.createElement('div');
      card.className = 'llm-motion-card';
      const title = document.createElement('strong');
      const label = command.type === 'preset' ? t('preset.' + command.id) :
        command.type === 'custom' ? command.name : command.type === 'grip' ? t('poses.gripper') :
        command.type.startsWith('joint') ? msg('joint') : 'TCP · ' + msg('tip');
      const detail = label + (viaQwen ? ' · Qwen' : '');
      title.textContent = msg('preview') + ' · ' + detail;
      const body = document.createElement('p');
      body.textContent = summary(plan);
      const note = document.createElement('small');
      note.textContent = msg('review', { sec: plan.duration.toFixed(1) });
      const actions = document.createElement('div');
      actions.className = 'llm-motion-options';
      const token = pending = { plan, grant, actions, note, title, detail, expires: performance.now() + 30000 };
      for (const confirm of [false, true]) {
        const button = document.createElement('button');
        button.type = 'button';
        button.dataset.i18n = confirm ? 'armChat.confirm' : 'poses.cancel';
        button.textContent = t(button.dataset.i18n);
        if (confirm) button.className = 'primary-btn';
        button.addEventListener('click', () => {
          if (token !== pending || ui.busy) return;
          if (confirm) void execute(token);
          else finishPreview('cancelled');
        });
        actions.append(button);
      }
      card.append(title, body, note, actions);
      ui.messages.append(card);
      bridge.showMeasured(plan.start);
      window.reBotSim.setAssistantTarget(plan.goal);
    }

    async function execute(token) {
      refresh();
      if (token !== pending) return;
      const { plan, grant, note } = token;
      if (!permitted(grant) || state().blocked) return finishPreview('changed');
      if (plan.command.type === 'custom') {
        // The pose editor on this page does not fire a storage event here.
        const stored = model()?.library?.list().find(p => p.name === plan.command.name)?.joints;
        if (!stored || planner.maxDelta(stored, plan.goal) || stored.gripper !== plan.goal.gripper) {
          return finishPreview('changed');
        }
      }
      ui.busy = true;
      ui.moving = 'arm';
      finishPreview('run');
      token.title.textContent = msg('motion') + ' · ' + token.detail;
      ui.updateComposer();
      if (matchMedia('(max-width: 900px)').matches) ui.input.blur();
      $('section').scrollIntoView({ block: 'start' });
      const progress = ratio => {
        if (permitted(grant) && Number.isFinite(ratio)) {
          note.textContent = msg('run') + ' · ' + Math.min(99, Math.round(100 * ratio)) + '%';
        }
      };
      try {
        const actual = await bridge.execute(plan, () => permitted(grant), progress);
        if (!permitted(grant)) throw new Error('stopped');
        bridge.showMeasured(actual);
        note.className = 'llm-motion-success';
        note.setAttribute('role', 'status');
        note.textContent = msg('done') + '\n' + summary(plan, actual);
      } catch (e) {
        const key = !permitted(grant) ? 'stopped' :
          /No action server available/i.test(e.message) ? 'server' :
          e.message === 'moved' ? 'changed' :
          ['stale', 'changed', 'unsettled', 'heartbeat', 'tracking', 'stopped'].includes(e.message) ? e.message : 'failed';
        if (note.parentElement === ui.messages.lastElementChild) {
          note.className = 'llm-motion-error';
          note.setAttribute('role', 'alert');
          note.textContent = msg(key);
        } else {
          note.remove();
          ui.addMessage('error', msg(key));
        }
        revoke();
      } finally {
        window.reBotSim?.setAssistantTarget?.(null);
        ui.busy = ui.moving = ui.stopping = false;
        ui.updateComposer();
        refresh();
        ui.scrollToEnd();
      }
    }

    return { open, close, refresh, handle, preview, permitted, revoke, finishPreview };
  };
})();
