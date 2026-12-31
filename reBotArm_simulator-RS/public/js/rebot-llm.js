(function () {
  const t = (key, params) => window.rebotI18n.t(key, params);
  const $ = name => document.getElementById('llm-' + name);
  const element = (tag, cls, text) => {
    const el = document.createElement(tag);
    if (cls) el.className = cls;
    if (text != null) el.textContent = text;
    return el;
  };
  const translated = (tag, key, cls) => {
    const node = element(tag, cls, t(key));
    node.dataset.i18n = key;
    return node;
  };

  // Only a complete, explicit instruction can enter the hardware path.
  // Never extract an action from questions, negations, a model reply or history.
  function wristCommand(input) {
    const phrase = input.normalize('NFKC').trim().toLowerCase().replace(/[。.!]+$/, '').trim();
    if (/^(?:请|立即|马上|快)?(?:停|停下|停一下|停止|取消)(?:动作|运动|移动|收纳|执行|机械臂)?$/.test(phrase) ||
        ['急停', '紧急停止', '别动', 'stop', 'cancel', 'stop now', 'stop move', 'stop motion', 'stop storage'].includes(phrase)) return 'stop';
    if (['扫描桌面', '检测桌面', '识别桌面', '重建桌面', 'scan table', 'detect blocks'].includes(phrase)) return 'scan';
    if (['预检收纳', 'preview storage'].includes(phrase)) return 'preview';
    if (['机械臂状态', '收纳状态', 'arm status'].includes(phrase)) return 'status';
    if (['/store all', 'store all', 'store all blocks', 'put away all blocks'].includes(phrase)) return 'execute';
    const zh = phrase.replace(/ /g, '');
    if (/^(?:请|麻烦)?(?:帮我|替我)?(?:全部收纳|一键收纳|收纳(?:桌子上|桌上|桌面上?)?的?(?:全部|所有)的?物块)$/.test(zh)) return 'execute';
    const all = /^(?:请|麻烦)?(?:帮我|替我)?(?:把|将)?(?:(?:桌子上|桌上|桌面上?)的?)?((?:所有|全部)的?)?(?:物块|积木|方块|物体|东西)(都|全都|全部)?收纳(?:起来|好)?吧?$/;
    const match = all.exec(zh);
    return match && (match[1] || match[2]) ? 'execute' : '';
  }

  async function readChatResponse(res, onProgress) {
    if (!res.headers.get('content-type')?.includes('application/x-ndjson')) return res.json();
    const reader = res.body.getReader();
    const decoder = new TextDecoder();
    let buffer = '';
    let result;
    try {
      while (true) {
        const { value, done } = await reader.read();
        buffer += decoder.decode(value, { stream: !done });
        const lines = buffer.split('\n');
        buffer = done ? '' : lines.pop();
        for (const line of lines) {
          if (!line.trim()) continue;
          const event = JSON.parse(line);
          if (event.type === 'progress' && event.message) onProgress(event.message);
          if (event.type === 'result') result = event.data;
        }
        if (done) break;
      }
    } finally {
      reader.releaseLock();
    }
    if (!result) throw new Error(t('llm.noReply'));
    return result;
  }

  class reBotLLMUI {
    constructor() {
      this.started = false;
      this.busy = false;
      this.providers = [];
      this.newChat = true;
    }

    init() {
      this.messages = $('chat-messages');
      this.input = $('input');
      if (!this.messages || !this.input) return;
      this.hardware = window.reBotRos?.namespace === 'rebot_arm_rs';
      if (this.hardware) {
        this.armChat = window.createArmChat?.(this);
        $('setup-guide').hidden = true;
        for (const [id, key] of [['title', 'llm.realTitle'], ['start', 'llm.realStart'], ['message', 'llm.realIntro']]) {
          $(id).dataset.i18n = key;
          $(id).textContent = t(key);
        }
        this.input.dataset.i18nPh = 'llm.realPlaceholder';
        this.input.placeholder = t('llm.realPlaceholder');
      }
      $('start').addEventListener('click', () => this.handleStart());
      $('stop').addEventListener('click', () => this.handleStop());
      $('provider').addEventListener('change', () => {
        if (!this.started || this.busy) return;
        this.provider = $('provider').value;
        this.startConversation();
      });
      const expanded = () => $('expand').getAttribute('aria-expanded') === 'true';
      $('expand').addEventListener('click', () => this.setExpanded(!expanded()));
      $('section').addEventListener('keydown', event => {
        if (event.defaultPrevented || event.key !== 'Escape' || event.isComposing || !expanded()) return;
        if (CSS.supports('selector(select:open)') && $('provider').matches(':open')) return;
        event.preventDefault();
        this.setExpanded(false);
        $('expand').focus({preventScroll: true});
      });
      for (const button of $('setup-guide').querySelectorAll('[data-copy-command]')) {
        button.addEventListener('click', () => this.copyCommand(button));
      }
      this.messages.addEventListener('scroll', () => {
        // Browsers may dispatch a layout-induced scroll before ResizeObserver.
        if (this.logWidth !== this.messages.clientWidth || this.logHeight !== this.messages.clientHeight) return;
        $('latest').hidden = this.atEnd();
      }, { passive: true });
      $('latest').addEventListener('click', () => {
        this.scrollToEnd();
        this.input.focus({preventScroll: true});
      });
      $('send').addEventListener('click', () => this.handleSend());
      this.input.addEventListener('input', () => this.updateComposer());
      this.input.addEventListener('keydown', e => {
        if (e.key === 'Enter' && !e.shiftKey && !e.isComposing && e.keyCode !== 229) {
          e.preventDefault();
          if (!e.repeat) this.handleSend();
        }
      });
      // Keep the same conversation and the unsent draft across layout changes.
      this.resize = new ResizeObserver(() => {
        if (!this.messages.clientWidth) return;
        this.updateComposer();
        this.logWidth = this.messages.clientWidth;
        this.logHeight = this.messages.clientHeight;
        if ($('latest').hidden) this.scrollToEnd();
        else $('latest').hidden = this.atEnd();
      });
      this.resize.observe(this.messages);
      window.rebotI18n.onLangChange(() => {
        this.renderProviders();
        if (this.info) this.showInfo(this.info.key, this.info.params);
      });
      this.updateStatus('llm.notStarted');
    }

    setExpanded(expanded) {
      const button = $('expand');
      const key = expanded ? 'llm.collapse' : 'llm.expand';
      const follow = this.atEnd();
      button.setAttribute('aria-expanded', String(expanded));
      button.dataset.i18nAria = button.dataset.i18nTitle = key;
      button.setAttribute('aria-label', t(key));
      button.title = t(key);
      if (!this.started) return;
      if (matchMedia('(max-width: 900px)').matches) {
        $('section').scrollIntoView({block: 'start'});
      } else {
        document.getElementById('pane-tools').scrollTop = 0;
      }
      if (follow) this.scrollToEnd();
    }

    async copyCommand(button) {
      const code = button.previousElementSibling;
      try {
        await navigator.clipboard.writeText(code.textContent);
        button.textContent = t('llm.copied');
      } catch {
        // Plain HTTP on another machine may not expose the clipboard API.
        const range = document.createRange();
        range.selectNodeContents(code);
        const selection = getSelection();
        selection.removeAllRanges();
        selection.addRange(range);
        button.textContent = t('llm.selected');
      }
      clearTimeout(button.resetTimer);
      button.resetTimer = setTimeout(() => { button.textContent = t('llm.copy'); }, 1600);
    }

    renderProviders() {
      const provider = $('provider');
      const keys = { local: 'llm.modeLocal', cloud: 'llm.modeCloud', builtin: 'llm.modeBuiltin' };
      $('provider-row').hidden = !this.started || !this.providers.length;
      provider.replaceChildren();
      for (const item of this.providers) {
        const label = t(keys[item.id], { model: item.model });
        provider.add(new Option(label, item.id));
      }
      provider.value = this.provider || '';
      provider.hidden = this.providers.length < 2;
      this.updateModelLabel();
    }

    updateModelLabel() {
      $('hardware').hidden = !this.hardware && this.provider !== 'local';
      const provider = $('provider');
      const label = provider.selectedOptions[0]?.textContent || '';
      // Keep the complete model ID in the native picker, tooltip and tool log.
      $('provider-row').title = label;
      $('model').setAttribute('aria-hidden', String(!provider.hidden));
      $('model').textContent = this.provider === 'local' ? label.replace(/-Q4_K_M$/, '') : label;
    }

    startConversation() {
      this.newChat = true;
      this.updateModelLabel();
      this.messages.replaceChildren();
      const time = element('time', 'llm-time', new Date().toLocaleTimeString([], {hour: '2-digit', minute: '2-digit', hour12: false}));
      time.dateTime = new Date().toISOString();
      this.messages.append(time);
      const key = this.hardware ? 'llm.realWelcome' : 'llm.welcome';
      const welcome = this.addMessage('assistant', t(key));
      welcome.dataset.i18n = key;
      if (this.provider === 'cloud' || this.provider === 'builtin') {
        this.messages.append(translated('div', this.provider === 'cloud' ? 'llm.cloudReady' : 'llm.builtinReady', 'llm-message-info'));
      }
      const suggestions = element('div', 'llm-suggestions');
      const suggestionsKeys = this.hardware ? ['llm.armStatus', 'armChat.list', 'armChat.help', 'llm.scan'] :
        ['llm.scan', 'llm.armStatus'];
      for (const key of suggestionsKeys) {
        const button = translated('button', key);
        button.type = 'button';
        button.addEventListener('click', () => this.handleSend(t(key)));
        suggestions.append(button);
      }
      this.messages.append(suggestions);
      this.input.value = '';
      this.updateComposer();
      this.showInfo(this.provider === 'local' ? 'llm.localReady' : 'llm.connected');
      this.scrollToEnd();
      this.input.focus({preventScroll: true});
    }

    updateStatus(key, state = 'offline') {
      $('status').dataset.i18n = key;
      $('status').textContent = t(key);
      $('status').className = state;
      $('start').hidden = this.started;
      $('start').disabled = state === 'warn';
      $('stop').hidden = $('expand').hidden = $('chat-container').hidden = !this.started;
      this.input.disabled = !this.started;
      this.armChat?.refresh();
      this.renderProviders();
      this.updateComposer();
    }

    updateComposer() {
      const input = this.input;
      const canInterrupt = this.moving && !this.stopping && wristCommand(input.value) === 'stop';
      $('send').disabled = !this.started || (this.busy && !canInterrupt) || !input.value.trim();
      $('stop').disabled = !this.started || (this.busy && !this.talking && (!this.moving || this.stopping));
      if (this.hardware) {
        const key = this.talking ? 'armChat.stopReply' : this.stopping ? 'llm.realStopping' : this.moving === 'arm' ? 'armChat.stop' :
          this.moving ? 'llm.realStop' : 'llm.stop';
        $('stop').classList.toggle('llm-stop-motion', !!this.moving);
        $('stop').dataset.i18n = key;
        $('stop').textContent = t(key);
      }
      $('provider').disabled = this.busy;
      if (!input.clientWidth) return;
      input.style.height = 'auto';
      input.style.height = input.scrollHeight + 'px';
    }

    showInfo(key, params) {
      this.info = { key, params };
      $('message').classList.toggle('llm-silent', this.started);
      $('message').textContent = t(key, params);
    }

    async handleStart() {
      if (this.started || $('start').disabled) return;
      if (this.hardware) {
        this.started = true;
        this.armChat?.open();
        this.updateStatus('llm.realReady', 'online');
        this.startConversation();
        return;
      }
      this.updateStatus('llm.starting', 'warn');
      this.showInfo('llm.connectingVm');
      try {
        const res = await fetch('/api/llm/health');
        const data = await res.json().catch(() => ({}));
        if (!res.ok || !data.ok) throw new Error(data.error || 'HTTP ' + res.status);
        this.started = true;
        this.providers = Array.isArray(data.providers)
          ? data.providers.filter(p => p && ['local', 'cloud', 'builtin'].includes(p.id)) : [];
        this.provider = this.providers.find(p => p.id === data.default_provider)?.id || this.providers[0]?.id;
        $('setup-guide').open = false;
        this.updateStatus('llm.started', 'online');
        this.startConversation();
      } catch (e) {
        this.started = false;
        $('setup-guide').open = true;
        this.updateStatus('llm.startFail', 'error');
        this.showInfo('llm.connectFailDetail', { err: e.message });
      }
    }

    openStorage() {
      if (!this.hardware) return;
      if (!this.started) this.handleStart();
      this.input.focus({ preventScroll: true });
      $('section').scrollIntoView({ block: 'start' });
    }

    handleStop() {
      if (this.talking) {
        this.talking.abort();
        return;
      }
      if (this.moving) {
        this.revokeHardware();
        return;
      }
      if (!this.started || this.busy) return;
      this.revokeHardware();
      this.started = false;
      this.setExpanded(false);
      this.messages.replaceChildren();
      this.input.value = '';
      this.updateStatus('llm.notStarted');
      this.showInfo('llm.stoppedChat');
      $('start').focus({preventScroll: true});
      if (this.hardware) {
        this.armChat?.close();
        window.reBotWristStorage?.disarm();
        return;
      }
      fetch('/api/llm/chat', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ text: '__reset__', reset: true, provider: this.provider })
      }).catch(() => {});
    }

    atEnd() {
      const log = this.messages;
      return log.scrollHeight - log.clientHeight - log.scrollTop < 32;
    }

    scrollToEnd() {
      this.messages.scrollTop = this.messages.scrollHeight;
      $('latest').hidden = true;
    }

    revokeHardware() {
      this.armChat?.revoke();
    }

    cancelPreview(reason) {
      this.armChat?.finishPreview(reason);
    }

    async sendHardware(text, progress) {
      const command = wristCommand(text);
      const storage = window.reBotWristStorage;
      this.cancelPreview('cancelled');
      if (command === 'stop') {
        this.revokeHardware();
        storage?.stop();
        return { ok: true, text: t('llm.realDisarm') };
      }
      if (!command || (command === 'status' && !text.includes('收纳'))) {
        return this.armChat?.handle(text) || { ok: false, error: t('armChat.model') };
      }
      if (!storage || window.reBotRos.namespace !== 'rebot_arm_rs') {
        return { ok: false, error: t('llm.realMissing') };
      }
      if (command === 'execute' && !this.armChat?.permitted()) {
        return { ok: false, error: t('armChat.locked') };
      }
      this.moving = command === 'execute' && 'storage';
      this.updateComposer();
      if (this.moving) {
        if (matchMedia('(max-width: 900px)').matches) this.input.blur();
        $('section').scrollIntoView({ block: 'start' });
      }
      try {
        return await storage[command](progress);
      } finally {
        this.moving = this.stopping = false;
      }
    }

    async handleSend(suggestion) {
      const text = (suggestion || this.input.value).trim();
      if (this.moving && !this.stopping && wristCommand(text) === 'stop') {
        this.input.value = '';
        this.addMessage('user', text);
        this.handleStop();
        this.scrollToEnd();
        return;
      }
      if (!text || !this.started || this.busy) return;
      this.busy = true;
      if (!suggestion) this.input.value = '';
      this.messages.querySelector('.llm-suggestions')?.remove();
      this.updateComposer();
      this.addMessage('user', text);
      const waiting = this.addMessage('loading', '');
      waiting.setAttribute('aria-label', t('llm.thinking'));
      waiting.append(element('i'), element('i'), element('i'));
      this.showInfo('llm.thinking');
      this.scrollToEnd();
      if (!suggestion) this.input.focus({preventScroll: true});

      let data;
      let hasProgress = false;
      const progress = message => {
        hasProgress = true;
        const follow = this.atEnd();
        waiting.removeAttribute('aria-label');
        waiting.setAttribute('role', 'status');
        waiting.textContent = message;
        if (follow) this.scrollToEnd();
      };
      try {
        if (this.hardware) {
          data = await this.sendHardware(text, progress);
        } else {
          const res = await fetch('/api/llm/chat', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json', 'Accept': 'application/x-ndjson, application/json' },
            body: JSON.stringify({ text, provider: this.provider, reset: this.newChat })
          });
          data = await readChatResponse(res, progress);
          if (!res.ok) throw new Error(data.error || 'HTTP ' + res.status);
        }
        this.newChat = false;
      } catch (e) {
        data = {ok: false, error: hasProgress ? t('llm.progressLost') : t('llm.requestFail', {err: e.message})};
      }
      const follow = this.atEnd() || !this.messages.clientHeight;
      waiting.remove();
      try {
        this.showResponse(data);
      } finally {
        this.busy = false;
        this.updateComposer();
        if (follow) this.scrollToEnd();
        else $('latest').hidden = this.atEnd();
      }
    }

    showResponse(data) {
      if (this.hardware && data.preview) return this.armChat.preview(data.preview);
      if (this.hardware && data.discussion) {
        const bubble = this.addMessage('assistant', data.discussion);
        bubble.append(translated('small', 'armChat.textOnly', 'llm-chat-source'));
        return;
      }
      if (this.hardware && data.setup) {
        const bubble = this.addMessage('assistant', t('armChat.setup'));
        const command = element('div', 'llm-command');
        const copy = translated('button', 'llm.copy');
        copy.type = 'button';
        copy.addEventListener('click', () => this.copyCommand(copy));
        command.append(element('code', '', 'REBOTARM_AGENT_HTTP_HOST=127.0.0.1 ./rebotarm start agent local'), copy);
        bubble.append(command);
        return;
      }
      const tools = (data.events || []).filter(event => event.type === 'tool');
      const primary = tools.length === 1 ? tools[0] : null;
      if (data.ok === false) {
        this.addMessage('error', data.error || data.text || t('llm.unknownError'));
      } else if (primary?.name === 'detect_blocks' && primary.result?.source === 'yolo-rgbd' &&
                 primary.result.detections?.length) {
        this.addDetections(primary.result.detections);
      } else {
        this.addMessage('assistant', data.text || t('llm.noReply'));
      }
      const timing = data.timing;
      const key = timing?.model_calls ? 'llm.timing' : 'llm.quickTiming';
      const params = timing && { model: (timing.model_ms / 1000).toFixed(2), total: (timing.total_ms / 1000).toFixed(2) };
      this.showInfo(timing ? key : 'llm.connected', params);
      for (const event of tools) {
        this.addToolResult(event, primary && timing ? t(key, params) : '', data.model, timing);
      }
      if (!primary && timing?.model_calls) this.addMessage('info', t(key, params));
      for (const event of data.events || []) {
        if (event.type === 'info') this.addMessage('info', event.message);
        if (event.type === 'error' && event.message !== data.error) this.addMessage('error', event.message);
      }
    }

    addDetections(items) {
      const bubble = this.addMessage('assistant', t(items.length === 1 ? 'llm.foundOne' : 'llm.found', {count: items.length}));
      bubble.classList.add('llm-detections');
      const list = element('ul');
      for (const item of items) {
        const row = element('li');
        row.dataset.color = item.color;
        const coords = element('small');
        for (const axis of ['x', 'y', 'z']) {
          const mm = Math.round(item[axis] * 1000);
          coords.append(element('span', '', axis.toUpperCase() + ' ' + mm + (axis === 'z' ? ' mm' : '')));
        }
        row.append(translated('b', 'camera.' + item.color), element('span', '', Math.round(item.confidence * 100) + '%'),
          coords);
        list.append(row);
      }
      bubble.append(list);
    }

    addToolResult(event, status, model, timing) {
      const details = element('details', 'llm-message-tool');
      const via = event.via === 'llm' ? 'LLM → MCP' : 'MCP';
      const failed = event.result?.ok === false;
      if (failed) details.dataset.failed = '';
      const verdict = t(failed ? 'llm.toolFailure' : 'llm.toolSuccess');
      const label = [via, event.name, verdict].join(' · ');
      const summary = element('summary', '', [failed ? verdict : '', status || label].filter(Boolean).join(' · '));
      summary.title = t('llm.toolDetails') + ' · ' + label;
      const json = JSON.stringify({ model: model || undefined, arguments: event.arguments, result: event.result, timing }, null, 2);
      const pre = element('pre', 'scroll-area', label + '\n' + json);
      pre.tabIndex = 0;
      details.append(summary, pre);
      details.addEventListener('toggle', () => {
        if (!details.open || !this.messages.clientHeight) return;
        const bottom = details.getBoundingClientRect().bottom - this.messages.getBoundingClientRect().bottom;
        if (bottom > 0) this.messages.scrollTop += Math.min(bottom + 10, details.offsetTop - this.messages.scrollTop);
      });
      this.messages.append(details);
    }

    addMessage(role, content) {
      const bubble = ['assistant', 'user', 'error', 'loading'].includes(role);
      const node = element('div', 'llm-message llm-message-' + role + (bubble ? ' llm-bubble' : ''), content);
      this.messages.append(node);
      return node;
    }
  }

  function init() {
    window.llmUI = new reBotLLMUI();
    window.llmUI.init();
  }
  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', init);
  else init();
})();
