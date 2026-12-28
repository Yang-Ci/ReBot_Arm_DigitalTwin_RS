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

  class ReBotLLMUI {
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
        if (event.key !== 'Escape' || event.isComposing || !expanded()) return;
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
      const welcome = this.addMessage('assistant', t('llm.welcome'));
      welcome.dataset.i18n = 'llm.welcome';
      if (this.provider === 'cloud' || this.provider === 'builtin') {
        this.messages.append(translated('div', this.provider === 'cloud' ? 'llm.cloudReady' : 'llm.builtinReady', 'llm-message-info'));
      }
      const suggestions = element('div', 'llm-suggestions');
      for (const key of ['llm.scan', 'llm.armStatus']) {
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
      this.renderProviders();
      this.updateComposer();
    }

    updateComposer() {
      const input = this.input;
      $('send').disabled = !this.started || this.busy || !input.value.trim();
      $('stop').disabled = !this.started || this.busy;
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

    handleStop() {
      if (!this.started || this.busy) return;
      this.started = false;
      this.setExpanded(false);
      this.messages.replaceChildren();
      this.input.value = '';
      this.updateStatus('llm.notStarted');
      this.showInfo('llm.stoppedChat');
      $('start').focus({preventScroll: true});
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

    async handleSend(suggestion) {
      const text = (suggestion || this.input.value).trim();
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
      try {
        const res = await fetch('/api/llm/chat', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json', 'Accept': 'application/x-ndjson, application/json' },
          body: JSON.stringify({ text, provider: this.provider, reset: this.newChat })
        });
        data = await readChatResponse(res, message => {
          hasProgress = true;
          const follow = this.atEnd();
          waiting.removeAttribute('aria-label');
          waiting.setAttribute('role', 'status');
          waiting.textContent = message;
          if (follow) this.scrollToEnd();
        });
        if (!res.ok) throw new Error(data.error || 'HTTP ' + res.status);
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
    window.llmUI = new ReBotLLMUI();
    window.llmUI.init();
  }
  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', init);
  else init();
})();
