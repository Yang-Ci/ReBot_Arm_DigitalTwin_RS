(function () {
  const MODES = ['motorbridge', 'ros'];
  const STORAGE_KEY = 'rebot-rs-control-mode-v2';
  const modePicker = document.querySelector('.control-mode-tabs');
  const tabs = Array.from(document.querySelectorAll('[data-control-mode]'));
  const panels = Array.from(document.querySelectorAll('[data-control-mode-panel]'));
  const listeners = new Set();

  if (!tabs.length || !panels.length) return;

  let activeMode = readStoredMode();

  function readStoredMode() {
    // A saved direct session must not reopen while the mode picker is hidden.
    if (modePicker.hidden) return 'ros';
    try {
      const stored = window.localStorage.getItem(STORAGE_KEY);
      return MODES.includes(stored) ? stored : 'ros';
    } catch (error) {
      return 'ros';
    }
  }

  function applyMode(mode, options) {
    const nextMode = MODES.includes(mode) ? mode : 'ros';
    const previousMode = activeMode;
    activeMode = nextMode;

    document.documentElement.dataset.controlMode = nextMode;

    tabs.forEach((tab) => {
      const selected = tab.dataset.controlMode === nextMode;
      tab.classList.toggle('is-active', selected);
      tab.setAttribute('aria-selected', String(selected));
      tab.tabIndex = selected ? 0 : -1;
    });

    panels.forEach((panel) => {
      const selected = panel.dataset.controlModePanel === nextMode;
      panel.classList.toggle('is-active', selected);
      panel.hidden = !selected;
    });

    if (
      nextMode === 'motorbridge' &&
      window.reBotSim &&
      typeof window.reBotSim.stopMotion === 'function'
    ) {
      window.reBotSim.stopMotion();
    }

    try {
      if (!modePicker.hidden) window.localStorage.setItem(STORAGE_KEY, nextMode);
    } catch (error) {
      // Private browsing or a locked-down WebView may reject storage.
    }

    if (!options || !options.silent) {
      const detail = { mode: nextMode, previousMode };
      listeners.forEach((listener) => listener(detail));
      window.dispatchEvent(new CustomEvent('rebot-control-mode-change', { detail }));
    }
  }

  function setMode(mode) {
    if (modePicker.hidden && mode !== 'ros') return;
    if (!MODES.includes(mode) || mode === activeMode) return;
    applyMode(mode);
  }

  function bindTabs(group, select) {
    group.forEach((tab, index) => {
      tab.addEventListener('click', () => select(tab));
      tab.addEventListener('keydown', (event) => {
        let nextIndex = null;
        if (event.key === 'ArrowRight') nextIndex = (index + 1) % group.length;
        if (event.key === 'ArrowLeft') nextIndex = (index - 1 + group.length) % group.length;
        if (event.key === 'Home') nextIndex = 0;
        if (event.key === 'End') nextIndex = group.length - 1;
        if (nextIndex === null) return;
        event.preventDefault();
        group[nextIndex].focus();
        select(group[nextIndex]);
      });
    });
  }

  const sidebar = document.getElementById('control-panel');
  const toggle = document.getElementById('sidebar-collapse');
  // Expanding a section alone shouldn't flash the scroll indicator.
  document.querySelectorAll('.scroll-area').forEach(area => {
    let idleTimer;
    area.addEventListener('scroll', () => {
      if (!idleTimer) area.classList.add('is-scrolling');
      clearTimeout(idleTimer);
      idleTimer = setTimeout(() => {
        area.classList.remove('is-scrolling');
        idleTimer = null;
      }, 650);
    }, { passive: true });
  });

  function showPanel(visible) {
    sidebar.hidden = !visible;
    toggle.setAttribute('aria-expanded', String(visible));
    toggle.dataset.i18nTitle = toggle.dataset.i18nAria = visible ? 'panel.collapse' : 'panel.expand';
    toggle.title = window.rebotI18n.t(toggle.dataset.i18nTitle);
    toggle.setAttribute('aria-label', toggle.title);
  }
  toggle.addEventListener('click', () => showPanel(sidebar.hidden));
  bindTabs(tabs, tab => {
    showPanel(true);
    setMode(tab.dataset.controlMode);
  });

  const tools = sidebar.querySelectorAll('.panel-tabs [role="tab"]');
  bindTabs(tools, selected => {
    tools.forEach(tab => {
      const active = tab === selected;
      tab.setAttribute('aria-selected', String(active));
      tab.tabIndex = active ? 0 : -1;
      document.getElementById(tab.getAttribute('aria-controls')).hidden = !active;
    });
  });

  const layers = document.getElementById('scene-layers');
  document.addEventListener('pointerdown', event => {
    if (!layers.contains(event.target)) layers.open = false;
  });
  layers.addEventListener('keydown', event => {
    if (event.key !== 'Escape' || !layers.open) return;
    // Let an open camera picker consume the first Escape.
    if (CSS.supports('selector(select:open)') && layers.querySelector('select:open')) return;
    layers.open = false;
    layers.querySelector('summary').focus();
  });
  layers.addEventListener('focusout', event => {
    if (event.relatedTarget && !layers.contains(event.relatedTarget)) layers.open = false;
  });

  window.reBotControlMode = {
    get: () => activeMode,
    is: (mode) => activeMode === mode,
    set: setMode,
    onChange(listener) {
      if (typeof listener !== 'function') return function () {};
      listeners.add(listener);
      return () => listeners.delete(listener);
    }
  };

  applyMode(activeMode, { silent: true });
})();
