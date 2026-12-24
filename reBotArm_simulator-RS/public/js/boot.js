(function () {
  const panel = document.querySelector('.control-panel');
  const dialog = document.getElementById('camera-dialog');
  // Connection diagnostics and camera previews can work without WebGL.
  // Motion, teaching and controller changes wait for model initialization.
  const waiting = panel.querySelectorAll([
    '.section:not(.ros-section, .camera-section, .log-section, .safety-section)',
    '.ros-section .switch-row', '.ros-section .button-grid:not(:has(#ros-connect))',
    '.camera-section .button-grid', '#reset-camera', '#sidebar-collapse'
  ].join(','));
  for (const control of waiting) control.inert = true;
  panel.inert = false;
  window.addEventListener('rebot-model-ready', () => {
    for (const control of waiting) control.inert = false;
  }, { once: true });

  function loadConsole() {
    // Request geometry in parallel with Three.js. Older servers only have STL.
    window.reBotVisuals = fetch('./api/visuals-v1')
      .then(response => response.ok ? response.arrayBuffer() : null)
      .catch(() => null);
    const scripts = document.getElementById('console-scripts').content.querySelectorAll('script');
    for (const source of scripts) {
      const script = document.createElement('script');
      script.async = false; // parallel downloads with ordered execution
      script.src = source.getAttribute('src');
      script.onerror = () => {
        document.getElementById('loading-text').textContent = window.rebotI18n.t('load.error');
      };
      document.body.appendChild(script);
    }
  }

  if (dialog.open && window.location.search === '?view=cameras') {
    dialog.addEventListener('close', loadConsole, { once: true });
  } else {
    loadConsole();
  }
})();
