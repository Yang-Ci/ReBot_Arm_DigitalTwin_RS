const CACHE_NAME = 'rebot-arm-rs-pwa-v204-sweep';
// Cache optional 3D assets only when the user actually opens the console.
const APP_SHELL = [
  '/', '/index.html', '/manifest.webmanifest', '/favicon.png',
  '/models/rs-poses.png', '/rs-handeye-a4.pdf',
  '/css/rebot-sim.css?v=20261229-teach1',
  '/css/wrist-vision.css?v=20261229-sweep1',
  '/css/leader-teleop.css?v=20261227-studio1',
  '/js/appearance.js?v=20261227-studio1',
  '/js/pwa.js?v=20261103-deepseek01',
  '/js/i18n.js?v=20261229-tabletop1',
  '/js/pose-library.js?v=20261229-arm2',
  '/js/ros/rebot-ros-client.js?v=20261229-gravity1',
  '/js/control-mode.js?v=20261228-studio1',
  '/js/camera-window.js?v=20261227-console1',
  '/js/ros/rebot-table-view.js?v=20261229-sweep1',
  '/js/ros/rebot-wrist-vision.js?v=20261229-sweep1',
  '/js/ros/rebot-ros-ui.js?v=20261229-sweep1',
  '/js/ros/rebot-leader-ui.js?v=20261229-follow1',
  '/js/rebot-arm-commands.js?v=20261229-arm2',
  '/js/rebot-arm-plan.js?v=20261229-arm2',
  '/js/rebot-arm-chat.js?v=20261229-chat3',
  '/js/rebot-llm.js?v=20261229-arm2',
  '/js/boot.js?v=20261227-console1'
];

self.addEventListener('install', (event) => {
  event.waitUntil(
    caches.open(CACHE_NAME)
      .then((cache) => cache.addAll(APP_SHELL))
      .then(() => self.skipWaiting())
  );
});

self.addEventListener('activate', (event) => {
  event.waitUntil(
    caches.keys()
      .then((keys) => Promise.all(
        keys.filter((key) => key !== CACHE_NAME).map((key) => caches.delete(key))
      ))
      .then(() => self.clients.claim())
  );
});

self.addEventListener('fetch', (event) => {
  const request = event.request;
  const url = new URL(request.url);

  if (request.method !== 'GET' || url.origin !== self.location.origin) return;

  if (url.pathname.startsWith('/api/')) {
    event.respondWith(fetch(request).catch(function () {
      return new Response('{"error":"network error"}', {
        status: 502,
        headers: { 'Content-Type': 'application/json' }
      });
    }));
    return;
  }

  const isControlAsset = request.mode === 'navigate' ||
    url.pathname.endsWith('.html') ||
    url.pathname.endsWith('.js') ||
    url.pathname.endsWith('.css');

  if (isControlAsset) {
    event.respondWith(
      fetch(request)
        .then((response) => {
          if (!response || response.status !== 200) return response;
          const copy = response.clone();
          caches.open(CACHE_NAME).then((cache) => cache.put(request, copy));
          return response;
        })
        .catch(() => caches.match(request).then((cached) => {
          if (cached) return cached;
          if (request.mode === 'navigate') return caches.match('/index.html');
          return Response.error();
        }))
    );
    return;
  }

  event.respondWith(
    caches.match(request).then((cached) => {
      if (cached) return cached;
      return fetch(request).then((response) => {
        if (!response || response.status !== 200) return response;
        const copy = response.clone();
        caches.open(CACHE_NAME).then((cache) => cache.put(request, copy));
        return response;
      });
    })
  );
});
