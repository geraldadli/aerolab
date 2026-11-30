const CACHE = 'aerolab-v27';
const SHELL = ['./', './index.html', './styles.css', './console.css', './wing-comparison.css', './hybrid-coach.css?v=3', './app.js?v=0.1.9', './physics.js', './wing-experiments.js', './firebase-client.js?v=0.1.1', './firebase-client.js?v=0.1.3', './firebase-client.js?v=0.1.4', './firebase-config.js', './icon.svg', './manifest.webmanifest', './airfoils.html', './airfoils.css?v=2', './airfoils.js?v=4', './airfoil-data.js', './airfoil-experiments.js', './airfoil-experiments.js?v=3'];
SHELL.push('./flight-3d.js', './flight.html', './flight.css', './flight.js?v=2', './flight-physics.js', './flight-designs.js', './flight-design-worker.js');
SHELL.push('./coach-navigation.js?v=3', './coach-navigation.css?v=3');
SHELL.push('./flight-design-lab.html', './trainer-view/flight-view.css', './trainer-view/flight-view.js',
  './trainer-view/scene.js', './trainer-view/preview/replay-model.js', './trainer-view/runtime/rigid-body.js',
  './trainer-view/calm.json', './trainer-view/from-left.json', './trainer-view/from-right.json');
self.addEventListener('install', event => { event.waitUntil(caches.open(CACHE).then(cache => cache.addAll(SHELL)).then(() => self.skipWaiting())); });
self.addEventListener('activate', event => { event.waitUntil(caches.keys().then(keys => Promise.all(keys.filter(key => key.startsWith('aerolab-') && key !== CACHE).map(key => caches.delete(key)))).then(() => self.clients.claim())); });
self.addEventListener('message', event => {
  if (event.data?.type === 'AEROLAB_DATA_CACHE_POLICY') {
    event.ports[0]?.postMessage({ version: CACHE, persistsAirfoilData: false });
  }
});
self.addEventListener('fetch', event => {
  if (event.request.method !== 'GET') return;
  const url = new URL(event.request.url);
  // Airfoil source data remain cloud-hosted and are never stored by this worker.
  if (url.pathname.startsWith('/airfoil-data/')) return;
  const shell = url.origin === self.location.origin;
  const staticSDK = url.origin === 'https://www.gstatic.com' && url.pathname.startsWith('/firebasejs/');
  const font = ['https://fonts.googleapis.com', 'https://fonts.gstatic.com'].includes(url.origin);
  if (!shell && !staticSDK && !font) return;
  event.respondWith(fetch(event.request, shell ? { cache: 'no-cache' } : {}).then(response => {
    if (response.ok) { const clone = response.clone(); caches.open(CACHE).then(cache => cache.put(event.request, clone)); }
    return response;
  }).catch(async () => {
    const cached = await caches.match(event.request);
    if (cached) return cached;
    if (event.request.mode === 'navigate') return caches.match('./index.html');
    return Response.error();
  }));
});
