// Service Worker — rend l'app utilisable sans connexion internet après le
// premier chargement réussi (terrain de vol = souvent zéro réseau). Met en
// cache la page elle-même + toutes les libs (avant hébergées sur des CDN,
// maintenant en local dans vendor/) et les icônes. Les tuiles de carte
// OpenStreetMap restent en ligne uniquement (pas de cache de tuiles, ça
// n'a pas de sens ici) — tout le reste (scan, balises, backpack, BLE avec
// l'ESP) ne dépend jamais du réseau de toute façon, ça passe par le port
// série/Bluetooth, pas par internet.
const CACHE_VERSION = 'dst-v1';
const PRECACHE_URLS = [
  './',
  'index.html',
  'manifest.json',
  'icons/icon-192.png',
  'icons/icon-512.png',
  'icons/icon-512-maskable.png',
  'vendor/leaflet.min.css',
  'vendor/leaflet.min.js',
  'vendor/crypto-js.min.js',
  'vendor/esptool-js-bundle.js',
  'vendor/images/layers.png',
  'vendor/images/layers-2x.png',
  'vendor/images/marker-icon.png',
  'vendor/images/marker-icon-2x.png',
  'vendor/images/marker-shadow.png',
];

self.addEventListener('install', (event) => {
  event.waitUntil(
    caches.open(CACHE_VERSION).then((cache) => cache.addAll(PRECACHE_URLS))
  );
  self.skipWaiting();
});

self.addEventListener('activate', (event) => {
  event.waitUntil(
    caches.keys().then((keys) =>
      Promise.all(keys.filter((k) => k !== CACHE_VERSION).map((k) => caches.delete(k)))
    )
  );
  self.clients.claim();
});

self.addEventListener('fetch', (event) => {
  const url = new URL(event.request.url);

  // Seules les requêtes same-origin sont interceptées : les tuiles OSM
  // (tile.openstreetmap.org) et tout autre tiers passent en direct,
  // en échouant simplement s'il n'y a pas de réseau.
  if (url.origin !== self.location.origin) return;
  // Le programme du C5 : toujours le dernier, jamais gardé en cache.
  if (url.pathname.includes('/c5/')) return;
  if (event.request.method !== 'GET') return;

  // La page elle-même (navigation / index.html) : réseau d'abord, cache en
  // secours. Sinon, une fois mise en cache une première fois, les mises à
  // jour déployées sur le serveur ne seraient plus jamais vues (cache-first
  // la servirait pour toujours tant que la version de cache ne change pas).
  const isNavigation = event.request.mode === 'navigate' ||
    url.pathname.endsWith('/index.html') || url.pathname.endsWith('/DST/');
  if (isNavigation) {
    event.respondWith(
      fetch(event.request)
        .then((resp) => {
          const copy = resp.clone();
          caches.open(CACHE_VERSION).then((cache) => cache.put(event.request, copy));
          return resp;
        })
        .catch(() => caches.match(event.request).then((c) => c || caches.match('index.html')))
    );
    return;
  }

  // Tout le reste (libs vendor, icônes, manifest) : cache d'abord, ça ne
  // change presque jamais et c'est ce qui permet le hors-ligne instantané.
  event.respondWith(
    caches.match(event.request).then((cached) => {
      if (cached) return cached;
      return fetch(event.request)
        .then((resp) => {
          if (resp.ok) {
            const copy = resp.clone();
            caches.open(CACHE_VERSION).then((cache) => cache.put(event.request, copy));
          }
          return resp;
        })
        .catch(() => cached); // hors-ligne et pas en cache : rien de mieux à faire
    })
  );
});
