//Service Worker estático para operación offline preservando cabeceras COOP/COEP y carga perezosa (G6b).

const CACHE_NAME = "landingsim-offline-v1";
const APP_SHELL_PATHS = ["./", "./index.html"];

self.addEventListener("install", (event) => {
  event.waitUntil(
    caches
      .open(CACHE_NAME)
      .then((cache) => cache.addAll(APP_SHELL_PATHS))
      .then(() => self.skipWaiting())
      .catch(() => self.skipWaiting()),
  );
});

self.addEventListener("activate", (event) => {
  event.waitUntil(
    caches
      .keys()
      .then((keys) =>
        Promise.all(
          keys.filter((key) => key !== CACHE_NAME).map((key) => caches.delete(key)),
        ),
      )
      .then(() => self.clients.claim()),
  );
});

function isCacheableSameOriginResponse(response) {
  return Boolean(response && response.ok && response.type === "basic");
}

//Solo cachea recursos bajo demanda: nunca precarga todos los chunks de misiones JSON
self.addEventListener("fetch", (event) => {
  const request = event.request;
  if (request.method !== "GET") {
    return;
  }

  let reqUrl;
  try {
    reqUrl = new URL(request.url);
  } catch {
    return;
  }
  if (reqUrl.origin !== self.location.origin) {
    return;
  }

  //Navegación HTML: red primero para recibir despliegues nuevos y caché local al estar offline
  if (request.mode === "navigate") {
    event.respondWith(
      fetch(request)
        .then((response) => {
          if (isCacheableSameOriginResponse(response)) {
            const copy = response.clone();
            event.waitUntil(caches.open(CACHE_NAME).then((cache) => cache.put(request, copy)));
          }
          return response;
        })
        .catch(() =>
          caches
            .match(request)
            .then((cached) => cached || caches.match("./index.html") || caches.match("./")),
        ),
    );
    return;
  }

  //Assets estáticos, WASM y chunks perezosos: caché primero y llenado bajo demanda
  event.respondWith(
    caches.match(request).then((cached) => {
      if (cached) {
        return cached;
      }
      return fetch(request).then((response) => {
        if (isCacheableSameOriginResponse(response)) {
          const copy = response.clone();
          event.waitUntil(caches.open(CACHE_NAME).then((cache) => cache.put(request, copy)));
        }
        return response;
      });
    }),
  );
});
