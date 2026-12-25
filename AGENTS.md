# Reglas de desarrollo

Este documento establece las directrices estrictas para el desarrollo del simulador. La prioridad absoluta es el **rendimiento (FPS estables, mínima latencia y cero pausas de Garbage Collector)** sobre la legibilidad humana del código.

## 1. Stack Tecnológico y Restricciones

* **Lenguaje:** TypeScript estricto (`strict: true`, `noImplicitAny: true`).

* **Frameworks:** PROHIBIDO el uso de frameworks de UI o de gestión de estado (React, Vue, Angular, Svelte, etc.). Todo el DOM y el ciclo de vida se manejan con Vanilla TS.

* **Renderizado:** Three.js (WebGL2/WebGPU según soporte).

* **Motor de Físicas:** Rapier (`@dimforge/rapier3d` o `rapier3d-compat` compilado a WASM).

* **Cálculo Crítico:** WebAssembly (WASM) para módulos de físicas personalizadas, generación de terreno o cálculos numéricos pesados que excedan las capacidades nativas de Rapier.

## 2. Gestión de Memoria y Cero Basura (Zero-GC)

El *Garbage Collector* (GC) de JavaScript es el enemigo principal en simulaciones en tiempo real.

* **Prohibición de asignaciones en el bucle principal (`update` / `render`):** Nunca instanciar `new THREE.Vector3()`, `new THREE.Quaternion()`, `new THREE.Matrix4()`, objetos literales `{}` ni arrays `[]` dentro de los loops de física o renderizado.

* **Pre-asignación (Object Pooling):** Toda estructura temporal debe declararse fuera del bucle (a nivel de módulo o clase como *scratch variables*) y reutilizarse mediante métodos `.copy()`, `.set()`, `.add()`, etc.

* **TypedArrays:** Para grandes volúmenes de datos (partículas, vértices de terreno, estados de cuerpos), usar exclusivamente `Float32Array`, `Float64Array` o `Uint32Array`.

* **Transferencia de datos JS ↔ WASM:** Minimizar el cruce de la frontera JS/WASM. Pasar punteros de memoria lineal (`WebAssembly.Memory`) en lugar de copiar objetos o arrays entre capas.

## 3. Arquitectura de Físicas (Rapier + Módulos Custom)

* **Timestep Fijo:** El bucle de físicas debe ejecutarse con un paso de tiempo fijo (`dt` constante) desacoplado de la tasa de refresco del monitor (`requestAnimationFrame`), usando un acumulador de tiempo.

* **Sincronización Unidireccional:** Rapier es la única fuente de verdad para posiciones y rotaciones. Three.js solo lee los resultados directamente desde los buffers de Rapier para actualizar matrices.

* **Extensión de Rapier:** Cualquier física compleja adicional (ej. aerodinámica planetaria, consumo de combustible con cambio de centro de masa, propulsión de retrocohetes, gravedad no uniforme) debe implementarse como módulos puros que operan sobre el estado de Rapier aplicando fuerzas/impulsos (`applyImpulse`, `addForce`) o modificando el tensor de inercia directamente.

## 4. Optimización Extrema de Código (TS / JS)

La legibilidad humana es secundaria frente a la velocidad de ejecución del motor V8/SpiderMonkey.

* **Aplanamiento de datos (Data-Oriented Design):** Preferir estructuras de datos contiguas en memoria (Structure of Arrays - SoA) en lugar de Arrays de Objetos (AoS) para maximizar los aciertos de caché (*cache hits*).

* **Inlining manual:** En funciones críticas llamadas miles de veces por frame, evitar la indirección de llamadas a funciones o métodos de clase; expandir la lógica matemática directamente en el sitio.

* **Aritmética rápida:**

  * Usar operaciones bit a bit (`| 0`, `>>`, `<<`) donde sea seguro y más rápido para enteros.

  * Evitar `Math.sqrt()` en comparaciones de distancia (usar distancia al cuadrado).

  * Reemplazar divisiones constantes por multiplicaciones por el inverso (ej. `* 0.5` en lugar de `/ 2`).

* **Evitar polimorfismo y clases pesadas en hot-paths:** Las llamadas a métodos deben ser monomórficas para permitir la optimización *inline caching* del motor JS.

* **Desenrollado de bucles (Loop Unrolling):** Permitido y recomendado en bucles pequeños de tamaño fijo (ej. operaciones de vectores/matrices 3x3 o 4x4).

## 5. Optimización de Three.js

* **Desactivar actualizaciones automáticas:** Poner `matrixAutoUpdate = false` en mallas estáticas o en aquellas cuya matriz se sincronice manualmente desde Rapier.

* **Instancing:** Usar `THREE.InstancedMesh` para cualquier elemento repetitivo (rocas, cráteres, partículas de escape, polvo lunar).

* **Shaders personalizados:** Mover todo cálculo visual posible (deformación de terreno, atmósfera, partículas, HUD diegético) a GLSL/WGSL en la GPU.

* **Minimizar Draw Calls:** Unificar geometrías estáticas (`BufferGeometryUtils.mergeGeometries`) y usar atlas de texturas.

## 6. Concurrencia

* **Web Workers / SharedArrayBuffer:** Si la simulación de física compleja o la generación procedural del terreno amenaza con superar los `16.6ms` por frame (o `8.3ms` para 120Hz), mover el motor de físicas y WASM a un Web Worker comunicándose mediante `SharedArrayBuffer` y `Atomics`.