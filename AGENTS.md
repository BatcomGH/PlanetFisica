# AGENTS.md / REGLAS.md — Contrato Operativo del Simulador Planetario Universal

> **Directiva Suprema:** La prioridad absoluta es el **máximo rendimiento ($< 2.5\text{ ms}$ en WASM, determinismo bit-a-bit, Zero-Heap y Zero-GC)** y la **física emergente real** por encima de la legibilidad humana del código.

## 1. Protocolo de Sesión, Alcance y Verificación (OBLIGATORIO)

* **Lectura de contexto:** Al iniciar sesión, leer `STATUS.md` (estado actual, structs congelados y offsets) y **únicamente** la sección del plan correspondiente a la fase solicitada (`PLAN.md`, `PLAN_SUBMOTOR.md`, `Mars2020_plan_vuelo.md` o `PLAN_SIMGEN.md`).
* **Control de alcance:** **PROHIBIDO** modificar archivos fuera de la fase activa, implementar fases futuras sin instrucción explícita o "limpiar/embellecer" código ya optimizado y validado.
* **Cero APIs inventadas:** Antes de invocar métodos de `rapier3d-f64` o `nalgebra`, verificar las firmas reales del crate instalado en el workspace.
* **Verificación obligatoria antes de cerrar cualquier tarea:**
  1. `cargo test --release`
  2. `RUSTFLAGS="-C target-feature=+simd128" wasm-pack build --target web --release`
  3. `npx tsc --noEmit` (si se tocó TypeScript)
* **Relevo (`STATUS.md`):** Al terminar una fase en verde, actualizar `STATUS.md` (máximo 20 líneas: structs congelados, offsets del puente WASM y último comando de prueba exitoso).

## 2. Stack Tecnológico y Cero Backend (INVARIANTE)

* **Binario Único Rust $\to$ WASM:** Todo el núcleo físico (`rapier3d-f64`, `nalgebra`, aerodinámica, termodinámica, masa variable, propulsión y GNC integrado) compila en **un único `.wasm`** con `opt-level = 3`, `lto = true`, `codegen-units = 1` y `+simd128`.
* **PROHIBIDO** usar `@dimforge/rapier3d` o `rapier3d-compat` en JS/TS.
* **Frontend:** Vanilla TypeScript (`strict: true`, `noImplicitAny: true`) + Three.js (WebGL2/WebGPU). **PROHIBIDO** React, Vue, Angular, Svelte o cualquier framework de UI/estado.
* **100% Client-Side:** Salida estrictamente estática (`.html`, `.js`, `.wasm`, `.json`). Sin backend; persistencia local únicamente vía **IndexedDB** y **File API**.

## 3. Reglas Anti-Trampa (Física Emergente Real)

* **PROHIBIDO** usar `set_translation`, `set_rotation`, `set_linvel` o `set_angvel` dentro del *hot loop* de simulación (únicas excepciones permitidas: inicialización, reajuste de `FloatingOrigin` y corrección exacta de momento lineal $\vec{\omega} \times \Delta\vec{r}_{CG}$ al mover el CG).
* **PROHIBIDO** disparar fases de vuelo por reloj global (`elapsed_time`) en lugar de condiciones físicas medidas/estimadas (solo se permiten retardos internos de hardware como persistencia de contacto o temporizador de secuencia pirotécnica).
* **PROHIBIDO** hardcodear constantes de telemetría final (ej. resultados de Jezero) dentro de `src/` (solo permitidas en `tests/`), ni agregar clamps/amortiguadores estéticos (`vel *= 0.99`, `pos.y.max(...)`).
* **Unidades SI estrictas (`f64`):** `m`, `s`, `kg`, `N`, `Pa`, `K`, `rad`. Cualquier valor en $\text{W/cm}^2$ se convierte a $\text{W/m}^2$ ($\times 10^4$) al cargarse.
* **Guardas de dominio obligatorias:** Proteger toda división, raíz, logaritmo o función trigonométrica inversa (`denom.max(1e-12)`, `temp.max(1.0)`, `acos/asin` acotados a `[-1.0, 1.0]`).
* **PROHIBIDO** modificar el submotor de físicas a la hora de integrar un nuevo vehículo o misión. El submotor debe de ser totalmente ciego a las misiones y vehículos y simular las físicas de manera emergente. Además, se tiene que buscar evitar la recompilación en cada caso de misión.

## 4. Memoria y Optimización Extrema (Rust + TS)

* **Rust (`Zero-Heap` en `step()`):** **PROHIBIDO** `Vec::push`, `Box::new`, `HashMap`, `String`, `format!` o `dyn Trait` en el *hot loop*. Usar arreglos fijos (`[T; MAX_N]`), bitmasks (`u16`/`u32`), `enum` dispatch y pools prealocados en `init_mission()`.
* **TypeScript (`Zero-GC` en `requestAnimationFrame`):** **PROHIBIDO** `new THREE.Vector3()`, `new THREE.Quaternion()`, `new THREE.Matrix4()`, `{}` o `[]` dentro de los bucles de actualización/render. Reutilizar *scratch variables* a nivel de módulo.
* **Puente Zero-Copy:** **PROHIBIDO** serializar JSON o copiar arrays por frame. Exponer punteros estáticos desde WASM y crear vistas `Float32Array`/`Float64Array`/`Uint32Array` sobre `wasm.memory.buffer` una sola vez (recreándolas solo si el buffer crece).
* **Data-Oriented Design y Bajo Nivel:**
  * Usar SoA alineado a 64 bytes (`#[repr(align(64))]`) para vectorización `simd128`.
  * Escribir *hot-paths* **branchless** (`.max(0.0)`, `.clamp()`, máscaras `0.0`/`1.0`, `v128_bitselect`) y LUTs $O(1)$.
  * Usar `#[inline(always)]` en kernels críticos de Rust, *loop unrolling* en matrices $3\times 3$ / $4\times 4$, distancia al cuadrado en lugar de `sqrt()`, multiplicación por inverso en lugar de división constante y llamadas monomórficas en TS.

## 5. Física Unificada sobre `rapier3d-f64`

* **Floating Origin (`f64` $\to$ `f32`):** Simulación interna en `f64`; origen visual desplazado en WASM al superar $500\text{ m}$ exportando deltas en `f32` a Three.js.
* **Único Dueño de la Masa:** Solo `MassPropertiesManager` / `MassPropertiesPool` puede llamar a `set_additional_mass_properties` en Rapier. Todos los colisionadores de vehículos deben tener `.density(0.0)`.
* **Diagonalización segura:** En `nalgebra::SymmetricEigen`, forzar siempre $\det(Q) > 0.0$ (mano derecha) antes de construir el cuaternión de inercia principal.
* **Sloshing y Paracaídas:** El *sloshing* es siempre analítico en stack (**PROHIBIDO** usar *joints* de Rapier para propelente). Si se suma masa añadida $m_{add}$ al paracaídas, compensar obligatoriamente el peso falso con $+m_{add}\vec{g}(h)$.
* **Colisiones:** **PROHIBIDO** `Trimesh` dinámico; usar `ColliderBuilder::compound` de primitivas/cascos convexos, `InteractionGroups` con guarda de $20\text{ ms}$ en separaciones y `enable_ccd(true)` en piezas rápidas.

## 6. Three.js, Modelos Procedurales y Compatibilidad Multi-Dispositivo

* **Three.js:** `matrixAutoUpdate = false` en toda malla estática o sincronizada desde WASM; usar `THREE.InstancedMesh` para elementos repetitivos y shaders GLSL/WGSL para plasma, calor y polvo PSI.
* **Geometría de Vehículos (Procedural Hoy, `.glb` Pospuesto):** Construir vehículos con primitivas procedurales de Three.js, colisionadores compuestos de Rapier y mallas aero analíticas a través de `VehicleBlueprint` (`GeometrySource`). **NO implementar cargador de Blender (`.glb`) todavía**; únicamente mantener desacoplada la interfaz y respetar el origen estructural `(0, 0, 0)` para conectarlo en el futuro.
* **Multi-Dispositivo y Determinismo:** `dt` físico estrictamente fijo. Limitar el acumulador a `max_steps_per_frame = 4` (en dispositivos lentos corre en cámara lenta determinista sin congelar la pestaña). Degradar solo calidad visual, **nunca** `dt` ni `f64`.
* **Concurrencia:** Soportar Web Worker + `SharedArrayBuffer` mediante `public/_headers` (`COOP`/`COEP`), con fallback automático al hilo principal si `crossOriginIsolated === false`.

## 7. Fronteras de Generalización (Respetar Hoy, Implementar en su Fase)

* **Aislamiento Ciego del GNC:** Ninguna computadora de vuelo puede importar `PlanetConfig` ni leer estado *ground truth* de Rapier; toda comunicación pasa exclusivamente por `#[repr(C)] SensorBus` $\to$ `#[repr(C)] CommandBus`.
* **Cero Hardcoding de Entorno/Nave:** Evitar condicionales por nombre de planeta o pieza en el núcleo físico; usar índices (`body_id`, `material_id`, `engine_id`) y máscaras de bits.