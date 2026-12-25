import * as THREE from "three";
import { JEZERO_LANDING_RADIUS } from "../physics/marsEnvironment";

//Sección detallada de superficie Mars 2020 en Cráter Jezero (marte_sup_mars2020.md):
//Origen (0, 0) = Octavia E. Butler (18.4447°N, 77.4508°E, -2,569 m MOLA), +X=Este, +Z=Sur
//Malla continua hiperbólica sin costuras (disco 129 km) + parche dinámico fino de seguimiento gradual
export const MARS_CORE_SIZE = 1024;
export const MARS_CORE_SEGMENTS = 192;
const CONTINUOUS_RADIUS_M = 64500;
const CONTINUOUS_SEGMENTS = 224;
const CONTINUOUS_HYPERBOLIC_K = 4.3;
const DETAIL_PATCH_SIZE_M = 1280;
const DETAIL_PATCH_SEGMENTS = 128;
const ROCK_INSTANCE_COUNT = 640;

const SCRATCH_ROCK_POS = new THREE.Vector3();
const SCRATCH_ROCK_QUAT = new THREE.Quaternion();
const SCRATCH_ROCK_EULER = new THREE.Euler();
const SCRATCH_ROCK_SCALE = new THREE.Vector3();
const SCRATCH_ROCK_MAT = new THREE.Matrix4();

//Centro del Cráter Jezero (45 km Ø) respecto a Octavia E. Butler:
//Δlon = +0.1292° -> +7,250 m Este; Δlat = -0.0647° -> +3,827 m Sur
const JEZERO_CENTER_X = 7250;
const JEZERO_CENTER_Z = 3827;
const JEZERO_RADIUS = 22500;

//Cráteres secundarios reales y de referencia (Belva ~900 m cerca del delta + cráteres en Máaz)
const LOCAL_CRATERS = new Float32Array([
  -3150, -1850, 450, 48, 12,
  1450, 1200, 180, 19, 4.5,
  -1150, 920, 110, 11, 2.8,
  410, -280, 32, 3.6, 0.9,
  -210, -340, 24, 2.7, 0.7,
  620, 390, 42, 4.4, 1.1,
  -540, -190, 28, 3.1, 0.8,
  86, -62, 14, 1.5, 0.35,
  -74, 58, 12, 1.3, 0.3,
]);
const LOCAL_CRATER_COUNT = (LOCAL_CRATERS.length / 5) | 0;

//Caída exacta por curvatura esférica de Marte (R = 3,386,931 m) en el plano tangente local
export function marsCurvatureDrop(x: number, z: number): number {
  const r2 = x * x + z * z;
  const rSq = JEZERO_LANDING_RADIUS * JEZERO_LANDING_RADIUS;
  if (r2 >= rSq * 0.25) {
    return -r2 / (2 * JEZERO_LANDING_RADIUS);
  }
  return Math.sqrt(rSq - r2) - JEZERO_LANDING_RADIUS;
}

//Evalúa la elevación topográfica exacta (relativa a -2,569 m MOLA) del corredor Mars 2020
export function sampleJezeroElevation(x: number, z: number): number {
  //1. Piso del Cráter Jezero (45 km Ø) y borde occidental elevado (+850 m a +1050 m)
  const jx = x - JEZERO_CENTER_X;
  const jz = z - JEZERO_CENTER_Z;
  const jDist = Math.hypot(jx, jz);
  const jAngle = Math.atan2(jz, jx);

  let h = 0;

  //Pared y borde elevado del Cráter Jezero (desnivel > 800 m en el borde oeste)
  if (jDist > 16500) {
    const rimClimbT = Math.min(1, (jDist - 16500) / 5600);
    const rimClimb = rimClimbT * rimClimbT * (3 - 2 * rimClimbT);
    //El borde occidental (-X, hacia Nili Fossae/Syrtis) es más alto que el oriental (hacia Isidis)
    const westWeight = 0.68 + 0.36 * Math.max(0, -Math.cos(jAngle));
    const rimCrest =
      Math.exp(-Math.pow((jDist - JEZERO_RADIUS) / 3600, 2)) * 280 * westWeight;
    const ridgeVar =
      1 + 0.14 * Math.sin(jAngle * 5 + 0.6) + 0.09 * Math.cos(jAngle * 11 - 0.9);
    const outerDecay = jDist > JEZERO_RADIUS ? Math.exp(-(jDist - JEZERO_RADIUS) / 26000) : 1;
    h += (rimClimb * 780 * westWeight * outerDecay + rimCrest) * ridgeVar;
  }

  //Valle de entrada Neretva Vallis cortando el borde occidental del cráter hacia el delta
  if (x < -4200 && x > -34000) {
    const canyonCenterZ = -3200 + (x + 5000) * 0.16 + Math.sin(x * 0.00055) * 950;
    const dzCanyon = z - canyonCenterZ;
    const canyonHalfW = 1550;
    if (Math.abs(dzCanyon) < canyonHalfW * 2.2) {
      const cProfile = Math.exp(-(dzCanyon * dzCanyon) / (canyonHalfW * canyonHalfW));
      const lengthMask =
        Math.min(1, Math.max(0, (-x - 4200) / 3500)) *
        Math.min(1, Math.max(0, (34000 + x) / 6000));
      h -= 520 * cProfile * lengthMask;
    }
  }

  //2. Delta Fluvial Occidental (~2.3 km al noroeste de Octavia E. Butler, escarpe 45-60 m)
  //Ápice en (-5400, -3300) abriéndose en abanico hacia el sureste hasta r ≈ 2.3 km del sitio
  const dxApex = x + 5400;
  const dzApex = z + 3300;
  const distApex = Math.hypot(dxApex, dzApex);
  if (distApex < 5200 && dxApex > -1200 && dzApex > -1600) {
    const fanAngle = Math.atan2(dzApex, dxApex) - 0.52;
    if (Math.abs(fanAngle) < 0.72) {
      const angMask = 1 - Math.pow(fanAngle / 0.72, 2);
      //Escarpe frontal abrupto a ~3950 m del ápice (queda a ~2.3 km al NO de (0, 0))
      const scarpEdge = 3900 + Math.sin(fanAngle * 7) * 260;
      const radialT = Math.min(1, Math.max(0, (scarpEdge - distApex) / 340));
      const scarp = radialT * radialT * (3 - 2 * radialT);
      const strataStep = Math.sin(radialT * Math.PI * 3) * 2.2;
      const apexSlope = Math.max(0, (scarpEdge - distApex) * 0.0055);
      h += (48 + apexSlope + strataStep) * scarp * angMask * angMask;
    }
  }

  //3. Formación Máaz (piso suave < 5° en el entorno del aterrizaje) + micro-relieve de regolito
  const maazBroad =
    Math.sin(x * 0.0042 + 0.3) * Math.cos(z * 0.0038 - 0.4) * 3.2 +
    Math.sin(x * 0.011 - z * 0.009 + 0.8) * 1.1;
  const regolithMicro =
    Math.sin(x * 0.065 + z * 0.032) * 0.22 +
    Math.cos(x * 0.16 - z * 0.13) * 0.09;
  h += maazBroad + regolithMicro;

  //4. Unidad Séítah (al oeste/suroeste inmediato: crestas fracturadas + megaripples de 1-2 m)
  const seitahDx = x + 1050;
  const seitahDz = z - 780;
  const seitahDistSq = seitahDx * seitahDx + seitahDz * seitahDz;
  if (seitahDistSq < 1100 * 1100) {
    const u = 1 - Math.sqrt(seitahDistSq) / 1100;
    const mask = u * u * (3 - 2 * u);
    const megaripples = Math.sin(x * 0.36 + z * 0.22) * 1.35;
    const fracturedBedrock =
      Math.cos(x * 0.025 - z * 0.032) * 4.2 + Math.sin(x * 0.07 + z * 0.05) * 1.6;
    h += (megaripples + fracturedBedrock - 3.5) * mask;
  }

  //5. Fracturas tectónicas Nili Fossae (noroeste > 24 km) y bajada hacia Isidis Planitia (este)
  if (x < -18000) {
    const nfMask = Math.min(1, (-x - 18000) / 18000);
    const graben = Math.sin((x * 0.45 + z * 0.89) * 0.00055);
    const trench = graben > 0.55 ? -(graben - 0.55) * 950 : 0;
    h += (320 * nfMask + trench * nfMask);
  } else if (x > 26000) {
    const isidisMask = Math.min(1, (x - 26000) / 28000);
    h -= 420 * isidisMask;
  }

  //6. Cráteres locales en la cuenca (incluyendo Belva cerca del frente del delta)
  for (let i = 0; i < LOCAL_CRATER_COUNT; i = (i + 1) | 0) {
    const base = i * 5;
    const dx = x - (LOCAL_CRATERS[base] ?? 0);
    const dz = z - (LOCAL_CRATERS[base + 1] ?? 0);
    const rad = LOCAL_CRATERS[base + 2] ?? 1;
    const d2 = dx * dx + dz * dz;
    const maxR = rad * 1.6;
    if (d2 >= maxR * maxR) {
      continue;
    }
    const rN = Math.sqrt(d2) / rad;
    const depth = LOCAL_CRATERS[base + 3] ?? 0;
    const rim = LOCAL_CRATERS[base + 4] ?? 0;
    if (rN < 1) {
      const bowl = 1 - rN * rN;
      h -= depth * bowl * bowl;
    }
    const dRim = rN - 1.05;
    h += rim * Math.exp(-dRim * dRim * 14);
  }

  //Funde suavemente el relieve local en radio circular (46-64.5 km) hasta empatar a -460 m con el globo 1:1
  const radialDist = Math.hypot(x, z);
  if (radialDist > 46000) {
    const fadeT = Math.min(1, (radialDist - 46000) / 18500);
    const smooth = fadeT * fadeT * (3 - 2 * fadeT);
    h = h * (1 - smooth) - 460 * smooth;
  }

  return h;
}

//Altura en el marco tangente 1:1 incluyendo la curvatura esférica de Marte
export function sampleMarsWorldY(x: number, z: number): number {
  return sampleJezeroElevation(x, z) + marsCurvatureDrop(x, z);
}

interface MarsSurfaceUniforms {
  uCraftAlt: { value: number };
  uFadeCenter: { value: THREE.Vector2 };
  uFadeInnerR: { value: number };
  uFadeOuterR: { value: number };
  uGlobalOpacity: { value: number };
  uCutoutCenter: { value: THREE.Vector2 };
  uCutoutRadius: { value: number };
  uCutoutActive: { value: number };
}

interface MarsTexturePair {
  map: THREE.CanvasTexture;
  bumpMap: THREE.CanvasTexture;
}

//Genera texturas PBR procedurales compartidas por la malla continua y el parche dinámico
function createMarsSurfaceTextures(): MarsTexturePair {
  const size = 512;
  const colorCanvas = document.createElement("canvas");
  colorCanvas.width = size;
  colorCanvas.height = size;
  const cCtx = colorCanvas.getContext("2d");

  const bumpCanvas = document.createElement("canvas");
  bumpCanvas.width = size;
  bumpCanvas.height = size;
  const bCtx = bumpCanvas.getContext("2d");

  if (cCtx !== null && bCtx !== null) {
    cCtx.fillStyle = "#b5744e";
    cCtx.fillRect(0, 0, size, size);
    bCtx.fillStyle = "#808080";
    bCtx.fillRect(0, 0, size, size);

    let seed = 202102;
    const nextRand = (): number => {
      seed = (seed * 16807) % 2147483647;
      return (seed - 1) / 2147483646;
    };

    for (let i = 0; i < 480; i = (i + 1) | 0) {
      const x = nextRand() * size;
      const y = nextRand() * size;
      const r = 10 + nextRand() * 44;
      const warm = nextRand();
      cCtx.fillStyle = `rgba(${(146 + warm * 54) | 0},${(88 + warm * 38) | 0},${(56 + warm * 24) | 0},0.22)`;
      cCtx.beginPath();
      cCtx.arc(x, y, r, 0, Math.PI * 2);
      cCtx.fill();

      const bv = (104 + warm * 48) | 0;
      bCtx.fillStyle = `rgba(${bv},${bv},${bv},0.2)`;
      bCtx.beginPath();
      bCtx.arc(x, y, r * 0.7, 0, Math.PI * 2);
      bCtx.fill();
    }

    for (let i = 0; i < 650; i = (i + 1) | 0) {
      const x = nextRand() * size;
      const y = nextRand() * size;
      const len = 18 + nextRand() * 72;
      const light = nextRand() > 0.5;
      cCtx.fillStyle = light ? "rgba(208,144,98,0.16)" : "rgba(105,62,42,0.16)";
      cCtx.fillRect(x, y, len, 2.5);
      bCtx.fillStyle = light ? "rgba(170,170,170,0.22)" : "rgba(92,92,92,0.22)";
      bCtx.fillRect(x, y, len, 2);
    }

    for (let i = 0; i < 3600; i = (i + 1) | 0) {
      const x = nextRand() * size;
      const y = nextRand() * size;
      const s = 1 + nextRand() * 2.8;
      const dark = nextRand() > 0.38;
      cCtx.fillStyle = dark ? "rgba(62,44,36,0.45)" : "rgba(218,162,116,0.34)";
      cCtx.fillRect(x, y, s, s);
      bCtx.fillStyle = dark ? "rgba(205,205,205,0.45)" : "rgba(75,75,75,0.35)";
      bCtx.fillRect(x, y, s, s);
    }
  }

  const map = new THREE.CanvasTexture(colorCanvas);
  map.colorSpace = THREE.SRGBColorSpace;
  map.wrapS = THREE.RepeatWrapping;
  map.wrapT = THREE.RepeatWrapping;
  map.anisotropy = 8;

  const bumpMap = new THREE.CanvasTexture(bumpCanvas);
  bumpMap.wrapS = THREE.RepeatWrapping;
  bumpMap.wrapT = THREE.RepeatWrapping;
  bumpMap.anisotropy = 8;

  return { map, bumpMap };
}

//Material PBR con octavas logarítmicas continuas (sin bandas de transición) y fundido circular suave
function createProgressiveMarsMaterial(
  textures: MarsTexturePair,
  cacheKey: string,
  fadeInnerR: number,
  fadeOuterR: number,
  transparentEdge: boolean,
  initialDepthWrite: boolean,
  polygonOffsetFactor: number,
): { material: THREE.MeshStandardMaterial; uniforms: MarsSurfaceUniforms } {
  const uniforms: MarsSurfaceUniforms = {
    uCraftAlt: { value: 135000 },
    uFadeCenter: { value: new THREE.Vector2(0, 0) },
    uFadeInnerR: { value: fadeInnerR },
    uFadeOuterR: { value: fadeOuterR },
    uGlobalOpacity: { value: 1.0 },
    uCutoutCenter: { value: new THREE.Vector2(0, 0) },
    uCutoutRadius: { value: 405 },
    uCutoutActive: { value: 0.0 },
  };

  const mat = new THREE.MeshStandardMaterial({
    map: textures.map,
    bumpMap: textures.bumpMap,
    bumpScale: 0.16,
    vertexColors: true,
    roughness: 0.93,
    metalness: 0.02,
    transparent: transparentEdge,
    depthWrite: initialDepthWrite,
    polygonOffset: polygonOffsetFactor !== 0,
    polygonOffsetFactor,
    polygonOffsetUnits: polygonOffsetFactor,
  });

  mat.customProgramCacheKey = () => cacheKey;
  mat.onBeforeCompile = (shader) => {
    shader.uniforms.uCraftAlt = uniforms.uCraftAlt;
    shader.uniforms.uFadeCenter = uniforms.uFadeCenter;
    shader.uniforms.uFadeInnerR = uniforms.uFadeInnerR;
    shader.uniforms.uFadeOuterR = uniforms.uFadeOuterR;
    shader.uniforms.uGlobalOpacity = uniforms.uGlobalOpacity;
    shader.uniforms.uCutoutCenter = uniforms.uCutoutCenter;
    shader.uniforms.uCutoutRadius = uniforms.uCutoutRadius;
    shader.uniforms.uCutoutActive = uniforms.uCutoutActive;

    shader.vertexShader = shader.vertexShader
      .replace(
        "#include <common>",
        `#include <common>
varying vec2 vTerrainXZ;
varying float vCamDist;`,
      )
      .replace(
        "#include <project_vertex>",
        `#include <project_vertex>
vTerrainXZ = position.xz;
vCamDist = length(mvPosition.xyz);`,
      );

    shader.fragmentShader = shader.fragmentShader
      .replace(
        "#include <common>",
        `#include <common>
uniform float uCraftAlt;
uniform vec2 uFadeCenter;
uniform float uFadeInnerR;
uniform float uFadeOuterR;
uniform float uGlobalOpacity;
uniform vec2 uCutoutCenter;
uniform float uCutoutRadius;
uniform float uCutoutActive;
varying vec2 vTerrainXZ;
varying float vCamDist;`,
      )
      .replace(
        "#include <map_fragment>",
        `#ifdef USE_MAP
  //Mezcla logarítmica continua entre 5 octavas espaciales (1 m -> 8 km) sin saltos visibles de LOD
  float logD = clamp(log2(max(vCamDist, 4.0) * 0.125), 0.0, 12.0);
  float oct = logD * 0.34;
  float idx = floor(oct);
  float frac = smoothstep(0.0, 1.0, fract(oct));
  float f0 = 0.22 / pow(3.6, idx);
  float f1 = f0 / 3.6;
  float f2 = f1 / 3.6;

  mat2 rotA = mat2(0.8, -0.6, 0.6, 0.8);
  mat2 rotB = mat2(0.6, 0.8, -0.8, 0.6);
  vec3 c0 = texture2D(map, vTerrainXZ * f0).rgb;
  vec3 c1 = texture2D(map, (rotA * vTerrainXZ) * f1 + vec2(0.37, 0.19)).rgb;
  vec3 c2 = texture2D(map, (rotB * vTerrainXZ) * f2 + vec2(0.71, 0.53)).rgb;

  vec3 detail = mix(c0 * 0.58 + c1 * 0.42, c1 * 0.58 + c2 * 0.42, frac);
  float altMicro = smoothstep(65000.0, 1500.0, uCraftAlt);
  float orbitalSmooth = smoothstep(28000.0, 105000.0, vCamDist);
  vec3 baseTone = vec3(0.57, 0.34, 0.21);
  detail = mix(mix(baseTone, detail, 0.45 + 0.55 * altMicro), baseTone, orbitalSmooth * 0.62);
  diffuseColor.rgb *= detail * 1.16;

  //Cede profundidad al parche cercano una vez opaco para evitar cortes en cráteres cóncavos
  if (uCutoutActive > 0.5 && length(vTerrainXZ - uCutoutCenter) < uCutoutRadius) {
    discard;
  }

  //Fundido radial circular suave para eliminar bordes cuadrados entre mallas y contra el globo 1:1
  float rFromCenter = length(vTerrainXZ - uFadeCenter);
  float edgeMask = 1.0 - smoothstep(uFadeInnerR, uFadeOuterR, rFromCenter);
  diffuseColor.a *= clamp(edgeMask * uGlobalOpacity, 0.0, 1.0);
  if (diffuseColor.a < 0.005) {
    discard;
  }
#endif`,
      );
  };

  return { material: mat, uniforms };
}

//Calcula la normal analítica exacta del terreno (elimina facetas y bandas de sombreado al variar densidad)
function sampleAnalyticalNormalY(
  x: number,
  z: number,
  outNormals: Float32Array,
  vIdx: number,
): number {
  const eps = 1.5;
  const hL = sampleMarsWorldY(x - eps, z);
  const hR = sampleMarsWorldY(x + eps, z);
  const hD = sampleMarsWorldY(x, z - eps);
  const hU = sampleMarsWorldY(x, z + eps);
  const nx = -(hR - hL) / (2 * eps);
  const nz = -(hU - hD) / (2 * eps);
  const invLen = 1 / Math.hypot(nx, 1, nz);
  const base = vIdx * 3;
  outNormals[base] = nx * invLen;
  outNormals[base + 1] = invLen;
  outNormals[base + 2] = nz * invLen;
  return invLen;
}

//Colorea las unidades geológicas de marte_sup_mars2020.md (Máaz, Séítah, Delta Occidental, bordes)
function writeJezeroVertexColor(
  colors: Float32Array,
  idx: number,
  x: number,
  elev: number,
  z: number,
  normalY: number,
): void {
  const slope = 1 - Math.max(0, Math.min(1, normalY));
  const basaltMix = Math.min(1, Math.max(0, (slope - 0.05) * 4.5));
  const dustNoise = 0.5 + 0.5 * Math.sin(x * 0.004 + z * 0.003) * Math.cos(z * 0.007 - x * 0.005);

  //Color base de Formación Máaz (regolito compactado ocre-rojizo)
  let r = 0.66 + dustNoise * 0.12;
  let g = 0.39 + dustNoise * 0.08;
  let b = 0.24 + dustNoise * 0.05;

  //Delta Fluvial Occidental: sedimentos arcillosos ligeramente más claros y estratificados
  if (x < -1200 && x > -6800 && z < 400 && z > -4800 && elev > 15) {
    const deltaT = Math.min(1, (elev - 15) / 35);
    const strata = 0.94 + 0.08 * Math.sin(elev * 0.55);
    r = (r * (1 - deltaT * 0.45) + 0.78 * deltaT * 0.45) * strata;
    g = (g * (1 - deltaT * 0.45) + 0.52 * deltaT * 0.45) * strata;
    b = (b * (1 - deltaT * 0.45) + 0.34 * deltaT * 0.45) * strata;
  }

  //Unidad Séítah: contraste entre arena brillante y afloramientos rocosos oscuros
  const sDist = Math.hypot(x + 1050, z - 780);
  if (sDist < 1100) {
    const sMask = 1 - sDist / 1100;
    const rippleBright = Math.sin(x * 0.36 + z * 0.22) > 0 ? 0.12 : -0.14;
    r += rippleBright * sMask;
    g += rippleBright * 0.7 * sMask;
    b += rippleBright * 0.45 * sMask;
  }

  //Bordes altos del cráter y mesas de Nili Fossae / Syrtis Major más oscuros y basálticos
  const highTint = Math.min(1, Math.max(0, (elev - 160) / 680));
  r = r * (1 - highTint * 0.28) + 0.44 * highTint * 0.28;
  g = g * (1 - highTint * 0.28) + 0.27 * highTint * 0.28;
  b = b * (1 - highTint * 0.28) + 0.19 * highTint * 0.28;

  //Pendientes pronunciadas descubren roca basáltica oscura
  r = r * (1 - basaltMix) + 0.35 * basaltMix;
  g = g * (1 - basaltMix) + 0.24 * basaltMix;
  b = b * (1 - basaltMix) + 0.19 * basaltMix;

  const base = idx * 3;
  colors[base] = r;
  colors[base + 1] = g;
  colors[base + 2] = b;
}

//Construye el heightfield base compatible con marsDescentPhysics (1,024 m x 1,024 m)
function buildCoreRapierHeights(): Float32Array {
  const vertsPerSide = MARS_CORE_SEGMENTS + 1;
  const half = MARS_CORE_SIZE * 0.5;
  const step = MARS_CORE_SIZE / MARS_CORE_SEGMENTS;
  const rapierHeights = new Float32Array(vertsPerSide * vertsPerSide);

  for (let row = 0; row < vertsPerSide; row = (row + 1) | 0) {
    const z = -half + row * step;
    for (let col = 0; col < vertsPerSide; col = (col + 1) | 0) {
      const x = -half + col * step;
      rapierHeights[col * vertsPerSide + row] = sampleMarsWorldY(x, z);
    }
  }
  return rapierHeights;
}

//Construye una única malla circular continua con densidad hiperbólica suave (cero cortes ni 3 niveles)
function buildContinuousJezeroDiskMesh(material: THREE.Material): THREE.Mesh {
  const segs = CONTINUOUS_SEGMENTS;
  const vertsPerSide = segs + 1;
  const vertCount = vertsPerSide * vertsPerSide;
  const invSinhK = 1 / Math.sinh(CONTINUOUS_HYPERBOLIC_K);

  const positions = new Float32Array(vertCount * 3);
  const normals = new Float32Array(vertCount * 3);
  const uvs = new Float32Array(vertCount * 2);
  const colors = new Float32Array(vertCount * 3);

  for (let row = 0; row < vertsPerSide; row = (row + 1) | 0) {
    const v = -1 + (2 * row) / segs;
    const v2Half = 0.5 * v * v;
    for (let col = 0; col < vertsPerSide; col = (col + 1) | 0) {
      const u = -1 + (2 * col) / segs;
      const u2Half = 0.5 * u * u;

      //Mapeo elíptico suave cuadrado -> disco circular sin polos ni esquinas
      const dx = u * Math.sqrt(Math.max(0, 1 - v2Half));
      const dz = v * Math.sqrt(Math.max(0, 1 - u2Half));
      const rUnit = Math.hypot(dx, dz);
      const rScaled =
        rUnit > 1e-7
          ? (CONTINUOUS_RADIUS_M * Math.sinh(CONTINUOUS_HYPERBOLIC_K * rUnit) * invSinhK) / rUnit
          : 0;

      const x = dx * rScaled;
      const z = dz * rScaled;
      const elev = sampleJezeroElevation(x, z);
      const y = elev + marsCurvatureDrop(x, z);

      const vIdx = row * vertsPerSide + col;
      positions[vIdx * 3] = x;
      positions[vIdx * 3 + 1] = y;
      positions[vIdx * 3 + 2] = z;
      uvs[vIdx * 2] = col / segs;
      uvs[vIdx * 2 + 1] = row / segs;

      const ny = sampleAnalyticalNormalY(x, z, normals, vIdx);
      writeJezeroVertexColor(colors, vIdx, x, elev, z, ny);
    }
  }

  const indices = new Uint32Array(segs * segs * 6);
  let ptr = 0;
  for (let row = 0; row < segs; row = (row + 1) | 0) {
    for (let col = 0; col < segs; col = (col + 1) | 0) {
      const a = row * vertsPerSide + col;
      const b = a + 1;
      const c = a + vertsPerSide;
      const d = c + 1;
      indices[ptr++] = a;
      indices[ptr++] = c;
      indices[ptr++] = b;
      indices[ptr++] = b;
      indices[ptr++] = c;
      indices[ptr++] = d;
    }
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geo.setAttribute("normal", new THREE.BufferAttribute(normals, 3));
  geo.setAttribute("uv", new THREE.BufferAttribute(uvs, 2));
  geo.setAttribute("color", new THREE.BufferAttribute(colors, 3));
  geo.setIndex(new THREE.BufferAttribute(indices, 1));
  geo.computeBoundingSphere();

  const mesh = new THREE.Mesh(geo, material);
  mesh.name = "MarsJezeroContinuousMesh";
  mesh.receiveShadow = true;
  mesh.castShadow = false;
  mesh.matrixAutoUpdate = false;
  mesh.updateMatrix();
  return mesh;
}

//Parche dinámico de alta resolución (10 m/celda) que acompaña al vehículo y emerge gradualmente al descender
interface DynamicDetailPatch {
  mesh: THREE.Mesh;
  positions: Float32Array;
  normals: Float32Array;
  colors: Float32Array;
  posAttr: THREE.BufferAttribute;
  normAttr: THREE.BufferAttribute;
  colorAttr: THREE.BufferAttribute;
  centerX: number;
  centerZ: number;
}

function buildDynamicDetailPatch(material: THREE.Material): DynamicDetailPatch {
  const segs = DETAIL_PATCH_SEGMENTS;
  const vertsPerSide = segs + 1;
  const vertCount = vertsPerSide * vertsPerSide;

  const positions = new Float32Array(vertCount * 3);
  const normals = new Float32Array(vertCount * 3);
  const uvs = new Float32Array(vertCount * 2);
  const colors = new Float32Array(vertCount * 3);

  for (let row = 0; row < vertsPerSide; row = (row + 1) | 0) {
    for (let col = 0; col < vertsPerSide; col = (col + 1) | 0) {
      const vIdx = row * vertsPerSide + col;
      uvs[vIdx * 2] = col / segs;
      uvs[vIdx * 2 + 1] = row / segs;
    }
  }

  const indices = new Uint32Array(segs * segs * 6);
  let ptr = 0;
  for (let row = 0; row < segs; row = (row + 1) | 0) {
    for (let col = 0; col < segs; col = (col + 1) | 0) {
      const a = row * vertsPerSide + col;
      const b = a + 1;
      const c = a + vertsPerSide;
      const d = c + 1;
      indices[ptr++] = a;
      indices[ptr++] = c;
      indices[ptr++] = b;
      indices[ptr++] = b;
      indices[ptr++] = c;
      indices[ptr++] = d;
    }
  }

  const posAttr = new THREE.BufferAttribute(positions, 3);
  const normAttr = new THREE.BufferAttribute(normals, 3);
  const colorAttr = new THREE.BufferAttribute(colors, 3);
  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", posAttr);
  geo.setAttribute("normal", normAttr);
  geo.setAttribute("uv", new THREE.BufferAttribute(uvs, 2));
  geo.setAttribute("color", colorAttr);
  geo.setIndex(new THREE.BufferAttribute(indices, 1));

  const mesh = new THREE.Mesh(geo, material);
  mesh.name = "MarsDynamicClosePatch";
  mesh.receiveShadow = true;
  mesh.castShadow = false;
  mesh.matrixAutoUpdate = false;
  mesh.frustumCulled = false;
  mesh.updateMatrix();

  const patch: DynamicDetailPatch = {
    mesh,
    positions,
    normals,
    colors,
    posAttr,
    normAttr,
    colorAttr,
    centerX: 1e9,
    centerZ: 1e9,
  };
  rebuildDynamicDetailPatch(patch, 0, 0);
  return patch;
}

//Reescribe in-place los buffers del parche cercano sin asignaciones al recolocar sobre la zona de descenso
function rebuildDynamicDetailPatch(patch: DynamicDetailPatch, cx: number, cz: number): void {
  const segs = DETAIL_PATCH_SEGMENTS;
  const vertsPerSide = segs + 1;
  const half = DETAIL_PATCH_SIZE_M * 0.5;
  const step = DETAIL_PATCH_SIZE_M / segs;

  for (let row = 0; row < vertsPerSide; row = (row + 1) | 0) {
    const z = cz - half + row * step;
    for (let col = 0; col < vertsPerSide; col = (col + 1) | 0) {
      const x = cx - half + col * step;
      const elev = sampleJezeroElevation(x, z);
      const y = elev + marsCurvatureDrop(x, z) + 0.03;
      const vIdx = row * vertsPerSide + col;
      patch.positions[vIdx * 3] = x;
      patch.positions[vIdx * 3 + 1] = y;
      patch.positions[vIdx * 3 + 2] = z;

      const ny = sampleAnalyticalNormalY(x, z, patch.normals, vIdx);
      writeJezeroVertexColor(patch.colors, vIdx, x, elev, z, ny);
    }
  }

  patch.centerX = cx;
  patch.centerZ = cz;
  patch.posAttr.needsUpdate = true;
  patch.normAttr.needsUpdate = true;
  patch.colorAttr.needsUpdate = true;
  patch.mesh.geometry.computeBoundingSphere();
}

//Datos base preasignados para reposicionar y escalar gradualmente las rocas instanciadas (Zero-GC)
interface RockScatterState {
  mesh: THREE.InstancedMesh;
  offsetsX: Float32Array;
  offsetsZ: Float32Array;
  baseScalesX: Float32Array;
  baseScalesY: Float32Array;
  baseScalesZ: Float32Array;
  rotX: Float32Array;
  rotY: Float32Array;
  rotZ: Float32Array;
  centerX: number;
  centerZ: number;
  lastReveal: number;
}

//Dispersa rocas basálticas de la formación Máaz y bloqueos del borde de Séítah en un solo draw call
function buildInstancedMarsRocks(): RockScatterState {
  const rockGeo = new THREE.IcosahedronGeometry(0.5, 1);
  const pos = rockGeo.getAttribute("position");
  for (let i = 0; i < pos.count; i = (i + 1) | 0) {
    const vx = pos.getX(i);
    const vy = pos.getY(i);
    const vz = pos.getZ(i);
    const n = 0.78 + 0.34 * Math.sin(vx * 7.3 + vy * 5.1) * Math.cos(vz * 6.7 - vx * 3.9);
    pos.setXYZ(i, vx * n, vy * n * 0.68, vz * n);
  }
  rockGeo.computeVertexNormals();

  const rockMat = new THREE.MeshStandardMaterial({
    color: 0x5c4235,
    roughness: 0.9,
    metalness: 0.06,
  });

  const instanced = new THREE.InstancedMesh(rockGeo, rockMat, ROCK_INSTANCE_COUNT);
  instanced.castShadow = true;
  instanced.receiveShadow = true;
  instanced.matrixAutoUpdate = false;
  instanced.frustumCulled = false;

  const offsetsX = new Float32Array(ROCK_INSTANCE_COUNT);
  const offsetsZ = new Float32Array(ROCK_INSTANCE_COUNT);
  const baseScalesX = new Float32Array(ROCK_INSTANCE_COUNT);
  const baseScalesY = new Float32Array(ROCK_INSTANCE_COUNT);
  const baseScalesZ = new Float32Array(ROCK_INSTANCE_COUNT);
  const rotX = new Float32Array(ROCK_INSTANCE_COUNT);
  const rotY = new Float32Array(ROCK_INSTANCE_COUNT);
  const rotZ = new Float32Array(ROCK_INSTANCE_COUNT);
  const rockColor = new THREE.Color();

  let seed = 8831;
  const nextRand = (): number => {
    seed = (seed * 16807) % 2147483647;
    return (seed - 1) / 2147483646;
  };

  for (let i = 0; i < ROCK_INSTANCE_COUNT; i = (i + 1) | 0) {
    const angle = nextRand() * Math.PI * 2;
    const radius = 10 + Math.pow(nextRand(), 1.35) * 480;
    offsetsX[i] = Math.cos(angle) * radius;
    offsetsZ[i] = Math.sin(angle) * radius;

    const sizeBase = 0.18 + Math.pow(nextRand(), 2.5) * 1.9;
    baseScalesX[i] = sizeBase * (0.8 + nextRand() * 0.55);
    baseScalesY[i] = sizeBase * (0.45 + nextRand() * 0.45);
    baseScalesZ[i] = sizeBase * (0.8 + nextRand() * 0.55);
    rotX[i] = nextRand() * 0.4;
    rotY[i] = nextRand() * Math.PI * 2;
    rotZ[i] = nextRand() * 0.4;

    const shade = 0.72 + nextRand() * 0.45;
    rockColor.setRGB(0.42 * shade, 0.3 * shade, 0.24 * shade);
    instanced.setColorAt(i, rockColor);
  }
  if (instanced.instanceColor !== null) {
    instanced.instanceColor.needsUpdate = true;
  }

  const state: RockScatterState = {
    mesh: instanced,
    offsetsX,
    offsetsZ,
    baseScalesX,
    baseScalesY,
    baseScalesZ,
    rotX,
    rotY,
    rotZ,
    centerX: 1e9,
    centerZ: 1e9,
    lastReveal: -1,
  };
  updateRockScatter(state, 0, 0, 1);
  return state;
}

function updateRockScatter(state: RockScatterState, cx: number, cz: number, reveal: number): void {
  const clamped = Math.max(0, Math.min(1, reveal));
  state.mesh.visible = clamped > 0.01;
  if (!state.mesh.visible) {
    state.lastReveal = clamped;
    return;
  }
  const moved = Math.abs(cx - state.centerX) > 1 || Math.abs(cz - state.centerZ) > 1;
  if (!moved && Math.abs(clamped - state.lastReveal) < 0.03) {
    return;
  }
  state.centerX = cx;
  state.centerZ = cz;
  state.lastReveal = clamped;

  for (let i = 0; i < ROCK_INSTANCE_COUNT; i = (i + 1) | 0) {
    const x = cx + (state.offsetsX[i] ?? 0);
    const z = cz + (state.offsetsZ[i] ?? 0);
    const y = sampleMarsWorldY(x, z);
    const sx = (state.baseScalesX[i] ?? 0.3) * clamped;
    const sy = (state.baseScalesY[i] ?? 0.2) * clamped;
    const sz = (state.baseScalesZ[i] ?? 0.3) * clamped;

    SCRATCH_ROCK_POS.set(x, y + sy * 0.22, z);
    SCRATCH_ROCK_EULER.set(state.rotX[i] ?? 0, state.rotY[i] ?? 0, state.rotZ[i] ?? 0);
    SCRATCH_ROCK_QUAT.setFromEuler(SCRATCH_ROCK_EULER);
    SCRATCH_ROCK_SCALE.set(sx, sy, sz);
    SCRATCH_ROCK_MAT.compose(SCRATCH_ROCK_POS, SCRATCH_ROCK_QUAT, SCRATCH_ROCK_SCALE);
    state.mesh.setMatrixAt(i, SCRATCH_ROCK_MAT);
  }
  state.mesh.instanceMatrix.needsUpdate = true;
  state.mesh.updateMatrix();
}

export interface MarsTerrainAsset {
  readonly group: THREE.Group;
  readonly rapierHeights: Float32Array;
  readonly coreSize: number;
  readonly coreSegments: number;
  readonly updateLod: (craftWorldX: number, craftWorldZ: number, altitudeAglM: number) => void;
}

export function createMarsJezeroDetail(): MarsTerrainAsset {
  const textures = createMarsSurfaceTextures();
  const rapierHeights = buildCoreRapierHeights();

  //Malla continua sin costuras (129 km) con fundido circular suave hacia el globo planetario 1:1
  const diskProg = createProgressiveMarsMaterial(
    textures,
    "mars_jezero_continuous_v3",
    43000,
    63800,
    true,
    true,
    -1,
  );
  const continuousMesh = buildContinuousJezeroDiskMesh(diskProg.material);
  continuousMesh.renderOrder = -2;

  //Parche dinámico de alta resolución (10 m/celda) con borde circular transparente y emergencia gradual
  const closeProg = createProgressiveMarsMaterial(
    textures,
    "mars_jezero_close_patch_v3",
    420,
    615,
    true,
    false,
    -3,
  );
  const closePatch = buildDynamicDetailPatch(closeProg.material);
  closePatch.mesh.renderOrder = -1;
  const rocks = buildInstancedMarsRocks();

  const group = new THREE.Group();
  group.name = "MarsJezeroCorridor1to1";
  group.matrixAutoUpdate = false;
  group.add(continuousMesh, closePatch.mesh, rocks.mesh);
  group.updateMatrix();

  const updateLod = (craftWorldX: number, craftWorldZ: number, altitudeAglM: number): void => {
    const alt = Math.max(0, altitudeAglM);
    diskProg.uniforms.uCraftAlt.value = alt;
    closeProg.uniforms.uCraftAlt.value = alt;

    //Funde gradualmente el corredor regional Jezero entre 125 km y 45 km (y 240->125 km radial)
    const diskT = Math.max(0, Math.min(1, (125000 - alt) / 80000));
    const diskSmooth = diskT * diskT * (3 - 2 * diskT);
    const distFromJezero = Math.hypot(craftWorldX, craftWorldZ);
    const rangeT = Math.max(0, Math.min(1, (240000 - distFromJezero) / 115000));
    const rangeSmooth = rangeT * rangeT * (3 - 2 * rangeT);
    const diskOpacity = diskSmooth * rangeSmooth;
    diskProg.uniforms.uGlobalOpacity.value = diskOpacity;
    continuousMesh.visible = diskOpacity > 0.008;

    //Emerge gradualmente el parche fino de 10 m entre 9.5 km y 1.8 km AGL centrado bajo la nave
    const closeT = Math.max(0, Math.min(1, (9500 - alt) / 7700));
    const closeSmooth = closeT * closeT * (3 - 2 * closeT);
    const inJezeroCorridor = distFromJezero < 62500;
    const closeOpacity = inJezeroCorridor ? closeSmooth : 0;
    closeProg.uniforms.uGlobalOpacity.value = closeOpacity;
    closePatch.mesh.visible = closeOpacity > 0.008;

    if (closePatch.mesh.visible) {
      const snapX = Math.round(craftWorldX / 128) * 128;
      const snapZ = Math.round(craftWorldZ / 128) * 128;
      if (Math.abs(snapX - closePatch.centerX) > 256 || Math.abs(snapZ - closePatch.centerZ) > 256) {
        rebuildDynamicDetailPatch(closePatch, snapX, snapZ);
        closeProg.uniforms.uFadeCenter.value.set(snapX, snapZ);
        diskProg.uniforms.uCutoutCenter.value.set(snapX, snapZ);
      }
    }

    const closeFullyOpaque = closeOpacity > 0.995;
    closeProg.material.depthWrite = closeFullyOpaque;
    diskProg.uniforms.uCutoutActive.value = closeFullyOpaque ? 1.0 : 0.0;

    //Escala suavemente las rocas basálticas entre 1,800 m y 350 m AGL sin aparición repentina
    const rockT = Math.max(0, Math.min(1, (1800 - alt) / 1450));
    const rockSmooth = inJezeroCorridor ? rockT * rockT * (3 - 2 * rockT) : 0;
    updateRockScatter(rocks, closePatch.centerX, closePatch.centerZ, rockSmooth);
  };

  return {
    group,
    rapierHeights,
    coreSize: MARS_CORE_SIZE,
    coreSegments: MARS_CORE_SEGMENTS,
    updateLod,
  };
}
