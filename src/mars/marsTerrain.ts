import * as THREE from "three";
import { JEZERO_LANDING_RADIUS } from "../physics/marsEnvironment";

//Sección detallada de superficie Mars 2020 en Cráter Jezero (marte_sup_mars2020.md):
//Origen (0, 0) = Octavia E. Butler (18.4447°N, 77.4508°E, -2,569 m MOLA), +X=Este, +Z=Sur
//3 mallas anidadas curvadas sobre la esfera 1:1 de Marte (1 km físico + 16 km cuenca/delta + 130 km corredor)
export const MARS_CORE_SIZE = 1024;
export const MARS_CORE_SEGMENTS = 192;
const MID_SIZE = 16000;
const MID_SEGMENTS = 168;
const MACRO_SIZE = 130000;
const MACRO_SEGMENTS = 168;
const ROCK_INSTANCE_COUNT = 640;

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

  //Funde suavemente el relieve local en radio circular (46-64.5 km) hasta empatar a -260 m con el globo 1:1
  const radialDist = Math.hypot(x, z);
  if (radialDist > 46000) {
    const fadeT = Math.min(1, (radialDist - 46000) / 18500);
    const smooth = fadeT * fadeT * (3 - 2 * fadeT);
    h = h * (1 - smooth) - 260 * smooth;
  }

  return h;
}

//Altura en el marco tangente 1:1 incluyendo la curvatura esférica de Marte
export function sampleMarsWorldY(x: number, z: number): number {
  return sampleJezeroElevation(x, z) + marsCurvatureDrop(x, z);
}

//Texturas PBR procedurales de regolito marciano con muestreo multiescala (1 m a 125 km sin mosaico)
function createMarsSurfaceMaterial(): THREE.MeshStandardMaterial {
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

  const mat = new THREE.MeshStandardMaterial({
    map,
    bumpMap,
    bumpScale: 0.14,
    vertexColors: true,
    roughness: 0.93,
    metalness: 0.02,
  });

  mat.onBeforeCompile = (shader) => {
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
varying vec2 vTerrainXZ;
varying float vCamDist;`,
      )
      .replace(
        "#include <map_fragment>",
        `#ifdef USE_MAP
  vec3 cNear = texture2D(map, vTerrainXZ * 0.14).rgb;
  vec3 cMid = texture2D(map, vTerrainXZ * 0.015 + vec2(0.37, 0.19)).rgb;
  vec2 rotMacro = mat2(0.8, -0.6, 0.6, 0.8) * vTerrainXZ;
  vec3 cMacroA = texture2D(map, vTerrainXZ * 0.00095 + vec2(0.71, 0.53)).rgb;
  vec3 cMacroB = texture2D(map, rotMacro * 0.00062 + vec2(0.23, 0.81)).rgb;
  vec3 cMacro = mix(cMacroA, cMacroB, 0.5);
  float midBlend = smoothstep(80.0, 900.0, vCamDist);
  float macroBlend = smoothstep(1500.0, 18000.0, vCamDist);
  float orbitalBlend = smoothstep(24000.0, 75000.0, vCamDist);
  vec3 detail = mix(cNear * 0.55 + cMid * 0.45, cMid * 0.55 + cMacro * 0.45, midBlend);
  detail = mix(detail, cMacro * 0.65 + vec3(0.56, 0.34, 0.22) * 0.35, macroBlend);
  detail = mix(detail, vec3(0.58, 0.34, 0.21), orbitalBlend * 0.65);
  diffuseColor.rgb *= detail * 1.15;
#endif`,
      );
  };

  return mat;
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

//Construye el parche físico central (1,024 m x 1,024 m) y el heightfield exacto de Rapier
function buildCorePatchAndHeights(): {
  geometry: THREE.BufferGeometry;
  rapierHeights: Float32Array;
} {
  const vertsPerSide = MARS_CORE_SEGMENTS + 1;
  const vertCount = vertsPerSide * vertsPerSide;
  const half = MARS_CORE_SIZE * 0.5;
  const step = MARS_CORE_SIZE / MARS_CORE_SEGMENTS;

  const positions = new Float32Array(vertCount * 3);
  const uvs = new Float32Array(vertCount * 2);
  const colors = new Float32Array(vertCount * 3);
  const elevations = new Float32Array(vertCount);
  const rapierHeights = new Float32Array(vertCount);

  for (let row = 0; row < vertsPerSide; row = (row + 1) | 0) {
    const z = -half + row * step;
    for (let col = 0; col < vertsPerSide; col = (col + 1) | 0) {
      const x = -half + col * step;
      const elev = sampleJezeroElevation(x, z);
      const y = elev + marsCurvatureDrop(x, z);

      const vIdx = row * vertsPerSide + col;
      positions[vIdx * 3] = x;
      positions[vIdx * 3 + 1] = y;
      positions[vIdx * 3 + 2] = z;
      uvs[vIdx * 2] = col / MARS_CORE_SEGMENTS;
      uvs[vIdx * 2 + 1] = row / MARS_CORE_SEGMENTS;
      elevations[vIdx] = elev;

      //Orden columna-mayor exacto de Rapier heightfield
      rapierHeights[col * vertsPerSide + row] = y;
    }
  }

  const indices = new Uint32Array(MARS_CORE_SEGMENTS * MARS_CORE_SEGMENTS * 6);
  let ptr = 0;
  for (let row = 0; row < MARS_CORE_SEGMENTS; row = (row + 1) | 0) {
    for (let col = 0; col < MARS_CORE_SEGMENTS; col = (col + 1) | 0) {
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
  geo.setAttribute("uv", new THREE.BufferAttribute(uvs, 2));
  geo.setIndex(new THREE.BufferAttribute(indices, 1));
  geo.computeVertexNormals();

  const normals = geo.getAttribute("normal");
  for (let i = 0; i < vertCount; i = (i + 1) | 0) {
    writeJezeroVertexColor(
      colors,
      i,
      positions[i * 3] ?? 0,
      elevations[i] ?? 0,
      positions[i * 3 + 2] ?? 0,
      normals.getY(i),
    );
  }
  geo.setAttribute("color", new THREE.BufferAttribute(colors, 3));
  geo.computeBoundingSphere();

  return { geometry: geo, rapierHeights };
}

//Construye una corona curvada LOD alrededor de un parche interior sin competencia de profundidad
function buildRingLodMesh(
  outerSize: number,
  segments: number,
  innerCutoutSize: number,
  innerDip: number,
  outerSkirtDip: number,
  material: THREE.Material,
): THREE.Mesh {
  const vertsPerSide = segments + 1;
  const vertCount = vertsPerSide * vertsPerSide;
  const half = outerSize * 0.5;
  const step = outerSize / segments;
  const innerHalf = innerCutoutSize * 0.5;

  const positions = new Float32Array(vertCount * 3);
  const uvs = new Float32Array(vertCount * 2);
  const colors = new Float32Array(vertCount * 3);
  const elevations = new Float32Array(vertCount);

  for (let row = 0; row < vertsPerSide; row = (row + 1) | 0) {
    const z = -half + row * step;
    for (let col = 0; col < vertsPerSide; col = (col + 1) | 0) {
      const x = -half + col * step;
      const elev = sampleJezeroElevation(x, z);
      const maxAxis = Math.max(Math.abs(x), Math.abs(z));
      let dip = 0;
      if (maxAxis < innerHalf + step * 0.4) {
        dip = innerDip;
      } else if (outerSkirtDip > 0 && (row === 0 || row === segments || col === 0 || col === segments)) {
        dip = outerSkirtDip;
      }
      const y = elev + marsCurvatureDrop(x, z) - dip;

      const vIdx = row * vertsPerSide + col;
      positions[vIdx * 3] = x;
      positions[vIdx * 3 + 1] = y;
      positions[vIdx * 3 + 2] = z;
      uvs[vIdx * 2] = col / segments;
      uvs[vIdx * 2 + 1] = row / segments;
      elevations[vIdx] = elev;
    }
  }

  const indexList: number[] = [];
  for (let row = 0; row < segments; row = (row + 1) | 0) {
    const zMid = -half + (row + 0.5) * step;
    for (let col = 0; col < segments; col = (col + 1) | 0) {
      const xMid = -half + (col + 0.5) * step;
      if (Math.abs(xMid) < innerHalf - step * 0.8 && Math.abs(zMid) < innerHalf - step * 0.8) {
        continue;
      }
      const a = row * vertsPerSide + col;
      const b = a + 1;
      const c = a + vertsPerSide;
      const d = c + 1;
      indexList.push(a, c, b, b, c, d);
    }
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geo.setAttribute("uv", new THREE.BufferAttribute(uvs, 2));
  geo.setIndex(indexList);
  geo.computeVertexNormals();

  const normals = geo.getAttribute("normal");
  for (let i = 0; i < vertCount; i = (i + 1) | 0) {
    writeJezeroVertexColor(
      colors,
      i,
      positions[i * 3] ?? 0,
      elevations[i] ?? 0,
      positions[i * 3 + 2] ?? 0,
      normals.getY(i),
    );
  }
  geo.setAttribute("color", new THREE.BufferAttribute(colors, 3));
  geo.computeBoundingSphere();

  const mesh = new THREE.Mesh(geo, material);
  mesh.receiveShadow = false;
  mesh.castShadow = false;
  mesh.matrixAutoUpdate = false;
  mesh.updateMatrix();
  return mesh;
}

//Dispersa rocas basálticas de la formación Máaz y bloqueos del borde de Séítah en un solo draw call
function buildInstancedMarsRocks(): THREE.InstancedMesh {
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

  const dummyPos = new THREE.Vector3();
  const dummyQuat = new THREE.Quaternion();
  const dummyEuler = new THREE.Euler();
  const dummyScale = new THREE.Vector3();
  const dummyMat = new THREE.Matrix4();
  const rockColor = new THREE.Color();

  let seed = 8831;
  const nextRand = (): number => {
    seed = (seed * 16807) % 2147483647;
    return (seed - 1) / 2147483646;
  };

  for (let i = 0; i < ROCK_INSTANCE_COUNT; i = (i + 1) | 0) {
    const angle = nextRand() * Math.PI * 2;
    const radius = 10 + Math.pow(nextRand(), 1.35) * 460;
    const x = Math.cos(angle) * radius;
    const z = Math.sin(angle) * radius;
    const y = sampleMarsWorldY(x, z);

    const sizeBase = 0.18 + Math.pow(nextRand(), 2.5) * 1.9;
    const sx = sizeBase * (0.8 + nextRand() * 0.55);
    const sy = sizeBase * (0.45 + nextRand() * 0.45);
    const sz = sizeBase * (0.8 + nextRand() * 0.55);

    dummyPos.set(x, y + sy * 0.22, z);
    dummyEuler.set(nextRand() * 0.4, nextRand() * Math.PI * 2, nextRand() * 0.4);
    dummyQuat.setFromEuler(dummyEuler);
    dummyScale.set(sx, sy, sz);
    dummyMat.compose(dummyPos, dummyQuat, dummyScale);
    instanced.setMatrixAt(i, dummyMat);

    const shade = 0.72 + nextRand() * 0.45;
    rockColor.setRGB(0.42 * shade, 0.3 * shade, 0.24 * shade);
    instanced.setColorAt(i, rockColor);
  }

  instanced.instanceMatrix.needsUpdate = true;
  if (instanced.instanceColor !== null) {
    instanced.instanceColor.needsUpdate = true;
  }
  instanced.computeBoundingSphere();
  instanced.updateMatrix();
  return instanced;
}

export interface MarsTerrainAsset {
  readonly group: THREE.Group;
  readonly rapierHeights: Float32Array;
  readonly coreSize: number;
  readonly coreSegments: number;
}

export function createMarsJezeroDetail(): MarsTerrainAsset {
  const material = createMarsSurfaceMaterial();
  const { geometry: coreGeo, rapierHeights } = buildCorePatchAndHeights();

  const coreMesh = new THREE.Mesh(coreGeo, material);
  coreMesh.receiveShadow = true;
  coreMesh.castShadow = false;
  coreMesh.matrixAutoUpdate = false;
  coreMesh.updateMatrix();

  const midMesh = buildRingLodMesh(MID_SIZE, MID_SEGMENTS, MARS_CORE_SIZE, 2.5, 0, material);
  const macroMesh = buildRingLodMesh(MACRO_SIZE, MACRO_SEGMENTS, MID_SIZE, 16, 0, material);
  const rocks = buildInstancedMarsRocks();

  const group = new THREE.Group();
  group.name = "MarsJezeroCorridor1to1";
  group.matrixAutoUpdate = false;
  group.add(coreMesh, midMesh, macroMesh, rocks);
  group.updateMatrix();

  return {
    group,
    rapierHeights,
    coreSize: MARS_CORE_SIZE,
    coreSegments: MARS_CORE_SEGMENTS,
  };
}
