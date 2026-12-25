import * as THREE from "three";
import {
  JEZERO_LANDING_LAT_DEG,
  JEZERO_LANDING_LON_DEG,
  JEZERO_LANDING_RADIUS,
} from "../physics/marsEnvironment";
import { MARS_SUN_DIRECTION } from "./marsAtmosphere";

const DEG2RAD = Math.PI / 180;
const LANDING_LAT = JEZERO_LANDING_LAT_DEG * DEG2RAD;
const LANDING_LON = JEZERO_LANDING_LON_DEG * DEG2RAD;

//Regiones planetarias reales IAU de Marte: [latDeg, lonDeg, radioDeg, peso]
//peso < 0 = basalto oscuro (Syrtis Major, Acidalia, Mare Erythraeum); peso > 0 = cuenca/meseta polvorienta brillante
const MARS_REGIONS_SPEC: ReadonlyArray<readonly [number, number, number, number]> = [
  //Syrtis Major Planum (escudo volcánico oscuro al OSO de Jezero)
  [9.0, 67.5, 14.5, -0.78],
  [15.2, 70.8, 9.5, -0.46],
  //Nili Fossae (terreno fracturado al ONO de Jezero)
  [21.8, 73.5, 6.2, -0.32],
  //Isidis Planitia (cuenca de impacto ocre brillante al ESE de Jezero)
  [12.9, 87.2, 13.0, 0.68],
  //Arabia Terra y Elysium / Amazonis (amplias llanuras de polvo brillante)
  [23.0, 30.0, 28.0, 0.56],
  [24.0, 146.0, 24.0, 0.46],
  [15.0, 202.0, 30.0, 0.54],
  //Hellas Planitia (gran cuenca brillante en el hemisferio sur)
  [-42.4, 70.5, 22.0, 0.72],
  //Acidalia Planitia, Chryse y cinturón oscuro austral (Mare Erythraeum / Sirenum / Tyrrhenum)
  [46.5, 338.0, 23.0, -0.68],
  [-24.0, 326.0, 22.0, -0.62],
  [-18.0, 22.0, 21.0, -0.54],
  [-22.0, 112.0, 22.0, -0.52],
  [-28.0, 210.0, 24.0, -0.46],
  //Tharsis, Olympus Mons y Elysium Mons
  [18.6, 226.2, 11.0, 0.44],
  [-2.0, 252.0, 20.0, 0.42],
  //Utopia Planitia y Arcadia
  [46.0, 118.0, 25.0, 0.36],
];

const REGION_COUNT = MARS_REGIONS_SPEC.length;

function latLonToPlanetDir(latDeg: number, lonDeg: number): THREE.Vector3 {
  const lat = latDeg * DEG2RAD;
  const lon = lonDeg * DEG2RAD;
  const cosLat = Math.cos(lat);
  return new THREE.Vector3(cosLat * Math.cos(lon), Math.sin(lat), -cosLat * Math.sin(lon));
}

//Construye la rotación ortonormal entre el marco ENU local (+X=Este, +Y=Arriba, +Z=Sur) y el marco IAU de Marte
function buildLandingToPlanetBasis(): { toPlanet: THREE.Matrix3; fromPlanet: THREE.Matrix3 } {
  const cosLat = Math.cos(LANDING_LAT);
  const sinLat = Math.sin(LANDING_LAT);
  const cosLon = Math.cos(LANDING_LON);
  const sinLon = Math.sin(LANDING_LON);

  const up = new THREE.Vector3(cosLat * cosLon, sinLat, -cosLat * sinLon).normalize();
  const east = new THREE.Vector3(-sinLon, 0, -cosLon).normalize();
  const south = new THREE.Vector3().crossVectors(east, up).normalize();

  //Columnas (east, up, south): transforma direcciones ENU locales hacia el marco IAU planetario
  const basis4 = new THREE.Matrix4().makeBasis(east, up, south);
  const toPlanet = new THREE.Matrix3().setFromMatrix4(basis4);
  const fromPlanet = toPlanet.clone().transpose();
  return { toPlanet, fromPlanet };
}

const PLANET_VERTEX_SHADER = /*glsl*/ `
#include <common>
#include <logdepthbuf_pars_vertex>

uniform mat3 uToPlanetMat;

varying vec3 vWorldNormal;
varying vec3 vPlanetDir;
varying vec3 vCamOffset;

void main() {
  vec3 unitLocal = normalize(position);
  vWorldNormal = unitLocal;
  vPlanetDir = uToPlanetMat * unitLocal;

  vec4 worldPos = modelMatrix * vec4(position, 1.0);
  vCamOffset = cameraPosition - worldPos.xyz;

  gl_Position = projectionMatrix * viewMatrix * worldPos;
  #include <logdepthbuf_vertex>
}
`;

//Superficie global procedural 3D sin costuras UV ni artefactos de muestreo, con iluminación solar física
const PLANET_FRAGMENT_SHADER = /*glsl*/ `
#include <common>
#include <logdepthbuf_pars_fragment>

uniform vec3 uSunDir;
uniform mat3 uFromPlanetMat;
uniform vec4 uRegionData[${REGION_COUNT}];
uniform float uRegionWeight[${REGION_COUNT}];
uniform vec3 uVallesA;
uniform vec3 uVallesB;

varying vec3 vWorldNormal;
varying vec3 vPlanetDir;
varying vec3 vCamOffset;

//Ruido Simplex 3D continuo C2 (Ashima/Gustavson) libre de patrones de rejilla y costuras
vec4 permute4(vec4 x) {
  return mod(((x * 34.0) + 1.0) * x, 289.0);
}

vec4 taylorInvSqrt4(vec4 r) {
  return 1.79284291400159 - 0.85373472095314 * r;
}

float snoise(vec3 v) {
  const vec2 C = vec2(1.0 / 6.0, 1.0 / 3.0);
  const vec4 D = vec4(0.0, 0.5, 1.0, 2.0);

  vec3 i = floor(v + dot(v, C.yyy));
  vec3 x0 = v - i + dot(i, C.xxx);

  vec3 g = step(x0.yzx, x0.xyz);
  vec3 l = 1.0 - g;
  vec3 i1 = min(g.xyz, l.zxy);
  vec3 i2 = max(g.xyz, l.zxy);

  vec3 x1 = x0 - i1 + C.xxx;
  vec3 x2 = x0 - i2 + C.yyy;
  vec3 x3 = x0 - D.yyy;

  i = mod(i, 289.0);
  vec4 p = permute4(
    permute4(
      permute4(i.z + vec4(0.0, i1.z, i2.z, 1.0)) + i.y + vec4(0.0, i1.y, i2.y, 1.0)
    ) + i.x + vec4(0.0, i1.x, i2.x, 1.0)
  );

  float n_ = 1.0 / 7.0;
  vec3 ns = n_ * D.wyz - D.xzx;

  vec4 j = p - 49.0 * floor(p * ns.z * ns.z);
  vec4 x_ = floor(j * ns.z);
  vec4 y_ = floor(j - 7.0 * x_);

  vec4 x = x_ * ns.x + ns.yyyy;
  vec4 y = y_ * ns.x + ns.yyyy;
  vec4 h = 1.0 - abs(x) - abs(y);

  vec4 b0 = vec4(x.xy, y.xy);
  vec4 b1 = vec4(x.zw, y.zw);

  vec4 s0 = floor(b0) * 2.0 + 1.0;
  vec4 s1 = floor(b1) * 2.0 + 1.0;
  vec4 sh = -step(h, vec4(0.0));

  vec4 a0 = b0.xzyw + s0.xzyw * sh.xxyy;
  vec4 a1 = b1.xzyw + s1.xzyw * sh.zzww;

  vec3 p0 = vec3(a0.xy, h.x);
  vec3 p1 = vec3(a0.zw, h.y);
  vec3 p2 = vec3(a1.xy, h.z);
  vec3 p3 = vec3(a1.zw, h.w);

  vec4 norm = taylorInvSqrt4(vec4(dot(p0, p0), dot(p1, p1), dot(p2, p2), dot(p3, p3)));
  p0 *= norm.x;
  p1 *= norm.y;
  p2 *= norm.z;
  p3 *= norm.w;

  vec4 m = max(0.6 - vec4(dot(x0, x0), dot(x1, x1), dot(x2, x2), dot(x3, x3)), 0.0);
  m = m * m;
  return 42.0 * dot(m * m, vec4(dot(p0, x0), dot(p1, x1), dot(p2, x2), dot(p3, x3)));
}

float fbm5(vec3 p) {
  float sum = 0.0;
  float amp = 0.5;
  float freq = 1.0;
  for (int i = 0; i < 5; i++) {
    sum += amp * snoise(p * freq);
    freq *= 2.07;
    amp *= 0.5;
  }
  return sum;
}

float fbm3(vec3 p) {
  return 0.56 * snoise(p) + 0.28 * snoise(p * 2.13) + 0.16 * snoise(p * 4.41);
}

//Relieve planetario continuo que incorpora octavas finas gradualmente según la distancia a cámara
float sampleRelief(vec3 p, float dMid, float dFine) {
  float h = fbm3(p * 4.8) * 0.65 + snoise(p * 14.5) * 0.22;
  if (dMid > 0.001) {
    h += (snoise(p * 68.0) * 0.11 + snoise(p * 210.0) * 0.055) * dMid;
  }
  if (dFine > 0.001) {
    h += (snoise(p * 680.0) * 0.028 + snoise(p * 1950.0) * 0.014) * dFine;
  }
  return h;
}

void main() {
  vec3 p = normalize(vPlanetDir);
  vec3 nWorld = normalize(vWorldNormal);
  float camDist = length(vCamOffset);
  vec3 viewDir = vCamOffset / max(camDist, 1.0);

  //Factores continuos sin escalones para revelar detalle orbital -> mesoescala -> regolito cercano
  float dMid = smoothstep(380000.0, 26000.0, camDist);
  float dFine = smoothstep(72000.0, 4200.0, camDist);

  //Deformación de dominio suave para contornos eólicos naturales de las regiones marcianas
  vec3 warp = vec3(
    fbm3(p * 2.4 + vec3(1.7, 9.2, 3.4)),
    fbm3(p * 2.4 + vec3(8.3, 2.8, 5.1)),
    fbm3(p * 2.4 + vec3(4.1, 6.5, 9.7))
  );
  vec3 pWarped = normalize(p + warp * 0.085);

  float macroFbm = fbm5(p * 3.1 + warp * 0.55);
  float fineDust = fbm3(p * 18.0 + warp * 0.9);
  float microGrain = snoise(p * 44.0) * 0.5 + 0.5;
  float mesoDunes = dMid > 0.001 ? snoise(p * 145.0 + warp * 1.4) * dMid : 0.0;
  float nearRegolith = dFine > 0.001
    ? (snoise(p * 520.0) * 0.6 + snoise(p * 1650.0) * 0.4) * dFine
    : 0.0;

  //Dicotomía hemisférica suave de Marte (tierras altas australes más oscuras que planicies boreales)
  float dichotomy = smoothstep(-0.28, 0.32, pWarped.y) * 0.22 - 0.11;
  float tone = dichotomy + macroFbm * 0.36 + fineDust * 0.10 + mesoDunes * 0.075 + nearRegolith * 0.055;

  //Regiones reales IAU suavizadas en la esfera 3D (Syrtis Major, Isidis, Hellas, Acidalia, Tharsis, etc.)
  for (int i = 0; i < ${REGION_COUNT}; i++) {
    vec4 reg = uRegionData[i];
    float cosAng = clamp(dot(pWarped, reg.xyz), -1.0, 1.0);
    float ang = acos(cosAng);
    float ratio = ang / reg.w;
    if (ratio < 2.2) {
      float falloff = exp(-ratio * ratio * 1.65);
      tone += uRegionWeight[i] * falloff * 0.56;
    }
  }

  //Valles Marineris: gran cicatriz ecuatorial oscura con bordes orgánicos suaves
  vec3 ab = uVallesB - uVallesA;
  float tSeg = clamp(dot(pWarped - uVallesA, ab) / max(dot(ab, ab), 1e-5), 0.0, 1.0);
  vec3 closest = normalize(uVallesA + ab * tSeg);
  float canyonDist = acos(clamp(dot(pWarped, closest), -1.0, 1.0));
  float canyonRatio = canyonDist / 0.042;
  float canyonMask = exp(-canyonRatio * canyonRatio) * smoothstep(0.0, 0.14, tSeg) * smoothstep(1.0, 0.86, tSeg);
  tone -= canyonMask * 0.52;

  //Paleta lineal realista de Marte (basalto umbrío -> óxido férrico -> polvo ocre-albaricoque)
  vec3 colBasalt = vec3(0.145, 0.056, 0.028);
  vec3 colRust = vec3(0.355, 0.115, 0.046);
  vec3 colOchre = vec3(0.575, 0.235, 0.095);
  vec3 colDustLight = vec3(0.665, 0.315, 0.140);

  float tNorm = clamp(tone * 0.58 + 0.5, 0.0, 1.0);
  vec3 albedo = mix(colBasalt, colRust, smoothstep(0.05, 0.48, tNorm));
  albedo = mix(albedo, colOchre, smoothstep(0.42, 0.82, tNorm));
  albedo = mix(albedo, colDustLight, smoothstep(0.76, 1.0, tNorm) * 0.65);

  //Variación sutil de polvo fino eólico sin romper la suavidad de la superficie
  albedo *= 0.93 + 0.12 * microGrain;

  //Casquetes polares de CO2 y hielo de agua con transición suave y orgánica
  float polarWarp = macroFbm * 0.042 + fineDust * 0.015;
  float northIce = smoothstep(0.968, 0.988, p.y + polarWarp);
  float southIce = smoothstep(0.974, 0.992, -p.y + polarWarp * 0.85);
  float iceMask = clamp(northIce + southIce, 0.0, 1.0);
  vec3 iceColor = mix(vec3(0.58, 0.49, 0.42), vec3(0.78, 0.73, 0.67), smoothstep(0.2, 0.9, iceMask));
  albedo = mix(albedo, iceColor, iceMask * 0.92);

  //Gradiente tangencial 3D continuo con paso adaptativo a la altitud para revelar relieve sin saltos
  vec3 upRef = abs(p.y) < 0.9 ? vec3(0.0, 1.0, 0.0) : vec3(1.0, 0.0, 0.0);
  vec3 t1 = normalize(cross(upRef, p));
  vec3 t2 = cross(p, t1);
  float eps = mix(0.0028, 0.00028, dFine);
  float hC = sampleRelief(p, dMid, dFine);
  float h1 = sampleRelief(normalize(p + t1 * eps), dMid, dFine);
  float h2 = sampleRelief(normalize(p + t2 * eps), dMid, dFine);
  vec3 planetGrad = (t1 * (h1 - hC) + t2 * (h2 - hC)) / eps;
  vec3 worldGrad = uFromPlanetMat * planetGrad;
  float reliefStrength = mix(0.014, 0.0045, dFine);
  vec3 surfNormal = normalize(nWorld - worldGrad * reliefStrength);

  //Iluminación difusa mate tipo Oren-Nayar / regolito polvoriento alimentada únicamente por el Sol
  float ndotlGeom = dot(nWorld, uSunDir);
  float ndotl = max(dot(surfNormal, uSunDir), 0.0);
  float ndotv = max(dot(nWorld, viewDir), 0.0);

  //Oren-Nayar simplificado para regolito altamente rugoso (sigma = 0.92, cero reflejo plástico)
  float sigma2 = 0.85;
  float A = 1.0 - 0.5 * (sigma2 / (sigma2 + 0.33));
  float B = 0.45 * (sigma2 / (sigma2 + 0.09));
  vec3 lProjRaw = uSunDir - nWorld * dot(uSunDir, nWorld);
  vec3 vProjRaw = viewDir - nWorld * dot(viewDir, nWorld);
  float lProjLen = length(lProjRaw);
  float vProjLen = length(vProjRaw);
  float gamma = (lProjLen > 1e-4 && vProjLen > 1e-4) ? max(0.0, dot(lProjRaw / lProjLen, vProjRaw / vProjLen)) : 0.0;
  float sinAlpha = sqrt(max(0.0, 1.0 - min(ndotl, ndotv) * min(ndotl, ndotv)));
  float tanBeta = sqrt(max(0.0, 1.0 - max(ndotl, ndotv) * max(ndotl, ndotv))) / max(max(ndotl, ndotv), 0.05);
  float orenNayar = ndotl * (A + B * gamma * sinAlpha * min(tanBeta, 1.2));

  //Envoltura suave del terminador y ligero enrojecimiento crepuscular por la atmósfera marciana
  float dayShadow = smoothstep(-0.07, 0.09, ndotlGeom);
  float twilight = smoothstep(-0.10, 0.06, ndotlGeom) * (1.0 - smoothstep(0.06, 0.30, ndotlGeom));

  vec3 sunColor = vec3(1.0, 0.90, 0.77);
  vec3 directLight = albedo * sunColor * (orenNayar * 1.32 * dayShadow);
  vec3 twilightBounce = albedo * vec3(0.42, 0.15, 0.06) * twilight * 0.24;

  //Dispersión aérea sutil del polvo marciano hacia el limbo iluminado por el Sol
  float limbFactor = pow(max(1.0 - ndotv, 0.0001), 2.8) * smoothstep(-0.08, 0.25, ndotlGeom);
  vec3 limbAerial = vec3(0.56, 0.29, 0.16) * limbFactor * 0.24;

  //Brillo residual mínimo en el lado nocturno para mantener silueta limpia sin iluminar la noche
  vec3 nightFloor = albedo * vec3(0.008, 0.006, 0.005);

  vec3 color = directLight + twilightBounce + limbAerial + nightFloor;

  gl_FragColor = vec4(color, 1.0);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
  #include <logdepthbuf_fragment>
}
`;

//Crea el globo planetario completo de Marte a escala 1:1 (shader 3D continuo sin costuras ni pixelado)
export function createMarsPlanetGlobe(): THREE.Mesh {
  const radius = JEZERO_LANDING_RADIUS - 460;
  const geo = new THREE.SphereGeometry(radius, 192, 128);
  geo.computeBoundingSphere();

  const { toPlanet, fromPlanet } = buildLandingToPlanetBasis();

  const regionData: THREE.Vector4[] = [];
  const regionWeights: number[] = [];
  for (let i = 0; i < REGION_COUNT; i = (i + 1) | 0) {
    const spec = MARS_REGIONS_SPEC[i];
    if (spec === undefined) {
      continue;
    }
    const dir = latLonToPlanetDir(spec[0], spec[1]);
    regionData.push(new THREE.Vector4(dir.x, dir.y, dir.z, spec[2] * DEG2RAD));
    regionWeights.push(spec[3]);
  }

  const material = new THREE.ShaderMaterial({
    uniforms: {
      uSunDir: { value: MARS_SUN_DIRECTION.clone() },
      uToPlanetMat: { value: toPlanet },
      uFromPlanetMat: { value: fromPlanet },
      uRegionData: { value: regionData },
      uRegionWeight: { value: regionWeights },
      uVallesA: { value: latLonToPlanetDir(-9.5, 266.0) },
      uVallesB: { value: latLonToPlanetDir(-15.5, 319.0) },
    },
    vertexShader: PLANET_VERTEX_SHADER,
    fragmentShader: PLANET_FRAGMENT_SHADER,
    fog: false,
  });

  const globe = new THREE.Mesh(geo, material);
  globe.name = "MarsPlanetGlobe1to1";
  globe.receiveShadow = false;
  globe.castShadow = false;
  globe.matrixAutoUpdate = false;
  globe.updateMatrix();
  return globe;
}
