//Rig visual fisicamente acoplado del paracaídas supersónico Disk-Gap-Band (DGB) de 21.5 m (Zero-GC en rAF).

import * as THREE from "three";
import { MARS_SUN_DIRECTION } from "../mars/marsAtmosphere";

const GORE_COUNT = 80;
const DISK_RINGS = 16;
const BAND_RINGS = 7;
const CANOPY_DIAMETER_M = 21.5;
const FILL_CONSTANT_N = 9.0;
const INFLATION_EXPONENT = 2.0;
const LINE_LENGTH_NOMINAL_M = 45.6;
const BRIDLE_LEG_COUNT = 3;
const VENT_LINE_COUNT = 16;

//Posiciones locales del collar de mortero (3 anclajes de la brida triple alrededor de BACKSHELL_MORTAR_BODY)
const BRIDLE_ANCHORS_BODY: readonly THREE.Vector3[] = [
  new THREE.Vector3(-2.9, 0.72, 0.0),
  new THREE.Vector3(-2.9, -0.36, 0.6235),
  new THREE.Vector3(-2.9, -0.36, -0.6235),
];

//Ángulos acimutales precalculados para los 80 gajos (cero trigonometría repetida en rAF)
const GORE_COS = new Float32Array(GORE_COUNT);
const GORE_SIN = new Float32Array(GORE_COUNT);
for (let i = 0; i < GORE_COUNT; i = (i + 1) | 0) {
  const theta = (i / GORE_COUNT) * Math.PI * 2;
  GORE_COS[i] = Math.cos(theta);
  GORE_SIN[i] = Math.sin(theta);
}

//Variables scratch a nivel de módulo: 0 bytes asignados en requestAnimationFrame
const SCRATCH_MORTAR_WORLD = new THREE.Vector3();
const SCRATCH_BRIDLE_WORLD = new THREE.Vector3();
const SCRATCH_CANOPY_POS = new THREE.Vector3();
const SCRATCH_AXIS = new THREE.Vector3();
const SCRATCH_FLOW_UP = new THREE.Vector3();
const SCRATCH_ALIGN_DIR = new THREE.Vector3();
const SCRATCH_TANGENT_U = new THREE.Vector3();
const SCRATCH_TANGENT_V = new THREE.Vector3();
const SCRATCH_SWIVEL = new THREE.Vector3();
const SCRATCH_CONFLUENCE = new THREE.Vector3();
const SCRATCH_RISER_MID = new THREE.Vector3();
const SCRATCH_RISER_SCALE = new THREE.Vector3();
const SCRATCH_QUAT = new THREE.Quaternion();
const SCRATCH_ROLL_QUAT = new THREE.Quaternion();
const SCRATCH_UP_Y = new THREE.Vector3(0, 1, 0);
const SCRATCH_ALT_AXIS = new THREE.Vector3(1, 0, 0);

//Codifica una palabra en bloques de 10 bits binarios para el patrón real de 80 gajos (Mars 2020)
function encodeRingBits(word: string, startSector: number): Uint8Array {
  const bits = new Uint8Array(GORE_COUNT);
  let cursor = startSector % GORE_COUNT;
  for (let i = 0; i < word.length; i = (i + 1) | 0) {
    const ch = word.charCodeAt(i);
    const val = ch >= 65 && ch <= 90 ? ch - 64 : ch >= 48 && ch <= 57 ? ch - 48 : 0;
    //3 ceros separadores + 7 bits del código
    for (let b = 6; b >= 0; b = (b - 1) | 0) {
      const idx = (cursor + 3 + (6 - b)) % GORE_COUNT;
      bits[idx] = (val >> b) & 1;
    }
    cursor = (cursor + 10) % GORE_COUNT;
  }
  //Rellena los sectores restantes del anillo con rojo-naranja sólido como el patrón real
  const used = word.length * 10;
  for (let k = used; k < GORE_COUNT; k = (k + 1) | 0) {
    bits[(startSector + k) % GORE_COUNT] = 1;
  }
  return bits;
}

//Codifica coordenadas numéricas JPL (34 N 118 W) en los 80 gajos de la banda exterior
function encodeCoordinateBandBits(): Uint8Array {
  const nums = [34, 11, 58, 14, 118, 10, 31, 23];
  const bits = new Uint8Array(GORE_COUNT);
  for (let s = 0; s < nums.length; s = (s + 1) | 0) {
    const val = nums[s] ?? 0;
    const base = s * 10;
    for (let b = 6; b >= 0; b = (b - 1) | 0) {
      bits[base + 3 + (6 - b)] = (val >> b) & 1;
    }
  }
  return bits;
}

//Hornea la textura procedural de nailon ripstop de 80 gajos ("DARE MIGHTY THINGS") una sola vez
function createMars2020CanopyTexture(): THREE.CanvasTexture {
  const width = 1024;
  const height = 512;
  const canvas = document.createElement("canvas");
  canvas.width = width;
  canvas.height = height;
  const ctx = canvas.getContext("2d");

  if (ctx !== null) {
    const ring0 = encodeRingBits("DARE", 4);
    const ring1 = encodeRingBits("MIGHTY", 10);
    const ring2 = encodeRingBits("THINGS", 2);
    const ring3 = encodeCoordinateBandBits();
    const rings = [ring0, ring1, ring2, ring3];

    //Franjas V: [0..0.24] anillo 0, [0.24..0.50] anillo 1, [0.50..0.76] anillo 2, [0.76..1.0] banda
    const vBounds = [0.0, 0.24, 0.5, 0.76, 1.0];
    const goreW = width / GORE_COUNT;

    for (let r = 0; r < 4; r = (r + 1) | 0) {
      const y0 = Math.floor((vBounds[r] ?? 0) * height);
      const y1 = Math.ceil((vBounds[r + 1] ?? 1) * height);
      const bits = rings[r];
      if (bits === undefined) {
        continue;
      }
      for (let g = 0; g < GORE_COUNT; g = (g + 1) | 0) {
        const isOrange = (bits[g] ?? 0) === 1;
        //Variación sutil entre paneles contiguos de tela ripstop
        const shade = ((g * 17 + r * 31) % 7) - 3;
        if (isOrange) {
          ctx.fillStyle = `rgb(${217 + shade}, ${75 + shade}, ${31 + shade})`;
        } else {
          ctx.fillStyle = `rgb(${241 + shade}, ${236 + shade}, ${226 + shade})`;
        }
        ctx.fillRect(g * goreW, y0, goreW + 0.6, y1 - y0);
      }
    }

    //Trama sutil de nailon ripstop (cuadrícula de refuerzo antidesgarro)
    ctx.strokeStyle = "rgba(38, 28, 22, 0.065)";
    ctx.lineWidth = 1;
    for (let x = 0; x < width; x += 8) {
      ctx.beginPath();
      ctx.moveTo(x + 0.5, 0);
      ctx.lineTo(x + 0.5, height);
      ctx.stroke();
    }
    for (let y = 0; y < height; y += 8) {
      ctx.beginPath();
      ctx.moveTo(0, y + 0.5);
      ctx.lineTo(width, y + 0.5);
      ctx.stroke();
    }

    //Costuras circunferenciales reforzadas entre anillos concéntricos
    ctx.strokeStyle = "rgba(92, 74, 58, 0.42)";
    ctx.lineWidth = 3;
    for (let r = 1; r < 4; r = (r + 1) | 0) {
      const y = (vBounds[r] ?? 0) * height;
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(width, y);
      ctx.stroke();
    }

    //80 cintas radiales de Kevlar/Technora (oscuras a contraluz en cada costura de gajo)
    ctx.strokeStyle = "rgba(62, 48, 38, 0.52)";
    ctx.lineWidth = 1.6;
    for (let g = 0; g <= GORE_COUNT; g = (g + 1) | 0) {
      const x = g * goreW;
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, height);
      ctx.stroke();
    }
  }

  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.wrapS = THREE.RepeatWrapping;
  texture.wrapT = THREE.ClampToEdgeWrapping;
  texture.anisotropy = 4;
  texture.needsUpdate = true;
  return texture;
}

//Construye una sección anular lobulada de 80 gajos (disco superior o banda inferior)
function buildLobedCanopySection(
  profile: ReadonlyArray<readonly [number, number]>,
  vStart: number,
  vEnd: number,
  lobeRadialAmp: number,
  lobeAxialAmp: number,
  isBand: number,
): THREE.BufferGeometry {
  //2 subdivisiones por gajo (160 columnas) para perfilar el abombamiento entre cintas radiales
  const cols = GORE_COUNT * 2;
  const rows = profile.length - 1;
  const vertCount = (cols + 1) * (rows + 1);

  const positions = new Float32Array(vertCount * 3);
  const uvs = new Float32Array(vertCount * 2);
  const meta = new Float32Array(vertCount * 4);
  const indices: number[] = [];

  let ptr3 = 0;
  let ptr2 = 0;
  let ptr4 = 0;

  for (let r = 0; r <= rows; r = (r + 1) | 0) {
    const rowFrac = r / Math.max(rows, 1);
    const p = profile[r];
    const baseRadius = p?.[0] ?? 1.0;
    const baseY = p?.[1] ?? 0.0;
    const vCoord = vStart + (vEnd - vStart) * rowFrac;

    for (let c = 0; c <= cols; c = (c + 1) | 0) {
      const uFrac = c / cols;
      const theta = uFrac * Math.PI * 2;
      //Fase dentro del gajo individual (0 en cinta radial, 0.5 en centro abombado del paño)
      const goreFrac = (c % 2) * 0.5;
      const pillow = Math.sin(goreFrac * Math.PI);
      const tapeMask = goreFrac < 0.01 ? 1.0 : 0.0;

      const rad = baseRadius * (1.0 + lobeRadialAmp * pillow);
      const y = baseY + lobeAxialAmp * pillow;

      positions[ptr3] = rad * Math.cos(theta);
      positions[ptr3 + 1] = y;
      positions[ptr3 + 2] = rad * Math.sin(theta);
      ptr3 = (ptr3 + 3) | 0;

      uvs[ptr2] = uFrac;
      uvs[ptr2 + 1] = vCoord;
      ptr2 = (ptr2 + 2) | 0;

      //aCanopyMeta: x=theta, y=rowFrac(0=corona/top,1=borde), z=isBand(0/1), w=tapeMask(1=cinta Kevlar)
      meta[ptr4] = theta;
      meta[ptr4 + 1] = rowFrac;
      meta[ptr4 + 2] = isBand;
      meta[ptr4 + 3] = tapeMask;
      ptr4 = (ptr4 + 4) | 0;
    }
  }

  const stride = cols + 1;
  for (let r = 0; r < rows; r = (r + 1) | 0) {
    for (let c = 0; c < cols; c = (c + 1) | 0) {
      const a = r * stride + c;
      const b = a + 1;
      const d = (r + 1) * stride + c;
      const e = d + 1;
      indices.push(a, d, b, b, d, e);
    }
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geo.setAttribute("uv", new THREE.BufferAttribute(uvs, 2));
  geo.setAttribute("aCanopyMeta", new THREE.BufferAttribute(meta, 4));
  geo.setIndex(indices);
  geo.computeVertexNormals();
  return geo;
}

const CANOPY_VERTEX_SHADER = /*glsl*/ `
#include <common>
#include <logdepthbuf_pars_vertex>

attribute vec4 aCanopyMeta;

uniform float uTime;
uniform float uInflation;
uniform float uBreathingAmp;
uniform float uFlutterAmp;
uniform float uOpeningPulse;

varying vec2 vUv;
varying vec3 vWorldNormal;
varying vec3 vWorldPos;
varying float vTapeMask;
varying float vBandFlag;

void main() {
  vUv = uv;
  float theta = aCanopyMeta.x;
  float rowFrac = aCanopyMeta.y;
  float isBand = aCanopyMeta.z;
  vTapeMask = aCanopyMeta.w;
  vBandFlag = isBand;

  //Inflación progresiva tipo "squid -> dome": la corona capta aire antes que el faldón inferior
  float lag = mix(0.0, 0.34, isBand * 0.65 + rowFrac * 0.35);
  float localInf = smoothstep(lag * 0.65, 1.0, clamp(uInflation * 1.18, 0.0, 1.0));
  float radScale = mix(0.085, 1.0, localInf);

  //Sobre-expansión elástica breve durante el pico de choque de apertura (~150 kN)
  radScale *= (1.0 + uOpeningPulse * 0.045 * (0.4 + 0.6 * rowFrac));

  //Respiración radial supersónica ("breathing") y modos lobulares m=3,5 excitados por la estela
  float breathWave = sin(uTime * 34.0 - rowFrac * 2.4 - isBand * 1.4);
  float lobarMode =
    0.55 * sin(theta * 3.0 + uTime * 19.0) +
    0.45 * cos(theta * 5.0 - uTime * 27.0);
  float breathScale = 1.0 + uBreathingAmp * (0.65 * breathWave + 0.35 * lobarMode) * (0.25 + 0.75 * rowFrac);

  //Aleteo de alta frecuencia en el borde libre del disco y faldón de la banda
  float skirtFactor = isBand > 0.5 ? (0.45 + 0.55 * rowFrac) : pow(rowFrac, 1.8);
  float flutter = uFlutterAmp * skirtFactor *
    (sin(theta * 14.0 + uTime * 52.0) * 0.6 + cos(theta * 23.0 - uTime * 68.0) * 0.4);

  vec3 pos = position;
  float rHoriz = length(pos.xz);
  float finalRadScale = radScale * breathScale;
  pos.xz *= finalRadScale;
  if (rHoriz > 1e-3) {
    vec2 radialDir = pos.xz / rHoriz;
    pos.xz += radialDir * flutter;
  }

  //Alargamiento axial cuando el paracaídas está todavía cerrado en forma de calamar
  float squidStretch = mix(1.85, 1.0, localInf);
  pos.y = pos.y * squidStretch - (1.0 - localInf) * 2.6 * (isBand * 0.6 + rowFrac * 0.4);
  pos.y += uBreathingAmp * 0.32 * cos(uTime * 34.0 - rowFrac * 1.8);

  vec4 worldPos = modelMatrix * vec4(pos, 1.0);
  vWorldPos = worldPos.xyz;
  vWorldNormal = normalize(mat3(modelMatrix) * normal);

  gl_Position = projectionMatrix * viewMatrix * worldPos;
  #include <logdepthbuf_vertex>
}
`;

const CANOPY_FRAGMENT_SHADER = /*glsl*/ `
#include <common>
#include <logdepthbuf_pars_fragment>

uniform sampler2D uMap;
uniform vec3 uSunDir;

varying vec2 vUv;
varying vec3 vWorldNormal;
varying vec3 vWorldPos;
varying float vTapeMask;
varying float vBandFlag;

void main() {
  vec4 texel = texture2D(uMap, vUv);
  vec3 albedo = texel.rgb;

  vec3 n = normalize(vWorldNormal);
  vec3 viewDir = normalize(cameraPosition - vWorldPos);
  if (!gl_FrontFacing) {
    n = -n;
  }

  //Iluminación solar directa suave sobre tela ripstop (difusa envolvente tipo tejido)
  float ndotl = dot(n, uSunDir);
  float frontDiff = max(ndotl, 0.0);
  float wrapDiff = clamp((ndotl + 0.25) / 1.25, 0.0, 1.0);

  //Translucidez solar a contraluz a través del nailon fino (opaca sobre cintas Kevlar radiales)
  float backLight = max(-ndotl, 0.0);
  float viewSunBoost = pow(max(dot(-viewDir, uSunDir), 0.0), 2.5) * 0.45 + 0.55;
  float translucency = (1.0 - vTapeMask * 0.82) * backLight * viewSunBoost * 0.68;

  //Luz ambiente marciana cálida (rebote del regolito y cielo polvoriento)
  vec3 ambient = mix(vec3(0.24, 0.14, 0.10), vec3(0.30, 0.22, 0.18), clamp(n.y * 0.5 + 0.5, 0.0, 1.0));
  vec3 sunColor = vec3(1.18, 1.06, 0.94);

  //Brillo especular satinado muy tenue propio del nailon/poliéster tensado
  vec3 halfVec = normalize(uSunDir + viewDir);
  float spec = pow(max(dot(n, halfVec), 0.0), 22.0) * 0.08 * frontDiff;

  vec3 directLight = sunColor * (frontDiff * 0.85 + wrapDiff * 0.22);
  vec3 transmitted = albedo * vec3(1.25, 0.92, 0.68) * translucency;
  vec3 color = albedo * (ambient + directLight) + transmitted + vec3(spec);

  //Sombra sutil en el borde interior de la banda por oclusión del disco superior
  float gapOcclusion = mix(1.0, 0.92, vBandFlag);
  color *= gapOcclusion;

  gl_FragColor = vec4(color, 1.0);
  #include <logdepthbuf_fragment>
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}
`;

//Rig visual de alta fidelidad del paracaídas DGB (80 gajos, 80 líneas, brida triple, bolsa y deformación GPU)
export class DgbParachuteVisualRig {
  public readonly root: THREE.Group;
  private readonly canopyGroup: THREE.Group;
  private readonly diskMesh: THREE.Mesh;
  private readonly bandMesh: THREE.Mesh;
  private readonly deploymentBagMesh: THREE.Mesh;
  private readonly swivelMesh: THREE.Mesh;
  private readonly confluenceRingMesh: THREE.Mesh;
  private readonly mainRiserMesh: THREE.Mesh;
  private readonly suspensionLines: THREE.LineSegments;
  private readonly linePositions: Float32Array;
  private readonly linePositionAttr: THREE.BufferAttribute;

  private readonly canopyTexture: THREE.CanvasTexture;
  private readonly canopyMaterial: THREE.ShaderMaterial;
  private readonly bagMaterial: THREE.MeshStandardMaterial;
  private readonly hardwareMaterial: THREE.MeshStandardMaterial;
  private readonly riserMaterial: THREE.MeshStandardMaterial;
  private readonly lineMaterial: THREE.LineBasicMaterial;
  private readonly geometries: THREE.BufferGeometry[] = [];

  private lineStretched = false;
  private stretchElapsedS = 0;
  private smoothedInflation = 0.06;
  private visualTimeS = 0;
  private canopyRollRad = 0;
  private prevTensionN = 0;

  constructor() {
    this.root = new THREE.Group();
    this.root.name = "DgbParachuteSystem";
    this.root.matrixAutoUpdate = false;
    this.root.visible = false;

    this.canopyGroup = new THREE.Group();
    this.canopyGroup.name = "DgbParachuteCanopy";
    this.canopyGroup.matrixAutoUpdate = false;

    this.canopyTexture = createMars2020CanopyTexture();
    this.canopyMaterial = new THREE.ShaderMaterial({
      uniforms: {
        uMap: { value: this.canopyTexture },
        uSunDir: { value: MARS_SUN_DIRECTION.clone() },
        uTime: { value: 0 },
        uInflation: { value: 0.06 },
        uBreathingAmp: { value: 0 },
        uFlutterAmp: { value: 0 },
        uOpeningPulse: { value: 0 },
      },
      vertexShader: CANOPY_VERTEX_SHADER,
      fragmentShader: CANOPY_FRAGMENT_SHADER,
      side: THREE.DoubleSide,
    });

    //Perfil meridional curvo del disco superior (radio 1.45 m en ventilación -> 10.15 m en borde)
    const diskProfile: Array<readonly [number, number]> = [];
    for (let i = 0; i <= DISK_RINGS; i = (i + 1) | 0) {
      const t = i / DISK_RINGS;
      const phi = 0.14 + t * 1.12;
      const r = 1.45 + 8.7 * Math.sin(phi) / Math.sin(1.26);
      const y = 3.85 - 2.7 * (1.0 - Math.cos(phi)) / (1.0 - Math.cos(1.26));
      diskProfile.push([r, y]);
    }
    const diskGeo = buildLobedCanopySection(diskProfile, 0.0, 0.76, 0.024, 0.15, 0.0);
    this.geometries.push(diskGeo);
    this.diskMesh = new THREE.Mesh(diskGeo, this.canopyMaterial);
    this.diskMesh.matrixAutoUpdate = false;
    this.diskMesh.frustumCulled = false;
    this.diskMesh.updateMatrix();

    //Perfil de la banda estabilizadora separada por la ranura supersónica (Gap: y = 0.05..1.15 m)
    const bandProfile: Array<readonly [number, number]> = [];
    for (let i = 0; i <= BAND_RINGS; i = (i + 1) | 0) {
      const t = i / BAND_RINGS;
      const r = 10.75 - 0.38 * t + 0.12 * Math.sin(t * Math.PI);
      const y = 0.05 - 2.3 * t;
      bandProfile.push([r, y]);
    }
    const bandGeo = buildLobedCanopySection(bandProfile, 0.76, 1.0, 0.02, 0.04, 1.0);
    this.geometries.push(bandGeo);
    this.bandMesh = new THREE.Mesh(bandGeo, this.canopyMaterial);
    this.bandMesh.matrixAutoUpdate = false;
    this.bandMesh.frustumCulled = false;
    this.bandMesh.updateMatrix();

    //Bolsa de despliegue empacada visible durante la extracción por mortero antes del tensado
    this.bagMaterial = new THREE.MeshStandardMaterial({
      color: 0xd8c6a6,
      roughness: 0.82,
      metalness: 0.05,
    });
    const bagGeo = new THREE.CylinderGeometry(0.42, 0.46, 1.25, 16);
    this.geometries.push(bagGeo);
    this.deploymentBagMesh = new THREE.Mesh(bagGeo, this.bagMaterial);
    this.deploymentBagMesh.matrixAutoUpdate = false;
    this.deploymentBagMesh.visible = false;
    this.deploymentBagMesh.updateMatrix();

    this.canopyGroup.add(this.diskMesh, this.bandMesh, this.deploymentBagMesh);
    this.canopyGroup.updateMatrix();

    //Herrajes metálicos: eslabón giratorio (swivel) y anillo de confluencia de las 80 líneas
    this.hardwareMaterial = new THREE.MeshStandardMaterial({
      color: 0xb7bcc4,
      roughness: 0.36,
      metalness: 0.82,
    });
    const swivelGeo = new THREE.CylinderGeometry(0.14, 0.14, 0.42, 12);
    const ringGeo = new THREE.TorusGeometry(0.24, 0.055, 8, 20);
    ringGeo.rotateX(Math.PI * 0.5);
    this.geometries.push(swivelGeo, ringGeo);

    this.swivelMesh = new THREE.Mesh(swivelGeo, this.hardwareMaterial);
    this.swivelMesh.matrixAutoUpdate = false;
    this.swivelMesh.frustumCulled = false;

    this.confluenceRingMesh = new THREE.Mesh(ringGeo, this.hardwareMaterial);
    this.confluenceRingMesh.matrixAutoUpdate = false;
    this.confluenceRingMesh.frustumCulled = false;

    //Correa principal trenzada de Kevlar entre el eslabón giratorio y el anillo de confluencia
    this.riserMaterial = new THREE.MeshStandardMaterial({
      color: 0xe2d4b7,
      roughness: 0.85,
      metalness: 0.02,
    });
    const riserGeo = new THREE.CylinderGeometry(0.065, 0.065, 1.0, 8, 1);
    this.geometries.push(riserGeo);
    this.mainRiserMesh = new THREE.Mesh(riserGeo, this.riserMaterial);
    this.mainRiserMesh.matrixAutoUpdate = false;
    this.mainRiserMesh.frustumCulled = false;

    //Líneas prealocadas (1 draw call): 3 bridas + 80 suspensión + 80 cintas de ranura + 16 ventilación
    const totalSegments = BRIDLE_LEG_COUNT + GORE_COUNT * 2 + VENT_LINE_COUNT;
    this.linePositions = new Float32Array(totalSegments * 6);
    const linesGeo = new THREE.BufferGeometry();
    this.linePositionAttr = new THREE.BufferAttribute(this.linePositions, 3);
    this.linePositionAttr.setUsage(THREE.DynamicDrawUsage);
    linesGeo.setAttribute("position", this.linePositionAttr);
    this.geometries.push(linesGeo);

    this.lineMaterial = new THREE.LineBasicMaterial({
      color: 0xe6dcc8,
      transparent: true,
      opacity: 0.84,
    });
    this.suspensionLines = new THREE.LineSegments(linesGeo, this.lineMaterial);
    this.suspensionLines.name = "DgbSuspensionLines80";
    this.suspensionLines.matrixAutoUpdate = false;
    this.suspensionLines.frustumCulled = false;
    this.suspensionLines.updateMatrix();

    this.root.add(
      this.canopyGroup,
      this.swivelMesh,
      this.confluenceRingMesh,
      this.mainRiserMesh,
      this.suspensionLines,
    );
    this.root.updateMatrix();
  }

  public reset(): void {
    this.lineStretched = false;
    this.stretchElapsedS = 0;
    this.smoothedInflation = 0.06;
    this.visualTimeS = 0;
    this.canopyRollRad = 0;
    this.prevTensionN = 0;
    this.root.visible = false;
  }

  //Sincroniza inflación física, respiración supersónica y las 80 líneas de suspensión sin asignar memoria
  public update(
    dtSeconds: number,
    canopyActive: boolean,
    primaryActive: boolean,
    canopyRelX: number,
    canopyRelY: number,
    canopyRelZ: number,
    primaryPos: THREE.Vector3,
    primaryQuat: THREE.Quaternion,
    airspeedMs: number,
    mach: number,
    dynamicPressurePa: number,
    tensionN: number,
    velDirX: number,
    velDirY: number,
    velDirZ: number,
  ): void {
    if (!canopyActive) {
      if (this.root.visible) {
        this.reset();
      }
      return;
    }

    const dt = dtSeconds > 0 && dtSeconds < 0.2 ? dtSeconds : 0;
    this.visualTimeS += dt;
    this.root.visible = true;

    SCRATCH_CANOPY_POS.set(canopyRelX, canopyRelY, canopyRelZ);

    //1. Calcula eje físico de suspensión entre el mortero del backshell y la campana
    let lineDist = LINE_LENGTH_NOMINAL_M;
    if (primaryActive) {
      SCRATCH_MORTAR_WORLD.set(-2.9, 0.0, 0.0).applyQuaternion(primaryQuat).add(primaryPos);
      SCRATCH_AXIS.subVectors(SCRATCH_CANOPY_POS, SCRATCH_MORTAR_WORLD);
      lineDist = SCRATCH_AXIS.length();
      if (lineDist > 1e-4) {
        SCRATCH_AXIS.multiplyScalar(1 / lineDist);
      } else {
        SCRATCH_AXIS.set(0, 1, 0);
      }
    } else {
      SCRATCH_AXIS.set(-velDirX, -velDirY, -velDirZ);
      if (SCRATCH_AXIS.lengthSq() > 1e-4) {
        SCRATCH_AXIS.normalize();
      } else {
        SCRATCH_AXIS.set(0, 1, 0);
      }
    }

    //2. Sigue la ley física de inflación del núcleo Rust (bolsa -> line stretch -> t_fill = n*D/V)
    if (!this.lineStretched && (lineDist >= LINE_LENGTH_NOMINAL_M - 0.8 || tensionN > 150)) {
      this.lineStretched = true;
    }
    let targetInflation = 0.06;
    if (this.lineStretched) {
      this.stretchElapsedS += dt;
      const tFill = (FILL_CONSTANT_N * CANOPY_DIAMETER_M) / Math.max(airspeedMs, 15.0);
      const ratio = Math.min(1.0, Math.max(0.0, this.stretchElapsedS / Math.max(tFill, 0.12)));
      const areaFrac = Math.pow(ratio, INFLATION_EXPONENT);
      targetInflation = 0.06 + 0.94 * Math.sqrt(areaFrac);
    }

    const lerpRate = 1.0 - Math.exp(-dt * 14.0);
    this.smoothedInflation += (targetInflation - this.smoothedInflation) * (dt > 0 ? lerpRate : 1.0);
    const infl = this.smoothedInflation;

    //3. Acopla respiración supersónica, aleteo de tela y pulso de choque de apertura a telemetría real
    const supersonicDrive = Math.max(0, Math.min(1, (mach - 0.72) / 1.1));
    const qDrive = Math.max(0, Math.min(1, dynamicPressurePa / 950.0));
    const tensionNorm = Math.max(0, Math.min(1.4, tensionN / 150000.0));
    const tensionSlope = dt > 1e-4 ? Math.max(0, (tensionN - this.prevTensionN) / (dt * 450000.0)) : 0;
    this.prevTensionN = tensionN;

    const breathingAmp = infl * (0.014 + 0.068 * supersonicDrive) * (0.35 + 0.65 * qDrive);
    const flutterAmp = infl * (0.08 + 0.24 * qDrive + 0.18 * supersonicDrive);
    const openingPulse = Math.min(1.0, tensionNorm * 0.6 + tensionSlope * 0.4);

    const u = this.canopyMaterial.uniforms;
    u.uTime.value = this.visualTimeS;
    u.uInflation.value = infl;
    u.uBreathingAmp.value = breathingAmp;
    u.uFlutterAmp.value = flutterAmp;
    u.uOpeningPulse.value = openingPulse;

    //4. Orientación realista de la campana: eje de brida + estela aerodinámica + leve cabeceo supersónico
    SCRATCH_FLOW_UP.set(-velDirX, -velDirY, -velDirZ);
    if (SCRATCH_FLOW_UP.lengthSq() > 1e-4) {
      SCRATCH_FLOW_UP.normalize();
      SCRATCH_ALIGN_DIR.copy(SCRATCH_AXIS).lerp(SCRATCH_FLOW_UP, 0.18 * infl).normalize();
    } else {
      SCRATCH_ALIGN_DIR.copy(SCRATCH_AXIS);
    }

    //Construye base ortonormal estable (U, V) perpendicular al eje de la campana
    if (Math.abs(SCRATCH_ALIGN_DIR.y) < 0.95) {
      SCRATCH_TANGENT_U.crossVectors(SCRATCH_UP_Y, SCRATCH_ALIGN_DIR).normalize();
    } else {
      SCRATCH_TANGENT_U.crossVectors(SCRATCH_ALT_AXIS, SCRATCH_ALIGN_DIR).normalize();
    }
    SCRATCH_TANGENT_V.crossVectors(SCRATCH_ALIGN_DIR, SCRATCH_TANGENT_U).normalize();

    const coneAmp = (0.015 + 0.045 * supersonicDrive) * infl;
    const swayU = Math.sin(this.visualTimeS * 2.9) * coneAmp;
    const swayV = Math.cos(this.visualTimeS * 2.3 + 0.9) * coneAmp;
    SCRATCH_ALIGN_DIR.addScaledVector(SCRATCH_TANGENT_U, swayU)
      .addScaledVector(SCRATCH_TANGENT_V, swayV)
      .normalize();

    //Recalcula la orientación final con rotación lenta y extrae su base exacta para alinear las 80 líneas
    this.canopyRollRad += dt * (0.12 + 0.22 * supersonicDrive);
    if (SCRATCH_ALIGN_DIR.y < -0.9999) {
      SCRATCH_QUAT.set(1, 0, 0, 0);
    } else {
      SCRATCH_QUAT.setFromUnitVectors(SCRATCH_UP_Y, SCRATCH_ALIGN_DIR);
    }
    SCRATCH_ROLL_QUAT.setFromAxisAngle(SCRATCH_UP_Y, this.canopyRollRad);
    SCRATCH_QUAT.multiply(SCRATCH_ROLL_QUAT);

    this.canopyGroup.position.copy(SCRATCH_CANOPY_POS);
    this.canopyGroup.quaternion.copy(SCRATCH_QUAT);
    this.canopyGroup.updateMatrix();

    //Muestra bolsa compacta durante la extracción inicial y la campana DGB al desplegarse
    const showBag = !this.lineStretched || infl < 0.22;
    this.deploymentBagMesh.visible = showBag;
    if (showBag) {
      this.deploymentBagMesh.position.set(0, this.lineStretched ? 2.4 + (infl - 0.06) * 8.0 : 0, 0);
      this.deploymentBagMesh.updateMatrix();
    }
    this.diskMesh.visible = this.lineStretched || lineDist > 12.0;
    this.bandMesh.visible = this.lineStretched || lineDist > 12.0;

    //5. Actualiza herrajes (swivel, riser principal, anillo) y 179 segmentos de líneas en un solo buffer
    const showRigging = primaryActive && lineDist > 0.5;
    this.swivelMesh.visible = showRigging;
    this.confluenceRingMesh.visible = showRigging;
    this.mainRiserMesh.visible = showRigging;
    this.suspensionLines.visible = showRigging;

    if (!showRigging) {
      return;
    }

    const swivelDist = Math.min(4.2, lineDist * 0.14);
    const confluenceDist = Math.min(15.6, lineDist * 0.36);
    const riserLen = Math.max(0.05, confluenceDist - swivelDist);

    SCRATCH_SWIVEL.copy(SCRATCH_MORTAR_WORLD).addScaledVector(SCRATCH_AXIS, swivelDist);
    SCRATCH_CONFLUENCE.copy(SCRATCH_MORTAR_WORLD).addScaledVector(SCRATCH_AXIS, confluenceDist);

    if (SCRATCH_AXIS.y < -0.9999) {
      SCRATCH_QUAT.set(1, 0, 0, 0);
    } else {
      SCRATCH_QUAT.setFromUnitVectors(SCRATCH_UP_Y, SCRATCH_AXIS);
    }

    this.swivelMesh.position.copy(SCRATCH_SWIVEL);
    this.swivelMesh.quaternion.copy(SCRATCH_QUAT);
    this.swivelMesh.updateMatrix();

    this.confluenceRingMesh.position.copy(SCRATCH_CONFLUENCE);
    this.confluenceRingMesh.quaternion.copy(SCRATCH_QUAT);
    this.confluenceRingMesh.updateMatrix();

    SCRATCH_RISER_MID.addVectors(SCRATCH_SWIVEL, SCRATCH_CONFLUENCE).multiplyScalar(0.5);
    SCRATCH_RISER_SCALE.set(1, riserLen, 1);
    this.mainRiserMesh.matrix.compose(SCRATCH_RISER_MID, SCRATCH_QUAT, SCRATCH_RISER_SCALE);
    this.mainRiserMesh.matrixWorldNeedsUpdate = true;

    //Coincide radialmente y axialmente con la deformación GPU del borde inferior de la banda y disco
    const bandInf = smoothstepJs(0.34 * 0.65, 1.0, Math.min(1.0, infl * 1.18));
    const diskInf = smoothstepJs(0.18 * 0.65, 1.0, Math.min(1.0, infl * 1.18));
    const breathFactor = 1.0 + breathingAmp * 0.65 * Math.sin(this.visualTimeS * 34.0 - 3.8);
    const bandHemR = 10.37 * (0.085 + 0.915 * bandInf) * breathFactor;
    const bandTopR = 10.75 * (0.085 + 0.915 * bandInf) * breathFactor;
    const diskSkirtR = 10.15 * (0.085 + 0.915 * diskInf) * breathFactor;
    const ventR = 1.45 * (0.085 + 0.915 * diskInf);

    const bandHemY = -2.25 * (1.85 - 0.85 * bandInf) - (1.0 - bandInf) * 2.6;
    const bandTopY = 0.05 * (1.85 - 0.85 * bandInf) - (1.0 - bandInf) * 1.56;
    const diskSkirtY = 1.15 * (1.85 - 0.85 * diskInf) - (1.0 - diskInf) * 0.91;
    const ventY = 3.85 * (1.85 - 0.85 * diskInf);

    //Extrae los ejes exactos (X, Y, Z) de la campana rotada para empalmar las 80 líneas con cada cinta Kevlar
    SCRATCH_TANGENT_U.set(1, 0, 0).applyQuaternion(this.canopyGroup.quaternion);
    SCRATCH_ALIGN_DIR.set(0, 1, 0).applyQuaternion(this.canopyGroup.quaternion);
    SCRATCH_TANGENT_V.set(0, 0, 1).applyQuaternion(this.canopyGroup.quaternion);
    const axX = SCRATCH_ALIGN_DIR.x;
    const axY = SCRATCH_ALIGN_DIR.y;
    const axZ = SCRATCH_ALIGN_DIR.z;
    const uX = SCRATCH_TANGENT_U.x;
    const uY = SCRATCH_TANGENT_U.y;
    const uZ = SCRATCH_TANGENT_U.z;
    const vX = SCRATCH_TANGENT_V.x;
    const vY = SCRATCH_TANGENT_V.y;
    const vZ = SCRATCH_TANGENT_V.z;

    const pos = this.linePositions;
    let cursor = 0;

    //A. Brida triple del backshell (3 patas del collar del mortero al swivel)
    for (let i = 0; i < BRIDLE_LEG_COUNT; i = (i + 1) | 0) {
      const anchorBody = BRIDLE_ANCHORS_BODY[i];
      if (anchorBody === undefined) {
        continue;
      }
      SCRATCH_BRIDLE_WORLD.copy(anchorBody).applyQuaternion(primaryQuat).add(primaryPos);
      pos[cursor] = SCRATCH_BRIDLE_WORLD.x;
      pos[cursor + 1] = SCRATCH_BRIDLE_WORLD.y;
      pos[cursor + 2] = SCRATCH_BRIDLE_WORLD.z;
      pos[cursor + 3] = SCRATCH_SWIVEL.x;
      pos[cursor + 4] = SCRATCH_SWIVEL.y;
      pos[cursor + 5] = SCRATCH_SWIVEL.z;
      cursor = (cursor + 6) | 0;
    }

    //B. 80 líneas de suspensión (anillo de confluencia -> borde inferior de la banda) + 80 cintas de ranura
    const confX = SCRATCH_CONFLUENCE.x;
    const confY = SCRATCH_CONFLUENCE.y;
    const confZ = SCRATCH_CONFLUENCE.z;

    for (let g = 0; g < GORE_COUNT; g = (g + 1) | 0) {
      const c0 = GORE_COS[g] ?? 1;
      const s0 = GORE_SIN[g] ?? 0;
      const rx = uX * c0 + vX * s0;
      const ry = uY * c0 + vY * s0;
      const rz = uZ * c0 + vZ * s0;

      //Punto de anclaje en el faldón inferior de la banda
      const hx = canopyRelX + axX * bandHemY + rx * bandHemR;
      const hy = canopyRelY + axY * bandHemY + ry * bandHemR;
      const hz = canopyRelZ + axZ * bandHemY + rz * bandHemR;

      pos[cursor] = confX;
      pos[cursor + 1] = confY;
      pos[cursor + 2] = confZ;
      pos[cursor + 3] = hx;
      pos[cursor + 4] = hy;
      pos[cursor + 5] = hz;
      cursor = (cursor + 6) | 0;

      //Cinta de carga cruzando la ranura supersónica (borde superior banda -> borde inferior disco)
      const tx = canopyRelX + axX * bandTopY + rx * bandTopR;
      const ty = canopyRelY + axY * bandTopY + ry * bandTopR;
      const tz = canopyRelZ + axZ * bandTopY + rz * bandTopR;

      const dx = canopyRelX + axX * diskSkirtY + rx * diskSkirtR;
      const dy = canopyRelY + axY * diskSkirtY + ry * diskSkirtR;
      const dz = canopyRelZ + axZ * diskSkirtY + rz * diskSkirtR;

      pos[cursor] = tx;
      pos[cursor + 1] = ty;
      pos[cursor + 2] = tz;
      pos[cursor + 3] = dx;
      pos[cursor + 4] = dy;
      pos[cursor + 5] = dz;
      cursor = (cursor + 6) | 0;
    }

    //C. 16 líneas radiales cruzando la ventilación central del ápice
    const ventCenterX = canopyRelX + axX * ventY;
    const ventCenterY = canopyRelY + axY * ventY;
    const ventCenterZ = canopyRelZ + axZ * ventY;
    const ventStep = (GORE_COUNT / VENT_LINE_COUNT) | 0;
    for (let k = 0; k < VENT_LINE_COUNT; k = (k + 1) | 0) {
      const g = (k * ventStep) % GORE_COUNT;
      const c0 = GORE_COS[g] ?? 1;
      const s0 = GORE_SIN[g] ?? 0;
      const rx = uX * c0 + vX * s0;
      const ry = uY * c0 + vY * s0;
      const rz = uZ * c0 + vZ * s0;

      pos[cursor] = ventCenterX;
      pos[cursor + 1] = ventCenterY;
      pos[cursor + 2] = ventCenterZ;
      pos[cursor + 3] = ventCenterX + rx * ventR;
      pos[cursor + 4] = ventCenterY + ry * ventR;
      pos[cursor + 5] = ventCenterZ + rz * ventR;
      cursor = (cursor + 6) | 0;
    }

    this.linePositionAttr.needsUpdate = true;
  }

  public dispose(): void {
    for (let i = 0; i < this.geometries.length; i = (i + 1) | 0) {
      this.geometries[i]?.dispose();
    }
    this.geometries.length = 0;
    this.canopyTexture.dispose();
    this.canopyMaterial.dispose();
    this.bagMaterial.dispose();
    this.hardwareMaterial.dispose();
    this.riserMaterial.dispose();
    this.lineMaterial.dispose();
  }
}

function smoothstepJs(edge0: number, edge1: number, x: number): number {
  const denom = edge1 - edge0;
  const t = denom > 1e-9 ? Math.max(0, Math.min(1, (x - edge0) / denom)) : x >= edge1 ? 1 : 0;
  return t * t * (3 - 2 * t);
}
