import * as THREE from "three";

const MR80B_COUNT = 8;
const RCS_COUNT = 8;
const CANT_ANGLE = (22.5 * Math.PI) / 180;
const OUTER_RX = 1.15;
const OUTER_RZ = 0.96;
const TRUSS_BOT_Y = 0.84;

const SCRATCH_POS = new THREE.Vector3();
const SCRATCH_DIR = new THREE.Vector3();
const SCRATCH_QUAT = new THREE.Quaternion();
const SCRATCH_SCALE = new THREE.Vector3(1, 1, 1);
const SCRATCH_MAT = new THREE.Matrix4();
const UP_AXIS = new THREE.Vector3(0, 1, 0);

//Textura procedural repetible de filamentos supersónicos y turbulencia gaseosa para chorros de escape
function createExhaustNoiseTexture(): THREE.CanvasTexture {
  const size = 256;
  const canvas = document.createElement("canvas");
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext("2d");

  if (ctx !== null) {
    const img = ctx.createImageData(size, size);
    const data = img.data;
    const tau = Math.PI * 2;
    for (let y = 0; y < size; y = (y + 1) | 0) {
      const v = (y / size) * tau;
      for (let x = 0; x < size; x = (x + 1) | 0) {
        const u = (x / size) * tau;
        //Filamentos axiales periódicos (R) y densidad turbulenta suave (G) sin costuras UV
        const streaks =
          0.5 +
          0.26 * Math.sin(u * 5 + Math.sin(v * 2) * 0.7) +
          0.16 * Math.cos(u * 11 - v * 3 + 0.8) +
          0.08 * Math.sin(u * 19 + v * 5);
        const clouds =
          0.5 +
          0.25 * Math.sin(u * 3 + v * 4) * Math.cos(v * 3 - u * 2) +
          0.17 * Math.cos(u * 7 - v * 6 + 1.3) +
          0.08 * Math.sin(u * 13 + v * 9);
        const idx = (y * size + x) * 4;
        data[idx] = Math.max(0, Math.min(255, (streaks * 255) | 0));
        data[idx + 1] = Math.max(0, Math.min(255, (clouds * 255) | 0));
        data[idx + 2] = 255;
        data[idx + 3] = 255;
      }
    }
    ctx.putImageData(img, 0, 0);
  }

  const tex = new THREE.CanvasTexture(canvas);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.minFilter = THREE.LinearMipmapLinearFilter;
  tex.magFilter = THREE.LinearFilter;
  tex.needsUpdate = true;
  return tex;
}

const MR80B_VERTEX_SHADER = /*glsl*/ `
#include <common>
#include <logdepthbuf_pars_vertex>

attribute float aThrottle;
attribute float aSeed;

uniform float uTime;

varying vec2 vUv;
varying float vAxial;
varying float vThrottle;
varying float vSeed;
varying vec3 vNormalView;
varying vec3 vViewDir;

void main() {
  vUv = uv;
  vThrottle = aThrottle;
  vSeed = aSeed;

  //Cilindro base en [0, 2.2] a lo largo de +Y (0 = borde de tobera, 1 = cola del chorro)
  float axial = clamp(position.y / 2.2, 0.0, 1.0);
  vAxial = axial;

  if (aThrottle <= 0.015) {
    gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
    return;
  }

  float flutter = 1.0 + 0.045 * sin(uTime * 52.0 + aSeed * 19.3 + axial * 9.0);
  float lenScale = mix(0.36, 1.32, aThrottle) * flutter;
  float radScale = mix(0.76, 1.12, aThrottle) * (1.0 + 0.06 * axial * sin(uTime * 38.0 + aSeed * 11.7));

  vec3 localPos = vec3(position.x * radScale, position.y * lenScale, position.z * radScale);
  mat4 instModel = modelMatrix * instanceMatrix;
  vec4 mvPos = viewMatrix * instModel * vec4(localPos, 1.0);
  vNormalView = normalize(mat3(viewMatrix) * mat3(instModel) * normal);
  vViewDir = normalize(-mvPos.xyz);

  gl_Position = projectionMatrix * mvPos;
  #include <logdepthbuf_vertex>
}
`;

const MR80B_FRAGMENT_SHADER = /*glsl*/ `
#include <common>
#include <logdepthbuf_pars_fragment>

uniform float uTime;
uniform sampler2D uNoiseTex;

varying vec2 vUv;
varying float vAxial;
varying float vThrottle;
varying float vSeed;
varying vec3 vNormalView;
varying vec3 vViewDir;

void main() {
  if (vThrottle <= 0.015) {
    discard;
  }

  //Advección supersónica de filamentos y ondas de Mach estacionarias (diamantes de choque)
  vec2 uvA = vec2(vUv.x * 1.5 + vSeed * 0.37, vAxial * 1.4 - uTime * 7.8);
  vec2 uvB = vec2(vUv.x * 2.5 - vSeed * 0.23, vAxial * 2.6 - uTime * 13.4);
  vec2 nA = texture2D(uNoiseTex, uvA).rg;
  vec2 nB = texture2D(uNoiseTex, uvB).rg;
  float turb = nA.r * 0.55 + nB.g * 0.45;

  float machWave = 0.5 + 0.5 * cos(vAxial * 24.0 - uTime * 14.0 + vSeed * 4.0);
  float diamonds = pow(machWave, 2.8) * (1.0 - smoothstep(0.08, 0.85, vAxial));

  //Suavizado volumétrico en bordes rasantes y desvanecimiento limpio en entrada y cola
  float ndv = abs(dot(normalize(vNormalView), normalize(vViewDir)));
  float edgeSoft = pow(clamp(ndv, 0.0, 1.0), 0.72);
  float throatFade = smoothstep(0.0, 0.055, vAxial);
  float tailFade = pow(1.0 - smoothstep(0.12, 1.0, vAxial), 1.55);

  //Espectro térmico de hidracina MR-80B: núcleo blanco-azulado -> diamantes ámbar -> cola naranja
  vec3 coreHot = vec3(1.65, 1.48, 1.25);
  vec3 midGold = vec3(1.55, 0.78, 0.24);
  vec3 tailRust = vec3(0.95, 0.32, 0.08);
  vec3 col = mix(coreHot, midGold, smoothstep(0.04, 0.38, vAxial));
  col = mix(col, tailRust, smoothstep(0.35, 0.92, vAxial));
  col += vec3(1.1, 0.85, 0.52) * diamonds * 0.75;

  float drive = smoothstep(0.015, 0.85, vThrottle);
  float alpha = clamp(
    throatFade * tailFade * edgeSoft * (0.52 + 0.48 * turb + 0.38 * diamonds) * (0.35 + 0.65 * drive),
    0.0,
    0.92
  );

  gl_FragColor = vec4(col * (0.75 + 0.65 * drive), alpha);
  #include <logdepthbuf_fragment>
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}
`;

const RCS_VERTEX_SHADER = /*glsl*/ `
#include <common>
#include <logdepthbuf_pars_vertex>

attribute float aDuty;
attribute float aSeed;

uniform float uTime;

varying vec2 vUv;
varying float vAxial;
varying float vDuty;
varying float vSeed;
varying vec3 vNormalView;
varying vec3 vViewDir;

void main() {
  vUv = uv;
  vDuty = aDuty;
  vSeed = aSeed;

  //Cono de expansión Prandtl-Meyer en [0, 2.35] a lo largo de +Y
  float axial = clamp(position.y / 2.35, 0.0, 1.0);
  vAxial = axial;

  if (aDuty <= 0.012) {
    gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
    return;
  }

  float pulse = 1.0 + 0.07 * sin(uTime * 68.0 + aSeed * 27.1 + axial * 6.0);
  float lenScale = mix(0.42, 1.18, aDuty) * pulse;
  float radScale = mix(0.72, 1.12, aDuty);

  vec3 localPos = vec3(position.x * radScale, position.y * lenScale, position.z * radScale);
  mat4 instModel = modelMatrix * instanceMatrix;
  vec4 mvPos = viewMatrix * instModel * vec4(localPos, 1.0);
  vNormalView = normalize(mat3(viewMatrix) * mat3(instModel) * normal);
  vViewDir = normalize(-mvPos.xyz);

  gl_Position = projectionMatrix * mvPos;
  #include <logdepthbuf_vertex>
}
`;

const RCS_FRAGMENT_SHADER = /*glsl*/ `
#include <common>
#include <logdepthbuf_pars_fragment>

uniform float uTime;
uniform sampler2D uNoiseTex;

varying vec2 vUv;
varying float vAxial;
varying float vDuty;
varying float vSeed;
varying vec3 vNormalView;
varying vec3 vViewDir;

void main() {
  if (vDuty <= 0.012) {
    discard;
  }

  //Chorro de hidracina subexpandido en atmósfera tenue/vacío: filamentos gaseosos rápidos y niebla cian-blanca
  vec2 uv1 = vec2(vUv.x * 2.0 + vSeed * 0.41, vAxial * 1.5 - uTime * 14.5);
  vec2 uv2 = vec2(vUv.x * 3.0 - vSeed * 0.29, vAxial * 2.8 - uTime * 23.0);
  vec2 s1 = texture2D(uNoiseTex, uv1).rg;
  vec2 s2 = texture2D(uNoiseTex, uv2).rg;
  float gasPattern = s1.r * 0.5 + s2.g * 0.5;

  float ndv = abs(dot(normalize(vNormalView), normalize(vViewDir)));
  float softEdge = pow(clamp(ndv, 0.0, 1.0), 0.92);
  float throatFlash = exp(-vAxial * 9.5);
  float plumeFade = smoothstep(0.0, 0.035, vAxial) * pow(1.0 - smoothstep(0.04, 1.0, vAxial), 1.85);

  vec3 coreFlash = vec3(1.85, 2.0, 2.35);
  vec3 icyMist = vec3(0.68, 0.86, 1.12);
  vec3 col = mix(icyMist, coreFlash, throatFlash);

  float intensity = smoothstep(0.012, 0.75, vDuty);
  float alpha = clamp(
    (plumeFade * (0.42 + 0.58 * gasPattern) + throatFlash * 0.55) * softEdge * (0.28 + 0.72 * intensity),
    0.0,
    0.85
  );

  gl_FragColor = vec4(col * (0.62 + 0.68 * intensity), alpha);
  #include <logdepthbuf_fragment>
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}
`;

function octagonPoint(index: number, rx: number, rz: number): readonly [number, number] {
  const a = (index / 8) * Math.PI * 2 + Math.PI / 8;
  return [Math.cos(a) * rx, Math.sin(a) * rz];
}

//Rig instanciado (1 draw call) de los 8 chorros supersónicos MR-80B alineados a las toberas del Skycrane
export class Mr80bPlumeRig {
  public readonly mesh: THREE.InstancedMesh;
  private readonly noiseTex: THREE.CanvasTexture;
  private readonly material: THREE.ShaderMaterial;
  private readonly throttleData = new Float32Array(MR80B_COUNT);
  private readonly throttleAttr: THREE.InstancedBufferAttribute;
  private elapsed = 0;

  constructor(skycraneVisualOffsetY: number) {
    this.noiseTex = createExhaustNoiseTexture();

    //Cono abierto con garganta en y=0 (r=0.105) expandiéndose hasta y=2.2 (r=0.27)
    const geo = new THREE.CylinderGeometry(0.27, 0.105, 2.2, 20, 8, true);
    geo.translate(0, 1.1, 0);

    this.throttleAttr = new THREE.InstancedBufferAttribute(this.throttleData, 1);
    this.throttleAttr.setUsage(THREE.DynamicDrawUsage);
    geo.setAttribute("aThrottle", this.throttleAttr);

    const seeds = new Float32Array(MR80B_COUNT);
    for (let i = 0; i < MR80B_COUNT; i = (i + 1) | 0) {
      seeds[i] = (i + 1) * 0.73;
    }
    geo.setAttribute("aSeed", new THREE.InstancedBufferAttribute(seeds, 1));

    this.material = new THREE.ShaderMaterial({
      uniforms: {
        uTime: { value: 0 },
        uNoiseTex: { value: this.noiseTex },
      },
      vertexShader: MR80B_VERTEX_SHADER,
      fragmentShader: MR80B_FRAGMENT_SHADER,
      transparent: true,
      depthTest: true,
      depthWrite: false,
      blending: THREE.AdditiveBlending,
      side: THREE.DoubleSide,
    });

    this.mesh = new THREE.InstancedMesh(geo, this.material, MR80B_COUNT);
    this.mesh.name = "Mr80bPlumesInstanced";
    this.mesh.visible = false;
    this.mesh.frustumCulled = false;
    this.mesh.matrixAutoUpdate = false;
    //Renderiza después del terreno transparente (-2/-1) y el polvo PSI (4) manteniendo depthTest real
    this.mesh.renderOrder = 10;

    //Posiciona cada instancia exactamente en la salida de cada tobera MR-80B de skyCrane.ts
    const sinC = Math.sin(CANT_ANGLE);
    const cosC = Math.cos(CANT_ANGLE);
    const cornerFaceStartIndices = [0, 2, 4, 6];
    let idx = 0;

    for (let c = 0; c < cornerFaceStartIndices.length; c = (c + 1) | 0) {
      const idx0 = cornerFaceStartIndices[c] ?? 0;
      const idx1 = (idx0 + 1) % 8;
      const [ax, az] = octagonPoint(idx0, OUTER_RX, OUTER_RZ);
      const [bx, bz] = octagonPoint(idx1, OUTER_RX, OUTER_RZ);

      const midX = (ax + bx) * 0.5;
      const midZ = (az + bz) * 0.5;
      const dx = bx - ax;
      const dz = bz - az;
      const invLen = 1 / Math.hypot(dx, dz);
      const tx = dx * invLen;
      const tz = dz * invLen;
      const nx = tz;
      const nz = -tx;

      const podX = midX + nx * 0.34;
      const podZ = midZ + nz * 0.34;
      const podY = TRUSS_BOT_Y - 0.04;

      const dirX = nx * sinC;
      const dirY = -cosC;
      const dirZ = nz * sinC;
      SCRATCH_DIR.set(dirX, dirY, dirZ).normalize();
      SCRATCH_QUAT.setFromUnitVectors(UP_AXIS, SCRATCH_DIR);

      for (let pair = -1; pair <= 1; pair = (pair + 2) | 0) {
        const anchorX = podX + tx * (pair * 0.165);
        const anchorY = podY - 0.02;
        const anchorZ = podZ + tz * (pair * 0.165);
        const exitDist = 0.8;
        SCRATCH_POS.set(
          anchorX + dirX * exitDist,
          anchorY + dirY * exitDist + skycraneVisualOffsetY,
          anchorZ + dirZ * exitDist,
        );
        SCRATCH_SCALE.set(1, 1, 1);
        SCRATCH_MAT.compose(SCRATCH_POS, SCRATCH_QUAT, SCRATCH_SCALE);
        this.mesh.setMatrixAt(idx, SCRATCH_MAT);
        idx = (idx + 1) | 0;
      }
    }

    this.mesh.instanceMatrix.needsUpdate = true;
    this.mesh.updateMatrix();
  }

  public update(dtSeconds: number, throttles: Float32Array, fallbackThrottle: number, active: boolean): void {
    if (!active) {
      this.mesh.visible = false;
      return;
    }

    let anyActive = false;
    for (let i = 0; i < MR80B_COUNT; i = (i + 1) | 0) {
      const u = throttles[i] ?? fallbackThrottle;
      const clamped = u > 0.015 ? (u > 1.25 ? 1.25 : u) : 0;
      this.throttleData[i] = clamped;
      if (clamped > 0.015) {
        anyActive = true;
      }
    }

    this.mesh.visible = anyActive;
    if (!anyActive) {
      return;
    }

    this.elapsed += dtSeconds;
    this.material.uniforms.uTime.value = this.elapsed;
    this.throttleAttr.needsUpdate = true;
  }

  public dispose(): void {
    this.mesh.geometry.dispose();
    this.material.dispose();
    this.noiseTex.dispose();
  }
}

//Rig instanciado (1 draw call) de los 8 chorros DRCS MR-107U montados en los 4 pods del backshell
export class BackshellRcsRig {
  public readonly mesh: THREE.InstancedMesh;
  private readonly noiseTex: THREE.CanvasTexture;
  private readonly material: THREE.ShaderMaterial;
  private readonly dutyData = new Float32Array(RCS_COUNT);
  private readonly dutyAttr: THREE.InstancedBufferAttribute;
  private elapsed = 0;

  constructor() {
    this.noiseTex = createExhaustNoiseTexture();

    //Cono subexpandido con garganta en y=0 (r=0.036) abriéndose a y=2.35 (r=0.46)
    const geo = new THREE.CylinderGeometry(0.46, 0.036, 2.35, 18, 6, true);
    geo.translate(0, 1.175, 0);

    this.dutyAttr = new THREE.InstancedBufferAttribute(this.dutyData, 1);
    this.dutyAttr.setUsage(THREE.DynamicDrawUsage);
    geo.setAttribute("aDuty", this.dutyAttr);

    const seeds = new Float32Array(RCS_COUNT);
    for (let i = 0; i < RCS_COUNT; i = (i + 1) | 0) {
      seeds[i] = (i + 1) * 1.19;
    }
    geo.setAttribute("aSeed", new THREE.InstancedBufferAttribute(seeds, 1));

    this.material = new THREE.ShaderMaterial({
      uniforms: {
        uTime: { value: 0 },
        uNoiseTex: { value: this.noiseTex },
      },
      vertexShader: RCS_VERTEX_SHADER,
      fragmentShader: RCS_FRAGMENT_SHADER,
      transparent: true,
      depthTest: true,
      depthWrite: false,
      blending: THREE.AdditiveBlending,
      side: THREE.DoubleSide,
    });

    this.mesh = new THREE.InstancedMesh(geo, this.material, RCS_COUNT);
    this.mesh.name = "BackshellRcsPlumesInstanced";
    this.mesh.visible = false;
    this.mesh.frustumCulled = false;
    this.mesh.matrixAutoUpdate = false;
    this.mesh.renderOrder = 10;

    //Alinea exactamente con los 4 pares de toberas MR-107U en backshell.ts (en espacio aeroAlign)
    const rPod = 2.02;
    const py = 0.81 + 0.5;
    let idx = 0;
    for (let pod = 0; pod < 4; pod = (pod + 1) | 0) {
      const a = pod * Math.PI * 0.5 + Math.PI * 0.25;
      const cosA = Math.cos(a);
      const sinA = Math.sin(a);
      const tangX = -sinA;
      const tangZ = cosA;

      for (let s = -1; s <= 1; s = (s + 2) | 0) {
        const nx = cosA * (rPod + 0.16) + tangX * (s * 0.13);
        const nz = sinA * (rPod + 0.16) + tangZ * (s * 0.13);
        SCRATCH_POS.set(nx, py + 0.02, nz);

        //Chorro radial-tangencial saliendo de la tobera (s=-1 da +Tx roll; s=+1 da -Tx roll)
        SCRATCH_DIR.set(
          cosA * 0.78 + tangX * (s * 0.44),
          0.45,
          sinA * 0.78 + tangZ * (s * 0.44),
        ).normalize();
        SCRATCH_QUAT.setFromUnitVectors(UP_AXIS, SCRATCH_DIR);
        SCRATCH_SCALE.set(1, 1, 1);
        SCRATCH_MAT.compose(SCRATCH_POS, SCRATCH_QUAT, SCRATCH_SCALE);
        this.mesh.setMatrixAt(idx, SCRATCH_MAT);
        idx = (idx + 1) | 0;
      }
    }

    this.mesh.instanceMatrix.needsUpdate = true;
    this.mesh.updateMatrix();
  }

  public update(dtSeconds: number, rcsDuties: Float32Array, active: boolean): void {
    if (!active) {
      this.mesh.visible = false;
      return;
    }

    let anyFiring = false;
    for (let i = 0; i < RCS_COUNT; i = (i + 1) | 0) {
      const d = rcsDuties[i] ?? 0;
      const clamped = d > 0.012 ? (d > 1 ? 1 : d) : 0;
      this.dutyData[i] = clamped;
      if (clamped > 0.012) {
        anyFiring = true;
      }
    }

    this.mesh.visible = anyFiring;
    if (!anyFiring) {
      return;
    }

    this.elapsed += dtSeconds;
    this.material.uniforms.uTime.value = this.elapsed;
    this.dutyAttr.needsUpdate = true;
  }

  public dispose(): void {
    this.mesh.geometry.dispose();
    this.material.dispose();
    this.noiseTex.dispose();
  }
}
