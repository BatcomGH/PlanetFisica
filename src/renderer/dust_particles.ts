import * as THREE from "three";
import { MARS_SUN_DIRECTION } from "../mars/marsAtmosphere";

const DUST_INSTANCE_COUNT = 1536;

//Advección GPU de partículas de regolito marciano impulsadas por el chorro radial PSI de los 8 MR-80B
const DUST_VERTEX_SHADER = /*glsl*/ `
#include <common>
#include <logdepthbuf_pars_vertex>

attribute vec4 aSeed;

uniform float uTime;
uniform vec3 uImpingementPos;
uniform float uPsiDustIntensity;
uniform float uPsiRadialOutflow;
uniform float uPsiStagPa;
uniform vec2 uWindXZ;

varying vec2 vUv;
varying float vAlpha;
varying float vHeightFrac;
varying float vShadeSeed;

void main() {
  vUv = uv;
  vShadeSeed = aSeed.w;

  float azimuth = aSeed.x;
  float phaseOffset = aSeed.y;
  float liftBias = aSeed.z;
  float sizeJitter = aSeed.w;

  //Velocidad visual del chorro de pared acoplada a la velocidad física PSI (m/s)
  float jetSpeed = clamp(uPsiRadialOutflow * 0.14, 2.5, 28.0);
  float cycleRate = 0.42 + jetSpeed * 0.045;
  float life = fract(uTime * cycleRate + phaseOffset);

  //Trayectoria radial de chorro de pared con enrollamiento toroidal al perder momento
  float rStart = 1.15 + liftBias * 1.9;
  float radialDist = rStart + pow(life, 0.72) * (6.0 + jetSpeed * 0.95) * (0.7 + 0.55 * liftBias);

  //Espiral suave y deriva por viento ambiental local
  float swirl = azimuth + life * (0.28 - 0.56 * fract(sizeJitter * 7.3));
  vec2 radialDir = vec2(cos(swirl), sin(swirl));
  vec2 xz = uImpingementPos.xz + radialDir * radialDist + uWindXZ * life * 0.85;

  //Elevación en cortina de polvo (baja en zona de choque, se levanta al expandirse)
  float loft = pow(life, 1.35) * (2.6 + 5.2 * liftBias) * (0.55 + 0.65 * uPsiDustIntensity);
  float turbulence = sin(uTime * 3.8 + phaseOffset * 31.4 + azimuth * 2.0) * 0.28 * life;
  float y = uImpingementPos.y + 0.22 + loft + turbulence;
  vHeightFrac = clamp(loft / 6.5, 0.0, 1.0);

  //Tamaño de nube creciente al dispersarse en la atmósfera tenue
  float puffScale = mix(0.45, 2.85, life) * (0.65 + 0.75 * sizeJitter) * (0.6 + 0.55 * uPsiDustIntensity);

  //Billboarding en espacio de cámara usando la matriz modelo-vista sin bucles en CPU
  vec4 centerView = modelViewMatrix * instanceMatrix * vec4(xz.x, y, xz.y, 1.0);
  centerView.xy += position.xy * puffScale;

  float fadeIn = smoothstep(0.0, 0.12, life);
  float fadeOut = 1.0 - smoothstep(0.48, 1.0, life);
  float pressureBoost = clamp(uPsiStagPa / 260.0, 0.25, 1.15);
  vAlpha = fadeIn * fadeOut * uPsiDustIntensity * pressureBoost * 0.42;

  gl_Position = projectionMatrix * centerView;
  #include <logdepthbuf_vertex>
}
`;

const DUST_FRAGMENT_SHADER = /*glsl*/ `
#include <common>
#include <logdepthbuf_pars_fragment>

uniform vec3 uSunDir;

varying vec2 vUv;
varying float vAlpha;
varying float vHeightFrac;
varying float vShadeSeed;

void main() {
  if (vAlpha <= 0.003) {
    discard;
  }

  vec2 centered = vUv * 2.0 - 1.0;
  float r2 = dot(centered, centered);
  if (r2 > 1.0) {
    discard;
  }

  //Perfil radial blando de partícula de regolito en suspensión
  float radialSoft = pow(1.0 - r2, 1.65);
  float sunLight = clamp(0.42 + 0.58 * max(uSunDir.y, 0.0), 0.25, 1.0);

  vec3 darkRegolith = vec3(0.44, 0.24, 0.14);
  vec3 sunlitDust = vec3(0.79, 0.53, 0.34);
  vec3 dustColor = mix(darkRegolith, sunlitDust, clamp(0.25 + 0.55 * vHeightFrac + 0.2 * vShadeSeed, 0.0, 1.0));
  dustColor *= sunLight;

  gl_FragColor = vec4(dustColor, radialSoft * vAlpha);
  #include <logdepthbuf_fragment>
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}
`;

//PRNG determinista Mulberry32 para poblar semillas estáticas de GPU una sola vez al iniciar
function mulberry32(seed: number): () => number {
  let state = seed >>> 0;
  return () => {
    state = (state + 0x6d2b79f5) | 0;
    let t = Math.imul(state ^ (state >>> 15), 1 | state);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export class PsiDustParticles {
  public readonly mesh: THREE.InstancedMesh;
  private readonly material: THREE.ShaderMaterial;
  private readonly impingementUniform = new THREE.Vector3();
  private readonly windUniform = new THREE.Vector2();
  private readonly sunDirUniform = MARS_SUN_DIRECTION.clone();
  private elapsed = 0;

  constructor() {
    const geom = new THREE.PlaneGeometry(1, 1);
    const seeds = new Float32Array(DUST_INSTANCE_COUNT * 4);
    const rng = mulberry32(0x20210218);

    for (let i = 0; i < DUST_INSTANCE_COUNT; i = (i + 1) | 0) {
      const base = i * 4;
      seeds[base] = rng() * Math.PI * 2;
      seeds[base + 1] = rng();
      seeds[base + 2] = rng();
      seeds[base + 3] = rng();
    }
    geom.setAttribute("aSeed", new THREE.InstancedBufferAttribute(seeds, 4));

    this.material = new THREE.ShaderMaterial({
      uniforms: {
        uTime: { value: 0 },
        uImpingementPos: { value: this.impingementUniform },
        uPsiDustIntensity: { value: 0 },
        uPsiRadialOutflow: { value: 0 },
        uPsiStagPa: { value: 0 },
        uWindXZ: { value: this.windUniform },
        uSunDir: { value: this.sunDirUniform },
      },
      vertexShader: DUST_VERTEX_SHADER,
      fragmentShader: DUST_FRAGMENT_SHADER,
      transparent: true,
      depthWrite: false,
      side: THREE.DoubleSide,
      forceSinglePass: true,
    });

    this.mesh = new THREE.InstancedMesh(geom, this.material, DUST_INSTANCE_COUNT);
    this.mesh.name = "PsiDustParticles";
    this.mesh.matrixAutoUpdate = false;
    this.mesh.frustumCulled = false;
    this.mesh.visible = false;
    this.mesh.renderOrder = 8;

    //Inicializa matrices de instancia en identidad una sola vez; toda la cinemática corre en GPU
    const identity = new THREE.Matrix4();
    for (let i = 0; i < DUST_INSTANCE_COUNT; i = (i + 1) | 0) {
      this.mesh.setMatrixAt(i, identity);
    }
    this.mesh.instanceMatrix.needsUpdate = true;
    this.mesh.updateMatrix();
  }

  //Escala la densidad de instancias visibles sin asignar memoria GPU/CPU (degradación visual G6a)
  public setParticleScale(scale: number): void {
    const clamped = Number.isFinite(scale) ? (scale < 0 ? 0 : scale > 1 ? 1 : scale) : 1;
    const count = Math.round(DUST_INSTANCE_COUNT * clamped);
    this.mesh.count = count < 0 ? 0 : count > DUST_INSTANCE_COUNT ? DUST_INSTANCE_COUNT : count;
  }

  public getActiveInstanceCount(): number {
    return this.mesh.count;
  }

  //Actualiza parámetros del chorro radial PSI mutando uniforms in-place (0 bytes asignados)
  public update(
    dtSeconds: number,
    impingementRelX: number,
    impingementRelY: number,
    impingementRelZ: number,
    psiDustIntensity: number,
    psiRadialOutflowMs: number,
    psiStagPa: number,
    windX: number,
    windZ: number,
  ): void {
    //Saltación de regolito fino marciano (<100 um) a partir de ~20 m/s de flujo radial PSI
    const saltationDrive = Math.max(0, Math.min(1, (psiRadialOutflowMs - 20) / 45));
    const effectiveIntensity = Math.max(psiDustIntensity, saltationDrive);
    const visible = effectiveIntensity > 0.004 && this.mesh.count > 0;
    this.mesh.visible = visible;
    if (!visible) {
      return;
    }

    this.elapsed += dtSeconds;
    this.impingementUniform.set(impingementRelX, impingementRelY, impingementRelZ);
    this.windUniform.set(windX, windZ);

    const u = this.material.uniforms;
    u.uTime.value = this.elapsed;
    u.uPsiDustIntensity.value = effectiveIntensity;
    u.uPsiRadialOutflow.value = psiRadialOutflowMs;
    u.uPsiStagPa.value = psiStagPa;
  }

  public dispose(): void {
    this.mesh.geometry.dispose();
    this.material.dispose();
    this.mesh.dispose();
  }
}
