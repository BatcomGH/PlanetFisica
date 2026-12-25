import * as THREE from "three";

//Envolvente del bow shock e incandescencia PICA en coordenadas BODY (+X = nariz del escudo térmico)
const SHOCK_VERTEX_SHADER = /*glsl*/ `
#include <common>
#include <logdepthbuf_pars_vertex>

uniform float uShockStandoff;
uniform float uTime;

varying vec3 vLocalPos;
varying vec3 vNormalBody;
varying vec3 vNormalView;
varying vec3 vViewDir;
varying float vAxialFrac;

void main() {
  //Desplaza la proa según la distancia física de Billig (delta) manteniendo la estela trasera
  float axialT = clamp((position.x + 4.2) / 4.2, 0.0, 1.0);
  vAxialFrac = axialT;

  vec3 displaced = position;
  float standoffShift = clamp(uShockStandoff, 0.05, 0.95);
  displaced.x += standoffShift * (0.35 + 0.85 * axialT);
  float radialExpand = 1.0 + standoffShift * (0.22 + 0.14 * (1.0 - axialT));
  displaced.yz *= radialExpand;

  //Micro-oscilación de la capa de choque hipersónica
  float ripple = sin(position.x * 7.5 + uTime * 28.0 + atan(position.z, position.y) * 3.0) * 0.018;
  displaced += normal * ripple * (0.3 + 0.7 * (1.0 - axialT));

  vLocalPos = displaced;
  vNormalBody = normalize(normal);
  vNormalView = normalize(normalMatrix * normal);

  vec4 mvPos = modelViewMatrix * vec4(displaced, 1.0);
  vViewDir = normalize(-mvPos.xyz);
  gl_Position = projectionMatrix * mvPos;
  #include <logdepthbuf_vertex>
}
`;

const SHOCK_FRAGMENT_SHADER = /*glsl*/ `
#include <common>
#include <logdepthbuf_pars_fragment>

uniform float uTime;
uniform float uShockTempK;
uniform float uLog10Ne;
uniform float uStagFlux;
uniform vec3 uFlowDirBody;

varying vec3 vLocalPos;
varying vec3 vNormalBody;
varying vec3 vNormalView;
varying vec3 vViewDir;
varying float vAxialFrac;

float hash31(vec3 p) {
  p = fract(p * 0.1031);
  p += dot(p, p.yzx + 33.33);
  return fract((p.x + p.y) * p.z);
}

float noise3(vec3 p) {
  vec3 i = floor(p);
  vec3 f = fract(p);
  f = f * f * (3.0 - 2.0 * f);
  float n000 = hash31(i);
  float n100 = hash31(i + vec3(1.0, 0.0, 0.0));
  float n010 = hash31(i + vec3(0.0, 1.0, 0.0));
  float n110 = hash31(i + vec3(1.0, 1.0, 0.0));
  float n001 = hash31(i + vec3(0.0, 0.0, 1.0));
  float n101 = hash31(i + vec3(1.0, 0.0, 1.0));
  float n011 = hash31(i + vec3(0.0, 1.0, 1.0));
  float n111 = hash31(i + vec3(1.0, 1.0, 1.0));
  float nx00 = mix(n000, n100, f.x);
  float nx10 = mix(n010, n110, f.x);
  float nx01 = mix(n001, n101, f.x);
  float nx11 = mix(n011, n111, f.x);
  return mix(mix(nx00, nx10, f.y), mix(nx01, nx11, f.y), f.z);
}

void main() {
  //Intensidad normalizada a partir del flujo convectivo Sutton-Graves y temperatura post-choque
  float fluxDrive = smoothstep(8.0e3, 4.5e5, uStagFlux);
  float tempDrive = smoothstep(1400.0, 6200.0, uShockTempK);
  float ionization = smoothstep(12.0, 18.5, uLog10Ne);
  float intensity = max(fluxDrive, tempDrive * 0.85);
  if (intensity <= 0.002) {
    discard;
  }

  vec3 nBody = normalize(vNormalBody);
  vec3 flowDir = normalize(uFlowDirBody);
  float windward = max(0.0, dot(nBody, flowDir));
  float leesProfile = pow(windward, 1.25);

  //Turbulencia advectada hacia atrás (-X) simulando estela de plasma disociado
  vec3 sampleCoord = vLocalPos * vec3(1.1, 1.7, 1.7) + vec3(uTime * 16.0, 0.0, 0.0);
  float turb = noise3(sampleCoord) * 0.65 + noise3(sampleCoord * 2.3 + vec3(uTime * 22.0, 4.1, 1.9)) * 0.35;

  //Efecto volumétrico de borde suave: brillante en la proa y translúcido en la estela
  float ndv = abs(dot(normalize(vNormalView), normalize(vViewDir)));
  float fresnelRim = mix(0.38, 1.0, pow(1.0 - ndv, 1.15));
  float wakeFade = smoothstep(0.0, 0.28, vAxialFrac);

  //Espectro térmico: naranja ablativo -> oro-blanco -> emisión cian/violeta de CO2/CN ionizado
  vec3 warmOrange = vec3(1.45, 0.34, 0.05);
  vec3 whiteHot = vec3(1.95, 1.52, 0.98);
  vec3 co2IonCore = vec3(0.72, 0.55, 2.05);
  vec3 cyanShock = vec3(0.42, 0.95, 1.92);

  vec3 shockColor = mix(warmOrange, whiteHot, smoothstep(0.15, 0.72, leesProfile * tempDrive + 0.12));
  shockColor = mix(shockColor, mix(co2IonCore, cyanShock, leesProfile), ionization * 0.65);

  float noseGlow = leesProfile * (0.85 + 0.25 * turb);
  float wakeTrail = (1.0 - vAxialFrac) * smoothstep(0.0, 0.45, vAxialFrac) * (0.3 + 0.7 * turb) * 0.45;
  float alpha = clamp((noseGlow * 0.88 + wakeTrail) * fresnelRim * wakeFade * intensity, 0.0, 0.82);

  gl_FragColor = vec4(shockColor * (0.55 + 1.15 * intensity), alpha);
  #include <logdepthbuf_fragment>
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}
`;

const INCANDESCENCE_VERTEX_SHADER = /*glsl*/ `
#include <common>
#include <logdepthbuf_pars_vertex>

varying vec3 vNormalBody;
varying vec3 vLocalPos;

void main() {
  vNormalBody = normalize(normal);
  vLocalPos = position;
  gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
  #include <logdepthbuf_vertex>
}
`;

//Emisión de cuerpo negro sobre el escudo térmico PICA acoplada a Tw y distribución de Lees
const INCANDESCENCE_FRAGMENT_SHADER = /*glsl*/ `
#include <common>
#include <logdepthbuf_pars_fragment>

uniform float uMaxWallTempK;
uniform vec3 uFlowDirBody;

varying vec3 vNormalBody;
varying vec3 vLocalPos;

vec3 blackbodyPica(float tempK) {
  float t = clamp((tempK - 720.0) / 1550.0, 0.0, 1.0);
  vec3 dullRed = vec3(0.75, 0.06, 0.01);
  vec3 brightOrange = vec3(1.6, 0.52, 0.08);
  vec3 incandWhite = vec3(2.2, 1.85, 1.25);
  vec3 mid = mix(dullRed, brightOrange, smoothstep(0.0, 0.55, t));
  return mix(mid, incandWhite, smoothstep(0.5, 1.0, t));
}

void main() {
  if (uMaxWallTempK < 720.0) {
    discard;
  }

  vec3 nBody = normalize(vNormalBody);
  float cosTheta = max(0.0, dot(nBody, normalize(uFlowDirBody)));
  float lees = pow(cosTheta, 1.5);
  float localTemp = mix(420.0, uMaxWallTempK, 0.25 + 0.75 * lees);

  float glowFactor = smoothstep(720.0, 1550.0, localTemp);
  if (glowFactor <= 0.002) {
    discard;
  }

  //Sutil patrón geométrico de juntas entre losetas PICA
  float radial = length(vLocalPos.yz);
  float angle = atan(vLocalPos.z, vLocalPos.y);
  float seam = smoothstep(0.94, 1.0, abs(sin(radial * 10.0))) + smoothstep(0.96, 1.0, abs(sin(angle * 12.0)));
  float tileMod = 1.0 - 0.14 * clamp(seam, 0.0, 1.0);

  vec3 rgb = blackbodyPica(localTemp) * glowFactor * tileMod;
  gl_FragColor = vec4(rgb, clamp(glowFactor * 0.88, 0.0, 0.92));
  #include <logdepthbuf_fragment>
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}
`;

//Construye la superficie de revolución del bow shock orientada a lo largo de +X_body (normales exteriores)
function createBowShockGeometry(): THREE.BufferGeometry {
  const pts: THREE.Vector2[] = [];
  //LatheGeometry requiere orden ascendente en Y para generar normales hacia afuera
  const profile: ReadonlyArray<readonly [number, number]> = [
    [1.15, -4.1],
    [1.95, -3.2],
    [2.48, -2.2],
    [2.58, -1.35],
    [2.34, -0.82],
    [1.76, -0.44],
    [1.12, -0.15],
    [0.52, 0.04],
    [0.01, 0.11],
  ];
  for (let i = 0; i < profile.length; i = (i + 1) | 0) {
    const p = profile[i];
    if (p !== undefined) {
      pts.push(new THREE.Vector2(p[0], p[1]));
    }
  }
  const geom = new THREE.LatheGeometry(pts, 48);
  //LatheGeometry gira sobre +Y; rotar -90° sobre Z mapea +Y -> +X_body (proa)
  geom.rotateZ(-Math.PI * 0.5);
  geom.computeVertexNormals();
  return geom;
}

//Construye la capa fina de incandescencia ajustada a la esfera-cono PICA de 70° (+X_body = ápice, normales exteriores)
function createPicaIncandescenceGeometry(): THREE.BufferGeometry {
  const noseR = 1.125;
  const maxCap = (20 * Math.PI) / 180;
  const coneSlope = Math.tan(maxCap);
  const pts: THREE.Vector2[] = [];

  const rTan = noseR * Math.sin(maxCap);
  const xTan = -noseR * (1 - Math.cos(maxCap)) + 0.025;
  //Orden ascendente desde el hombro (-X) hasta el ápice (+X) para normales hacia afuera
  pts.push(new THREE.Vector2(2.26, xTan - (2.25 - rTan) * coneSlope - 0.05));
  pts.push(new THREE.Vector2(2.2, xTan - (2.2 - rTan) * coneSlope));
  pts.push(new THREE.Vector2(1.4, xTan - (1.4 - rTan) * coneSlope));

  for (let i = 8; i >= 0; i = (i - 1) | 0) {
    const a = (i / 8) * maxCap;
    const r = Math.max(0.004, noseR * Math.sin(a));
    const xBack = -noseR * (1 - Math.cos(a)) + 0.025;
    pts.push(new THREE.Vector2(r, xBack));
  }

  const geom = new THREE.LatheGeometry(pts, 48);
  geom.rotateZ(-Math.PI * 0.5);
  geom.computeVertexNormals();
  return geom;
}

export class PlasmaEffectsRig {
  public readonly root: THREE.Group;
  private readonly bowShockMesh: THREE.Mesh;
  private readonly incandescenceMesh: THREE.Mesh;
  private readonly shockMaterial: THREE.ShaderMaterial;
  private readonly incandescenceMaterial: THREE.ShaderMaterial;
  private readonly flowDirUniform = new THREE.Vector3(1, 0, 0);
  private elapsed = 0;

  constructor() {
    this.root = new THREE.Group();
    this.root.name = "PlasmaEffectsRig";
    this.root.matrixAutoUpdate = false;
    this.root.visible = false;

    this.shockMaterial = new THREE.ShaderMaterial({
      uniforms: {
        uTime: { value: 0 },
        uShockStandoff: { value: 0.16 },
        uShockTempK: { value: 200 },
        uLog10Ne: { value: 0 },
        uStagFlux: { value: 0 },
        uFlowDirBody: { value: this.flowDirUniform },
      },
      vertexShader: SHOCK_VERTEX_SHADER,
      fragmentShader: SHOCK_FRAGMENT_SHADER,
      transparent: true,
      depthWrite: false,
      blending: THREE.AdditiveBlending,
      side: THREE.DoubleSide,
      forceSinglePass: true,
    });

    this.incandescenceMaterial = new THREE.ShaderMaterial({
      uniforms: {
        uMaxWallTempK: { value: 200 },
        uFlowDirBody: { value: this.flowDirUniform },
      },
      vertexShader: INCANDESCENCE_VERTEX_SHADER,
      fragmentShader: INCANDESCENCE_FRAGMENT_SHADER,
      transparent: true,
      depthWrite: false,
      blending: THREE.AdditiveBlending,
      side: THREE.FrontSide,
    });

    this.bowShockMesh = new THREE.Mesh(createBowShockGeometry(), this.shockMaterial);
    this.bowShockMesh.matrixAutoUpdate = false;
    this.bowShockMesh.renderOrder = 12;

    this.incandescenceMesh = new THREE.Mesh(
      createPicaIncandescenceGeometry(),
      this.incandescenceMaterial,
    );
    this.incandescenceMesh.matrixAutoUpdate = false;
    this.incandescenceMesh.renderOrder = 11;

    this.root.add(this.incandescenceMesh, this.bowShockMesh);
    this.root.updateMatrix();
  }

  //Actualiza uniforms del plasma e incandescencia sin asignaciones en heap
  public update(
    dtSeconds: number,
    maxWallTempK: number,
    shockStandoffM: number,
    shockTempK: number,
    log10Ne: number,
    stagFluxWM2: number,
    flowDirBodyX: number,
    flowDirBodyY: number,
    flowDirBodyZ: number,
    heatshieldAttached: boolean,
  ): void {
    const active = heatshieldAttached && (stagFluxWM2 > 6000 || maxWallTempK > 720 || shockTempK > 1400);
    this.root.visible = active;
    if (!active) {
      return;
    }

    this.elapsed += dtSeconds;
    this.flowDirUniform.set(flowDirBodyX, flowDirBodyY, flowDirBodyZ);
    if (this.flowDirUniform.lengthSq() < 1e-6) {
      this.flowDirUniform.set(1, 0, 0);
    } else {
      this.flowDirUniform.normalize();
    }

    const su = this.shockMaterial.uniforms;
    su.uTime.value = this.elapsed;
    su.uShockStandoff.value = shockStandoffM;
    su.uShockTempK.value = shockTempK;
    su.uLog10Ne.value = log10Ne;
    su.uStagFlux.value = stagFluxWM2;

    this.incandescenceMaterial.uniforms.uMaxWallTempK.value = maxWallTempK;
  }

  public dispose(): void {
    this.bowShockMesh.geometry.dispose();
    this.incandescenceMesh.geometry.dispose();
    this.shockMaterial.dispose();
    this.incandescenceMaterial.dispose();
  }
}
