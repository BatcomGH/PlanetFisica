import * as THREE from "three";
import { JEZERO_LANDING_RADIUS, MARS_SCALE_HEIGHT } from "../physics/marsEnvironment";

//Posición real del Sol sobre Jezero el 18/02/2021 a las 15:55 LTST (Ls = 5.2°, elevación ~30.2° OSO)
export const MARS_SUN_DIRECTION = new THREE.Vector3(-0.855, 0.503, 0.127).normalize();
export const MARS_HORIZON_FOG_HEX = 0xc79e7a;
export const MARS_ATMO_TOP_RADIUS = JEZERO_LANDING_RADIUS + 115000;
const ORBITAL_HAZE_RADIUS = JEZERO_LANDING_RADIUS + 42000;

const SKY_VERTEX_SHADER = /*glsl*/ `
#include <common>
#include <logdepthbuf_pars_vertex>

varying vec3 vRayDir;

void main() {
  vRayDir = normalize(position);
  gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
  #include <logdepthbuf_vertex>
}
`;

//Ray-marching físico del cielo marciano y limbo atmosférico desde órbita (125 km) hasta el suelo (0 m)
const SKY_FRAGMENT_SHADER = /*glsl*/ `
#include <common>
#include <logdepthbuf_pars_fragment>

uniform vec3 uSunDir;
uniform vec3 uCamFromPlanet;
uniform float uPlanetRadius;
uniform float uAtmoRadius;
uniform float uScaleHeight;

varying vec3 vRayDir;

vec2 raySphereIntersect(vec3 ro, vec3 rd, float rad) {
  float b = dot(ro, rd);
  float c = dot(ro, ro) - rad * rad;
  float disc = b * b - c;
  if (disc < 0.0) {
    return vec2(1e12, -1e12);
  }
  float s = sqrt(disc);
  return vec2(-b - s, -b + s);
}

void main() {
  vec3 rd = normalize(vRayDir);
  vec3 ro = uCamFromPlanet;

  vec2 atmoHit = raySphereIntersect(ro, rd, uAtmoRadius);
  vec3 color = vec3(0.0);
  float opticalDepthCam = 0.0;

  vec2 planetHit = raySphereIntersect(ro, rd, uPlanetRadius - 1000.0);
  bool hitsPlanet = planetHit.x > 0.0 && planetHit.x < atmoHit.y;

  if (atmoHit.y > 0.0) {
    float tStart = max(0.0, atmoHit.x);
    float tEnd = hitsPlanet ? planetHit.x : atmoHit.y;
    float segLen = max(0.0, tEnd - tStart);

    if (segLen > 1.0) {
      const int STEPS = 10;
      float stepLen = segLen / float(STEPS);

      vec3 betaDust = vec3(5.6e-6, 3.1e-6, 1.85e-6);
      vec3 betaRayleigh = vec3(0.45e-6, 0.95e-6, 2.0e-6);
      vec3 betaExtinct = vec3(6.2e-6, 7.6e-6, 10.5e-6);

      float mu = dot(rd, uSunDir);
      float phaseRayleigh = 0.75 * (1.0 + mu * mu);
      float g = 0.68;
      float g2 = g * g;
      float phaseMie = 1.5 * ((1.0 - g2) / (2.0 + g2)) * (1.0 + mu * mu) / pow(max(0.001, 1.0 + g2 - 2.0 * g * mu), 1.5);

      vec3 totalScatter = vec3(0.0);

      for (int i = 0; i < STEPS; i++) {
        float t = tStart + (float(i) + 0.5) * stepLen;
        vec3 samplePos = ro + rd * t;
        float rSample = length(samplePos);
        float alt = max(0.0, rSample - uPlanetRadius);

        float density = exp(-alt / uScaleHeight);
        opticalDepthCam += density * stepLen;

        vec3 upNormal = samplePos / rSample;
        float sunZenithCos = dot(upNormal, uSunDir);
        float sunVis = smoothstep(-0.14, 0.12, sunZenithCos);

        if (sunVis > 0.001) {
          float airMass = 1.0 / max(0.08, sunZenithCos + 0.15);
          float opticalDepthSun = density * uScaleHeight * airMass;
          vec3 transmittance = exp(-betaExtinct * (opticalDepthCam + opticalDepthSun));
          vec3 localScatter = (betaDust * (0.45 + 0.55 * phaseMie) + betaRayleigh * phaseRayleigh * 0.55) * density;
          totalScatter += transmittance * localScatter * stepLen * sunVis;
        }
      }

      color = totalScatter * 14.5;
    }
  }

  //Disco solar marciano visible en el cielo y desde el espacio (ocultado por el planeta)
  if (!hitsPlanet) {
    float sunCos = max(dot(rd, uSunDir), 0.0);
    float sunDisc = smoothstep(0.99993, 0.999988, sunCos);
    float sunHalo = pow(sunCos, 180.0) * 0.55;
    vec3 sunExtinct = exp(-vec3(6.2e-6, 7.6e-6, 10.5e-6) * opticalDepthCam * 0.7);
    color += (vec3(9.0, 8.4, 7.6) * sunDisc + vec3(1.1, 0.98, 0.88) * sunHalo) * sunExtinct;
  }

  gl_FragColor = vec4(color, 1.0);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
  #include <logdepthbuf_fragment>
}
`;

//Velo atmosférico frontal sutil sobre el disco de Marte visto desde órbita (> 50 km)
const ORBITAL_HAZE_VERTEX = /*glsl*/ `
#include <common>
#include <logdepthbuf_pars_vertex>

varying vec3 vNormalWorld;
varying vec3 vViewDir;

void main() {
  vNormalWorld = normalize(position);
  vec4 worldPos = modelMatrix * vec4(position, 1.0);
  vViewDir = normalize(cameraPosition - worldPos.xyz);
  gl_Position = projectionMatrix * viewMatrix * worldPos;
  #include <logdepthbuf_vertex>
}
`;

const ORBITAL_HAZE_FRAGMENT = /*glsl*/ `
#include <common>
#include <logdepthbuf_pars_fragment>

uniform vec3 uSunDir;
uniform float uOpacity;

varying vec3 vNormalWorld;
varying vec3 vViewDir;

void main() {
  vec3 n = normalize(vNormalWorld);
  vec3 v = normalize(vViewDir);
  float ndotv = max(dot(n, v), 0.0);
  float limb = pow(1.0 - ndotv, 3.6);
  float dayMask = smoothstep(-0.15, 0.25, dot(n, uSunDir));
  vec3 hazeColor = mix(vec3(0.46, 0.27, 0.17), vec3(0.84, 0.56, 0.37), limb);
  vec3 col = hazeColor * (0.025 + 0.58 * limb) * dayMask * uOpacity;
  gl_FragColor = vec4(col, 1.0);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
  #include <logdepthbuf_fragment>
}
`;

export interface MarsSkyRig {
  readonly skyMesh: THREE.Mesh;
  readonly orbitalHazeMesh: THREE.Mesh;
  readonly camFromPlanetUniform: THREE.Vector3;
  readonly orbitalHazeOpacity: { value: number };
}

//Crea el cielo atmosférico con prueba de profundidad por hardware (sin sangrar sobre montañas ni nave)
export function createMarsAtmosphereRig(): MarsSkyRig {
  const camFromPlanetUniform = new THREE.Vector3(0, JEZERO_LANDING_RADIUS + 125000, 0);
  const orbitalHazeOpacity = { value: 1.0 };

  const skyGeo = new THREE.SphereGeometry(1.4e7, 48, 32);
  const skyMat = new THREE.ShaderMaterial({
    uniforms: {
      uSunDir: { value: MARS_SUN_DIRECTION.clone() },
      uCamFromPlanet: { value: camFromPlanetUniform },
      uPlanetRadius: { value: JEZERO_LANDING_RADIUS },
      uAtmoRadius: { value: MARS_ATMO_TOP_RADIUS },
      uScaleHeight: { value: MARS_SCALE_HEIGHT },
    },
    vertexShader: SKY_VERTEX_SHADER,
    fragmentShader: SKY_FRAGMENT_SHADER,
    side: THREE.BackSide,
    transparent: true,
    blending: THREE.AdditiveBlending,
    depthWrite: false,
    depthTest: true,
    fog: false,
  });

  const skyMesh = new THREE.Mesh(skyGeo, skyMat);
  skyMesh.name = "MarsAtmosphericSky";
  skyMesh.frustumCulled = false;
  skyMesh.matrixAutoUpdate = false;
  skyMesh.updateMatrix();

  const hazeGeo = new THREE.SphereGeometry(ORBITAL_HAZE_RADIUS, 96, 64);
  const hazeMat = new THREE.ShaderMaterial({
    uniforms: {
      uSunDir: { value: MARS_SUN_DIRECTION.clone() },
      uOpacity: orbitalHazeOpacity,
    },
    vertexShader: ORBITAL_HAZE_VERTEX,
    fragmentShader: ORBITAL_HAZE_FRAGMENT,
    side: THREE.FrontSide,
    transparent: true,
    blending: THREE.AdditiveBlending,
    depthWrite: false,
    depthTest: true,
    fog: false,
  });

  const orbitalHazeMesh = new THREE.Mesh(hazeGeo, hazeMat);
  orbitalHazeMesh.name = "MarsOrbitalHaze";
  orbitalHazeMesh.frustumCulled = false;
  orbitalHazeMesh.matrixAutoUpdate = false;
  orbitalHazeMesh.updateMatrix();

  return { skyMesh, orbitalHazeMesh, camFromPlanetUniform, orbitalHazeOpacity };
}

export function createSpaceStarfield(): { points: THREE.Points; material: THREE.PointsMaterial } {
  const starCount = 1800;
  const positions = new Float32Array(starCount * 3);
  const colors = new Float32Array(starCount * 3);

  let seed = 4109;
  const nextRand = (): number => {
    seed = (seed * 16807) % 2147483647;
    return (seed - 1) / 2147483646;
  };

  const radius = 1.6e7;
  for (let i = 0; i < starCount; i = (i + 1) | 0) {
    const u = nextRand() * 2 - 1;
    const phi = nextRand() * Math.PI * 2;
    const sinTheta = Math.sqrt(Math.max(0, 1 - u * u));
    positions[i * 3] = radius * sinTheta * Math.cos(phi);
    positions[i * 3 + 1] = radius * u;
    positions[i * 3 + 2] = radius * sinTheta * Math.sin(phi);

    const bright = 0.45 + Math.pow(nextRand(), 2.2) * 0.55;
    const tint = nextRand();
    colors[i * 3] = bright * (0.9 + tint * 0.1);
    colors[i * 3 + 1] = bright * (0.92 + tint * 0.06);
    colors[i * 3 + 2] = bright * (1.0 - tint * 0.12);
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geo.setAttribute("color", new THREE.BufferAttribute(colors, 3));

  const material = new THREE.PointsMaterial({
    size: 1.8,
    sizeAttenuation: false,
    vertexColors: true,
    transparent: true,
    opacity: 0.9,
    depthWrite: false,
    depthTest: true,
    fog: false,
  });

  const points = new THREE.Points(geo, material);
  points.frustumCulled = false;
  points.matrixAutoUpdate = false;
  points.updateMatrix();
  return { points, material };
}

//Hornea entorno IBL marciano impulsado únicamente por el Sol (cielo dispersado + rebote del regolito)
export function createMarsSolarEnvironment(renderer: THREE.WebGLRenderer): THREE.Texture {
  const pmrem = new THREE.PMREMGenerator(renderer);
  const envScene = new THREE.Scene();

  const domeGeo = new THREE.SphereGeometry(30, 32, 20);
  const domeMat = new THREE.ShaderMaterial({
    uniforms: {
      uSunDir: { value: MARS_SUN_DIRECTION.clone() },
    },
    vertexShader: /*glsl*/ `
      varying vec3 vDir;
      void main() {
        vDir = normalize(position);
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
      }
    `,
    fragmentShader: /*glsl*/ `
      uniform vec3 uSunDir;
      varying vec3 vDir;
      void main() {
        vec3 d = normalize(vDir);
        float up = max(d.y, 0.0);
        vec3 sky = mix(vec3(0.68, 0.39, 0.23), vec3(0.14, 0.07, 0.045), pow(up, 0.55));
        float sunCos = max(dot(d, uSunDir), 0.0);
        sky += vec3(1.1, 0.95, 0.82) * pow(sunCos, 16.0) * 0.6;
        sky += vec3(6.5, 6.0, 5.4) * smoothstep(0.996, 0.9995, sunCos);
        vec3 ground = vec3(0.28, 0.14, 0.08);
        vec3 col = mix(ground, sky, smoothstep(-0.12, 0.04, d.y));
        gl_FragColor = vec4(col, 1.0);
      }
    `,
    side: THREE.BackSide,
    depthWrite: false,
  });

  const envDome = new THREE.Mesh(domeGeo, domeMat);
  envScene.add(envDome);

  const renderTarget = pmrem.fromScene(envScene, 0.04);
  domeGeo.dispose();
  domeMat.dispose();
  pmrem.dispose();

  return renderTarget.texture;
}

export function createMarsSunLight(): THREE.DirectionalLight {
  //Única fuente directa de luz: el Sol marciano a las 15:55 LTST (elevación ~30.2° OSO)
  const sun = new THREE.DirectionalLight(0xfff1de, 3.8);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  sun.shadow.camera.left = -28;
  sun.shadow.camera.right = 28;
  sun.shadow.camera.top = 28;
  sun.shadow.camera.bottom = -28;
  sun.shadow.camera.near = 5;
  sun.shadow.camera.far = 260;
  sun.shadow.normalBias = 0.045;
  sun.shadow.bias = -0.0003;
  sun.shadow.radius = 1.6;
  sun.shadow.camera.updateProjectionMatrix();
  return sun;
}
