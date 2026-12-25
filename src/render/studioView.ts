import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { PERSEVERANCE_STUDIO_SPECS } from "../data/vehicles";
import { createBackshell } from "../models/perseverance/backshell";
import { createCruiseStage } from "../models/perseverance/cruiseStage";
import { createHeatShield } from "../models/perseverance/heatShield";
import { createPerseveranceRover } from "../models/perseverance/rover";
import { createSkyCrane, createSkyCranePlumes } from "../models/perseverance/skyCrane";
import {
  ensureRapierInit,
  PHASE_DROPPED,
  PHASE_LOWERING,
  StudioPhysicsSimulation,
  type StudioStageBundle,
} from "../physics/studioPhysics";

const BG_HEX = 0x121214;
const FOG_DENSITY = 0.0155;
const CLICK_DRAG_THRESHOLD_SQ = 36;
const CABLE_COUNT = 4;
const MAX_SPEC_ROWS = 8;

const UP_AXIS = new THREE.Vector3(0, 1, 0);
const SCRATCH_SKY = new THREE.Vector3();
const SCRATCH_ROVER = new THREE.Vector3();
const SCRATCH_DIR = new THREE.Vector3();
const SCRATCH_MID = new THREE.Vector3();
const SCRATCH_SCALE = new THREE.Vector3();
const SCRATCH_QUAT = new THREE.Quaternion();

const floorRevealUniform = { value: 0.0 };

let containerEl: HTMLElement | null = null;
let renderer: THREE.WebGLRenderer | null = null;
let scene: THREE.Scene | null = null;
let camera: THREE.PerspectiveCamera | null = null;
let controls: OrbitControls | null = null;
let timer: THREE.Timer | null = null;
let keyLight: THREE.DirectionalLight | null = null;
let studioSpotLight: THREE.SpotLight | null = null;

let floorMesh: THREE.Mesh | null = null;
let stageBundle: StudioStageBundle | null = null;
let skyCranePlumes: THREE.Mesh | null = null;
const cableMeshes: THREE.Mesh[] = [];

let specTitleEl: HTMLSpanElement | null = null;
const specLabelEls: HTMLSpanElement[] = [];
const specValueEls: HTMLSpanElement[] = [];
let lastSpecPhase = -1;

let simulation: StudioPhysicsSimulation | null = null;
let isInitialized = false;
let isInitializing = false;
let isActive = false;

let pointerDownId = -1;
let pointerDownX = 0;
let pointerDownY = 0;

function createStudioEnvironment(targetRenderer: THREE.WebGLRenderer): THREE.Texture {
  const pmrem = new THREE.PMREMGenerator(targetRenderer);
  const envScene = new THREE.Scene();
  envScene.background = new THREE.Color(0x0c0d10);

  const overheadGeo = new THREE.PlaneGeometry(18, 14);
  const overheadMat = new THREE.MeshBasicMaterial({ color: 0xffffff, side: THREE.DoubleSide });
  const overhead = new THREE.Mesh(overheadGeo, overheadMat);
  overhead.position.set(0, 8, 0);
  overhead.rotation.x = Math.PI * 0.5;
  envScene.add(overhead);

  const keyGeo = new THREE.PlaneGeometry(8, 6);
  const keyMat = new THREE.MeshBasicMaterial({ color: 0xfff5e8, side: THREE.DoubleSide });
  const keyPanel = new THREE.Mesh(keyGeo, keyMat);
  keyPanel.position.set(7, 4, 6);
  keyPanel.lookAt(0, 0, 0);
  envScene.add(keyPanel);

  const rimGeo = new THREE.PlaneGeometry(12, 4);
  const rimMat = new THREE.MeshBasicMaterial({ color: 0xc8dcff, side: THREE.DoubleSide });
  const rimPanel = new THREE.Mesh(rimGeo, rimMat);
  rimPanel.position.set(-6, 3, -7);
  rimPanel.lookAt(0, 0, 0);
  envScene.add(rimPanel);

  const bounceGeo = new THREE.PlaneGeometry(20, 14);
  const bounceMat = new THREE.MeshBasicMaterial({ color: 0x70747d, side: THREE.DoubleSide });
  const bounceFloor = new THREE.Mesh(bounceGeo, bounceMat);
  bounceFloor.position.set(0, -5, 0);
  bounceFloor.rotation.x = -Math.PI * 0.5;
  envScene.add(bounceFloor);

  const renderTarget = pmrem.fromScene(envScene, 0.04);

  overheadGeo.dispose();
  overheadMat.dispose();
  keyGeo.dispose();
  keyMat.dispose();
  rimGeo.dispose();
  rimMat.dispose();
  bounceGeo.dispose();
  bounceMat.dispose();
  pmrem.dispose();

  return renderTarget.texture;
}

//Genera el suelo PBR metálico mate que emerge gradualmente desde la profundidad #121214
function createMatteMetalFloorMaterial(): THREE.MeshStandardMaterial {
  const size = 512;
  const colorCanvas = document.createElement("canvas");
  colorCanvas.width = size;
  colorCanvas.height = size;
  const cCtx = colorCanvas.getContext("2d");

  const roughCanvas = document.createElement("canvas");
  roughCanvas.width = size;
  roughCanvas.height = size;
  const rCtx = roughCanvas.getContext("2d");

  const bumpCanvas = document.createElement("canvas");
  bumpCanvas.width = size;
  bumpCanvas.height = size;
  const bCtx = bumpCanvas.getContext("2d");

  if (cCtx !== null && rCtx !== null && bCtx !== null) {
    cCtx.fillStyle = "#c8ccd2";
    cCtx.fillRect(0, 0, size, size);
    rCtx.fillStyle = "#989898";
    rCtx.fillRect(0, 0, size, size);
    bCtx.fillStyle = "#808080";
    bCtx.fillRect(0, 0, size, size);

    let seed = 9187;
    const nextRand = (): number => {
      seed = (seed * 16807) % 2147483647;
      return (seed - 1) / 2147483646;
    };

    for (let i = 0; i < 1600; i = (i + 1) | 0) {
      const x = nextRand() * size;
      const y = nextRand() * size;
      const len = 18 + nextRand() * 95;
      const v = (182 + nextRand() * 38) | 0;
      cCtx.fillStyle = `rgba(${v},${v + 2},${v + 5},0.18)`;
      cCtx.fillRect(x, y, len, 1.5);

      const rv = (128 + nextRand() * 68) | 0;
      rCtx.fillStyle = `rgba(${rv},${rv},${rv},0.25)`;
      rCtx.fillRect(x, y, len, 2);

      const bv = (108 + nextRand() * 44) | 0;
      bCtx.fillStyle = `rgba(${bv},${bv},${bv},0.3)`;
      bCtx.fillRect(x, y, len, 1.5);
    }

    for (let i = 0; i < 2400; i = (i + 1) | 0) {
      const x = nextRand() * size;
      const y = nextRand() * size;
      const s = 1 + nextRand() * 2.5;
      const bv = (96 + nextRand() * 64) | 0;
      bCtx.fillStyle = `rgba(${bv},${bv},${bv},0.22)`;
      bCtx.fillRect(x, y, s, s);
    }

    const panels = 2;
    const step = size / panels;
    cCtx.strokeStyle = "rgba(85,90,98,0.45)";
    cCtx.lineWidth = 2;
    rCtx.strokeStyle = "rgba(215,215,215,0.6)";
    rCtx.lineWidth = 2;
    bCtx.strokeStyle = "rgba(45,45,45,0.8)";
    bCtx.lineWidth = 2;
    for (let p = 0; p < panels; p = (p + 1) | 0) {
      const pos = p * step;
      cCtx.beginPath();
      cCtx.moveTo(pos, 0);
      cCtx.lineTo(pos, size);
      cCtx.moveTo(0, pos);
      cCtx.lineTo(size, pos);
      cCtx.stroke();

      rCtx.beginPath();
      rCtx.moveTo(pos, 0);
      rCtx.lineTo(pos, size);
      rCtx.moveTo(0, pos);
      rCtx.lineTo(size, pos);
      rCtx.stroke();

      bCtx.beginPath();
      bCtx.moveTo(pos, 0);
      bCtx.lineTo(pos, size);
      bCtx.moveTo(0, pos);
      bCtx.lineTo(size, pos);
      bCtx.stroke();
    }
  }

  const repeat = 36;
  const map = new THREE.CanvasTexture(colorCanvas);
  map.colorSpace = THREE.SRGBColorSpace;
  map.wrapS = THREE.RepeatWrapping;
  map.wrapT = THREE.RepeatWrapping;
  map.repeat.set(repeat, repeat);
  map.anisotropy = 8;

  const roughnessMap = new THREE.CanvasTexture(roughCanvas);
  roughnessMap.wrapS = THREE.RepeatWrapping;
  roughnessMap.wrapT = THREE.RepeatWrapping;
  roughnessMap.repeat.set(repeat, repeat);
  roughnessMap.anisotropy = 8;

  const bumpMap = new THREE.CanvasTexture(bumpCanvas);
  bumpMap.wrapS = THREE.RepeatWrapping;
  bumpMap.wrapT = THREE.RepeatWrapping;
  bumpMap.repeat.set(repeat, repeat);
  bumpMap.anisotropy = 8;

  const mat = new THREE.MeshStandardMaterial({
    map,
    roughnessMap,
    bumpMap,
    bumpScale: 0.008,
    metalness: 0.68,
    roughness: 0.62,
  });

  mat.onBeforeCompile = (shader) => {
    shader.uniforms.uFloorReveal = floorRevealUniform;
    shader.vertexShader = shader.vertexShader
      .replace(
        "#include <common>",
        `#include <common>
varying vec2 vFloorXZ;`,
      )
      .replace(
        "#include <project_vertex>",
        `#include <project_vertex>
vec4 floorWorld = modelMatrix * vec4(transformed, 1.0);
vFloorXZ = floorWorld.xz;`,
      );

    shader.fragmentShader = shader.fragmentShader
      .replace(
        "#include <common>",
        `#include <common>
uniform float uFloorReveal;
varying vec2 vFloorXZ;`,
      )
      .replace(
        "#include <color_fragment>",
        `#include <color_fragment>
float flDist2 = dot(vFloorXZ, vFloorXZ) * 0.22;
float flDist = sqrt(flDist2);
float flPool = clamp(exp(-flDist2 * 0.11) * 0.65 + exp(-flDist * 0.25) * 0.35, 0.0, 1.0);
diffuseColor.rgb *= mix(0.28, 1.45, flPool);`,
      )
      .replace(
        "#include <dithering_fragment>",
        `#include <dithering_fragment>
float edgeDist = length(vFloorXZ);
float edgeFade = smoothstep(8.5, 25.0, edgeDist);
float depthFade = 1.0 - clamp(uFloorReveal, 0.0, 1.0);
float totalBgMix = clamp(max(edgeFade, depthFade), 0.0, 1.0);
vec3 studioBg = vec3(0.0706, 0.0706, 0.0784);
float ditherNoise = (fract(sin(dot(gl_FragCoord.xy, vec2(12.9898, 78.233))) * 43758.5453) - 0.5) * 0.004;
gl_FragColor.rgb = clamp(mix(gl_FragColor.rgb, studioBg, totalBgMix) + ditherNoise, 0.0, 1.0);`,
      );
  };

  return mat;
}

//Preasigna la ficha técnica reutilizando el estilo de cristal de la telemetría
function buildStudioSpecHud(parent: HTMLElement): void {
  const aside = document.createElement("aside");
  aside.className = "mars-hud studio-spec-hud";
  aside.setAttribute("aria-label", "Ficha técnica del módulo");

  const title = document.createElement("span");
  title.className = "studio-spec-title";
  specTitleEl = title;

  const fragment = document.createDocumentFragment();
  fragment.append(title);

  specLabelEls.length = 0;
  specValueEls.length = 0;
  for (let i = 0; i < MAX_SPEC_ROWS; i = (i + 1) | 0) {
    const label = document.createElement("span");
    label.className = "mars-hud-label";
    label.hidden = true;

    const value = document.createElement("span");
    value.className = "mars-hud-value";
    value.hidden = true;

    specLabelEls.push(label);
    specValueEls.push(value);
    fragment.append(label, value);
  }

  aside.append(fragment);
  parent.append(aside);
}

function updateStudioSpecHud(phase: number): void {
  if (phase === lastSpecPhase || specTitleEl === null) {
    return;
  }
  const specIndex = phase >= PHASE_DROPPED ? 4 : phase === PHASE_LOWERING ? 3 : phase;
  const sheet = PERSEVERANCE_STUDIO_SPECS[specIndex];
  if (sheet === undefined) {
    return;
  }
  lastSpecPhase = phase;
  specTitleEl.textContent = sheet.title;

  const rowCount = sheet.rows.length;
  for (let i = 0; i < MAX_SPEC_ROWS; i = (i + 1) | 0) {
    const labelEl = specLabelEls[i];
    const valueEl = specValueEls[i];
    if (labelEl === undefined || valueEl === undefined) {
      continue;
    }
    if (i < rowCount) {
      const row = sheet.rows[i];
      labelEl.textContent = row?.[0] ?? "";
      valueEl.textContent = row?.[1] ?? "";
      labelEl.hidden = false;
      valueEl.hidden = false;
    } else {
      labelEl.hidden = true;
      valueEl.hidden = true;
    }
  }
}

function createCableVisuals(targetScene: THREE.Scene): void {
  const unitCyl = new THREE.CylinderGeometry(1, 1, 1, 8, 1);
  const bridleMat = new THREE.MeshStandardMaterial({
    color: 0xd0c8b8,
    roughness: 0.72,
    metalness: 0.08,
  });
  const umbilicalMat = new THREE.MeshStandardMaterial({
    color: 0x262a31,
    roughness: 0.65,
    metalness: 0.15,
  });

  cableMeshes.length = 0;
  for (let i = 0; i < CABLE_COUNT; i = (i + 1) | 0) {
    const mesh = new THREE.Mesh(unitCyl, i < 3 ? bridleMat : umbilicalMat);
    mesh.visible = false;
    mesh.castShadow = true;
    mesh.matrixAutoUpdate = false;
    mesh.updateMatrix();
    targetScene.add(mesh);
    cableMeshes.push(mesh);
  }
}

function updateCableVisuals(): void {
  if (simulation === null) {
    return;
  }
  const show = simulation.areCablesVisible();
  for (let i = 0; i < CABLE_COUNT; i = (i + 1) | 0) {
    const mesh = cableMeshes[i];
    if (mesh === undefined) {
      continue;
    }
    mesh.visible = show;
    if (!show) {
      continue;
    }
    simulation.getCableEndpoints(i, SCRATCH_SKY, SCRATCH_ROVER);
    SCRATCH_DIR.subVectors(SCRATCH_ROVER, SCRATCH_SKY);
    const length = SCRATCH_DIR.length();
    if (length < 1e-4) {
      mesh.visible = false;
      continue;
    }
    SCRATCH_DIR.multiplyScalar(1 / length);
    SCRATCH_MID.addVectors(SCRATCH_SKY, SCRATCH_ROVER).multiplyScalar(0.5);

    if (SCRATCH_DIR.y < -0.9999) {
      SCRATCH_QUAT.set(1, 0, 0, 0);
    } else {
      SCRATCH_QUAT.setFromUnitVectors(UP_AXIS, SCRATCH_DIR);
    }

    const radius = i < 3 ? 0.011 : 0.015;
    SCRATCH_SCALE.set(radius, length, radius);
    mesh.matrix.compose(SCRATCH_MID, SCRATCH_QUAT, SCRATCH_SCALE);
    mesh.matrixWorldNeedsUpdate = true;
  }
}

function resetSimulation(): void {
  if (simulation !== null) {
    simulation.dispose();
    simulation = null;
  }
  if (stageBundle === null) {
    return;
  }

  stageBundle.cruise.root.visible = true;
  stageBundle.heatShield.root.visible = true;
  stageBundle.backshell.root.visible = true;
  stageBundle.skyCrane.root.visible = true;
  stageBundle.rover.root.visible = true;

  if (skyCranePlumes !== null) {
    skyCranePlumes.visible = false;
  }
  if (floorMesh !== null) {
    floorMesh.visible = false;
    floorMesh.position.y = -165;
    floorMesh.updateMatrix();
  }
  floorRevealUniform.value = 0;
  if (studioSpotLight !== null) {
    studioSpotLight.intensity = 0;
  }
  for (let i = 0; i < cableMeshes.length; i = (i + 1) | 0) {
    const mesh = cableMeshes[i];
    if (mesh !== undefined) {
      mesh.visible = false;
    }
  }

  simulation = new StudioPhysicsSimulation(stageBundle);
  lastSpecPhase = -1;
  updateStudioSpecHud(simulation.getPhase());

  if (camera !== null && controls !== null) {
    const focusY = simulation.getHoverTargetY() - 0.1;
    camera.position.set(5.4, focusY + 1.8, 7.6);
    controls.target.set(0, focusY, 0);
    controls.maxPolarAngle = Math.PI;
    controls.update();
  }
}

function handlePointerDown(event: PointerEvent): void {
  if (event.button !== 0) {
    return;
  }
  pointerDownId = event.pointerId;
  pointerDownX = event.clientX;
  pointerDownY = event.clientY;
}

function handlePointerUp(event: PointerEvent): void {
  if (event.pointerId !== pointerDownId || simulation === null) {
    return;
  }
  pointerDownId = -1;
  const dx = event.clientX - pointerDownX;
  const dy = event.clientY - pointerDownY;
  if (dx * dx + dy * dy <= CLICK_DRAG_THRESHOLD_SQ) {
    simulation.triggerNextStage();
  }
}

function handlePointerCancel(): void {
  pointerDownId = -1;
}

function updateCameraAndEnvironment(deltaSeconds: number): void {
  if (simulation === null || camera === null || controls === null) {
    return;
  }

  const floorActive = simulation.isFloorActive();
  if (floorMesh !== null) {
    floorMesh.visible = floorActive;
    if (floorActive) {
      const floorY = simulation.getFloorWorldY();
      floorMesh.position.y = floorY;
      floorMesh.updateMatrix();

      //Revela gradualmente el suelo metálico mate conforme asciende desde y = -120 m hasta y = 0 m
      const reveal = Math.max(0, Math.min(1, 1 + floorY / 110));
      const smoothReveal = reveal * reveal * (3 - 2 * reveal);
      floorRevealUniform.value = smoothReveal;
      if (studioSpotLight !== null) {
        studioSpotLight.intensity = 420 * smoothReveal;
        studioSpotLight.target.position.set(0, floorY, 0);
        studioSpotLight.target.updateMatrixWorld();
      }
    }
  }

  if (skyCranePlumes !== null) {
    skyCranePlumes.visible = simulation.areEnginesFiring();
  }

  //Impide atravesar el suelo únicamente cuando ya emergió cerca de y = 0
  const floorSettled = floorActive && simulation.getFloorWorldY() > -2.5;
  controls.maxPolarAngle = floorSettled ? Math.PI * 0.485 : Math.PI;

  const phase = simulation.getPhase();
  let desiredTargetY = simulation.getHoverTargetY() - 0.1;
  if (phase === PHASE_LOWERING) {
    desiredTargetY = Math.max(1.1, simulation.getRoverWorldY() * 0.65 + 0.55);
  } else if (phase === PHASE_DROPPED) {
    desiredTargetY = Math.max(0.95, simulation.getRoverWorldY());
  }

  const followAlpha = 1 - Math.exp(-5.2 * deltaSeconds);
  const deltaY = (desiredTargetY - controls.target.y) * followAlpha;
  controls.target.y += deltaY;
  camera.position.y += deltaY;
  if (floorSettled && camera.position.y < 0.35) {
    camera.position.y = 0.35;
  }

  if (keyLight !== null) {
    keyLight.position.y = controls.target.y + 9.5;
    keyLight.target.position.set(0, controls.target.y - 0.5, 0);
    keyLight.target.updateMatrixWorld();
  }
}

function animate(): void {
  if (renderer === null || scene === null || camera === null || timer === null) {
    return;
  }
  timer.update();
  const dt = timer.getDelta();

  if (simulation !== null) {
    simulation.update(dt);
    updateStudioSpecHud(simulation.getPhase());
    updateCableVisuals();
    updateCameraAndEnvironment(dt);
  }
  if (controls !== null) {
    controls.update(dt);
  }
  renderer.render(scene, camera);
}

function handleResize(): void {
  if (!isActive || containerEl === null || renderer === null || camera === null) {
    return;
  }
  const width = containerEl.clientWidth | 0;
  const height = containerEl.clientHeight | 0;
  if (width <= 0 || height <= 0) {
    return;
  }
  camera.aspect = width / height;
  camera.updateProjectionMatrix();
  renderer.setSize(width, height, false);
}

function startActiveLoop(): void {
  if (!isInitialized || !isActive) {
    return;
  }
  resetSimulation();
  window.addEventListener("resize", handleResize);
  handleResize();
  if (controls !== null) {
    controls.enabled = true;
  }
  if (timer !== null) {
    //Evita que el tiempo de compilación salte el primer tramo de aproximación desde el vacío
    timer.reset();
  }
  if (renderer !== null) {
    renderer.setAnimationLoop(animate);
  }
}

export function initStudio(container: HTMLElement): void {
  if (isInitialized || isInitializing) {
    return;
  }
  isInitializing = true;
  containerEl = container;

  void ensureRapierInit().then(() => {
    if (containerEl === null) {
      isInitializing = false;
      return;
    }
    const width = Math.max(containerEl.clientWidth | 0, 1);
    const height = Math.max(containerEl.clientHeight | 0, 1);

    renderer = new THREE.WebGLRenderer({
      antialias: true,
      powerPreference: "high-performance",
    });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.setSize(width, height, false);
    renderer.setClearColor(BG_HEX, 1);
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.05;
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFShadowMap;

    scene = new THREE.Scene();
    scene.fog = new THREE.FogExp2(BG_HEX, FOG_DENSITY);
    scene.environment = createStudioEnvironment(renderer);
    scene.environmentIntensity = 0.88;

    camera = new THREE.PerspectiveCamera(40, width / height, 0.1, 520);

    keyLight = new THREE.DirectionalLight(0xfffdf8, 2.5);
    keyLight.position.set(4.5, 16, 6.5);
    keyLight.castShadow = true;
    keyLight.shadow.mapSize.set(2048, 2048);
    keyLight.shadow.camera.left = -7.5;
    keyLight.shadow.camera.right = 7.5;
    keyLight.shadow.camera.top = 7.5;
    keyLight.shadow.camera.bottom = -7.5;
    keyLight.shadow.camera.near = 1;
    keyLight.shadow.camera.far = 32;
    keyLight.shadow.normalBias = 0.025;
    keyLight.shadow.bias = -0.0002;
    keyLight.shadow.radius = 2.5;
    keyLight.shadow.camera.updateProjectionMatrix();
    scene.add(keyLight);
    scene.add(keyLight.target);

    studioSpotLight = new THREE.SpotLight(0xffffff, 0, 32, Math.PI * 0.34, 0.82, 2);
    studioSpotLight.position.set(0, 11, 0);
    studioSpotLight.target.position.set(0, 0, 0);
    scene.add(studioSpotLight);
    scene.add(studioSpotLight.target);

    const rimLight = new THREE.DirectionalLight(0xdbe7ff, 0.9);
    rimLight.position.set(-7.5, 10, -8.5);
    scene.add(rimLight);

    scene.add(new THREE.HemisphereLight(0xffffff, 0xb8bcc4, 0.45));

    const floorGeometry = new THREE.PlaneGeometry(140, 140);
    floorGeometry.rotateX(-Math.PI * 0.5);
    floorMesh = new THREE.Mesh(floorGeometry, createMatteMetalFloorMaterial());
    floorMesh.receiveShadow = true;
    floorMesh.visible = false;
    floorMesh.matrixAutoUpdate = false;
    floorMesh.updateMatrix();
    scene.add(floorMesh);

    const cruise = createCruiseStage();
    const heatShield = createHeatShield();
    const backshell = createBackshell();
    const skyCrane = createSkyCrane();
    const rover = createPerseveranceRover(true);

    skyCranePlumes = createSkyCranePlumes(skyCrane.centerOffset);
    skyCrane.root.add(skyCranePlumes);

    stageBundle = { cruise, heatShield, backshell, skyCrane, rover };

    const allRoots = [cruise.root, heatShield.root, backshell.root, skyCrane.root, rover.root];
    for (let i = 0; i < allRoots.length; i = (i + 1) | 0) {
      const root = allRoots[i];
      if (root !== undefined) {
        root.matrixAutoUpdate = false;
        scene.add(root);
      }
    }

    createCableVisuals(scene);

    controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    controls.minDistance = 2.4;
    controls.maxDistance = 30;

    renderer.domElement.addEventListener("pointerdown", handlePointerDown);
    renderer.domElement.addEventListener("pointerup", handlePointerUp);
    renderer.domElement.addEventListener("pointercancel", handlePointerCancel);

    timer = new THREE.Timer();
    timer.connect(document);

    containerEl.append(renderer.domElement);
    buildStudioSpecHud(containerEl);
    isInitialized = true;
    isInitializing = false;

    void renderer.compileAsync(scene, camera).then(() => {
      if (isActive) {
        startActiveLoop();
      }
    });
  });
}

export function setStudioActive(active: boolean): void {
  if (isActive === active) {
    return;
  }
  isActive = active;
  if (active) {
    if (isInitialized) {
      startActiveLoop();
    }
  } else {
    window.removeEventListener("resize", handleResize);
    pointerDownId = -1;
    if (controls !== null) {
      controls.enabled = false;
    }
    if (renderer !== null) {
      renderer.setAnimationLoop(null);
    }
    if (simulation !== null) {
      simulation.dispose();
      simulation = null;
    }
  }
}
