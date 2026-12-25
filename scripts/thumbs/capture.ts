import * as THREE from "three";
import { createPerseveranceRover } from "../../src/models/perseverance/rover";

const THUMB_WIDTH = 640;
const THUMB_HEIGHT = 360;
const BG_HEX = 0x121214;

interface ThumbJob {
  readonly file: string;
  readonly azimuthDeg: number;
  readonly elevationDeg: number;
  readonly buildModel: () => THREE.Object3D;
}

const THUMB_JOBS: readonly ThumbJob[] = [
  {
    file: "perseverance.webp",
    //Ángulo 3/4 frontal-derecho que destaca mástil SuperCam, brazo robótico y ruedas
    azimuthDeg: -38,
    elevationDeg: 18,
    buildModel: () => createPerseveranceRover(false).root,
  },
];

function createStudioEnvironment(targetRenderer: THREE.WebGLRenderer): THREE.Texture {
  const pmrem = new THREE.PMREMGenerator(targetRenderer);
  const envScene = new THREE.Scene();
  envScene.background = new THREE.Color(0x0d0f13);

  const overheadGeo = new THREE.PlaneGeometry(18, 14);
  const overheadMat = new THREE.MeshBasicMaterial({ color: 0xffffff, side: THREE.DoubleSide });
  const overhead = new THREE.Mesh(overheadGeo, overheadMat);
  overhead.position.set(0, 8, 0);
  overhead.rotation.x = Math.PI * 0.5;
  envScene.add(overhead);

  const keyGeo = new THREE.PlaneGeometry(9, 6);
  const keyMat = new THREE.MeshBasicMaterial({ color: 0xfff5e6, side: THREE.DoubleSide });
  const keyPanel = new THREE.Mesh(keyGeo, keyMat);
  keyPanel.position.set(6, 4, 7);
  keyPanel.lookAt(0, 0, 0);
  envScene.add(keyPanel);

  const rimGeo = new THREE.PlaneGeometry(12, 4);
  const rimMat = new THREE.MeshBasicMaterial({ color: 0xc8dcff, side: THREE.DoubleSide });
  const rimPanel = new THREE.Mesh(rimGeo, rimMat);
  rimPanel.position.set(-6, 3, -7);
  rimPanel.lookAt(0, 0, 0);
  envScene.add(rimPanel);

  const bounceGeo = new THREE.PlaneGeometry(20, 14);
  const bounceMat = new THREE.MeshBasicMaterial({ color: 0x626770, side: THREE.DoubleSide });
  const bounce = new THREE.Mesh(bounceGeo, bounceMat);
  bounce.position.set(0, -4, 0);
  bounce.rotation.x = -Math.PI * 0.5;
  envScene.add(bounce);

  const rt = pmrem.fromScene(envScene, 0.04);
  overheadGeo.dispose();
  overheadMat.dispose();
  keyGeo.dispose();
  keyMat.dispose();
  rimGeo.dispose();
  rimMat.dispose();
  bounceGeo.dispose();
  bounceMat.dispose();
  pmrem.dispose();
  return rt.texture;
}

function createStudioFloor(): THREE.Mesh {
  const geo = new THREE.CircleGeometry(14, 48);
  geo.rotateX(-Math.PI * 0.5);
  const mat = new THREE.MeshStandardMaterial({
    color: 0x3b3f47,
    roughness: 0.72,
    metalness: 0.35,
  });
  mat.onBeforeCompile = (shader) => {
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", "#include <common>\nvarying vec2 vXZ;")
      .replace("#include <project_vertex>", "#include <project_vertex>\nvXZ = position.xz;");
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", "#include <common>\nvarying vec2 vXZ;")
      .replace(
        "#include <dithering_fragment>",
        `#include <dithering_fragment>
float dist = length(vXZ);
float fade = smoothstep(1.8, 9.0, dist);
gl_FragColor.rgb = mix(gl_FragColor.rgb, vec3(0.0706, 0.0706, 0.0784), fade);`,
      );
  };
  const floor = new THREE.Mesh(geo, mat);
  floor.receiveShadow = true;
  return floor;
}

function frameObject(
  camera: THREE.PerspectiveCamera,
  model: THREE.Object3D,
  azimuthDeg: number,
  elevationDeg: number,
): void {
  model.updateMatrixWorld(true);
  const box = new THREE.Box3().setFromObject(model);
  //Asienta la parte inferior del modelo en y = 0 para contacto limpio con el suelo de estudio
  model.position.y -= box.min.y;
  model.updateMatrix();
  model.updateMatrixWorld(true);

  const settledBox = new THREE.Box3().setFromObject(model);
  const center = new THREE.Vector3();
  const size = new THREE.Vector3();
  settledBox.getCenter(center);
  settledBox.getSize(size);

  const vFov = THREE.MathUtils.degToRad(camera.fov);
  const hFov = 2 * Math.atan(Math.tan(vFov * 0.5) * camera.aspect);
  const radius = size.length() * 0.5;
  const distV = radius / Math.sin(vFov * 0.5);
  const distH = radius / Math.sin(hFov * 0.5);
  const distance = Math.max(distV, distH) * 0.92;

  const az = THREE.MathUtils.degToRad(azimuthDeg);
  const el = THREE.MathUtils.degToRad(elevationDeg);
  const cosEl = Math.cos(el);
  camera.position.set(
    center.x + Math.sin(az) * cosEl * distance,
    center.y + Math.sin(el) * distance,
    center.z + Math.cos(az) * cosEl * distance,
  );
  camera.lookAt(center);
  camera.updateProjectionMatrix();
}

async function renderAndUpload(job: ThumbJob, renderer: THREE.WebGLRenderer, envTex: THREE.Texture): Promise<void> {
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(BG_HEX);
  scene.environment = envTex;
  scene.environmentIntensity = 0.9;

  const camera = new THREE.PerspectiveCamera(34, THUMB_WIDTH / THUMB_HEIGHT, 0.05, 80);

  const keyLight = new THREE.DirectionalLight(0xfffdf8, 2.7);
  keyLight.position.set(-4.5, 8.5, 6.5);
  keyLight.castShadow = true;
  keyLight.shadow.mapSize.set(1024, 1024);
  keyLight.shadow.camera.left = -3.5;
  keyLight.shadow.camera.right = 3.5;
  keyLight.shadow.camera.top = 3.5;
  keyLight.shadow.camera.bottom = -3.5;
  keyLight.shadow.camera.near = 1;
  keyLight.shadow.camera.far = 24;
  keyLight.shadow.normalBias = 0.02;
  keyLight.shadow.bias = -0.0002;
  scene.add(keyLight);

  const rimLight = new THREE.DirectionalLight(0xcfe0ff, 1.15);
  rimLight.position.set(6, 5.5, -6);
  scene.add(rimLight);

  scene.add(new THREE.HemisphereLight(0xffffff, 0x7c828d, 0.52));

  const floor = createStudioFloor();
  scene.add(floor);

  const model = job.buildModel();
  model.traverse((obj) => {
    if (obj instanceof THREE.Mesh) {
      obj.castShadow = true;
      obj.receiveShadow = true;
    }
  });
  scene.add(model);

  frameObject(camera, model, job.azimuthDeg, job.elevationDeg);
  renderer.render(scene, camera);

  const dataUrl = renderer.domElement.toDataURL("image/webp", 0.92);
  if (!dataUrl.startsWith("data:image/webp;base64,")) {
    throw new Error(`El navegador no codificó WebP para ${job.file}`);
  }
  const base64 = dataUrl.slice("data:image/webp;base64,".length);
  const res = await fetch(`/__save-thumb?name=${encodeURIComponent(job.file)}`, {
    method: "POST",
    headers: { "Content-Type": "text/plain" },
    body: base64,
  });
  if (!res.ok) {
    throw new Error(`Error al guardar ${job.file}: HTTP ${res.status}`);
  }

  model.traverse((obj) => {
    if (obj instanceof THREE.Mesh) {
      obj.geometry.dispose();
    }
  });
  floor.geometry.dispose();
  (floor.material as THREE.Material).dispose();
}

async function main(): Promise<void> {
  const renderer = new THREE.WebGLRenderer({
    antialias: true,
    preserveDrawingBuffer: true,
    powerPreference: "high-performance",
  });
  renderer.setPixelRatio(1);
  renderer.setSize(THUMB_WIDTH, THUMB_HEIGHT, false);
  renderer.setClearColor(BG_HEX, 1);
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.08;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  document.body.append(renderer.domElement);

  const envTex = createStudioEnvironment(renderer);
  for (let i = 0; i < THUMB_JOBS.length; i = (i + 1) | 0) {
    const job = THUMB_JOBS[i];
    if (job !== undefined) {
      await renderAndUpload(job, renderer, envTex);
    }
  }
  envTex.dispose();
  renderer.dispose();

  await fetch("/__done", { method: "POST" });
}

main().catch(async (err: unknown) => {
  const msg = err instanceof Error ? err.stack ?? err.message : String(err);
  try {
    await fetch("/__error", { method: "POST", body: msg });
  } catch {
    //Ignora error de red si el servidor ya cerró
  }
});
