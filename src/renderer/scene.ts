import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { EdlTelemetryHud } from "../hud/telemetry";
import {
  createMarsAtmosphereRig,
  createMarsSolarEnvironment,
  createMarsSunLight,
  createSpaceStarfield,
  MARS_HORIZON_FOG_HEX,
  MARS_SUN_DIRECTION,
  type MarsSkyRig,
} from "../mars/marsAtmosphere";
import { createMarsPlanetGlobe } from "../mars/marsPlanet";
import {
  createMarsJezeroDetail,
  sampleMarsWorldY,
  type MarsTerrainAsset,
} from "../mars/marsTerrain";
import { createBackshell } from "../models/perseverance/backshell";
import { createHeatShield } from "../models/perseverance/heatShield";
import {
  createPerseveranceRover,
  ROVER_BRIDLE_DESIGN_ANCHORS,
  ROVER_UMBILICAL_DESIGN_ANCHOR,
} from "../models/perseverance/rover";
import {
  createSkyCrane,
  SKYCRANE_UMBILICAL_DESIGN_ANCHOR,
  SKYCRANE_WINCH_DESIGN_ANCHORS,
} from "../models/perseverance/skyCrane";
import {
  JEZERO_LANDING_RADIUS,
  sampleMarsAtmosphereAGL,
  type MarsAtmoSample,
} from "../physics/marsEnvironment";
import {
  BODY_SLOT_CANOPY,
  BODY_SLOT_HEATSHIELD,
  BODY_SLOT_PRIMARY,
  BODY_SLOT_ROVER,
  BODY_SLOT_SKYCRANE,
  EDL_PHASE_BACKSHELL_SEP_BAM,
  EDL_PHASE_TOUCHDOWN,
  GNC_BRIDLES_ACTIVE,
  PSI_ACTIVE_HITS,
  PSI_DUST_INTENSITY,
  PSI_IMPACT_REL_X,
  PSI_IMPACT_REL_Y,
  PSI_IMPACT_REL_Z,
  PSI_RADIAL_OUTFLOW_M_S,
  PSI_STAG_PA,
  PSI_WIND_X_M_S,
  PSI_WIND_Z_M_S,
  TEL_ALTITUDE_AGL_M,
  TEL_EDL_PHASE,
  TEL_LOG10_NE,
  TEL_MAX_WALL_TEMP_K,
  TEL_SHOCK_STANDOFF_M,
  TEL_SHOCK_TEMP_K,
  TEL_STAG_HEAT_FLUX_W_M2,
  TEL_TOTAL_THRUST_N,
  TEL_VEL_DIR_X,
  TEL_VEL_DIR_Y,
  TEL_VEL_DIR_Z,
  WasmAeroBridge,
} from "../wasm_bridge";
import { PsiDustParticles } from "./dust_particles";
import { BackshellRcsRig, Mr80bPlumeRig } from "./exhaust_shader";
import { PlasmaEffectsRig } from "./plasma_shader";

const SUN_SHADOW_OFFSET = 110;
const SURFACE_FOG_MAX_DENSITY = 0.00024;
const SURFACE_RHO_REF = 0.01614;
const HUD_UPDATE_INTERVAL = 1 / 15;
const MR80B_MAX_CLUSTER_THRUST_N = 8 * 3310;
const DEFAULT_ENTRY_SEED = 20210218;
const DEFAULT_SKYCRANE_SEED = 0x5c7c2020;

//Vectores y cuaterniones reutilizables: cero asignaciones en el bucle rAF
const SCRATCH_CRAFT_WORLD = new THREE.Vector3();
const SCRATCH_TRACKED_REL = new THREE.Vector3();
const SCRATCH_POS = new THREE.Vector3();
const SCRATCH_QUAT = new THREE.Quaternion();
const SCRATCH_INV_QUAT = new THREE.Quaternion();
const SCRATCH_FLOW_DIR = new THREE.Vector3();
const SCRATCH_ANCHOR_A = new THREE.Vector3();
const SCRATCH_ANCHOR_B = new THREE.Vector3();
const SCRATCH_CANOPY_DIR = new THREE.Vector3();
const SCRATCH_UP_Y = new THREE.Vector3(0, 1, 0);
const SCRATCH_SC_POS = new THREE.Vector3();
const SCRATCH_SC_QUAT = new THREE.Quaternion();
const SCRATCH_ROV_POS = new THREE.Vector3();
const SCRATCH_ROV_QUAT = new THREE.Quaternion();
const SCRATCH_CABLE_DIR = new THREE.Vector3();
const SCRATCH_CABLE_MID = new THREE.Vector3();
const SCRATCH_CABLE_SCALE = new THREE.Vector3();
const SCRATCH_CABLE_QUAT = new THREE.Quaternion();
const SCRATCH_ATMO: MarsAtmoSample = {
  temperatureK: 235,
  pressurePa: 724,
  densityKgM3: SURFACE_RHO_REF,
  speedOfSound: 245,
  dynamicViscosity: 1.2e-5,
  windEastMs: 0,
  windNorthMs: 0,
};

const STUDIO_CABLE_COUNT = 4;
const SKYCRANE_VISUAL_OFFSET_Y = -0.55;
const ROVER_VISUAL_OFFSET_Y = -0.92;
const BACKSHELL_MORTAR_BODY = new THREE.Vector3(-2.9, 0.0, 0.0);

//Construye la campana supersónica Disk-Gap-Band (DGB) de 21.5 m con patrón blanco/naranja Mars 2020
function createDgbParachuteVisual(): THREE.Group {
  const group = new THREE.Group();
  group.name = "DgbParachuteCanopy";
  group.matrixAutoUpdate = false;

  const whiteMat = new THREE.MeshStandardMaterial({
    color: 0xf2f0eb,
    roughness: 0.78,
    metalness: 0.02,
    side: THREE.DoubleSide,
  });
  const orangeMat = new THREE.MeshStandardMaterial({
    color: 0xd94b1e,
    roughness: 0.72,
    metalness: 0.02,
    side: THREE.DoubleSide,
  });

  //Disco superior (corona de 10.75 m de radio con ventilación central)
  const diskProfile: THREE.Vector2[] = [
    new THREE.Vector2(1.4, 3.6),
    new THREE.Vector2(4.2, 3.25),
    new THREE.Vector2(7.8, 2.15),
    new THREE.Vector2(9.9, 0.9),
  ];
  const diskGeo = new THREE.LatheGeometry(diskProfile, 32);
  const diskMesh = new THREE.Mesh(diskGeo, whiteMat);
  diskMesh.matrixAutoUpdate = false;
  diskMesh.updateMatrix();

  //Banda cilíndrica inferior separada por la ranura supersónica (Gap)
  const bandGeo = new THREE.CylinderGeometry(10.55, 10.1, 2.25, 32, 1, true);
  bandGeo.translate(0, -1.05, 0);
  const bandMesh = new THREE.Mesh(bandGeo, orangeMat);
  bandMesh.matrixAutoUpdate = false;
  bandMesh.updateMatrix();

  //Gajos naranjas radiales sobre el disco superior
  const accentGeo = new THREE.RingGeometry(4.2, 9.75, 16, 1, 0, Math.PI * 0.4);
  accentGeo.rotateX(-Math.PI * 0.5);
  accentGeo.translate(0, 2.35, 0);
  for (let i = 0; i < 4; i = (i + 1) | 0) {
    const gore = new THREE.Mesh(accentGeo, orangeMat);
    gore.rotation.y = (i * Math.PI) * 0.5;
    gore.matrixAutoUpdate = false;
    gore.updateMatrix();
    group.add(gore);
  }

  group.add(diskMesh, bandMesh);
  group.updateMatrix();
  return group;
}

//Escena Three.js de alta fidelidad acoplada en Zero-Copy al motor Rust/WASM con matrixAutoUpdate = false
export class MarsEdlScene {
  private readonly container: HTMLElement;
  private readonly renderer: THREE.WebGLRenderer;
  private readonly scene: THREE.Scene;
  private readonly sceneFog: THREE.FogExp2;
  private readonly camera: THREE.PerspectiveCamera;
  private readonly controls: OrbitControls;
  private readonly timer: THREE.Timer;
  private readonly bridge: WasmAeroBridge;
  private readonly hud: EdlTelemetryHud;

  private readonly skyRig: MarsSkyRig;
  private readonly starPoints: THREE.Points;
  private readonly starMaterial: THREE.PointsMaterial;
  private readonly sunLight: THREE.DirectionalLight;
  private readonly planetGlobe: THREE.Mesh;
  private readonly terrainAsset: MarsTerrainAsset;
  private readonly terrainZeroOffsetY: number;

  private readonly primaryGroup: THREE.Group;
  private readonly attachedHeatShieldRoot: THREE.Group;
  private readonly attachedPayloadGroup: THREE.Group;
  private readonly detachedHeatShieldGroup: THREE.Group;
  private readonly parachuteGroup: THREE.Group;
  private readonly riserLine: THREE.Line;
  private readonly riserPositions: Float32Array;
  private readonly skycraneGroup: THREE.Group;
  private readonly stowedRoverUnderSkycrane: THREE.Group;
  private readonly mr80bPlumes: Mr80bPlumeRig;
  private readonly backshellRcsRig: BackshellRcsRig;
  private readonly roverGroup: THREE.Group;
  private readonly cableMeshes: THREE.Mesh[];
  private readonly cableGeometry: THREE.CylinderGeometry;
  private readonly bridleMaterial: THREE.MeshStandardMaterial;
  private readonly umbilicalMaterial: THREE.MeshStandardMaterial;
  private readonly skyCableAnchors: THREE.Vector3[];
  private readonly roverCableAnchors: THREE.Vector3[];

  private readonly plasmaRig: PlasmaEffectsRig;
  private readonly dustParticles: PsiDustParticles;

  private active = false;
  private disposed = false;
  private hasActivatedOnce = false;
  private hudElapsed = 0;
  private fpsAccumTime = 0;
  private fpsFrames = 0;
  private currentFps = 60;
  private lastPhase = -1;

  private readonly boundAnimate = (): void => {
    this.animate();
  };
  private readonly boundResize = (): void => {
    this.handleResize();
  };

  private constructor(container: HTMLElement, bridge: WasmAeroBridge) {
    this.container = container;
    this.bridge = bridge;

    const width = Math.max(container.clientWidth | 0, 1);
    const height = Math.max(container.clientHeight | 0, 1);

    this.renderer = new THREE.WebGLRenderer({
      antialias: true,
      logarithmicDepthBuffer: true,
      powerPreference: "high-performance",
    });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setSize(width, height, false);
    this.renderer.setClearColor(0x000000, 1);
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.0;
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFShadowMap;

    this.scene = new THREE.Scene();
    this.sceneFog = new THREE.FogExp2(MARS_HORIZON_FOG_HEX, 0);
    this.scene.fog = this.sceneFog;
    this.scene.environment = createMarsSolarEnvironment(this.renderer);
    this.scene.environmentIntensity = 0.25;

    this.camera = new THREE.PerspectiveCamera(45, width / height, 0.25, 2.2e7);

    const stars = createSpaceStarfield();
    this.starPoints = stars.points;
    this.starMaterial = stars.material;
    this.starPoints.matrixAutoUpdate = false;
    this.scene.add(this.starPoints);

    this.skyRig = createMarsAtmosphereRig();
    this.skyRig.skyMesh.matrixAutoUpdate = false;
    this.skyRig.orbitalHazeMesh.matrixAutoUpdate = false;
    this.scene.add(this.skyRig.skyMesh, this.skyRig.orbitalHazeMesh);

    this.sunLight = createMarsSunLight();
    this.sunLight.position.set(
      MARS_SUN_DIRECTION.x * SUN_SHADOW_OFFSET,
      MARS_SUN_DIRECTION.y * SUN_SHADOW_OFFSET,
      MARS_SUN_DIRECTION.z * SUN_SHADOW_OFFSET,
    );
    this.sunLight.target.position.set(0, 0, 0);
    this.sunLight.matrixAutoUpdate = false;
    this.sunLight.updateMatrix();
    this.sunLight.target.matrixAutoUpdate = false;
    this.sunLight.target.updateMatrix();
    this.scene.add(this.sunLight, this.sunLight.target);

    this.planetGlobe = createMarsPlanetGlobe();
    this.planetGlobe.matrixAutoUpdate = false;
    this.scene.add(this.planetGlobe);

    this.terrainAsset = createMarsJezeroDetail();
    this.terrainAsset.group.matrixAutoUpdate = false;
    this.terrainZeroOffsetY = sampleMarsWorldY(0, 0);
    this.scene.add(this.terrainAsset.group);

    //1. Cápsula primaria Mars 2020 (alineada a Rust BODY: +X = nariz del escudo, -X = mortero)
    this.primaryGroup = new THREE.Group();
    this.primaryGroup.name = "PrimaryAeroshell";
    this.primaryGroup.matrixAutoUpdate = false;

    const aeroAlign = new THREE.Group();
    aeroAlign.rotation.z = Math.PI * 0.5;
    aeroAlign.matrixAutoUpdate = false;

    const heatShieldStage = createHeatShield();
    this.attachedHeatShieldRoot = heatShieldStage.root;
    this.attachedHeatShieldRoot.position.set(0, heatShieldStage.centerOffset[1], 0);
    this.attachedHeatShieldRoot.matrixAutoUpdate = false;
    this.attachedHeatShieldRoot.updateMatrix();

    const backshellStage = createBackshell();
    backshellStage.root.position.set(0, 0.81 + backshellStage.centerOffset[1], 0);
    backshellStage.root.matrixAutoUpdate = false;
    backshellStage.root.updateMatrix();

    //Skycrane + Rover estibados dentro del escudo trasero (revelados al eyectar el escudo térmico)
    this.attachedPayloadGroup = new THREE.Group();
    this.attachedPayloadGroup.name = "BackshellStowedPayload";
    this.attachedPayloadGroup.matrixAutoUpdate = false;
    this.attachedPayloadGroup.visible = false;

    const stowedSkycrane = createSkyCrane();
    stowedSkycrane.root.position.set(
      stowedSkycrane.centerOffset[0],
      1.0 + stowedSkycrane.centerOffset[1],
      stowedSkycrane.centerOffset[2],
    );
    stowedSkycrane.root.matrixAutoUpdate = false;
    stowedSkycrane.root.updateMatrix();

    const stowedRoverInBackshell = createPerseveranceRover(true);
    stowedRoverInBackshell.root.position.set(
      stowedRoverInBackshell.centerOffset[0],
      0.65 + stowedRoverInBackshell.centerOffset[1],
      stowedRoverInBackshell.centerOffset[2],
    );
    stowedRoverInBackshell.root.matrixAutoUpdate = false;
    stowedRoverInBackshell.root.updateMatrix();

    this.attachedPayloadGroup.add(stowedSkycrane.root, stowedRoverInBackshell.root);
    this.attachedPayloadGroup.updateMatrix();

    this.backshellRcsRig = new BackshellRcsRig();
    aeroAlign.add(
      this.attachedHeatShieldRoot,
      backshellStage.root,
      this.attachedPayloadGroup,
      this.backshellRcsRig.mesh,
    );
    aeroAlign.updateMatrix();

    this.plasmaRig = new PlasmaEffectsRig();
    this.primaryGroup.add(aeroAlign, this.plasmaRig.root);
    this.primaryGroup.updateMatrix();
    this.scene.add(this.primaryGroup);

    //2. Escudo térmico independiente tras eyección (slot 1)
    this.detachedHeatShieldGroup = new THREE.Group();
    this.detachedHeatShieldGroup.name = "DetachedHeatShield";
    this.detachedHeatShieldGroup.matrixAutoUpdate = false;
    this.detachedHeatShieldGroup.visible = false;

    const detachedAlign = new THREE.Group();
    detachedAlign.rotation.z = Math.PI * 0.5;
    detachedAlign.matrixAutoUpdate = false;
    const detachedModel = createHeatShield();
    detachedModel.root.position.set(0, detachedModel.centerOffset[1], 0);
    detachedModel.root.matrixAutoUpdate = false;
    detachedModel.root.updateMatrix();
    detachedAlign.add(detachedModel.root);
    detachedAlign.updateMatrix();
    this.detachedHeatShieldGroup.add(detachedAlign);
    this.detachedHeatShieldGroup.updateMatrix();
    this.scene.add(this.detachedHeatShieldGroup);

    //3. Paracaídas supersónico DGB de 21.5 m y línea de suspensión de 45.6 m (slot 2)
    this.parachuteGroup = createDgbParachuteVisual();
    this.parachuteGroup.visible = false;
    this.scene.add(this.parachuteGroup);

    this.riserPositions = new Float32Array(6);
    const riserGeo = new THREE.BufferGeometry();
    riserGeo.setAttribute("position", new THREE.BufferAttribute(this.riserPositions, 3));
    const riserMat = new THREE.LineBasicMaterial({ color: 0xe6dcc8 });
    this.riserLine = new THREE.Line(riserGeo, riserMat);
    this.riserLine.matrixAutoUpdate = false;
    this.riserLine.frustumCulled = false;
    this.riserLine.visible = false;
    this.riserLine.updateMatrix();
    this.scene.add(this.riserLine);

    //4. Skycrane (slot 3) + Rover estibado antes de bridas + 8 plumas MR-80B
    this.skycraneGroup = new THREE.Group();
    this.skycraneGroup.name = "SkycraneStage";
    this.skycraneGroup.matrixAutoUpdate = false;
    this.skycraneGroup.visible = false;
    const skycraneStage = createSkyCrane();
    skycraneStage.root.position.set(
      skycraneStage.centerOffset[0],
      skycraneStage.centerOffset[1] + SKYCRANE_VISUAL_OFFSET_Y,
      skycraneStage.centerOffset[2],
    );
    skycraneStage.root.matrixAutoUpdate = false;
    skycraneStage.root.updateMatrix();

    const stowedRoverUnderSc = createPerseveranceRover(true);
    this.stowedRoverUnderSkycrane = stowedRoverUnderSc.root;
    this.stowedRoverUnderSkycrane.position.set(
      stowedRoverUnderSc.centerOffset[0],
      stowedRoverUnderSc.centerOffset[1] + SKYCRANE_VISUAL_OFFSET_Y - 0.35,
      stowedRoverUnderSc.centerOffset[2],
    );
    this.stowedRoverUnderSkycrane.matrixAutoUpdate = false;
    this.stowedRoverUnderSkycrane.visible = false;
    this.stowedRoverUnderSkycrane.updateMatrix();

    this.mr80bPlumes = new Mr80bPlumeRig(SKYCRANE_VISUAL_OFFSET_Y);
    this.skycraneGroup.add(skycraneStage.root, this.stowedRoverUnderSkycrane, this.mr80bPlumes.mesh);
    this.skycraneGroup.updateMatrix();
    this.scene.add(this.skycraneGroup);

    //5. Rover Perseverance con ruedas desplegadas (slot 4)
    this.roverGroup = new THREE.Group();
    this.roverGroup.name = "PerseveranceRover";
    this.roverGroup.matrixAutoUpdate = false;
    this.roverGroup.visible = false;
    const roverStage = createPerseveranceRover(false);
    roverStage.root.position.set(
      roverStage.centerOffset[0],
      roverStage.centerOffset[1] + ROVER_VISUAL_OFFSET_Y,
      roverStage.centerOffset[2],
    );
    roverStage.root.matrixAutoUpdate = false;
    roverStage.root.updateMatrix();
    this.roverGroup.add(roverStage.root);
    this.roverGroup.updateMatrix();
    this.scene.add(this.roverGroup);

    //6. Modelo 3D cilíndrico de cables de estudio (3 bridas de nylon + 1 cordón umbilical) acoplado a Rapier
    this.skyCableAnchors = [];
    this.roverCableAnchors = [];
    for (let i = 0; i < 3; i = (i + 1) | 0) {
      const sa = SKYCRANE_WINCH_DESIGN_ANCHORS[i];
      const ra = ROVER_BRIDLE_DESIGN_ANCHORS[i];
      this.skyCableAnchors.push(
        new THREE.Vector3(sa?.[0] ?? 0, (sa?.[1] ?? 0) + SKYCRANE_VISUAL_OFFSET_Y, sa?.[2] ?? 0),
      );
      this.roverCableAnchors.push(
        new THREE.Vector3(ra?.[0] ?? 0, (ra?.[1] ?? 0) + ROVER_VISUAL_OFFSET_Y, ra?.[2] ?? 0),
      );
    }
    this.skyCableAnchors.push(
      new THREE.Vector3(
        SKYCRANE_UMBILICAL_DESIGN_ANCHOR[0],
        SKYCRANE_UMBILICAL_DESIGN_ANCHOR[1] + SKYCRANE_VISUAL_OFFSET_Y,
        SKYCRANE_UMBILICAL_DESIGN_ANCHOR[2],
      ),
    );
    this.roverCableAnchors.push(
      new THREE.Vector3(
        ROVER_UMBILICAL_DESIGN_ANCHOR[0],
        ROVER_UMBILICAL_DESIGN_ANCHOR[1] + ROVER_VISUAL_OFFSET_Y,
        ROVER_UMBILICAL_DESIGN_ANCHOR[2],
      ),
    );

    this.cableGeometry = new THREE.CylinderGeometry(1, 1, 1, 8, 1);
    this.bridleMaterial = new THREE.MeshStandardMaterial({
      color: 0xd0c8b8,
      roughness: 0.72,
      metalness: 0.08,
    });
    this.umbilicalMaterial = new THREE.MeshStandardMaterial({
      color: 0x262a31,
      roughness: 0.65,
      metalness: 0.15,
    });
    this.cableMeshes = [];
    for (let i = 0; i < STUDIO_CABLE_COUNT; i = (i + 1) | 0) {
      const mesh = new THREE.Mesh(
        this.cableGeometry,
        i < 3 ? this.bridleMaterial : this.umbilicalMaterial,
      );
      mesh.visible = false;
      mesh.castShadow = true;
      mesh.matrixAutoUpdate = false;
      mesh.frustumCulled = false;
      mesh.updateMatrix();
      this.scene.add(mesh);
      this.cableMeshes.push(mesh);
    }

    //7. Partículas GPU de polvo marciano acopladas al campo radial PSI
    this.dustParticles = new PsiDustParticles();
    this.dustParticles.mesh.renderOrder = 4;
    this.scene.add(this.dustParticles.mesh);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.zoomSpeed = 1.35;
    this.controls.minDistance = 4.5;
    this.controls.maxDistance = 1.2e7;

    this.timer = new THREE.Timer();
    this.timer.connect(document);

    this.container.append(this.renderer.domElement);
    this.hud = new EdlTelemetryHud(this.container, {
      onResetEntry: () => {
        this.resetEntryScenario();
      },
      onResetSkycrane: () => {
        this.resetSkycraneScenario();
      },
      onDeployParachute: () => {
        this.bridge.deployParachute();
      },
      onEjectHeatshield: () => {
        this.bridge.ejectHeatshield();
      },
      onTimeScaleChange: (scale: number) => {
        this.bridge.setTimeScale(scale);
      },
    });
  }

  public static async create(container: HTMLElement): Promise<MarsEdlScene> {
    const bridge = await WasmAeroBridge.create();
    const instance = new MarsEdlScene(container, bridge);
    instance.resetEntryScenario();
    await instance.renderer.compileAsync(instance.scene, instance.camera);
    return instance;
  }

  public resetEntryScenario(): void {
    this.bridge.setTimeScale(1);
    this.bridge.setAutoSequence(true);
    this.bridge.resetMars2020Entry(DEFAULT_ENTRY_SEED);
    this.hud.highlightSpeed(1);
    this.lastPhase = -1;

    this.controls.target.set(0, 0, 0);
    this.camera.position.set(9.5, 6.2, 10.5);
    this.controls.update();

    this.syncFromWasm(0);
    this.hud.update(this.bridge.telemetry, this.bridge.gncState, this.currentFps);
  }

  public resetSkycraneScenario(): void {
    this.bridge.setTimeScale(1);
    this.bridge.setAutoSequence(true);
    this.bridge.resetSkycraneLanding(DEFAULT_SKYCRANE_SEED);
    this.hud.highlightSpeed(1);
    this.lastPhase = -1;

    this.controls.target.set(0, -1.5, 0);
    this.camera.position.set(14.0, 5.5, 16.0);
    this.controls.update();

    this.syncFromWasm(0);
    this.hud.update(this.bridge.telemetry, this.bridge.gncState, this.currentFps);
  }

  public setActive(active: boolean): void {
    if (this.disposed || this.active === active) {
      return;
    }
    this.active = active;
    if (active) {
      if (this.hasActivatedOnce) {
        this.resetEntryScenario();
      }
      this.hasActivatedOnce = true;
      window.addEventListener("resize", this.boundResize);
      this.handleResize();
      this.controls.enabled = true;
      this.timer.reset();
      this.renderer.setAnimationLoop(this.boundAnimate);
    } else {
      window.removeEventListener("resize", this.boundResize);
      this.controls.enabled = false;
      this.renderer.setAnimationLoop(null);
    }
  }

  public getBridge(): WasmAeroBridge {
    return this.bridge;
  }

  public getRendererInfo(): { calls: number; triangles: number; fps: number } {
    return {
      calls: this.renderer.info.render.calls,
      triangles: this.renderer.info.render.triangles,
      fps: this.currentFps,
    };
  }

  //Sincroniza matrices Three.js (matrixAutoUpdate = false), planeta 1:1, plasma y polvo PSI sin alocaciones
  private syncFromWasm(dtSeconds: number): void {
    const tel = this.bridge.telemetry;
    const primaryActive = this.bridge.isBodySlotActive(BODY_SLOT_PRIMARY);
    const hsActive = this.bridge.isBodySlotActive(BODY_SLOT_HEATSHIELD);
    const canopyActive = this.bridge.isBodySlotActive(BODY_SLOT_CANOPY);
    const skycraneActive = this.bridge.isBodySlotActive(BODY_SLOT_SKYCRANE);
    const roverActive = this.bridge.isBodySlotActive(BODY_SLOT_ROVER);
    const phase = (tel[TEL_EDL_PHASE] ?? 0) | 0;

    //Determina el slot rastreado como pivote visual (0, 0, 0) para cámara libre de jitter
    let trackedSlot = BODY_SLOT_PRIMARY;
    if (phase === EDL_PHASE_TOUCHDOWN && roverActive) {
      trackedSlot = BODY_SLOT_ROVER;
    } else if (skycraneActive) {
      trackedSlot = BODY_SLOT_SKYCRANE;
    } else if (!primaryActive && roverActive) {
      trackedSlot = BODY_SLOT_ROVER;
    }
    this.bridge.readBodyTransform(trackedSlot, SCRATCH_TRACKED_REL, SCRATCH_QUAT);
    const tx = SCRATCH_TRACKED_REL.x;
    const ty = SCRATCH_TRACKED_REL.y;
    const tz = SCRATCH_TRACKED_REL.z;

    //Reencuadra suavemente al separar el backshell e iniciar el descenso propulsado
    if (this.lastPhase !== phase) {
      if (
        phase >= EDL_PHASE_BACKSHELL_SEP_BAM &&
        this.lastPhase >= 0 &&
        this.lastPhase < EDL_PHASE_BACKSHELL_SEP_BAM
      ) {
        this.camera.position.set(14.0, 5.5, 16.0);
        this.controls.target.set(0, -1.5, 0);
      }
      this.lastPhase = phase;
    }

    //1. Cápsula primaria + escudo térmico acoplado + carga interna estibada + plasma volumétrico
    this.primaryGroup.visible = primaryActive;
    if (primaryActive) {
      this.bridge.readBodyTransform(BODY_SLOT_PRIMARY, SCRATCH_POS, SCRATCH_QUAT);
      this.primaryGroup.position.set(SCRATCH_POS.x - tx, SCRATCH_POS.y - ty, SCRATCH_POS.z - tz);
      this.primaryGroup.quaternion.copy(SCRATCH_QUAT);
      this.primaryGroup.updateMatrix();
      this.attachedHeatShieldRoot.visible = !hsActive;
      this.attachedPayloadGroup.visible = hsActive && !skycraneActive;

      if (!skycraneActive) {
        //Rota dirección de velocidad LOCAL al marco BODY para orientar bow shock e incandescencia
        SCRATCH_INV_QUAT.copy(SCRATCH_QUAT).invert();
        SCRATCH_FLOW_DIR.set(
          tel[TEL_VEL_DIR_X] ?? 1,
          tel[TEL_VEL_DIR_Y] ?? 0,
          tel[TEL_VEL_DIR_Z] ?? 0,
        ).applyQuaternion(SCRATCH_INV_QUAT);

        this.plasmaRig.update(
          dtSeconds,
          tel[TEL_MAX_WALL_TEMP_K] ?? 200,
          tel[TEL_SHOCK_STANDOFF_M] ?? 0,
          tel[TEL_SHOCK_TEMP_K] ?? 200,
          tel[TEL_LOG10_NE] ?? 0,
          tel[TEL_STAG_HEAT_FLUX_W_M2] ?? 0,
          SCRATCH_FLOW_DIR.x,
          SCRATCH_FLOW_DIR.y,
          SCRATCH_FLOW_DIR.z,
          !hsActive,
        );
        this.backshellRcsRig.update(dtSeconds, this.bridge.rcsThrusters, true);
      } else {
        this.plasmaRig.root.visible = false;
        this.backshellRcsRig.update(dtSeconds, this.bridge.rcsThrusters, false);
      }
    } else {
      this.plasmaRig.root.visible = false;
      this.backshellRcsRig.update(dtSeconds, this.bridge.rcsThrusters, false);
    }

    //2. Escudo térmico eyectado
    this.detachedHeatShieldGroup.visible = hsActive;
    if (hsActive) {
      this.bridge.readBodyTransform(BODY_SLOT_HEATSHIELD, SCRATCH_POS, SCRATCH_QUAT);
      this.detachedHeatShieldGroup.position.set(
        SCRATCH_POS.x - tx,
        SCRATCH_POS.y - ty,
        SCRATCH_POS.z - tz,
      );
      this.detachedHeatShieldGroup.quaternion.copy(SCRATCH_QUAT);
      this.detachedHeatShieldGroup.updateMatrix();
    }

    //3. Paracaídas DGB y línea de 45.6 m
    this.parachuteGroup.visible = canopyActive;
    this.riserLine.visible = canopyActive && primaryActive;
    if (canopyActive) {
      this.bridge.readBodyTransform(BODY_SLOT_CANOPY, SCRATCH_POS, SCRATCH_QUAT);
      const cx = SCRATCH_POS.x - tx;
      const cy = SCRATCH_POS.y - ty;
      const cz = SCRATCH_POS.z - tz;
      this.parachuteGroup.position.set(cx, cy, cz);

      if (primaryActive) {
        SCRATCH_ANCHOR_A.copy(BACKSHELL_MORTAR_BODY)
          .applyQuaternion(this.primaryGroup.quaternion)
          .add(this.primaryGroup.position);

        SCRATCH_CANOPY_DIR.set(
          cx - SCRATCH_ANCHOR_A.x,
          cy - SCRATCH_ANCHOR_A.y,
          cz - SCRATCH_ANCHOR_A.z,
        );
        if (SCRATCH_CANOPY_DIR.lengthSq() > 1e-4) {
          SCRATCH_CANOPY_DIR.normalize();
          this.parachuteGroup.quaternion.setFromUnitVectors(SCRATCH_UP_Y, SCRATCH_CANOPY_DIR);
        }

        this.riserPositions[0] = SCRATCH_ANCHOR_A.x;
        this.riserPositions[1] = SCRATCH_ANCHOR_A.y;
        this.riserPositions[2] = SCRATCH_ANCHOR_A.z;
        this.riserPositions[3] = cx;
        this.riserPositions[4] = cy;
        this.riserPositions[5] = cz;
        const riserAttr = this.riserLine.geometry.getAttribute("position") as THREE.BufferAttribute;
        riserAttr.needsUpdate = true;
      }
      this.parachuteGroup.updateMatrix();
    }

    //4. Skycrane + Rover estibado hasta suelta de bridas + 8 plumas MR-80B
    this.skycraneGroup.visible = skycraneActive;
    this.stowedRoverUnderSkycrane.visible = skycraneActive && !roverActive;
    if (skycraneActive) {
      this.bridge.readBodyTransform(BODY_SLOT_SKYCRANE, SCRATCH_SC_POS, SCRATCH_SC_QUAT);
      SCRATCH_SC_POS.set(SCRATCH_SC_POS.x - tx, SCRATCH_SC_POS.y - ty, SCRATCH_SC_POS.z - tz);
      this.skycraneGroup.position.copy(SCRATCH_SC_POS);
      this.skycraneGroup.quaternion.copy(SCRATCH_SC_QUAT);
      this.skycraneGroup.updateMatrix();

      const thrust = tel[TEL_TOTAL_THRUST_N] ?? 0;
      const throttleRatio = Math.max(0, Math.min(1.25, thrust / MR80B_MAX_CLUSTER_THRUST_N));
      this.mr80bPlumes.update(dtSeconds, this.bridge.commandedThrottle, throttleRatio, true);
    } else {
      this.mr80bPlumes.update(dtSeconds, this.bridge.commandedThrottle, 0, false);
    }

    //5. Rover Perseverance
    this.roverGroup.visible = roverActive;
    if (roverActive) {
      this.bridge.readBodyTransform(BODY_SLOT_ROVER, SCRATCH_ROV_POS, SCRATCH_ROV_QUAT);
      SCRATCH_ROV_POS.set(SCRATCH_ROV_POS.x - tx, SCRATCH_ROV_POS.y - ty, SCRATCH_ROV_POS.z - tz);
      this.roverGroup.position.copy(SCRATCH_ROV_POS);
      this.roverGroup.quaternion.copy(SCRATCH_ROV_QUAT);
      this.roverGroup.updateMatrix();
    }

    //6. Cables cilíndricos 3D de estudio guiados estrictamente por poses reales de Rapier (cero trucos)
    const gnc = this.bridge.gncState;
    const showCables = skycraneActive && roverActive && (gnc[GNC_BRIDLES_ACTIVE] ?? 0) > 0.5;
    for (let i = 0; i < STUDIO_CABLE_COUNT; i = (i + 1) | 0) {
      const mesh = this.cableMeshes[i];
      if (mesh === undefined) {
        continue;
      }
      if (!showCables) {
        mesh.visible = false;
        continue;
      }
      const scLocal = this.skyCableAnchors[i];
      const rovLocal = this.roverCableAnchors[i];
      if (scLocal === undefined || rovLocal === undefined) {
        mesh.visible = false;
        continue;
      }
      SCRATCH_ANCHOR_A.copy(scLocal).applyQuaternion(SCRATCH_SC_QUAT).add(SCRATCH_SC_POS);
      SCRATCH_ANCHOR_B.copy(rovLocal).applyQuaternion(SCRATCH_ROV_QUAT).add(SCRATCH_ROV_POS);
      SCRATCH_CABLE_DIR.subVectors(SCRATCH_ANCHOR_B, SCRATCH_ANCHOR_A);
      const length = SCRATCH_CABLE_DIR.length();
      if (length < 1e-4) {
        mesh.visible = false;
        continue;
      }
      mesh.visible = true;
      SCRATCH_CABLE_DIR.multiplyScalar(1 / length);
      SCRATCH_CABLE_MID.addVectors(SCRATCH_ANCHOR_A, SCRATCH_ANCHOR_B).multiplyScalar(0.5);
      if (SCRATCH_CABLE_DIR.y < -0.9999) {
        SCRATCH_CABLE_QUAT.set(1, 0, 0, 0);
      } else {
        SCRATCH_CABLE_QUAT.setFromUnitVectors(SCRATCH_UP_Y, SCRATCH_CABLE_DIR);
      }
      const radius = i < 3 ? 0.011 : 0.015;
      SCRATCH_CABLE_SCALE.set(radius, length, radius);
      mesh.matrix.compose(SCRATCH_CABLE_MID, SCRATCH_CABLE_QUAT, SCRATCH_CABLE_SCALE);
      mesh.matrixWorldNeedsUpdate = true;
    }

    //7. Sincronización del mundo planetario Marte 1:1 en Float64 con Floating Origin y LOD continuo
    this.bridge.readCraftWorld(SCRATCH_CRAFT_WORLD);
    const wx = SCRATCH_CRAFT_WORLD.x;
    const wy = SCRATCH_CRAFT_WORLD.y;
    const wz = SCRATCH_CRAFT_WORLD.z;

    const camWorldX = wx + this.camera.position.x;
    const camWorldY = wy + this.camera.position.y;
    const camWorldZ = wz + this.camera.position.z;
    const camFloorY = sampleMarsWorldY(camWorldX, camWorldZ) - this.terrainZeroOffsetY + 0.9;
    if (camWorldY < camFloorY) {
      this.camera.position.y = camFloorY - wy;
    }

    this.terrainAsset.updateLod(wx, wz, tel[TEL_ALTITUDE_AGL_M] ?? 0);
    this.terrainAsset.group.position.set(-wx, -wy - this.terrainZeroOffsetY, -wz);
    this.terrainAsset.group.updateMatrix();

    const planetRelY = -JEZERO_LANDING_RADIUS - wy;
    this.planetGlobe.position.set(-wx, planetRelY, -wz);
    this.planetGlobe.updateMatrix();

    //8. Campo de polvo PSI bajo el Skycrane en contacto con el regolito (Zero-Copy desde psiField)
    const psi = this.bridge.psiField;
    const psiHits = (psi[PSI_ACTIVE_HITS] ?? 0) | 0;
    const psiIntensity = psi[PSI_DUST_INTENSITY] ?? 0;
    const psiOutflow = psi[PSI_RADIAL_OUTFLOW_M_S] ?? 0;
    const psiStag = psi[PSI_STAG_PA] ?? 0;
    const psiWindX = psi[PSI_WIND_X_M_S] ?? 0;
    const psiWindZ = psi[PSI_WIND_Z_M_S] ?? 0;
    const impX = psiHits > 0 ? (psi[PSI_IMPACT_REL_X] ?? 0) - tx : skycraneActive ? SCRATCH_SC_POS.x : 0;
    const impZ = psiHits > 0 ? (psi[PSI_IMPACT_REL_Z] ?? 0) - tz : skycraneActive ? SCRATCH_SC_POS.z : 0;
    const impY =
      psiHits > 0
        ? (psi[PSI_IMPACT_REL_Y] ?? 0) - ty
        : sampleMarsWorldY(wx + impX, wz + impZ) - this.terrainZeroOffsetY - wy;
    this.dustParticles.update(
      dtSeconds,
      impX,
      impY,
      impZ,
      psiIntensity,
      psiOutflow,
      psiStag,
      psiWindX,
      psiWindZ,
    );

    //9. Cielo atmosférico solar, estrellas y neblina marciana dependiente de rho(h)
    const camFromPlanetX = wx + this.camera.position.x;
    const camFromPlanetY = JEZERO_LANDING_RADIUS + wy + this.camera.position.y;
    const camFromPlanetZ = wz + this.camera.position.z;
    const camAlt =
      Math.hypot(camFromPlanetX, camFromPlanetY, camFromPlanetZ) - JEZERO_LANDING_RADIUS;

    this.skyRig.camFromPlanetUniform.set(camFromPlanetX, camFromPlanetY, camFromPlanetZ);
    this.skyRig.skyMesh.position.copy(this.camera.position);
    this.skyRig.skyMesh.updateMatrix();

    this.skyRig.orbitalHazeMesh.position.set(-wx, planetRelY, -wz);
    this.skyRig.orbitalHazeMesh.updateMatrix();

    const hazeFade = Math.max(0, Math.min(1, (camAlt - 52000) / 38000));
    this.skyRig.orbitalHazeOpacity.value = hazeFade;
    this.skyRig.orbitalHazeMesh.visible = hazeFade > 0.005;

    this.starPoints.position.copy(this.camera.position);
    this.starPoints.updateMatrix();
    const starVis = Math.max(0, Math.min(1, (camAlt - 18000) / 35000));
    this.starMaterial.opacity = starVis * 0.92;
    this.starPoints.visible = starVis > 0.01;

    sampleMarsAtmosphereAGL(camAlt, SCRATCH_ATMO);
    const rhoRatio = Math.max(0, Math.min(1, SCRATCH_ATMO.densityKgM3 / SURFACE_RHO_REF));
    this.sceneFog.density = SURFACE_FOG_MAX_DENSITY * rhoRatio * rhoRatio;
    this.scene.environmentIntensity = 0.22 + 0.52 * rhoRatio;
  }

  private animate(): void {
    this.timer.update();
    const dt = this.timer.getDelta();

    this.fpsAccumTime += dt;
    this.fpsFrames = (this.fpsFrames + 1) | 0;
    if (this.fpsAccumTime >= 0.5) {
      this.currentFps = this.fpsFrames / this.fpsAccumTime;
      this.fpsAccumTime = 0;
      this.fpsFrames = 0;
    }

    this.bridge.step(dt);
    this.controls.update(dt);
    this.syncFromWasm(dt);

    this.hudElapsed += dt;
    if (this.hudElapsed >= HUD_UPDATE_INTERVAL) {
      this.hudElapsed = 0;
      this.hud.update(this.bridge.telemetry, this.bridge.gncState, this.currentFps);
    }

    this.renderer.render(this.scene, this.camera);
  }

  private handleResize(): void {
    if (!this.active) {
      return;
    }
    const width = this.container.clientWidth | 0;
    const height = this.container.clientHeight | 0;
    if (width <= 0 || height <= 0) {
      return;
    }
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(width, height, false);
  }

  public dispose(): void {
    if (this.disposed) {
      return;
    }
    this.setActive(false);
    this.disposed = true;
    this.hud.dispose();
    this.plasmaRig.dispose();
    this.mr80bPlumes.dispose();
    this.backshellRcsRig.dispose();
    this.dustParticles.dispose();
    this.riserLine.geometry.dispose();
    (this.riserLine.material as THREE.Material).dispose();
    this.cableGeometry.dispose();
    this.bridleMaterial.dispose();
    this.umbilicalMaterial.dispose();
    this.controls.dispose();
    this.bridge.dispose();
    this.renderer.dispose();
    this.renderer.domElement.remove();
  }
}
