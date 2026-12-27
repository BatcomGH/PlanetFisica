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
  type RoverStageModel,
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
  TEL_DYNAMIC_PRESSURE_PA,
  TEL_EDL_PHASE,
  TEL_LOG10_NE,
  TEL_MACH,
  TEL_MAX_WALL_TEMP_K,
  TEL_PARACHUTE_TENSION_N,
  TEL_REL_SPEED_M_S,
  TEL_SHOCK_STANDOFF_M,
  TEL_SHOCK_TEMP_K,
  TEL_SIM_TIME_S,
  TEL_STAG_HEAT_FLUX_W_M2,
  TEL_TOTAL_THRUST_N,
  TEL_VEL_DIR_X,
  TEL_VEL_DIR_Y,
  TEL_VEL_DIR_Z,
  type WasmAeroBridge,
} from "../wasm_bridge";
import {
  DEFAULT_MAX_STEPS_PER_FRAME,
  FRAME_BUDGET_MS,
  VisualQualityGovernor,
} from "../worker/sim_protocol";
import {
  createSimulationRuntime,
  MainThreadSimulationRuntime,
  type ISimulationRuntime,
} from "../worker/sim_runtime";
import { PsiDustParticles } from "./dust_particles";
import { BackshellRcsRig, Mr80bPlumeRig } from "./exhaust_shader";
import { DgbParachuteVisualRig } from "./parachute_visual";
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
const SCRATCH_PRIM_POS = new THREE.Vector3();
const SCRATCH_PRIM_QUAT = new THREE.Quaternion();
const SCRATCH_MOUNT_OFFSET = new THREE.Vector3();
const SCRATCH_POS = new THREE.Vector3();
const SCRATCH_QUAT = new THREE.Quaternion();
const SCRATCH_INV_QUAT = new THREE.Quaternion();
const SCRATCH_FLOW_DIR = new THREE.Vector3();
const SCRATCH_ANCHOR_A = new THREE.Vector3();
const SCRATCH_ANCHOR_B = new THREE.Vector3();
const SCRATCH_UP_Y = new THREE.Vector3(0, 1, 0);
const SCRATCH_SC_POS = new THREE.Vector3();
const SCRATCH_SC_QUAT = new THREE.Quaternion();
const SCRATCH_ROV_POS = new THREE.Vector3();
const SCRATCH_ROV_QUAT = new THREE.Quaternion();
const SCRATCH_CABLE_DIR = new THREE.Vector3();
const SCRATCH_CABLE_MID = new THREE.Vector3();
const SCRATCH_CABLE_SCALE = new THREE.Vector3();
const SCRATCH_CABLE_QUAT = new THREE.Quaternion();
const MOUNT_QUAT = new THREE.Quaternion(0, 0, Math.SQRT1_2, Math.SQRT1_2);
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
//Alineación exacta con studioPhysics.ts y mars2020.json para transición continua sin saltos
const SKYCRANE_VISUAL_OFFSET_Y = -1.15;
const ROVER_VISUAL_OFFSET_Y = -0.8825;
const BACKSHELL_SKYCRANE_OFFSET_Y = 2.15;
const BACKSHELL_ROVER_OFFSET_Y = 1.5325;
const MAST_DEPLOY_START_DIST_M = 1.35;
const MAST_DEPLOY_RATE = 1.85;

//Escena Three.js de alta fidelidad acoplada en Zero-Copy al motor Rust/WASM con matrixAutoUpdate = false
export class MarsEdlScene {
  private readonly container: HTMLElement;
  private readonly renderer: THREE.WebGLRenderer;
  private readonly scene: THREE.Scene;
  private readonly sceneFog: THREE.FogExp2;
  private readonly camera: THREE.PerspectiveCamera;
  private readonly controls: OrbitControls;
  private readonly timer: THREE.Timer;
  private readonly runtime: ISimulationRuntime;
  private readonly qualityGovernor: VisualQualityGovernor;
  private readonly hud: EdlTelemetryHud;

  private readonly skyRig: MarsSkyRig;
  private readonly starPoints: THREE.Points;
  private readonly starMaterial: THREE.PointsMaterial;
  private readonly sunLight: THREE.DirectionalLight;
  private readonly planetGlobe: THREE.Mesh;
  private readonly terrainAsset: MarsTerrainAsset;
  private readonly terrainZeroOffsetY: number;

  private readonly primaryGroup: THREE.Group;
  private readonly heatShieldGroup: THREE.Group;
  private readonly parachuteRig: DgbParachuteVisualRig;
  private readonly skycraneGroup: THREE.Group;
  private readonly mr80bPlumes: Mr80bPlumeRig;
  private readonly backshellRcsRig: BackshellRcsRig;
  private readonly roverGroup: THREE.Group;
  private readonly roverModel: RoverStageModel;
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
  private customMissionActive = false;
  private hudElapsed = 0;
  private fpsAccumTime = 0;
  private fpsFrames = 0;
  private currentFps = 60;
  private lastPhase = -1;
  private lastSimTime = 0;
  private mastDeployProgress = 0;

  private readonly boundAnimate = (): void => {
    this.animate();
  };
  private readonly boundResize = (): void => {
    this.handleResize();
  };

  private constructor(container: HTMLElement, runtime: ISimulationRuntime) {
    this.container = container;
    this.runtime = runtime;
    this.qualityGovernor = new VisualQualityGovernor(FRAME_BUDGET_MS);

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

    //1. Backshell primario Mars 2020 (alineado a Rust BODY: +X = nariz del escudo, -X = mortero)
    this.primaryGroup = new THREE.Group();
    this.primaryGroup.name = "PrimaryBackshell";
    this.primaryGroup.matrixAutoUpdate = false;

    const aeroAlign = new THREE.Group();
    aeroAlign.rotation.z = Math.PI * 0.5;
    aeroAlign.matrixAutoUpdate = false;

    const backshellStage = createBackshell();
    backshellStage.root.position.set(0, 0.81 + backshellStage.centerOffset[1], 0);
    backshellStage.root.matrixAutoUpdate = false;
    backshellStage.root.updateMatrix();

    this.backshellRcsRig = new BackshellRcsRig();
    aeroAlign.add(backshellStage.root, this.backshellRcsRig.mesh);
    aeroAlign.updateMatrix();

    this.plasmaRig = new PlasmaEffectsRig();
    this.primaryGroup.add(aeroAlign, this.plasmaRig.root);
    this.primaryGroup.updateMatrix();
    this.scene.add(this.primaryGroup);

    //2. Instancia única del Escudo Térmico (acoplado a slot 0 antes de eyección, libre en slot 1 después)
    this.heatShieldGroup = new THREE.Group();
    this.heatShieldGroup.name = "HeatShieldStage";
    this.heatShieldGroup.matrixAutoUpdate = false;
    this.heatShieldGroup.visible = false;

    const heatShieldAlign = new THREE.Group();
    heatShieldAlign.rotation.z = Math.PI * 0.5;
    heatShieldAlign.matrixAutoUpdate = false;
    const heatShieldStage = createHeatShield();
    heatShieldStage.root.position.set(0, heatShieldStage.centerOffset[1], 0);
    heatShieldStage.root.matrixAutoUpdate = false;
    heatShieldStage.root.updateMatrix();
    heatShieldAlign.add(heatShieldStage.root);
    heatShieldAlign.updateMatrix();
    this.heatShieldGroup.add(heatShieldAlign);
    this.heatShieldGroup.updateMatrix();
    this.scene.add(this.heatShieldGroup);

    //3. Paracaídas supersónico DGB de 21.5 m (80 gajos, 80 líneas, brida triple, inflación y respiración GPU)
    this.parachuteRig = new DgbParachuteVisualRig();
    this.scene.add(this.parachuteRig.root);

    //4. Instancia única del Skycrane (estibado dentro del backshell y luego libre en slot 3) + 8 plumas MR-80B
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

    this.mr80bPlumes = new Mr80bPlumeRig(SKYCRANE_VISUAL_OFFSET_Y);
    this.skycraneGroup.add(skycraneStage.root, this.mr80bPlumes.mesh);
    this.skycraneGroup.updateMatrix();
    this.scene.add(this.skycraneGroup);

    //5. Instancia única del Rover Perseverance (idéntica dentro del backshell, bajo Skycrane y en superficie)
    this.roverGroup = new THREE.Group();
    this.roverGroup.name = "PerseveranceRover";
    this.roverGroup.matrixAutoUpdate = false;
    this.roverGroup.visible = false;
    this.roverModel = createPerseveranceRover(true);
    this.roverModel.root.position.set(
      this.roverModel.centerOffset[0],
      this.roverModel.centerOffset[1] + ROVER_VISUAL_OFFSET_Y,
      this.roverModel.centerOffset[2],
    );
    this.roverModel.root.matrixAutoUpdate = false;
    this.roverModel.root.updateMatrix();
    this.roverGroup.add(this.roverModel.root);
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
        this.runtime.deployParachute();
      },
      onEjectHeatshield: () => {
        this.runtime.ejectHeatshield();
      },
      onTimeScaleChange: (scale: number) => {
        this.runtime.setTimeScale(scale);
      },
    });
  }

  public static async create(container: HTMLElement): Promise<MarsEdlScene> {
    const runtime = await createSimulationRuntime({
      maxStepsPerFrame: DEFAULT_MAX_STEPS_PER_FRAME,
    });
    const instance = new MarsEdlScene(container, runtime);
    instance.resetEntryScenario();
    await instance.renderer.compileAsync(instance.scene, instance.camera);
    instance.syncFromWasm(0);
    return instance;
  }

  public resetEntryScenario(): void {
    this.customMissionActive = false;
    this.parachuteRig.reset();
    this.runtime.setTimeScale(1);
    this.runtime.setAutoSequence(true);
    this.runtime.resetMars2020Entry(DEFAULT_ENTRY_SEED);
    this.hud.highlightSpeed(1);
    this.lastPhase = -1;
    this.lastSimTime = 0;
    this.mastDeployProgress = 0;
    this.roverModel.setMastDeployProgress(0);

    this.controls.target.set(0, 0, 0);
    this.camera.position.set(9.5, 6.2, 10.5);
    this.controls.update();

    this.syncFromWasm(0);
    this.hud.update(this.runtime.telemetry, this.runtime.gncState, this.currentFps);
  }

  public resetSkycraneScenario(): void {
    this.customMissionActive = false;
    this.parachuteRig.reset();
    this.runtime.setTimeScale(1);
    this.runtime.setAutoSequence(true);
    this.runtime.resetSkycraneLanding(DEFAULT_SKYCRANE_SEED);
    this.hud.highlightSpeed(1);
    this.lastPhase = -1;
    this.lastSimTime = 0;
    this.mastDeployProgress = 0;
    this.roverModel.setMastDeployProgress(0);

    this.controls.target.set(0, -1.5, 0);
    this.camera.position.set(14.0, 5.5, 16.0);
    this.controls.update();

    this.syncFromWasm(0);
    this.hud.update(this.runtime.telemetry, this.runtime.gncState, this.currentFps);
  }

  //Carga un paquete JSON validado (Planeta + Vehículo + Manifiesto) sobre el runtime sin recompilar WASM
  public async loadCustomMission(
    planetJson: string,
    vehicleJson: string,
    missionJson: string,
  ): Promise<void> {
    this.customMissionActive = true;
    this.parachuteRig.reset();
    await this.runtime.initMissionFromJson(planetJson, vehicleJson, missionJson);
    this.runtime.setTimeScale(1);
    this.hud.highlightSpeed(1);
    this.lastPhase = -1;
    this.lastSimTime = 0;
    this.mastDeployProgress = 0;
    this.roverModel.setMastDeployProgress(0);

    this.controls.target.set(0, 0, 0);
    this.camera.position.set(14.0, 6.5, 16.0);
    this.controls.update();

    this.syncFromWasm(0);
    this.hud.update(this.runtime.telemetry, this.runtime.gncState, this.currentFps);
  }

  public setActive(active: boolean): void {
    if (this.disposed || this.active === active) {
      return;
    }
    this.active = active;
    if (active) {
      if (this.hasActivatedOnce && !this.customMissionActive) {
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

  public getRuntime(): ISimulationRuntime {
    return this.runtime;
  }

  public getBridge(): WasmAeroBridge | null {
    return this.runtime instanceof MainThreadSimulationRuntime ? this.runtime.getBridge() : null;
  }

  public getVisualQualityTier(): number {
    return this.qualityGovernor.getTier();
  }

  //Aplica degradación estrictamente visual (partículas PSI, sombras, DPR) sin alterar dt ni f64
  private applyVisualQuality(): void {
    const shadowsEnabled = this.qualityGovernor.getShadowsEnabled();
    this.sunLight.castShadow = shadowsEnabled;
    this.renderer.shadowMap.enabled = shadowsEnabled;
    this.dustParticles.setParticleScale(this.qualityGovernor.getPsiParticleScale());
    const dpr = window.devicePixelRatio || 1;
    const targetDpr = Math.min(dpr, this.qualityGovernor.getMaxPixelRatio());
    if (this.renderer.getPixelRatio() !== targetDpr) {
      this.renderer.setPixelRatio(targetDpr);
    }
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
    const tel = this.runtime.telemetry;
    const primaryActive = this.runtime.isBodySlotActive(BODY_SLOT_PRIMARY);
    const hsActive = this.runtime.isBodySlotActive(BODY_SLOT_HEATSHIELD);
    const canopyActive = this.runtime.isBodySlotActive(BODY_SLOT_CANOPY);
    const skycraneActive = this.runtime.isBodySlotActive(BODY_SLOT_SKYCRANE);
    const roverActive = this.runtime.isBodySlotActive(BODY_SLOT_ROVER);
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
    this.runtime.readBodyTransform(trackedSlot, SCRATCH_TRACKED_REL, SCRATCH_QUAT);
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

    //1. Backshell primario + plasma volumétrico + propulsores DRCS
    const simTime = tel[TEL_SIM_TIME_S] ?? 0;
    const simDt = simTime >= this.lastSimTime ? Math.min(0.25, simTime - this.lastSimTime) : 0;
    this.lastSimTime = simTime;

    this.primaryGroup.visible = primaryActive;
    if (primaryActive) {
      this.runtime.readBodyTransform(BODY_SLOT_PRIMARY, SCRATCH_PRIM_POS, SCRATCH_PRIM_QUAT);
      SCRATCH_PRIM_POS.set(SCRATCH_PRIM_POS.x - tx, SCRATCH_PRIM_POS.y - ty, SCRATCH_PRIM_POS.z - tz);
      this.primaryGroup.position.copy(SCRATCH_PRIM_POS);
      this.primaryGroup.quaternion.copy(SCRATCH_PRIM_QUAT);
      this.primaryGroup.updateMatrix();

      if (!skycraneActive) {
        //Rota dirección de velocidad LOCAL al marco BODY para orientar bow shock e incandescencia
        SCRATCH_INV_QUAT.copy(SCRATCH_PRIM_QUAT).invert();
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
        this.backshellRcsRig.update(dtSeconds, this.runtime.rcsThrusters, true);
      } else {
        this.plasmaRig.root.visible = false;
        this.backshellRcsRig.update(dtSeconds, this.runtime.rcsThrusters, false);
      }
    } else {
      this.plasmaRig.root.visible = false;
      this.backshellRcsRig.update(dtSeconds, this.runtime.rcsThrusters, false);
    }

    //2. Instancia única del Escudo Térmico (acoplado a primaryGroup o libre en slot 1)
    this.heatShieldGroup.visible = hsActive || primaryActive;
    if (hsActive) {
      this.runtime.readBodyTransform(BODY_SLOT_HEATSHIELD, SCRATCH_POS, SCRATCH_QUAT);
      this.heatShieldGroup.position.set(
        SCRATCH_POS.x - tx,
        SCRATCH_POS.y - ty,
        SCRATCH_POS.z - tz,
      );
      this.heatShieldGroup.quaternion.copy(SCRATCH_QUAT);
      this.heatShieldGroup.updateMatrix();
    } else if (primaryActive) {
      this.heatShieldGroup.position.copy(SCRATCH_PRIM_POS);
      this.heatShieldGroup.quaternion.copy(SCRATCH_PRIM_QUAT);
      this.heatShieldGroup.updateMatrix();
    }

    //3. Paracaídas DGB de 80 gajos, bolsa de despliegue, brida triple y 80 líneas de suspensión
    if (canopyActive) {
      this.runtime.readBodyTransform(BODY_SLOT_CANOPY, SCRATCH_POS, SCRATCH_QUAT);
      this.parachuteRig.update(
        dtSeconds,
        true,
        primaryActive,
        SCRATCH_POS.x - tx,
        SCRATCH_POS.y - ty,
        SCRATCH_POS.z - tz,
        this.primaryGroup.position,
        this.primaryGroup.quaternion,
        tel[TEL_REL_SPEED_M_S] ?? 0,
        tel[TEL_MACH] ?? 0,
        tel[TEL_DYNAMIC_PRESSURE_PA] ?? 0,
        tel[TEL_PARACHUTE_TENSION_N] ?? 0,
        tel[TEL_VEL_DIR_X] ?? 0,
        tel[TEL_VEL_DIR_Y] ?? -1,
        tel[TEL_VEL_DIR_Z] ?? 0,
      );
    } else {
      this.parachuteRig.update(
        dtSeconds,
        false,
        primaryActive,
        0,
        0,
        0,
        this.primaryGroup.position,
        this.primaryGroup.quaternion,
        0,
        0,
        0,
        0,
        0,
        -1,
        0,
      );
    }

    //4. Instancia única del Skycrane (estibado dentro del backshell antes de separar, o en slot 3) + 8 plumas MR-80B
    const skycraneStowedInBackshell = primaryActive && !skycraneActive;
    this.skycraneGroup.visible = skycraneActive || skycraneStowedInBackshell;
    if (skycraneActive) {
      this.runtime.readBodyTransform(BODY_SLOT_SKYCRANE, SCRATCH_SC_POS, SCRATCH_SC_QUAT);
      SCRATCH_SC_POS.set(SCRATCH_SC_POS.x - tx, SCRATCH_SC_POS.y - ty, SCRATCH_SC_POS.z - tz);
      this.skycraneGroup.position.copy(SCRATCH_SC_POS);
      this.skycraneGroup.quaternion.copy(SCRATCH_SC_QUAT);
      this.skycraneGroup.updateMatrix();

      const thrust = tel[TEL_TOTAL_THRUST_N] ?? 0;
      const throttleRatio = Math.max(0, Math.min(1.25, thrust / MR80B_MAX_CLUSTER_THRUST_N));
      this.mr80bPlumes.update(dtSeconds, this.runtime.commandedThrottle, throttleRatio, true);
    } else if (skycraneStowedInBackshell) {
      SCRATCH_SC_QUAT.copy(SCRATCH_PRIM_QUAT).multiply(MOUNT_QUAT);
      SCRATCH_MOUNT_OFFSET.set(0, BACKSHELL_SKYCRANE_OFFSET_Y, 0).applyQuaternion(SCRATCH_SC_QUAT);
      SCRATCH_SC_POS.copy(SCRATCH_PRIM_POS).add(SCRATCH_MOUNT_OFFSET);
      this.skycraneGroup.position.copy(SCRATCH_SC_POS);
      this.skycraneGroup.quaternion.copy(SCRATCH_SC_QUAT);
      this.skycraneGroup.updateMatrix();
      this.mr80bPlumes.update(dtSeconds, this.runtime.commandedThrottle, 0, false);
    } else {
      this.mr80bPlumes.update(dtSeconds, this.runtime.commandedThrottle, 0, false);
    }

    //5. Instancia única del Rover Perseverance (dentro del backshell, bajo Skycrane y desplegando mástil como en estudio)
    const gnc = this.runtime.gncState;
    const showCables = skycraneActive && roverActive && (gnc[GNC_BRIDLES_ACTIVE] ?? 0) > 0.5;
    const roverStowedInBackshell = primaryActive && !skycraneActive && !roverActive;
    this.roverGroup.visible = roverActive || roverStowedInBackshell;
    if (roverActive) {
      this.runtime.readBodyTransform(BODY_SLOT_ROVER, SCRATCH_ROV_POS, SCRATCH_ROV_QUAT);
      SCRATCH_ROV_POS.set(SCRATCH_ROV_POS.x - tx, SCRATCH_ROV_POS.y - ty, SCRATCH_ROV_POS.z - tz);
      this.roverGroup.position.copy(SCRATCH_ROV_POS);
      this.roverGroup.quaternion.copy(SCRATCH_ROV_QUAT);
      this.roverGroup.updateMatrix();

      const scToRovDist = skycraneActive ? SCRATCH_SC_POS.distanceTo(SCRATCH_ROV_POS) : 0;
      const shouldDeployMast =
        (showCables && scToRovDist >= MAST_DEPLOY_START_DIST_M) ||
        phase >= EDL_PHASE_TOUCHDOWN ||
        !skycraneActive;
      if (shouldDeployMast) {
        if (this.mastDeployProgress < 1 && simDt > 0) {
          this.mastDeployProgress = Math.min(1, this.mastDeployProgress + MAST_DEPLOY_RATE * simDt);
          this.roverModel.setMastDeployProgress(this.mastDeployProgress);
        }
      } else if (this.mastDeployProgress !== 0) {
        this.mastDeployProgress = 0;
        this.roverModel.setMastDeployProgress(0);
      }
    } else if (roverStowedInBackshell) {
      SCRATCH_ROV_QUAT.copy(SCRATCH_PRIM_QUAT).multiply(MOUNT_QUAT);
      SCRATCH_MOUNT_OFFSET.set(0, BACKSHELL_ROVER_OFFSET_Y, 0).applyQuaternion(SCRATCH_ROV_QUAT);
      SCRATCH_ROV_POS.copy(SCRATCH_PRIM_POS).add(SCRATCH_MOUNT_OFFSET);
      this.roverGroup.position.copy(SCRATCH_ROV_POS);
      this.roverGroup.quaternion.copy(SCRATCH_ROV_QUAT);
      this.roverGroup.updateMatrix();
      if (this.mastDeployProgress !== 0) {
        this.mastDeployProgress = 0;
        this.roverModel.setMastDeployProgress(0);
      }
    }

    //6. Cables cilíndricos 3D de estudio guiados estrictamente por poses reales de Rapier (cero trucos)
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
    this.runtime.readCraftWorld(SCRATCH_CRAFT_WORLD);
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
    const psi = this.runtime.psiField;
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
    const frameStartMs = performance.now();
    this.timer.update();
    const dt = this.timer.getDelta();

    this.fpsAccumTime += dt;
    this.fpsFrames = (this.fpsFrames + 1) | 0;
    if (this.fpsAccumTime >= 0.5) {
      this.currentFps = this.fpsFrames / this.fpsAccumTime;
      this.fpsAccumTime = 0;
      this.fpsFrames = 0;
    }

    this.runtime.stepFrame(dt);
    this.controls.update(dt);
    this.syncFromWasm(dt);

    this.hudElapsed += dt;
    if (this.hudElapsed >= HUD_UPDATE_INTERVAL) {
      this.hudElapsed = 0;
      this.hud.update(this.runtime.telemetry, this.runtime.gncState, this.currentFps);
    }

    this.renderer.render(this.scene, this.camera);

    //Protección de frame (>16.6 ms): degrada solo calidad visual (partículas PSI y sombras), nunca dt ni f64
    const workMs = performance.now() - frameStartMs;
    const intervalMs = dt * 1000;
    const effectiveFrameMs =
      workMs > FRAME_BUDGET_MS ? workMs : intervalMs > 20.0 ? intervalMs : workMs;
    if (this.qualityGovernor.recordFrameMs(effectiveFrameMs)) {
      this.applyVisualQuality();
    }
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
    this.parachuteRig.dispose();
    this.cableGeometry.dispose();
    this.bridleMaterial.dispose();
    this.umbilicalMaterial.dispose();
    this.controls.dispose();
    this.runtime.dispose();
    this.renderer.dispose();
    this.renderer.domElement.remove();
  }
}
