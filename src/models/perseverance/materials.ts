import * as THREE from "three";

export type SpacecraftMaterialKey =
  | "whitePaint"
  | "warmWhiteDeck"
  | "goldMli"
  | "titanium"
  | "darkTitanium"
  | "aluminumPanel"
  | "blueAnodized"
  | "nozzleMetal"
  | "carbonBlack"
  | "copperGold"
  | "solarArray"
  | "radiatorWhite"
  | "opticLens"
  | "accentOrange"
  | "tankSilver"
  | "picaTiles"
  | "warmComposite";

export type SpacecraftMaterialSet = Record<SpacecraftMaterialKey, THREE.Material>;

let cachedMaterials: SpacecraftMaterialSet | null = null;

//Genera un mapa de relieve arrugado determinista para lámina térmica Kapton MLI
function createGoldMliBumpTexture(): THREE.CanvasTexture {
  const size = 256;
  const canvas = document.createElement("canvas");
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext("2d");
  if (ctx !== null) {
    ctx.fillStyle = "#808080";
    ctx.fillRect(0, 0, size, size);

    let seed = 1337;
    const nextRand = (): number => {
      seed = (seed * 16807) % 2147483647;
      return (seed - 1) / 2147483646;
    };

    for (let i = 0; i < 420; i = (i + 1) | 0) {
      const x = nextRand() * size;
      const y = nextRand() * size;
      const r = 8 + nextRand() * 24;
      const a0 = nextRand() * Math.PI * 2;
      const shade = (70 + nextRand() * 155) | 0;
      ctx.fillStyle = `rgba(${shade},${shade},${shade},0.48)`;
      ctx.beginPath();
      ctx.moveTo(x + Math.cos(a0) * r, y + Math.sin(a0) * r);
      ctx.lineTo(x + Math.cos(a0 + 2.1) * r * 0.8, y + Math.sin(a0 + 2.1) * r * 0.8);
      ctx.lineTo(x + Math.cos(a0 + 4.3) * r * 0.9, y + Math.sin(a0 + 4.3) * r * 0.9);
      ctx.closePath();
      ctx.fill();
    }

    ctx.strokeStyle = "rgba(255,255,255,0.22)";
    ctx.lineWidth = 1;
    for (let i = 0; i < 180; i = (i + 1) | 0) {
      const x0 = nextRand() * size;
      const y0 = nextRand() * size;
      const len = 10 + nextRand() * 26;
      const ang = nextRand() * Math.PI * 2;
      ctx.beginPath();
      ctx.moveTo(x0, y0);
      ctx.lineTo(x0 + Math.cos(ang) * len, y0 + Math.sin(ang) * len);
      ctx.stroke();
    }
  }

  const texture = new THREE.CanvasTexture(canvas);
  texture.wrapS = THREE.RepeatWrapping;
  texture.wrapT = THREE.RepeatWrapping;
  texture.repeat.set(3, 3);
  texture.anisotropy = 4;
  return texture;
}

//Genera textura sRGB de celdas fotovoltaicas para el anillo solar del módulo de crucero
function createSolarArrayTexture(): THREE.CanvasTexture {
  const size = 512;
  const canvas = document.createElement("canvas");
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext("2d");
  if (ctx !== null) {
    ctx.fillStyle = "#0e1d36";
    ctx.fillRect(0, 0, size, size);

    const cols = 16;
    const rows = 32;
    const cellW = size / cols;
    const cellH = size / rows;

    for (let r = 0; r < rows; r = (r + 1) | 0) {
      for (let c = 0; c < cols; c = (c + 1) | 0) {
        const tint = ((r * 7 + c * 13) % 5) * 2;
        ctx.fillStyle = `rgb(${15 + tint}, ${31 + tint}, ${60 + tint * 2})`;
        ctx.fillRect(c * cellW + 1.5, r * cellH + 1, cellW - 3, cellH - 2);
      }
    }

    ctx.strokeStyle = "rgba(182, 206, 232, 0.36)";
    ctx.lineWidth = 1;
    for (let c = 0; c < cols; c = (c + 1) | 0) {
      const x = c * cellW + cellW * 0.5;
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, size);
      ctx.stroke();
    }

    ctx.strokeStyle = "rgba(12, 16, 24, 0.85)";
    ctx.lineWidth = 2;
    for (let r = 0; r <= rows; r = (r + 1) | 0) {
      const y = r * cellH;
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(size, y);
      ctx.stroke();
    }
  }

  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.wrapS = THREE.RepeatWrapping;
  texture.wrapT = THREE.RepeatWrapping;
  texture.repeat.set(3, 3);
  texture.anisotropy = 4;
  return texture;
}

//Genera líneas paralelas sutiles para los radiadores térmicos del módulo de crucero
function createRadiatorBumpTexture(): THREE.CanvasTexture {
  const size = 128;
  const canvas = document.createElement("canvas");
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext("2d");
  if (ctx !== null) {
    ctx.fillStyle = "#888888";
    ctx.fillRect(0, 0, size, size);
    for (let y = 0; y < size; y = (y + 8) | 0) {
      ctx.fillStyle = "#b8b8b8";
      ctx.fillRect(0, y, size, 3);
      ctx.fillStyle = "#5a5a5a";
      ctx.fillRect(0, y + 3, size, 1);
    }
  }

  const texture = new THREE.CanvasTexture(canvas);
  texture.wrapS = THREE.RepeatWrapping;
  texture.wrapT = THREE.RepeatWrapping;
  texture.repeat.set(2, 2);
  return texture;
}

//Genera mapa de paneles remachados para el casco exterior de la etapa de crucero
function createPanelSeamBumpTexture(): THREE.CanvasTexture {
  const size = 256;
  const canvas = document.createElement("canvas");
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext("2d");
  if (ctx !== null) {
    ctx.fillStyle = "#888888";
    ctx.fillRect(0, 0, size, size);

    ctx.strokeStyle = "#484848";
    ctx.lineWidth = 2;
    for (let x = 0; x < size; x = (x + 64) | 0) {
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, size);
      ctx.stroke();
    }
    ctx.beginPath();
    ctx.moveTo(0, size * 0.5);
    ctx.lineTo(size, size * 0.5);
    ctx.stroke();

    //Remaches sutiles junto a las juntas verticales de los paneles
    ctx.fillStyle = "#c0c0c0";
    for (let x = 0; x < size; x = (x + 64) | 0) {
      for (let y = 12; y < size; y = (y + 24) | 0) {
        ctx.fillRect(x + 5, y, 3, 3);
        ctx.fillRect((x + 56) % size, y, 3, 3);
      }
    }
  }

  const texture = new THREE.CanvasTexture(canvas);
  texture.wrapS = THREE.RepeatWrapping;
  texture.wrapT = THREE.RepeatWrapping;
  texture.repeat.set(8, 1);
  texture.anisotropy = 4;
  return texture;
}

//Genera textura sRGB de losetas hexagonales PICA del escudo térmico
function createPicaTileTextures(): { map: THREE.CanvasTexture; bump: THREE.CanvasTexture } {
  const size = 512;
  const colorCanvas = document.createElement("canvas");
  colorCanvas.width = size;
  colorCanvas.height = size;
  const cCtx = colorCanvas.getContext("2d");

  const bumpCanvas = document.createElement("canvas");
  bumpCanvas.width = size;
  bumpCanvas.height = size;
  const bCtx = bumpCanvas.getContext("2d");

  if (cCtx !== null && bCtx !== null) {
    cCtx.fillStyle = "#5b4a3b";
    cCtx.fillRect(0, 0, size, size);
    bCtx.fillStyle = "#404040";
    bCtx.fillRect(0, 0, size, size);

    const cols = 12;
    const rows = 10;
    const cellW = size / cols;
    const cellH = size / rows;

    let seed = 4201;
    const nextRand = (): number => {
      seed = (seed * 16807) % 2147483647;
      return (seed - 1) / 2147483646;
    };

    for (let r = 0; r < rows; r = (r + 1) | 0) {
      const xOffset = (r & 1) === 1 ? cellW * 0.5 : 0;
      for (let c = -1; c <= cols; c = (c + 1) | 0) {
        const x = c * cellW + xOffset;
        const y = r * cellH;
        const shade = nextRand();
        const cr = (86 + shade * 46) | 0;
        const cg = (72 + shade * 38) | 0;
        const cb = (56 + shade * 28) | 0;

        cCtx.fillStyle = `rgb(${cr},${cg},${cb})`;
        cCtx.fillRect(x + 2, y + 2, cellW - 4, cellH - 4);
        cCtx.strokeStyle = "#2b231c";
        cCtx.lineWidth = 2;
        cCtx.strokeRect(x + 1, y + 1, cellW - 2, cellH - 2);

        const bv = (145 + shade * 60) | 0;
        bCtx.fillStyle = `rgb(${bv},${bv},${bv})`;
        bCtx.fillRect(x + 2, y + 2, cellW - 4, cellH - 4);
      }
    }
  }

  const map = new THREE.CanvasTexture(colorCanvas);
  map.colorSpace = THREE.SRGBColorSpace;
  map.wrapS = THREE.RepeatWrapping;
  map.wrapT = THREE.RepeatWrapping;
  map.repeat.set(3, 2);
  map.anisotropy = 4;

  const bump = new THREE.CanvasTexture(bumpCanvas);
  bump.wrapS = THREE.RepeatWrapping;
  bump.wrapT = THREE.RepeatWrapping;
  bump.repeat.set(3, 2);
  bump.anisotropy = 4;

  return { map, bump };
}

export function getSpacecraftMaterials(): SpacecraftMaterialSet {
  if (cachedMaterials !== null) {
    return cachedMaterials;
  }

  const goldMliBump = createGoldMliBumpTexture();
  const solarMap = createSolarArrayTexture();
  const radiatorBump = createRadiatorBumpTexture();
  const panelBump = createPanelSeamBumpTexture();
  const pica = createPicaTileTextures();

  cachedMaterials = {
    whitePaint: new THREE.MeshStandardMaterial({
      color: 0xe6e7ea,
      roughness: 0.44,
      metalness: 0.08,
    }),
    warmWhiteDeck: new THREE.MeshStandardMaterial({
      color: 0xd8d5cc,
      roughness: 0.56,
      metalness: 0.06,
    }),
    goldMli: new THREE.MeshStandardMaterial({
      color: 0xd8a12e,
      roughness: 0.3,
      metalness: 0.92,
      bumpMap: goldMliBump,
      bumpScale: 0.022,
    }),
    titanium: new THREE.MeshStandardMaterial({
      color: 0xa6acb6,
      roughness: 0.32,
      metalness: 0.86,
    }),
    darkTitanium: new THREE.MeshStandardMaterial({
      color: 0x353941,
      roughness: 0.4,
      metalness: 0.78,
    }),
    aluminumPanel: new THREE.MeshStandardMaterial({
      color: 0xbec3ca,
      roughness: 0.36,
      metalness: 0.78,
      bumpMap: panelBump,
      bumpScale: 0.012,
    }),
    blueAnodized: new THREE.MeshStandardMaterial({
      color: 0x3c5878,
      roughness: 0.32,
      metalness: 0.82,
    }),
    nozzleMetal: new THREE.MeshStandardMaterial({
      color: 0x524e4b,
      roughness: 0.34,
      metalness: 0.88,
    }),
    carbonBlack: new THREE.MeshStandardMaterial({
      color: 0x1d2025,
      roughness: 0.68,
      metalness: 0.16,
    }),
    copperGold: new THREE.MeshStandardMaterial({
      color: 0xbb8b44,
      roughness: 0.28,
      metalness: 0.88,
    }),
    solarArray: new THREE.MeshPhysicalMaterial({
      map: solarMap,
      roughness: 0.2,
      metalness: 0.42,
      clearcoat: 0.88,
      clearcoatRoughness: 0.08,
    }),
    radiatorWhite: new THREE.MeshStandardMaterial({
      color: 0xedeff2,
      roughness: 0.28,
      metalness: 0.14,
      bumpMap: radiatorBump,
      bumpScale: 0.008,
    }),
    opticLens: new THREE.MeshPhysicalMaterial({
      color: 0x091422,
      roughness: 0.06,
      metalness: 0.25,
      clearcoat: 1.0,
      clearcoatRoughness: 0.04,
    }),
    accentOrange: new THREE.MeshStandardMaterial({
      color: 0xc84b24,
      roughness: 0.44,
      metalness: 0.14,
    }),
    tankSilver: new THREE.MeshStandardMaterial({
      color: 0xc8b99e,
      roughness: 0.26,
      metalness: 0.88,
    }),
    picaTiles: new THREE.MeshStandardMaterial({
      map: pica.map,
      bumpMap: pica.bump,
      bumpScale: 0.016,
      roughness: 0.72,
      metalness: 0.14,
    }),
    warmComposite: new THREE.MeshStandardMaterial({
      color: 0xc9b38c,
      roughness: 0.54,
      metalness: 0.22,
      bumpMap: pica.bump,
      bumpScale: 0.01,
    }),
  };

  return cachedMaterials;
}
