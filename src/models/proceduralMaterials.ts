import * as THREE from 'three';

function createCanvas(size = 256): [HTMLCanvasElement, CanvasRenderingContext2D] {
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d')!;
  return [canvas, ctx];
}

function makeSeededValue(idx: number): number {
  const x = Math.sin(idx * 12.9898 + 78.233) * 43758.5453;
  return x - Math.floor(x);
}

/**
 * Generates and caches lightweight 256x256 procedural PBR textures & shared materials
 * so we get realistic brushed metals, concrete pipe grain, water staining, and tire treads
 * with zero external texture downloads and minimal 8GB RAM footprint.
 */
export interface SharedMaterialSuite {
  brushedAluminum: THREE.MeshStandardMaterial;
  stainlessSteel: THREE.MeshStandardMaterial;
  industrialOrangePaint: THREE.MeshStandardMaterial;
  darkAnodized: THREE.MeshStandardMaterial;
  rubberTire: THREE.MeshStandardMaterial;
  cameraGlass: THREE.MeshPhysicalMaterial;
  imuHousing: THREE.MeshStandardMaterial;
  esp32Enclosure: THREE.MeshStandardMaterial;
  brassConnector: THREE.MeshStandardMaterial;
  ledEmitter: THREE.MeshStandardMaterial;
  concretePipe: THREE.MeshStandardMaterial;
  steelCollar: THREE.MeshStandardMaterial;
  glowSpriteTexture: THREE.CanvasTexture;
  contactShadowTexture: THREE.CanvasTexture;
}

let cachedSuite: SharedMaterialSuite | null = null;

function createBrushedMetalMaps(): { bumpMap: THREE.CanvasTexture; roughnessMap: THREE.CanvasTexture } {
  const size = 256;
  const [cBump, ctxB] = createCanvas(size);
  const [cRough, ctxR] = createCanvas(size);

  ctxB.fillStyle = '#808080';
  ctxB.fillRect(0, 0, size, size);
  ctxR.fillStyle = '#585858';
  ctxR.fillRect(0, 0, size, size);

  for (let y = 0; y < size; y++) {
    const streak = Math.floor(110 + makeSeededValue(y) * 36);
    ctxB.fillStyle = `rgb(${streak},${streak},${streak})`;
    ctxB.fillRect(0, y, size, 1);

    const rVal = Math.floor(68 + makeSeededValue(y + 500) * 42);
    ctxR.fillStyle = `rgb(${rVal},${rVal},${rVal})`;
    ctxR.fillRect(0, y, size, 1);
  }

  const bumpMap = new THREE.CanvasTexture(cBump);
  bumpMap.wrapS = bumpMap.wrapT = THREE.RepeatWrapping;
  bumpMap.repeat.set(2, 2);

  const roughnessMap = new THREE.CanvasTexture(cRough);
  roughnessMap.wrapS = roughnessMap.wrapT = THREE.RepeatWrapping;
  roughnessMap.repeat.set(2, 2);

  return { bumpMap, roughnessMap };
}

function createConcretePipeMaps(): {
  map: THREE.CanvasTexture;
  bumpMap: THREE.CanvasTexture;
  roughnessMap: THREE.CanvasTexture;
} {
  const size = 256;
  const [cCol, ctxC] = createCanvas(size);
  const [cBump, ctxB] = createCanvas(size);
  const [cRough, ctxR] = createCanvas(size);

  // Base industrial concrete & mineral gray-slate tone
  ctxC.fillStyle = '#3e4752';
  ctxC.fillRect(0, 0, size, size);
  ctxB.fillStyle = '#808080';
  ctxB.fillRect(0, 0, size, size);
  ctxR.fillStyle = '#cccccc';
  ctxR.fillRect(0, 0, size, size);

  // Aggregate speckles & subtle vertical water-flow staining
  for (let i = 0; i < 2400; i++) {
    const x = makeSeededValue(i * 3) * size;
    const y = makeSeededValue(i * 3 + 1) * size;
    const sz = 1 + makeSeededValue(i * 3 + 2) * 3.5;
    const shade = Math.floor(46 + makeSeededValue(i + 900) * 34);
    ctxC.fillStyle = `rgba(${shade},${shade + 4},${shade + 9},0.45)`;
    ctxC.fillRect(x, y, sz, sz);

    const bShade = Math.floor(95 + makeSeededValue(i + 1500) * 65);
    ctxB.fillStyle = `rgba(${bShade},${bShade},${bShade},0.5)`;
    ctxB.fillRect(x, y, sz, sz);
  }

  // Circumferential flow & moisture bands (U along pipe length, V around circumference)
  const grad = ctxC.createLinearGradient(0, 0, 0, size);
  grad.addColorStop(0, 'rgba(18, 24, 30, 0.35)');
  grad.addColorStop(0.2, 'rgba(26, 36, 44, 0.15)');
  grad.addColorStop(0.5, 'rgba(15, 22, 28, 0.42)'); // invert damp water stain
  grad.addColorStop(0.8, 'rgba(26, 36, 44, 0.15)');
  grad.addColorStop(1, 'rgba(18, 24, 30, 0.35)');
  ctxC.fillStyle = grad;
  ctxC.fillRect(0, 0, size, size);

  // Glossy dampness along invert (lower roughness around center V)
  const rGrad = ctxR.createLinearGradient(0, 0, 0, size);
  rGrad.addColorStop(0, '#dcdcdc');
  rGrad.addColorStop(0.38, '#c8c8c8');
  rGrad.addColorStop(0.5, '#787878'); // wetter bottom invert reflects headlights slightly
  rGrad.addColorStop(0.62, '#c8c8c8');
  rGrad.addColorStop(1, '#dcdcdc');
  ctxR.fillStyle = rGrad;
  ctxR.fillRect(0, 0, size, size);

  // Subtle concrete form/joint rings every 128px along U
  ctxC.fillStyle = 'rgba(12, 16, 22, 0.55)';
  ctxC.fillRect(0, 0, 3, size);
  ctxC.fillRect(128, 0, 2, size);
  ctxB.fillStyle = '#252525';
  ctxB.fillRect(0, 0, 3, size);
  ctxB.fillRect(128, 0, 2, size);

  const map = new THREE.CanvasTexture(cCol);
  map.colorSpace = THREE.SRGBColorSpace;
  map.wrapS = map.wrapT = THREE.RepeatWrapping;
  map.repeat.set(8, 1);

  const bumpMap = new THREE.CanvasTexture(cBump);
  bumpMap.wrapS = bumpMap.wrapT = THREE.RepeatWrapping;
  bumpMap.repeat.set(8, 1);

  const roughnessMap = new THREE.CanvasTexture(cRough);
  roughnessMap.wrapS = roughnessMap.wrapT = THREE.RepeatWrapping;
  roughnessMap.repeat.set(8, 1);

  return { map, bumpMap, roughnessMap };
}

function createTireTreadBump(): THREE.CanvasTexture {
  const size = 128;
  const [c, ctx] = createCanvas(size);
  ctx.fillStyle = '#606060';
  ctx.fillRect(0, 0, size, size);

  ctx.fillStyle = '#e0e0e0';
  for (let y = 0; y < size; y += 16) {
    ctx.beginPath();
    ctx.moveTo(0, y);
    ctx.lineTo(size * 0.5, y + 7);
    ctx.lineTo(size, y);
    ctx.lineTo(size, y + 7);
    ctx.lineTo(size * 0.5, y + 14);
    ctx.lineTo(0, y + 7);
    ctx.closePath();
    ctx.fill();
  }

  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(3, 1);
  return tex;
}

function createGlowSpriteTexture(): THREE.CanvasTexture {
  const size = 128;
  const [c, ctx] = createCanvas(size);
  const grad = ctx.createRadialGradient(size / 2, size / 2, 2, size / 2, size / 2, size / 2);
  grad.addColorStop(0, 'rgba(224, 242, 254, 0.95)');
  grad.addColorStop(0.25, 'rgba(186, 230, 253, 0.45)');
  grad.addColorStop(0.6, 'rgba(56, 189, 248, 0.12)');
  grad.addColorStop(1, 'rgba(56, 189, 248, 0.0)');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, size, size);
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

function createContactShadowTexture(): THREE.CanvasTexture {
  const size = 128;
  const [c, ctx] = createCanvas(size);
  const grad = ctx.createRadialGradient(size / 2, size / 2, 8, size / 2, size / 2, size / 2);
  grad.addColorStop(0, 'rgba(0, 0, 0, 0.52)');
  grad.addColorStop(0.55, 'rgba(0, 0, 0, 0.24)');
  grad.addColorStop(1, 'rgba(0, 0, 0, 0.0)');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, size, size);
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

export function getSharedIndustrialMaterials(): SharedMaterialSuite {
  if (cachedSuite) return cachedSuite;

  const metalMaps = createBrushedMetalMaps();
  const concreteMaps = createConcretePipeMaps();
  const tireBump = createTireTreadBump();
  const glowSpriteTexture = createGlowSpriteTexture();
  const contactShadowTexture = createContactShadowTexture();

  cachedSuite = {
    brushedAluminum: new THREE.MeshStandardMaterial({
      color: '#aeb9c6',
      metalness: 0.86,
      roughness: 0.34,
      roughnessMap: metalMaps.roughnessMap,
      bumpMap: metalMaps.bumpMap,
      bumpScale: 0.002,
    }),
    stainlessSteel: new THREE.MeshStandardMaterial({
      color: '#d4dce4',
      metalness: 0.92,
      roughness: 0.22,
      roughnessMap: metalMaps.roughnessMap,
    }),
    industrialOrangePaint: new THREE.MeshStandardMaterial({
      color: '#f59e0b',
      metalness: 0.18,
      roughness: 0.48,
    }),
    darkAnodized: new THREE.MeshStandardMaterial({
      color: '#1b2432',
      metalness: 0.65,
      roughness: 0.42,
    }),
    rubberTire: new THREE.MeshStandardMaterial({
      color: '#181c22',
      metalness: 0.05,
      roughness: 0.88,
      bumpMap: tireBump,
      bumpScale: 0.006,
    }),
    cameraGlass: new THREE.MeshPhysicalMaterial({
      color: '#7dd3fc',
      metalness: 0.05,
      roughness: 0.06,
      transmission: 0.65,
      ior: 1.52,
      thickness: 0.02,
      clearcoat: 1.0,
      clearcoatRoughness: 0.05,
    }),
    imuHousing: new THREE.MeshStandardMaterial({
      color: '#0284c7',
      metalness: 0.72,
      roughness: 0.28,
    }),
    esp32Enclosure: new THREE.MeshStandardMaterial({
      color: '#0f172a',
      metalness: 0.35,
      roughness: 0.55,
    }),
    brassConnector: new THREE.MeshStandardMaterial({
      color: '#d99b26',
      metalness: 0.9,
      roughness: 0.28,
    }),
    ledEmitter: new THREE.MeshStandardMaterial({
      color: '#f8fafc',
      emissive: '#e0f2fe',
      emissiveIntensity: 2.6,
      toneMapped: false,
      roughness: 0.15,
    }),
    concretePipe: new THREE.MeshStandardMaterial({
      map: concreteMaps.map,
      bumpMap: concreteMaps.bumpMap,
      bumpScale: 0.014,
      roughnessMap: concreteMaps.roughnessMap,
      roughness: 0.88,
      metalness: 0.12,
      side: THREE.DoubleSide,
    }),
    steelCollar: new THREE.MeshStandardMaterial({
      color: '#475569',
      metalness: 0.78,
      roughness: 0.38,
      bumpMap: metalMaps.bumpMap,
      bumpScale: 0.002,
    }),
    glowSpriteTexture,
    contactShadowTexture,
  };

  return cachedSuite;
}
