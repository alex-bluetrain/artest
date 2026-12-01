import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { MeshoptDecoder } from 'three/addons/libs/meshopt_decoder.module.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { KTX2Loader } from 'three/addons/loaders/KTX2Loader.js';
import { RectAreaLightUniformsLib } from 'three/addons/lights/RectAreaLightUniformsLib.js';

// Arquitectura: la sesión immersive-ar solo aporta tracking (~20 Hz en ARCore) y su capa queda en negro.
// El living se dibuja en un canvas WebGL normal dentro del dom-overlay, con window.requestAnimationFrame
// (60 Hz). En cada tick el estabilizador da un paso hacia la última pose cruda con el dt real del tick,
// así la cámara se desliza entre poses en vez de saltar a 20 Hz.

const params = new URLSearchParams(location.search);
const num = (k, d) => (params.has(k) ? Number(params.get(k)) : d);

// Pose inicial = cámara de la escena Web de living_room.blend, en coords glTF.
// Blender (-3.3665, -2.4405, 1.8503) mirando (0.9755, 0.0377, -0.217) → glTF (x, z, -y).
// Altura inicial fija en 1.00 m (la cámara del .blend está a 1.85 m).
const SPAWN_POS = new THREE.Vector3(-3.3665, 1.0, 2.4405);
const SPAWN_YAW = Math.atan2(-0.9755, 0.0377); // la cámara three mira hacia -Z
let SPAWN_PITCH = 0;                          // horizontal; solo para la vista previa (sin AR)
// ?cam=x,y,z,yaw°,pitch° fija la vista previa (capturas headless, tools/shot.mjs)
const CAM = params.get('cam')?.split(',').map(Number);
// Zoom por pinch: focal equivalente 35 mm (diagonal 43.27 mm = diagonal del canvas). ?mm= focal inicial.
const FOCAL_MIN = 26, FOCAL_MAX = 260, DIAG_35 = 43.27;
const TAU_ZOOM = 0.08; // s
// Interior del piso (Blender X -3.70..3.34, Y -4.0..0 → glTF z 0..4.0) menos un margen para no atravesar paredes.
const MARGEN = 0.3;
const LIMITE = { xMin: -3.70 + MARGEN, xMax: 3.34 - MARGEN, zMin: 0 + MARGEN, zMax: 4.0 - MARGEN };
// Joystick tipo tanque: Y = avanzar/retroceder, X = girar.
const VELOCIDAD = 1.2;                              // m/s con deflexión total
const GIRO = THREE.MathUtils.degToRad(60);          // rad/s con deflexión total
const ZONA_MUERTA = 0.12;
const TAU_JOY = 0.12;                               // s: suavizado de avance y giro
// Estabilizador (como phone_camera_link/pose.py). ?modo=smooth|gimbal|steadicam|ninguno,
// ?horizonte=1 quita el roll, ?ext=1 extrapola la pose con la velocidad entre las dos últimas.
// En los modos One Euro se puede pisar ?mc= (Hz), ?bp= (Hz por m/s), ?br= (Hz por rad/s).
let MODO = params.get('modo') ?? 'smooth';
let HORIZONTE = params.get('horizonte') === '1';
let EXTRAPOLAR = params.get('ext') === '1';
const D_CUTOFF = 1.0;      // Hz: filtro de la velocidad estimada
const MAX_DT = 0.1;        // s: un hueco más largo se filtra como este, para no saltar
// Si ARCore pierde el tracking (pared lisa, giro rápido) y al recuperarlo corrige de golpe, el salto no
// se muestra: se recentra en la vista actual. Umbral por pose (~33 ms): imposible moviendo el celu de verdad.
const SALTO_M = 0.15, SALTO_RAD = THREE.MathUtils.degToRad(25);
const saltos = []; // registro para diagnóstico: window.__saltos()

const $ = (id) => document.getElementById(id);
const UP = new THREE.Vector3(0, 1, 0);

// ---------- Estabilizadores ----------
const alfa = (cutoff, dt) => 1 / (1 + 1 / (2 * Math.PI * cutoff * dt));

function oneEuro(minCutoff, betaPos, betaRot) {
  const mc = num('mc', minCutoff), bp = num('bp', betaPos), br = num('br', betaRot);
  return {
    p: new THREE.Vector3(), q: new THREE.Quaternion(), v: 0, w: 0,
    reset(p, q) { this.p.copy(p); this.q.copy(q); this.v = 0; this.w = 0; },
    step(p, q, dt) {
      const a = alfa(D_CUTOFF, dt);
      this.v += a * (this.p.distanceTo(p) / dt - this.v);
      this.w += a * (this.q.angleTo(q) / dt - this.w);
      this.p.lerp(p, alfa(mc + bp * this.v, dt));
      this.q.slerp(q, alfa(mc / Math.sqrt(this.zoom) + br * this.w, dt)); // más zoom, rotación más quieta
    },
    zoom: 1,
  };
}
// Dos low-pass en serie: la cámara tiene peso y arranca/frena con inercia.
function pesado(segundos) {
  return {
    p: new THREE.Vector3(), q: new THREE.Quaternion(), p0: new THREE.Vector3(), q0: new THREE.Quaternion(),
    reset(p, q) { this.p0.copy(p); this.p.copy(p); this.q0.copy(q); this.q.copy(q); },
    step(p, q, dt) {
      const a = 1 - Math.exp(-dt / segundos);
      this.p0.lerp(p, a); this.p.lerp(this.p0, a);
      this.q0.slerp(q, a); this.q.slerp(this.q0, a);
    },
  };
}
// Custom: One Euro con corte mínimo separado para posición y rotación, + inercia opcional (2 low-pass
// en serie, como steadicam) a la salida. Los sliders cambian CUSTOM en vivo. URL: ?cmcp= &cbp= &cmcr= &cbr= &cdc= &cpes=
const CUSTOM = { mcp: num('cmcp', 2.0), bp: num('cbp', 10), mcr: num('cmcr', 2.0), br: num('cbr', 4), dc: num('cdc', D_CUTOFF), pes: num('cpes', 0) };
function custom() {
  return {
    p: new THREE.Vector3(), q: new THREE.Quaternion(), ep: new THREE.Vector3(), eq: new THREE.Quaternion(),
    p0: new THREE.Vector3(), q0: new THREE.Quaternion(), v: 0, w: 0, zoom: 1,
    reset(p, q) { for (const x of [this.p, this.ep, this.p0]) x.copy(p); for (const x of [this.q, this.eq, this.q0]) x.copy(q); this.v = 0; this.w = 0; },
    step(p, q, dt) {
      const c = CUSTOM, a = alfa(c.dc, dt);
      this.v += a * (this.ep.distanceTo(p) / dt - this.v);
      this.w += a * (this.eq.angleTo(q) / dt - this.w);
      this.ep.lerp(p, alfa(c.mcp + c.bp * this.v, dt));
      this.eq.slerp(q, alfa(c.mcr / Math.sqrt(this.zoom) + c.br * this.w, dt));
      const k = c.pes > 0 ? 1 - Math.exp(-dt / c.pes) : 1;
      this.p0.lerp(this.ep, k); this.p.lerp(this.p0, k);
      this.q0.slerp(this.eq, k); this.q.slerp(this.q0, k);
    },
  };
}
const MODOS = {
  custom,
  smooth: () => oneEuro(2.0, 10, 4),        // saca el temblor, casi sin retraso
  gimbal: () => oneEuro(0.4, 4, 1.5),       // movimientos lentos muy quietos; se nota retraso
  steadicam: () => pesado(0.12),            // inercia visible
  ninguno: () => ({ p: new THREE.Vector3(), q: new THREE.Quaternion(), reset(p, q) { this.p.copy(p); this.q.copy(q); }, step(p, q) { this.reset(p, q); } }),
};
if (!MODOS[MODO]) MODO = 'smooth';
let est = MODOS[MODO]();

// ---------- Escena (canvas normal dentro del dom-overlay) ----------
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.setSize(innerWidth, innerHeight);
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = params.get('tm') === 'agx' ? THREE.AgXToneMapping : THREE.NeutralToneMapping; // Neutral respeta los colores saturados (AgX volvía oliva/crema el amarillo); ?tm=agx compara
const SOMBRA = params.get('sombra') === '1';       // sombra real del plafón frontal (cubemap: 6 pasadas, cara en el celu)
if (SOMBRA) { renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFSoftShadowMap; }
$('ui').prepend(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x1a1d22);
const camera = new THREE.PerspectiveCamera(70, innerWidth / innerHeight, 0.05, 50);
camera.rotation.order = 'YXZ';

// vista: dónde está y hacia dónde mira el usuario en el living (vale con y sin AR)
const vista = { pos: SPAWN_POS.clone(), yaw: SPAWN_YAW };
if (CAM) { vista.pos.set(CAM[0], CAM[1], CAM[2]); vista.yaw = THREE.MathUtils.degToRad(CAM[3]); SPAWN_PITCH = THREE.MathUtils.degToRad(CAM[4] ?? 0); }
// base: posición + yaw del espacio local de XR dentro del living
const base = { pos: new THREE.Vector3(), yaw: 0 };

const cargador = new GLTFLoader().setMeshoptDecoder(MeshoptDecoder);
// Texturas KTX2 ETC1S (misma pinta que WebP, 1/3 de memoria de GPU). ?tex=webp o ?tex=ktx2 para comparar.
const TEX = params.get('tex') ?? 'etc1s';
if (TEX !== 'webp') {
  const ktx2 = new KTX2Loader().setTranscoderPath('./node_modules/three/examples/jsm/libs/basis/').detectSupport(renderer);
  window.__ktxFmt = Object.entries(ktx2.workerConfig).filter(([k, v]) => v && k.endsWith('Supported')).map(([k]) => k.replace('Supported', ''));
  cargador.setKTX2Loader(ktx2);
}
// ---------- Living PBR con luces en tiempo real ----------
// Luces tomadas del .blend (coords glTF).
// Difusores: x 1.14–1.54 (frente, sobre los monitores) y x −2.36…−1.96 (atrás), z 1.8–2.2.
// La luz "Luz_Plafon" del .blend está en (−1.196, 1.84, 3.505), fuera de los dos difusores;
// la del frente se pone debajo de su difusor.
const PLAFONES = {
  frente: { pos: [1.34, 2.55, 2.0], W: 12, difusor: (x) => x > -0.3 },  // 12 W (el .blend tiene 18; bajado a ojo)
  atras: { pos: [-2.16, 2.55, 2.0], W: 9, difusor: (x) => x <= -0.3 },
};
const COLOR_PLAFON = [1.0, 0.75, 0.5]; // blanco cálido (~3800 K, lineal); en el .blend era blanco puro
const TUBOS_LED = [ // esquineros RGB: tubo vertical en x 3.27, emisión 50
  { color: [1.0, 0.0, 0.75], z: 0.33 },
  { color: [0.0, 0.9, 1.0], z: 3.646 },
];
const AMBIENTE = num('amb', 0.1);   // RoomEnvironment suave (relleno + reflejos); ?amb=0 lo apaga
const PR_REAL = num('pr', Math.min(devicePixelRatio, 2));
const VIDRIO = /vidrio|glass|acrylic|fep/i;
// ?plafones=frente,atras elige cuáles se prenden (luz + difusor); por defecto el de frente (sobre los monitores); ?plafones=0 apaga todos
const PLAFONES_ON = (params.get('plafones') ?? 'frente').split(',').filter((k) => k in PLAFONES);
// Tubo LED del Robust (asset 3d-assets/tubo-led-robust): difusor en Blender x 0.029–1.185, y −0.297–−0.277, z 1.543–1.560 (tornillo del soporte a 60 mm del borde del aéreo).
// La luz cubre solo el tramo visible entre soportes (caras internas x 0.077–1.137) y va 1 mm debajo de su base
// (z 1.5404): si entra en los soportes los ilumina desde adentro.
// Intensidad base = emisión 21 del .blend / π, ×40 a ojo (con ×1 casi no iluminaba); ?robust= cambia el factor, 0 la apaga.
const ROBUST = { pos: [0.607, 1.539, 0.287], ancho: 1.060, alto: 0.02, color: [1.0, 0.55, 0.2], intensidad: 21 / Math.PI };
const ROBUST_K = num('robust', 40);
const LEDS_ON = params.get('leds') !== '0';         // tubos rosa/cian prendidos por defecto; ?leds=0 apaga luz y tubo

// Luces puntuales en vez de RectAreaLight: en el celu cuestan menos (ver PERFORMANCE.md).
function armarLuces() {
  const g = new THREE.Group();
  for (const p of PLAFONES_ON.map((k) => PLAFONES[k])) { // E = I/d² ≈ la del area light de P W a distancia d → I = P/π
    const l = new THREE.PointLight(new THREE.Color().setRGB(...COLOR_PLAFON, THREE.LinearSRGBColorSpace), p.W / Math.PI, 0, 2);
    l.position.fromArray(p.pos);
    if (SOMBRA) { l.castShadow = true; l.shadow.mapSize.set(2048, 2048); l.shadow.camera.near = 0.1; l.shadow.camera.far = 8; l.shadow.bias = -0.0003; l.shadow.normalBias = 0.005; }
    g.add(l);
  }
  for (const t of LEDS_ON ? TUBOS_LED : []) { // el tubo ya es emisivo; alcance ?ledr= en m (0 = sin límite)
    const l = new THREE.PointLight(new THREE.Color().setRGB(...t.color, THREE.LinearSRGBColorSpace), 3 * 50 * 0.03 * 1.43, num('ledr', 0), 2);
    l.position.set(3.15, 0.785, t.z);
    g.add(l);
  }
  if (ROBUST_K > 0) { // RectAreaLight: franja pareja sobre el tablero, como la tira real (sin sombras)
    RectAreaLightUniformsLib.init();
    const r = ROBUST, l = new THREE.RectAreaLight(new THREE.Color().setRGB(...r.color, THREE.LinearSRGBColorSpace), r.intensidad * ROBUST_K, r.ancho, r.alto);
    l.position.fromArray(r.pos);
    l.lookAt(r.pos[0], 0, r.pos[2]); // emite hacia abajo
    g.add(l);
  }
  return g;
}

// Divide la malla en dos grupos: los triángulos cuyo centro (en coords de mundo) cumple apagar() usan una copia
// del material sin emisión.
function apagarTriangulos(o, apagar) {
  const g = o.geometry, pos = g.attributes.position;
  const idx = g.index ? Array.from(g.index.array) : [...Array(pos.count).keys()];
  const v = new THREE.Vector3(), c = new THREE.Vector3(), on = [], off = [];
  for (let i = 0; i < idx.length; i += 3) {
    c.set(0, 0, 0);
    for (let j = 0; j < 3; j++) c.add(v.fromBufferAttribute(pos, idx[i + j]).applyMatrix4(o.matrixWorld));
    (apagar(c.divideScalar(3)) ? off : on).push(idx[i], idx[i + 1], idx[i + 2]);
  }
  if (!off.length) return;
  const m = o.material, mOff = m.clone(); mOff.emissiveIntensity = 0;
  g.setIndex([...on, ...off]); g.clearGroups();
  g.addGroup(0, on.length, 0); g.addGroup(on.length, off.length, 1);
  o.material = [m, mOff];
  (window.__apagados ??= []).push(`${o.name} ${off.length / 3}/${idx.length / 3} tris`);
}

cargador.load(TEX === 'webp' ? './living_room_pbr.glb' : `./living_room_pbr_${TEX}.glb`, (gltf) => {
  gltf.scene.updateMatrixWorld(true);
  gltf.scene.traverse((o) => {
    if (!o.isMesh) return;
    let m = o.material;
    if (m.isMeshPhysicalMaterial) { // transmisión/clearcoat cuestan mucho en el celu: se pasa a Standard
      const s = new THREE.MeshStandardMaterial().copy(m);
      s.name = m.name;
      if (m.transmission > 0) s.opacity = 1 - 0.85 * m.transmission;
      m.dispose();
      m = o.material = s;
    }
    const vidrio = VIDRIO.test(m.name) || m.opacity < 1;
    // difusor del plafón y tubos LED: el optimizador fusiona materiales y pierde el nombre → se reconoce por estar emisivo en el techo
    const caja = m.emissiveIntensity > 0 && new THREE.Box3().setFromObject(o);
    // tubos esquineros: emisivos verticales en la pared derecha (x ≈ 3.27)
    if (caja && caja.min.y > 2.5) { // los dos difusores son una sola malla: se apagan los triángulos de los plafones apagados
      const prendido = (x) => PLAFONES_ON.some((k) => PLAFONES[k].difusor(x));
      apagarTriangulos(o, (c) => !prendido(c.x));
    } else if (caja && !LEDS_ON && caja.min.x > 3.1 && caja.max.y - caja.min.y > 0.5) {
      m = o.material = m.clone(); m.emissiveIntensity = 0; (window.__apagados ??= []).push(o.name);
    }
    if (SOMBRA && !vidrio) { // lo que está sobre la luz (plafón, techo) no proyecta; el resto proyecta y recibe
      const bb = new THREE.Box3().setFromObject(o);
      o.castShadow = bb.min.y < 2.4; o.receiveShadow = true;
    }
    if (vidrio) Object.assign(m, { transparent: true, opacity: Math.min(m.opacity, 0.2), depthWrite: false });
  });
  scene.add(gltf.scene, armarLuces());
  // vidrio negro translúcido en el hueco de 1 cm detrás de los paneles perforados: en la realidad por los agujeros casi no llega luz a la pared
  // (en Blender: x 0.057–1.157, z 1.081–1.576, y −0.055 → en three.js z = 0.055). ?vidrio= opacidad (0 = sin vidrio)
  const VIDRIO_OP = num('vidrio', 0.5);
  if (VIDRIO_OP > 0) {
    const v = new THREE.Mesh(new THREE.PlaneGeometry(1.100, 0.495),
      new THREE.MeshBasicMaterial({ color: 0x000000, transparent: true, opacity: VIDRIO_OP, depthWrite: false }));
    v.position.set(0.607, 1.3285, 0.055);
    scene.add(v);
  }
  if (AMBIENTE > 0) {
    scene.environment = new THREE.PMREMGenerator(renderer).fromScene(new RoomEnvironment(), 0.04).texture;
    scene.environmentIntensity = AMBIENTE;
  }
  renderer.setPixelRatio(PR_REAL);
  renderer.setSize(innerWidth, innerHeight);
  $('joy').hidden = false; $('altura').hidden = false; $('strafe').hidden = false; $('estab').hidden = false;
});

// ---------- Sesión AR: solo tracking ----------
// WebXR exige activación del usuario; en touch la da pointerup/click (no pointerdown), así que se escuchan esos.
const cruda = {
  hay: false, calibrar: false,
  p: new THREE.Vector3(), q: new THREE.Quaternion(), t: 0,
  pp: new THREE.Vector3(), pq: new THREE.Quaternion(), pt: 0,   // la anterior, para extrapolar
};
let sesion = null, refEspacio = null, xrGl = null, abriendo = false, arSoportado = false;
navigator.xr?.isSessionSupported('immersive-ar').then((ok) => { arSoportado = ok; });

async function abrirAR() {
  if (!arSoportado || abriendo || sesion) return;
  abriendo = true;
  try {
    const s = await navigator.xr.requestSession('immersive-ar', {
      optionalFeatures: ['dom-overlay'],
      domOverlay: { root: $('ui') },
    });
    if (!xrGl) xrGl = document.createElement('canvas').getContext('webgl2', { xrCompatible: true, antialias: false, alpha: false });
    s.updateRenderState({ baseLayer: new XRWebGLLayer(s, xrGl, { antialias: false, depth: false, framebufferScaleFactor: 0.2 }) });
    refEspacio = await s.requestReferenceSpace('local');
    refEspacio.addEventListener('reset', () => { // ARCore movió el origen: recentrar sin salto
      saltos.push({ t: +(performance.now() / 1000).toFixed(2), motivo: 'reset' });
      cruda.calibrar = true;
    });
    cruda.hay = false;
    cruda.calibrar = true;
    s.addEventListener('end', () => { sesion = null; soltarStick({ pointerId: joyId }); soltarBarra({ pointerId: barraId }); vistaPrevia(); });
    sesion = s;
    s.requestAnimationFrame(enFrameXR);
  } catch (err) {
    console.warn('AR no disponible:', err);
  } finally {
    abriendo = false;
  }
}
for (const ev of ['pointerup', 'click']) document.addEventListener(ev, abrirAR, true);

const _m = new THREE.Matrix4(), _s = new THREE.Vector3();
function enFrameXR(t, frame) {
  const s = frame.session;
  s.requestAnimationFrame(enFrameXR);
  xrGl.bindFramebuffer(xrGl.FRAMEBUFFER, s.renderState.baseLayer.framebuffer);
  xrGl.clearColor(0, 0, 0, 1);
  xrGl.clear(xrGl.COLOR_BUFFER_BIT);
  medir(fpsXR);
  const vp = frame.getViewerPose(refEspacio);
  if (!vp) return;
  cruda.pp.copy(cruda.p); cruda.pq.copy(cruda.q); cruda.pt = cruda.t;
  _m.fromArray(vp.transform.matrix).decompose(cruda.p, cruda.q, _s);
  if (HORIZONTE) nivelar(cruda.q);
  cruda.t = performance.now() / 1000;
  if (!cruda.hay) { cruda.pp.copy(cruda.p); cruda.pq.copy(cruda.q); cruda.pt = cruda.t; cruda.emulada = vp.emulatedPosition; }
  else {
    const dp = cruda.p.distanceTo(cruda.pp), dq = cruda.q.angleTo(cruda.pq);
    const emulada = vp.emulatedPosition;
    if (dp > SALTO_M || dq > SALTO_RAD || emulada !== cruda.emulada) {
      saltos.push({ t: +cruda.t.toFixed(2), cm: Math.round(dp * 100), grados: Math.round(THREE.MathUtils.radToDeg(dq)), emulada, motivo: dp > SALTO_M || dq > SALTO_RAD ? 'salto' : 'tracking' });
      if (saltos.length > 50) saltos.shift();
      if (dp > SALTO_M || dq > SALTO_RAD) cruda.calibrar = true;
    }
    cruda.emulada = emulada;
  }
  cruda.hay = true;
}

// Altura base de la vista (m sobre el piso); el slider la mueve sin salto, también dentro de AR. ?altura=
let altura = num('altura', CAM ? CAM[1] : SPAWN_POS.y);
const alturaIn = $('alturaIn');
function ponerAltura(h) {
  const d = h - altura;
  altura = h;
  vista.pos.y += d;
  base.pos.y += d;
  alturaIn.value = h;
  $('alturaTxt').textContent = h.toFixed(2) + ' m';
}
alturaIn.addEventListener('input', () => ponerAltura(+alturaIn.value));
vista.pos.y = altura; alturaIn.value = altura; $('alturaTxt').textContent = altura.toFixed(2) + ' m';
function vistaPrevia() {
  vista.pos.y = altura;
}

// ---------- Joystick (abajo a la derecha) ----------
const joy = $('joy'), perilla = $('perilla');
const stick = new THREE.Vector2(); // x: derecha, y: adelante; módulo ≤ 1
let joyId = null;

function moverStick(e) {
  const r = joy.getBoundingClientRect();
  const radio = r.width / 2;
  stick.set(e.clientX - (r.left + radio), (r.top + radio) - e.clientY).divideScalar(radio);
  if (stick.length() > 1) stick.normalize();
  perilla.style.transform = `translate(${stick.x * radio}px, ${-stick.y * radio}px)`;
}
function soltarStick(e) {
  if (e.pointerId !== joyId) return;
  joyId = null;
  stick.set(0, 0);
  perilla.style.transform = '';
}
joy.addEventListener('pointerdown', (e) => {
  if (joyId !== null) return;
  joyId = e.pointerId;
  joy.setPointerCapture(e.pointerId);
  moverStick(e);
});
joy.addEventListener('pointermove', (e) => { if (e.pointerId === joyId) moverStick(e); });
joy.addEventListener('pointerup', soltarStick);
joy.addEventListener('pointercancel', soltarStick);

// ---------- Strafe (slider horizontal sobre el joystick; vuelve al centro al soltar) ----------
const barra = $('strafe'), barraPerilla = $('strafePerilla');
let lateral = 0, barraId = null; // -1 izquierda … 1 derecha
function moverBarra(e) {
  const r = barra.getBoundingClientRect(), recorrido = (r.width - r.height) / 2;
  lateral = THREE.MathUtils.clamp((e.clientX - (r.left + r.width / 2)) / recorrido, -1, 1);
  barraPerilla.style.transform = `translateX(${lateral * recorrido}px)`;
}
function soltarBarra(e) {
  if (e.pointerId !== barraId) return;
  barraId = null; lateral = 0; barraPerilla.style.transform = '';
}
barra.addEventListener('pointerdown', (e) => {
  if (barraId !== null) return;
  barraId = e.pointerId;
  barra.setPointerCapture(e.pointerId);
  moverBarra(e);
});
barra.addEventListener('pointermove', (e) => { if (e.pointerId === barraId) moverBarra(e); });
barra.addEventListener('pointerup', soltarBarra);
barra.addEventListener('pointercancel', soltarBarra);

// ---------- Zoom (pinch con dos dedos fuera del joystick y del botón; doble tap = 26 mm) ----------
const zoom = { mm: THREE.MathUtils.clamp(num('mm', FOCAL_MIN), FOCAL_MIN, FOCAL_MAX), obj: 0, d0: 0, mm0: 0, tapT: 0, tapX: 0, tapY: 0 };
zoom.obj = zoom.mm;
const dedos = new Map(); // pointerId → {x, y}
const indicador = $('zoom');
let tIndicador = 0;
function mostrarZoom() {
  indicador.textContent = `${Math.round(zoom.mm)} mm · ${(zoom.mm / FOCAL_MIN).toFixed(1)}x`;
  indicador.style.opacity = 1;
  clearTimeout(tIndicador);
  tIndicador = setTimeout(() => { indicador.style.opacity = 0; }, 1500);
}
const distDedos = () => { const [a, b] = [...dedos.values()]; return Math.hypot(a.x - b.x, a.y - b.y); };
document.addEventListener('pointerdown', (e) => {
  if (e.target.closest('#joy, #altura, #strafe, #estab')) return;
  dedos.set(e.pointerId, { x: e.clientX, y: e.clientY });
  if (dedos.size === 2) { zoom.d0 = distDedos(); zoom.mm0 = zoom.obj; }
  if (dedos.size === 1) {
    if (e.timeStamp - zoom.tapT < 300 && Math.hypot(e.clientX - zoom.tapX, e.clientY - zoom.tapY) < 40) {
      zoom.obj = FOCAL_MIN; zoom.tapT = 0; mostrarZoom();
    } else Object.assign(zoom, { tapT: e.timeStamp, tapX: e.clientX, tapY: e.clientY });
  }
});
document.addEventListener('pointermove', (e) => {
  if (!dedos.has(e.pointerId)) return;
  dedos.set(e.pointerId, { x: e.clientX, y: e.clientY });
  if (dedos.size !== 2 || zoom.d0 < 1) return;
  zoom.obj = THREE.MathUtils.clamp(zoom.mm0 * distDedos() / zoom.d0, FOCAL_MIN, FOCAL_MAX);
  zoom.tapT = 0;
  mostrarZoom();
});
for (const ev of ['pointerup', 'pointercancel']) document.addEventListener(ev, (e) => {
  if (!dedos.delete(e.pointerId)) return;
  if (dedos.size === 2) { zoom.d0 = distDedos(); zoom.mm0 = zoom.obj; } // con 3 dedos, sigue con los que quedan
});
// FOV vertical a partir de la focal: la diagonal de 43.27 mm se reparte sobre la diagonal del canvas.
function aplicarZoom(dt) {
  zoom.mm = Math.exp(Math.log(zoom.mm) + (Math.log(zoom.obj) - Math.log(zoom.mm)) * (1 - Math.exp(-dt / TAU_ZOOM)));
  const w = innerWidth, h = innerHeight;
  const fov = THREE.MathUtils.radToDeg(2 * Math.atan((DIAG_35 / 2) * (h / Math.hypot(w, h)) / zoom.mm));
  if (Math.abs(fov - camera.fov) > 1e-4 || camera.aspect !== w / h) {
    camera.fov = fov; camera.aspect = w / h; camera.updateProjectionMatrix();
  }
  est.zoom = zoom.mm / FOCAL_MIN;
}
// ---------- Selector de estabilización (arriba a la izquierda; queda en la URL al recargar) ----------
const NOMBRES = { smooth: 'Smooth', gimbal: 'Gimbal', steadicam: 'Steadicam', ninguno: 'Ninguno', custom: 'Custom' };
// [clave, etiqueta, min, max, paso, unidad, parámetro URL]
// Escala logarítmica: cada tramo igual del slider multiplica el valor por lo mismo.
// cero=true: la punta izquierda vale 0 (apagado).
const SLIDERS = [
  ['mcp', 'Corte mín. posición', 0.05, 10, false, 'Hz', 'cmcp'],
  ['bp', 'Beta posición', 0.1, 40, true, '', 'cbp'],
  ['mcr', 'Corte mín. rotación', 0.05, 10, false, 'Hz', 'cmcr'],
  ['br', 'Beta rotación', 0.05, 20, true, '', 'cbr'],
  ['dc', 'Corte de velocidad', 0.1, 5, false, 'Hz', 'cdc'],
  ['pes', 'Inercia', 0.005, 0.3, true, 's', 'cpes'],
];
const PASOS = 1000;
const redondear = (v) => +v.toPrecision(v < 1 ? 2 : 3);
for (const [k, etiqueta, lo, hi, cero, unidad] of SLIDERS) {
  const l = document.createElement('label');
  l.innerHTML = `${etiqueta} <span></span><input type="range" min="0" max="${PASOS}" step="1">`;
  const input = l.querySelector('input'), valor = l.querySelector('span');
  const t0 = cero ? 1 / PASOS : 0; // con cero, el primer paso queda para el 0
  const aValor = (i) => (cero && i == 0) ? 0 : redondear(lo * (hi / lo) ** ((i / PASOS - t0) / (1 - t0)));
  const aPos = (v) => (cero && v <= 0) ? 0 : Math.round((t0 + (1 - t0) * Math.log(Math.min(Math.max(v, lo), hi) / lo) / Math.log(hi / lo)) * PASOS);
  const mostrar = () => { valor.textContent = CUSTOM[k] + (unidad ? ' ' + unidad : ''); };
  input.value = aPos(CUSTOM[k]); mostrar();
  input.addEventListener('input', () => { CUSTOM[k] = aValor(+input.value); mostrar(); pintarEstab(); });
  $('custom').append(l);
}
function pintarEstab() {
  $('estabBtn').textContent = NOMBRES[MODO] + (HORIZONTE ? ' +H' : '') + (EXTRAPOLAR ? ' +E' : '') + ' ▾';
  for (const b of $('estabOpc').children) {
    b.classList.toggle('on', b.dataset.modo ? b.dataset.modo === MODO : b.dataset.flag === 'horizonte' ? HORIZONTE : EXTRAPOLAR);
  }
  const u = new URL(location.href);
  u.searchParams.set('modo', MODO);
  HORIZONTE ? u.searchParams.set('horizonte', '1') : u.searchParams.delete('horizonte');
  EXTRAPOLAR ? u.searchParams.set('ext', '1') : u.searchParams.delete('ext');
  for (const [k, , , , , , q] of SLIDERS) MODO === 'custom' ? u.searchParams.set(q, CUSTOM[k]) : u.searchParams.delete(q);
  $('custom').hidden = MODO !== 'custom' || $('estabOpc').hidden;
  history.replaceState(null, '', u);
}
$('estabBtn').addEventListener('click', () => { $('estabOpc').hidden = !$('estabOpc').hidden; pintarEstab(); });
$('estabOpc').addEventListener('click', (e) => {
  const b = e.target.closest('button');
  if (!b) return;
  if (b.dataset.modo && b.dataset.modo !== MODO) {
    const nuevo = MODOS[b.dataset.modo]();
    nuevo.reset(est.p, est.q); // arranca donde está la vista: sin salto
    if ('zoom' in nuevo) nuevo.zoom = est.zoom ?? 1;
    est = nuevo; MODO = b.dataset.modo;
  } else if (b.dataset.flag === 'horizonte') HORIZONTE = !HORIZONTE;
  else if (b.dataset.flag === 'ext') EXTRAPOLAR = !EXTRAPOLAR;
  pintarEstab();
});
pintarEstab();
window.__saltos = () => saltos;
window.__zoom = () => ({ mm: zoom.mm, obj: zoom.obj, fov: camera.fov, dedos: dedos.size, stick: stick.toArray(), lateral });

const zonaMuerta = (v) => Math.sign(v) * Math.max(Math.abs(v) - ZONA_MUERTA, 0) / (1 - ZONA_MUERTA);

// ---------- Utilidades de pose ----------
const _f = new THREE.Vector3(), ORIGEN = new THREE.Vector3();
// Yaw de una rotación (de su -Z proyectado al piso; si mira casi vertical, del "arriba" del celu)
function yawDe(q) {
  _f.set(0, 0, -1).applyQuaternion(q);
  if (Math.abs(_f.y) > 0.95) _f.set(0, 1, 0).applyQuaternion(q);
  return Math.atan2(-_f.x, -_f.z);
}
// Misma dirección de vista sin roll; mirando casi vertical el horizonte no está definido y no se toca.
function nivelar(q) {
  _f.set(0, 0, -1).applyQuaternion(q);
  if (Math.hypot(_f.x, _f.z) < 0.05) return;
  q.setFromRotationMatrix(_m.lookAt(ORIGEN, _f, UP));
}
// punto del espacio local XR → living
const aLiving = (p, out) => out.copy(p).applyAxisAngle(UP, base.yaw).add(base.pos);

// fps medidos (ventana de 2 s), leíbles por CDP: window.__fps
const fpsPantalla = [], fpsXR = [];
function medir(arr) {
  const t = performance.now();
  arr.push(t);
  while (arr[0] < t - 2000) arr.shift();
}

// Métricas de render leíbles por CDP: window.__perf(). GPU ms con EXT_disjoint_timer_query_webgl2 (si existe).
const gl = renderer.getContext();
const extT = gl.getExtension('EXT_disjoint_timer_query_webgl2');
const gpu = { pend: [], ms: [] }, info = { calls: 0, triangles: 0 };
function gpuInicio() {
  if (!extT || gpu.pend.length > 3) return null;
  const q = gl.createQuery(); gl.beginQuery(extT.TIME_ELAPSED_EXT, q); return q;
}
function gpuFin(q) {
  if (q) { gl.endQuery(extT.TIME_ELAPSED_EXT); gpu.pend.push(q); }
  while (gpu.pend.length && gl.getQueryParameter(gpu.pend[0], gl.QUERY_RESULT_AVAILABLE)) {
    const q0 = gpu.pend.shift();
    if (!gl.getParameter(extT.GPU_DISJOINT_EXT)) gpu.ms.push(gl.getQueryParameter(q0, gl.QUERY_RESULT) / 1e6);
    gl.deleteQuery(q0);
    if (gpu.ms.length > 120) gpu.ms.shift();
  }
}
function memTexturas() {
  let b = 0; const vistas = new Set(); // por imagen: varias Texture pueden compartir la misma
  scene.traverse((o) => {
    if (!o.material) return;
    for (const m of [o.material].flat()) for (const k in m) {
      const t = m[k];
      if (!t?.isTexture || !t.image || vistas.has(t.image)) continue;
      vistas.add(t.image);
      // comprimidas (KTX2 transcodificado a ASTC/ETC2/BC): bytes reales de cada mip; si no, RGBA8 + mips
      b += t.isCompressedTexture ? t.mipmaps.reduce((s, mm) => s + mm.data.byteLength, 0)
        : (t.image.width || 0) * (t.image.height || 0) * 4 * (t.generateMipmaps ? 4 / 3 : 1);
    }
  });
  return { n: vistas.size, MB: +(b / 2 ** 20).toFixed(1) };
}
window.__perf = () => {
  const ms = [...gpu.ms].sort((a, b) => a - b);
  let mallas = 0, mats = new Set();
  scene.traverse((o) => { if (o.isMesh && o.visible) { mallas++; mats.add(o.material); } });
  return {
    overlay: fpsPantalla.length / 2, xr: fpsXR.length / 2, sesion: !!sesion,
    gpuMs: ms.length ? { p50: +ms[ms.length >> 1].toFixed(2), p95: +ms[Math.floor(ms.length * 0.95)].toFixed(2) } : (extT ? 'sin datos' : 'sin extensión'),
    calls: info.calls, tris: info.triangles, mallas, materiales: mats.size,
    texturas: memTexturas(), formatoKTX: window.__ktxFmt ?? null, pixelRatio: renderer.getPixelRatio(), canvas: [renderer.domElement.width, renderer.domElement.height],
  };
};
// Sin timer queries en el celu: costo por frame = N renders seguidos, cada uno esperado con readPixels
// (bloquea hasta que la GPU termina). Mide lo mismo que se dibuja, sin el tope de 60 fps del vsync.
window.__bench = (n = 60) => {
  const gl = renderer.getContext(), px = new Uint8Array(4), ms = [];
  renderer.render(scene, camera); gl.readPixels(0, 0, 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, px);
  for (let i = 0; i < n; i++) {
    const t = performance.now();
    renderer.render(scene, camera);
    gl.readPixels(0, 0, 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, px);
    ms.push(performance.now() - t);
  }
  ms.sort((a, b) => a - b);
  return { p50: +ms[n >> 1].toFixed(2), p95: +ms[Math.floor(n * 0.95)].toFixed(2) };
};
// contador arriba a la derecha (pantalla; en AR también poses/s de ARCore)
setInterval(() => {
  $('fps').textContent = (fpsPantalla.length / 2).toFixed(0) + ' fps' + (sesion ? ' · XR ' + (fpsXR.length / 2).toFixed(0) : '');
}, 500);
window.__fps = () => ({ overlay: fpsPantalla.length / 2, xr: fpsXR.length / 2, sesion: !!sesion, pose: cruda.hay });

// ---------- Loop a 60 Hz (window.requestAnimationFrame) ----------
let avance = 0, giro = 0, paso = 0, tAnterior = null;
const objP = new THREE.Vector3(), objQ = new THREE.Quaternion(), _v = new THREE.Vector3(), _q = new THREE.Quaternion();

renderer.setAnimationLoop((t) => {
  medir(fpsPantalla);
  const dt = tAnterior === null ? 1 / 60 : Math.min(Math.max((t - tAnterior) / 1000, 1e-3), MAX_DT);
  tAnterior = t;
  const k = 1 - Math.exp(-dt / TAU_JOY);
  avance += (zonaMuerta(stick.y) * VELOCIDAD - avance) * k;
  giro += (-zonaMuerta(stick.x) * GIRO - giro) * k; // derecha = yaw negativo
  paso += (zonaMuerta(lateral) * VELOCIDAD - paso) * k;

  aplicarZoom(dt);
  const ar = sesion && cruda.hay;
  if (ar) {
    if (cruda.calibrar) {
      // sin salto: la pose actual del celu (posición + yaw, nivelada) pasa a ser la vista previa
      cruda.calibrar = false;
      base.yaw = vista.yaw - yawDe(cruda.q);
      base.pos.copy(vista.pos).sub(_v.copy(cruda.p).applyAxisAngle(UP, base.yaw));
      est.reset(cruda.p, cruda.q);
    }
    objP.copy(cruda.p); objQ.copy(cruda.q);
    if (EXTRAPOLAR && cruda.t > cruda.pt) {
      // adelanta la pose lo que pasó desde que llegó (máx. un intervalo entre poses)
      const f = 1 + Math.min((performance.now() / 1000 - cruda.t) / (cruda.t - cruda.pt), 1);
      objP.lerpVectors(cruda.pp, cruda.p, f);
      objQ.copy(cruda.pq).slerp(cruda.q, f);
    }
    est.step(objP, objQ, dt);
    // giro: rota el living alrededor de la posición actual del usuario
    aLiving(est.p, vista.pos);
    base.yaw += giro * dt;
    base.pos.copy(vista.pos).sub(_v.copy(est.p).applyAxisAngle(UP, base.yaw));
    vista.yaw = base.yaw + yawDe(est.q);
  } else {
    vista.yaw += giro * dt;
  }

  // avance según hacia dónde mira (plano horizontal) + límites del living
  // (también frena si caminás físicamente contra una pared)
  _v.set(-Math.sin(vista.yaw) * avance + Math.cos(vista.yaw) * paso, 0, -Math.cos(vista.yaw) * avance - Math.sin(vista.yaw) * paso).multiplyScalar(dt);
  _v.x = THREE.MathUtils.clamp(vista.pos.x + _v.x, LIMITE.xMin, LIMITE.xMax) - vista.pos.x;
  _v.z = THREE.MathUtils.clamp(vista.pos.z + _v.z, LIMITE.zMin, LIMITE.zMax) - vista.pos.z;
  vista.pos.add(_v);

  if (ar) {
    base.pos.add(_v);
    aLiving(est.p, camera.position);
    camera.quaternion.copy(_q.setFromAxisAngle(UP, base.yaw).multiply(est.q));
  } else {
    camera.position.copy(vista.pos);
    camera.rotation.set(SPAWN_PITCH, vista.yaw, 0);
  }
  const q = gpuInicio();
  renderer.render(scene, camera);
  gpuFin(q);
  info.calls = renderer.info.render.calls; info.triangles = renderer.info.render.triangles;
});

addEventListener('resize', () => {
  renderer.setSize(innerWidth, innerHeight);
  if (!sesion) vistaPrevia();
});
