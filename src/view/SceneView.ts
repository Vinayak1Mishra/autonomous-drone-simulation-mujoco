import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { PADS } from '../sim/config';
import type { Simulation } from '../sim/Simulation';
import { TerrainView } from './TerrainView';

export type CameraMode = 'Chase' | 'Orbit' | 'Top' | 'Onboard';
export const CAMERA_MODES: CameraMode[] = ['Chase', 'Orbit', 'Top', 'Onboard'];

/** MuJoCo geom type ids. */
const GEOM = { hfield: 1, sphere: 2, ellipsoid: 4, cylinder: 5, box: 6 } as const;

const TRAIL_POINTS = 700;
/** Shared by the fog and the sky, so the ground fades out without a visible edge. */
const HORIZON = new THREE.Color('#03060d');
const UP = new THREE.Vector3(0, 0, 1);

interface MovingGeom { geom: number; mesh: THREE.Object3D }

/** Draws the MuJoCo world. Every object is built from the geoms in scene.xml. */
export class SceneView {
  cameraMode: CameraMode = 'Chase';
  onCameraChange: (mode: CameraMode) => void = () => {};

  private readonly renderer: THREE.WebGLRenderer;
  private readonly scene = new THREE.Scene();
  private readonly camera = new THREE.PerspectiveCamera(52, 1, 0.05, 120);
  private readonly controls: OrbitControls;
  private readonly terrain: TerrainView;
  private readonly moving: MovingGeom[] = [];
  private readonly propellers: THREE.Object3D[] = [];
  private readonly rings: THREE.Mesh[] = [];
  private readonly route = new THREE.Mesh(new THREE.BufferGeometry(), new THREE.MeshBasicMaterial({ color: '#2bff88' }));
  private readonly trail: THREE.Line;
  private readonly beacon: THREE.Mesh;
  private readonly sun = new THREE.DirectionalLight('#eaf2ff', 2.4);
  private readonly lookAt = new THREE.Vector3();
  private readonly matrix = new THREE.Matrix4();
  private drawnPath: unknown = null;
  private trailCount = 0;
  private lastTrail = new THREE.Vector3(Infinity, 0, 0);
  private chaseYaw = 0;
  private spin = 0;
  private lastTime = 0;

  constructor(canvas: HTMLCanvasElement, private readonly sim: Simulation) {
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: 'high-performance' });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.15;
    this.camera.up.copy(UP);

    this.scene.fog = new THREE.Fog(HORIZON, 12, 34);
    this.scene.add(SceneView.sky(), new THREE.HemisphereLight('#a9c8ff', '#26304a', 1.7));
    this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(2048, 2048);
    this.sun.shadow.bias = -0.0006;
    Object.assign(this.sun.shadow.camera, { left: -7, right: 7, top: 7, bottom: -7, near: 1, far: 30 });
    this.scene.add(this.sun, this.sun.target);

    this.terrain = new TerrainView(sim.world);
    this.scene.add(this.terrain.mesh, SceneView.horizon());
    this.buildGeoms();
    this.buildPadLabels();

    const trail = new THREE.BufferGeometry();
    trail.setAttribute('position', new THREE.BufferAttribute(new Float32Array(TRAIL_POINTS * 3), 3));
    this.trail = new THREE.Line(trail, new THREE.LineBasicMaterial({ color: '#ffffff', transparent: true, opacity: 0.45 }));
    this.trail.frustumCulled = false;
    this.beacon = new THREE.Mesh(
      new THREE.CylinderGeometry(0.42, 0.42, 3, 40, 1, true),
      new THREE.MeshBasicMaterial({ color: '#2bff88', transparent: true, opacity: 0.14, side: THREE.DoubleSide, depthWrite: false }),
    );
    this.beacon.rotation.x = Math.PI / 2;
    this.scene.add(this.trail, this.route, this.beacon);

    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enablePan = false;
    this.controls.minDistance = 1;
    this.controls.maxDistance = 22;
    this.controls.maxPolarAngle = Math.PI * 0.495;
    // Dragging the view in chase mode hands the camera to the visitor.
    this.controls.addEventListener('start', () => { if (this.cameraMode !== 'Orbit') this.setCamera('Orbit'); });

    const { x, y, z } = sim.autopilot.state;
    this.lookAt.set(x, y, z);
    this.camera.position.set(x - 3.2, y - 1.6, z + 1.9);
    new ResizeObserver(() => this.resize()).observe(canvas.parentElement!);
    this.resize();
  }

  setCamera(mode: CameraMode): void {
    this.cameraMode = mode;
    this.camera.up.copy(UP);
    if (mode === 'Orbit') {
      const { x, y, z } = this.sim.autopilot.state;
      if (this.camera.position.distanceTo(new THREE.Vector3(x, y, z)) < 1) this.camera.position.set(x - 3, y - 2, z + 2);
    }
    this.onCameraChange(mode);
  }

  nextCamera(): void { this.setCamera(CAMERA_MODES[(CAMERA_MODES.indexOf(this.cameraMode) + 1) % CAMERA_MODES.length]); }

  clearTrail(): void { this.trailCount = 0; this.lastTrail.set(Infinity, 0, 0); }

  render(now: number): void {
    const dt = Math.min(0.1, (now - this.lastTime) / 1000);
    this.lastTime = now;
    const drone = this.sim.autopilot;
    const { x, y, z, yaw } = drone.state;

    this.syncMoving();
    this.terrain.update(drone.scanner, x, y, yaw, drone.airborne);
    this.spin += (drone.airborne ? 42 : 0) * dt;
    this.propellers.forEach((p, i) => { p.rotation.y = this.spin * (i % 2 ? 1 : -1); });
    this.updateRoute();
    this.updateTrail(x, y, z);
    this.updateRings();
    this.sun.position.set(x - 5, y + 4, 10);
    this.sun.target.position.set(x, y, 0);
    this.updateCamera(dt);
    this.renderer.render(this.scene, this.camera);
  }

  // ---------------------------------------------------------------- building

  private static sky(): THREE.Object3D {
    const sky = new THREE.Mesh(
      new THREE.SphereGeometry(90, 32, 24),
      new THREE.ShaderMaterial({
        side: THREE.BackSide, depthWrite: false, fog: false,
        uniforms: { uHorizon: { value: HORIZON } },
        vertexShader: 'varying vec3 vDir; void main(){ vDir = normalize(position); gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
        fragmentShader: `varying vec3 vDir; uniform vec3 uHorizon;
          float hash(vec3 p){ return fract(sin(dot(p, vec3(12.9, 78.2, 37.7))) * 43758.5); }
          void main(){
            float h = max(vDir.z, 0.0);
            vec3 c = mix(uHorizon, vec3(0.004, 0.012, 0.035), smoothstep(0.02, 0.4, h));
            c = mix(c, vec3(0.001, 0.002, 0.006), smoothstep(0.2, 0.8, h));
            float star = step(0.9975, hash(floor(normalize(vDir) * 170.0))) * smoothstep(0.15, 0.6, h);
            gl_FragColor = vec4(c + star * 0.7, 1.0);
            #include <tonemapping_fragment>
            #include <colorspace_fragment>
          }`,
      }),
    );
    return sky;
  }

  /** Flat ground outside the arena, so the world does not end in a cliff. */
  private static horizon(): THREE.Object3D {
    const shape = new THREE.Shape([[-70, -70], [70, -70], [70, 70], [-70, 70]].map(([a, b]) => new THREE.Vector2(a, b)));
    shape.holes.push(new THREE.Path([[-8, -8], [-8, 8], [8, 8], [8, -8]].map(([a, b]) => new THREE.Vector2(a, b))));
    const ground = new THREE.Mesh(new THREE.ShapeGeometry(shape), new THREE.MeshStandardMaterial({ color: '#04070f', roughness: 1 }));
    ground.position.z = 0.02;
    return ground;
  }

  private buildGeoms(): void {
    const { model, data } = this.sim.world;
    for (let g = 0; g < model.ngeom; g++) {
      const type = model.geom_type[g];
      if (type === GEOM.hfield) continue;
      const [a, b, c] = [model.geom_size[g * 3], model.geom_size[g * 3 + 1], model.geom_size[g * 3 + 2]];
      let geometry: THREE.BufferGeometry;
      if (type === GEOM.box) geometry = new THREE.BoxGeometry(2 * a, 2 * b, 2 * c);
      else if (type === GEOM.cylinder) geometry = new THREE.CylinderGeometry(a, a, 2 * b, a > 0.09 ? 48 : 14).rotateX(Math.PI / 2);
      else if (type === GEOM.ellipsoid) geometry = new THREE.IcosahedronGeometry(1, 3).scale(a, b, c);
      else geometry = new THREE.SphereGeometry(a, 20, 14);

      const body = model.geom_bodyid[g];
      const name = this.sim.world.bodyName(body);
      const material = this.material(g, name);
      const mesh = new THREE.Mesh(geometry, material);
      mesh.matrixAutoUpdate = false;
      mesh.castShadow = !material.transparent && !name.startsWith('landing');
      mesh.receiveShadow = !material.transparent;
      this.place(mesh, g, data.geom_xpos, data.geom_xmat);
      this.scene.add(mesh);
      if (name === 'drone' || name.startsWith('dynamic_obstacle')) this.moving.push({ geom: g, mesh });

      // The rotor discs are symmetrical, so add two thin blades that visibly spin.
      if (name === 'drone' && type === GEOM.cylinder && Math.abs(a - 0.1) < 1e-6) {
        const holder = new THREE.Group();
        holder.rotation.x = Math.PI / 2;
        const blades = new THREE.Mesh(new THREE.BoxGeometry(0.19, 0.004, 0.014), new THREE.MeshStandardMaterial({ color: '#e9fff2' }));
        blades.position.y = 0.004;
        holder.add(blades);
        mesh.add(holder);
        this.propellers.push(blades);
      }
    }
    for (let i = 0; i < 5; i++) {
      const ring = new THREE.Mesh(new THREE.TorusGeometry(1, 0.03, 8, 48), new THREE.MeshBasicMaterial({ color: '#ff4fc4' }));
      ring.visible = false;
      this.rings.push(ring);
      this.scene.add(ring);
    }
  }

  private material(geom: number, body: string): THREE.MeshStandardMaterial {
    const { model } = this.sim.world;
    const id = model.geom_matid[geom];
    const rgba = id >= 0 ? model.mat_rgba.slice(id * 4, id * 4 + 4) : model.geom_rgba.slice(geom * 4, geom * 4 + 4);
    const emission = id >= 0 ? model.mat_emission[id] : 0;
    const color = new THREE.Color().setRGB(rgba[0], rgba[1], rgba[2], THREE.SRGBColorSpace);
    const isRock = (body.startsWith('rock_') || body.startsWith('dyn_')) && emission === 0;
    if (isRock) color.set('#6d6560');
    return new THREE.MeshStandardMaterial({
      color, flatShading: isRock, roughness: isRock ? 1 : 0.45, metalness: isRock || emission ? 0 : 0.35,
      emissive: color, emissiveIntensity: emission * 0.75,
      transparent: rgba[3] < 0.75, opacity: rgba[3] < 0.75 ? rgba[3] : 1,
    });
  }

  private buildPadLabels(): void {
    for (const pad of PADS) {
      const canvas = document.createElement('canvas');
      canvas.width = 256; canvas.height = 80;
      const c = canvas.getContext('2d')!;
      c.fillStyle = '#04101c';
      c.beginPath(); c.roundRect(8, 8, 240, 64, 10); c.fill();
      c.fillStyle = '#5ff0ff';
      c.font = '700 40px B612, sans-serif';
      c.textAlign = 'center'; c.textBaseline = 'middle';
      c.fillText(pad.name, 128, 43);
      const texture = new THREE.CanvasTexture(canvas);
      texture.colorSpace = THREE.SRGBColorSpace;
      const label = new THREE.Sprite(new THREE.SpriteMaterial({ map: texture, fog: false, toneMapped: false }));
      label.scale.set(0.8, 0.25, 1);
      label.position.set(pad.x, pad.y + pad.radius + 0.15, 0.75);
      this.scene.add(label);
    }
  }

  // ---------------------------------------------------------------- per frame

  private place(mesh: THREE.Object3D, g: number, pos: Float64Array, mat: Float64Array): void {
    const m = g * 9;
    const p = g * 3;
    mesh.matrix.set(
      mat[m], mat[m + 1], mat[m + 2], pos[p],
      mat[m + 3], mat[m + 4], mat[m + 5], pos[p + 1],
      mat[m + 6], mat[m + 7], mat[m + 8], pos[p + 2],
      0, 0, 0, 1,
    );
    mesh.matrixWorldNeedsUpdate = true;
  }

  private syncMoving(): void {
    const { geom_xpos, geom_xmat } = this.sim.world.data;
    for (const { geom, mesh } of this.moving) this.place(mesh, geom, geom_xpos, geom_xmat);
  }

  private updateRoute(): void {
    const { path, targetPad, routeActive } = this.sim.autopilot;
    const pad = PADS.find((p) => p.name === targetPad);
    this.beacon.visible = !!pad;
    if (pad) this.beacon.position.set(pad.x, pad.y, 1.5);
    (this.route.material as THREE.MeshBasicMaterial).color.set(routeActive ? '#2bff88' : '#ffc400');
    if (path === this.drawnPath) return;
    this.drawnPath = path;
    this.route.geometry.dispose();
    this.route.visible = path.length > 1;
    if (path.length < 2) { this.route.geometry = new THREE.BufferGeometry(); return; }
    const points = path.map((p) => new THREE.Vector3(p.x, p.y, this.sim.world.terrainHeight(p.x, p.y) + 0.1));
    this.route.geometry = new THREE.TubeGeometry(new THREE.CatmullRomCurve3(points), points.length * 2, 0.03, 6);
  }

  private updateTrail(x: number, y: number, z: number): void {
    const attribute = this.trail.geometry.attributes.position as THREE.BufferAttribute;
    if (this.sim.autopilot.airborne && this.lastTrail.distanceToSquared(new THREE.Vector3(x, y, z)) > 0.0025) {
      if (this.trailCount === TRAIL_POINTS) {
        attribute.array.copyWithin(0, 3);
        this.trailCount--;
      }
      attribute.setXYZ(this.trailCount++, x, y, z);
      attribute.needsUpdate = true;
      this.lastTrail.set(x, y, z);
    }
    this.trail.geometry.setDrawRange(0, this.trailCount);
  }

  private updateRings(): void {
    const { active } = this.sim.autopilot.obstacles;
    this.rings.forEach((ring, i) => {
      const o = active[i];
      ring.visible = !!o;
      if (o) { ring.position.set(o.x, o.y, o.z - 0.15); ring.scale.set(o.radius + 0.08, o.radius + 0.08, 1); }
    });
  }

  private updateCamera(dt: number): void {
    const drone = this.sim.autopilot;
    const { x, y, z, yaw, quat } = drone.state;
    const target = new THREE.Vector3(x, y, z);
    const ease = 1 - Math.exp(-6 * dt);
    this.controls.enabled = true;

    if (this.cameraMode === 'Orbit') {
      const move = target.clone().sub(this.controls.target);
      this.controls.target.copy(target);
      this.camera.position.add(move);
      this.controls.update();
      return;
    }
    if (this.cameraMode === 'Onboard') {
      this.matrix.makeRotationFromQuaternion(new THREE.Quaternion(quat[1], quat[2], quat[3], quat[0]));
      const forward = new THREE.Vector3(1, 0, -0.28).applyMatrix4(this.matrix);
      this.camera.position.copy(target).add(new THREE.Vector3(0.2, 0, 0.0).applyMatrix4(this.matrix));
      this.lookAt.copy(this.camera.position).add(forward);
    } else if (this.cameraMode === 'Top') {
      this.camera.position.lerp(new THREE.Vector3(x, y - 0.01, z + 9), ease);
      this.lookAt.copy(this.camera.position).add(new THREE.Vector3(0, 0.01, -9));
    } else {
      // Keep the camera still during a scan, otherwise the whole world would spin.
      if (drone.mode !== 'SCANNING') {
        this.chaseYaw += Math.atan2(Math.sin(yaw - this.chaseYaw), Math.cos(yaw - this.chaseYaw)) * (1 - Math.exp(-2.5 * dt));
      }
      const goal = new THREE.Vector3(x - Math.cos(this.chaseYaw) * 3.4, y - Math.sin(this.chaseYaw) * 3.4, z + 1.5);
      goal.z = Math.max(goal.z, this.sim.world.terrainHeight(goal.x, goal.y) + 0.5);
      this.camera.position.lerp(goal, ease);
      this.lookAt.lerp(target, 1 - Math.exp(-12 * dt));
    }
    this.controls.target.copy(target);
    this.camera.lookAt(this.lookAt);
  }

  private resize(): void {
    const { clientWidth: w, clientHeight: h } = this.renderer.domElement.parentElement!;
    if (!w || !h) return;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.fov = w < h ? 64 : 52;
    this.camera.updateProjectionMatrix();
  }
}
