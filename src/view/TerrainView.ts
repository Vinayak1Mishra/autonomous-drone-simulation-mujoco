import * as THREE from 'three';
import { ARENA_HALF, GRID_SIZE, SENSOR } from '../sim/config';
import type { MujocoWorld } from '../sim/MujocoWorld';
import type { TerrainScanner } from '../sim/TerrainScanner';

const SEGMENTS = 256;

/** The ground. Its shader draws the metre grid, the fog of war and the live sensor cone. */
export class TerrainView {
  readonly mesh: THREE.Mesh;
  private readonly map: THREE.DataTexture;
  private readonly pixels = new Uint8Array(GRID_SIZE * GRID_SIZE * 4);
  private readonly uniforms: Record<string, THREE.IUniform>;
  private drawnScanner: TerrainScanner | null = null;
  private drawnVersion = -1;

  constructor(world: MujocoWorld) {
    const geometry = new THREE.PlaneGeometry(2 * ARENA_HALF, 2 * ARENA_HALF, SEGMENTS, SEGMENTS);
    const p = geometry.attributes.position;
    for (let i = 0; i < p.count; i++) p.setZ(i, world.terrainHeight(p.getX(i), p.getY(i)));
    geometry.computeVertexNormals();

    this.map = new THREE.DataTexture(this.pixels, GRID_SIZE, GRID_SIZE);
    this.map.magFilter = this.map.minFilter = THREE.LinearFilter;
    this.uniforms = {
      uMap: { value: this.map },
      uDrone: { value: new THREE.Vector3() },
      uCone: { value: 0 },
    };
    const material = new THREE.MeshStandardMaterial({ color: '#14203c', roughness: 0.8 });
    material.onBeforeCompile = (shader) => {
      Object.assign(shader.uniforms, this.uniforms);
      shader.vertexShader = shader.vertexShader
        .replace('#include <common>', '#include <common>\nvarying vec2 vGround;')
        .replace('#include <begin_vertex>', '#include <begin_vertex>\nvGround = position.xy;');
      shader.fragmentShader = shader.fragmentShader
        .replace('#include <common>', `#include <common>
          varying vec2 vGround;
          uniform sampler2D uMap; uniform vec3 uDrone; uniform float uCone;
          float gridLine(vec2 p, float width) {
            vec2 d = abs(fract(p - 0.5) - 0.5) / fwidth(p);
            return 1.0 - smoothstep(width, width + 1.0, min(d.x, d.y));
          }`)
        .replace('#include <color_fragment>', `#include <color_fragment>
          vec4 cell = texture2D(uMap, (vGround + ${ARENA_HALF.toFixed(1)}) / ${(2 * ARENA_HALF).toFixed(1)});
          diffuseColor.rgb *= mix(0.45, 1.5, cell.r);
          diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.5, 0.035, 0.05), cell.g * 0.6);`)
        .replace('#include <emissivemap_fragment>', `#include <emissivemap_fragment>
          totalEmissiveRadiance += vec3(0.0, 0.42, 1.0) * gridLine(vGround / 0.4, 0.5) * mix(0.16, 1.0, cell.r) * (1.0 - 0.5 * cell.g);
          vec2 toPoint = vGround - uDrone.xy;
          float range = length(toPoint);
          float bearing = abs(atan(sin(atan(toPoint.y, toPoint.x) - uDrone.z), cos(atan(toPoint.y, toPoint.x) - uDrone.z)));
          float halfFov = ${(SENSOR.fov / 2).toFixed(4)};
          float reach = ${SENSOR.radius.toFixed(1)};
          if (uCone > 0.0 && range < reach && bearing < halfFov) {
            float edge = max(smoothstep(reach - 0.05, reach, range), smoothstep(halfFov - 0.03, halfFov, bearing));
            totalEmissiveRadiance += vec3(0.0, 0.62, 0.8) * (0.16 + 0.6 * edge) * uCone;
          }`);
    };
    this.mesh = new THREE.Mesh(geometry, material);
    this.mesh.receiveShadow = true;
  }

  update(scanner: TerrainScanner, x: number, y: number, yaw: number, scanning: boolean): void {
    this.uniforms.uDrone.value.set(x, y, yaw);
    this.uniforms.uCone.value += ((scanning ? 1 : 0) - this.uniforms.uCone.value) * 0.1;
    if (scanner === this.drawnScanner && scanner.version === this.drawnVersion) return;
    this.drawnScanner = scanner;
    this.drawnVersion = scanner.version;
    scanner.discovered.cells.forEach((c, i) => {
      this.pixels[i * 4] = c >= 0 ? 255 : 0;
      this.pixels[i * 4 + 1] = c === 1 ? 255 : 0;
      this.pixels[i * 4 + 3] = 255;
    });
    this.map.needsUpdate = true;
  }
}
