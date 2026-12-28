import * as THREE from 'three';
import { heatRgb, regionCells, regionPeak } from './data';
import type { Region } from './types';

// Visual bounds are measured in the distal link frame, including GLTF node transforms.
export function createPad(link: THREE.Object3D, visuals: THREE.Object3D[], axis: THREE.Vector3) {
  link.updateWorldMatrix(true, true);
  const inverse = link.matrixWorld.clone().invert();
  const bounds = new THREE.Box3();
  const meshes = new Map<THREE.Mesh, THREE.Matrix4>();
  for (const visual of visuals) {
    visual.traverse(mesh => {
      if (!(mesh instanceof THREE.Mesh)) return;
      mesh.geometry.computeBoundingBox();
      const transform = inverse.clone().multiply(mesh.matrixWorld);
      meshes.set(mesh, transform);
      bounds.union(mesh.geometry.boundingBox.clone().applyMatrix4(transform));
    });
  }
  if (bounds.isEmpty()) return;
  const size = bounds.getSize(new THREE.Vector3());
  const center = bounds.getCenter(new THREE.Vector3());
  const tip = new THREE.Vector3(0, 0, center.z < 0 ? -1 : 1);
  const normal = new THREE.Vector3().crossVectors(axis, tip).normalize();
  if (!normal.lengthSq()) return;
  const across = new THREE.Vector3().crossVectors(tip, normal);
  const extent = (direction: THREE.Vector3) => Math.abs(direction.x) * size.x + Math.abs(direction.y) * size.y;
  const width = extent(across) * 0.65;
  // Keep the projected rows on the distal rubber pad, clear of the joint.
  center.addScaledVector(tip, size.z * 0.07);
  const length = size.z * 0.44;
  if (!(width > 0 && length > 0)) return;
  const rowOffset = { value: 0 };
  const enabled = { value: false };
  const samples = { value: null as THREE.DataTexture | null };
  for (const [mesh, transform] of meshes) {
    // Project each original fragment in link coordinates. The third component
    // selects the flexion-facing half, so a hotspot cannot bleed through the nail.
    const projection = new THREE.Matrix4().set(
      across.x / width, across.y / width, across.z / width, 0.5 - center.dot(across) / width,
      -tip.x / length, -tip.y / length, -tip.z / length, 0.5 + center.dot(tip) / length,
      normal.x, normal.y, normal.z, -center.dot(normal),
      0, 0, 0, 1,
    ).multiply(transform);
    for (const material of Array.isArray(mesh.material) ? mesh.material : [mesh.material]) {
      material.onBeforeCompile = shader => {
        shader.uniforms.tactileProjection = { value: projection };
        shader.uniforms.tactileRowOffset = rowOffset;
        shader.uniforms.tactileEnabled = enabled;
        shader.uniforms.tactileSamples = samples;
        shader.vertexShader = 'uniform mat4 tactileProjection; uniform float tactileRowOffset; varying vec3 tactileCoord;\n' +
          shader.vertexShader.replace('#include <begin_vertex>',
            '#include <begin_vertex>\ntactileCoord = (tactileProjection * vec4(position, 1.0)).xyz;\ntactileCoord.y += tactileRowOffset;');
        shader.fragmentShader = 'uniform bool tactileEnabled; uniform sampler2D tactileSamples; varying vec3 tactileCoord;\n' +
          shader.fragmentShader.replace('#include <color_fragment>', `#include <color_fragment>
            if (tactileEnabled && tactileCoord.z > 0.0 &&
                all(greaterThanEqual(tactileCoord.xy, vec2(0.0))) && all(lessThan(tactileCoord.xy, vec2(1.0)))) {
              vec4 sampleColor = texture2D(tactileSamples, tactileCoord.xy);
              diffuseColor.rgb = mix(diffuseColor.rgb, sampleColor.rgb, sampleColor.a);
            }`);
      };
      material.needsUpdate = true;
    }
  }
  return { enabled, samples, rowOffset, width, length };
}

export function paintPad(pad: NonNullable<ReturnType<typeof createPad>>, region: Region, min: number, max: number) {
  const { rows, columns } = region;
  const values = regionCells(region);
  if (!values) return false;
  if (values.length < 2 || values.length > 4096 || rows * columns !== values.length ||
      !Number.isInteger(rows) || !Number.isInteger(columns) || rows < 1 || columns < 1) return false;
  let texture = pad.samples.value;
  if (!texture || texture.image.width !== columns || texture.image.height !== rows) {
    // Row coordinates decrease toward the tip, so a positive sampling offset
    // moves the footprint distally by two rendered column widths.
    pad.rowOffset.value = (2 * pad.width / columns) / pad.length;
    texture?.dispose();
    texture = new THREE.DataTexture(new Uint8Array(values.length * 4), columns, rows);
    texture.colorSpace = THREE.SRGBColorSpace;
    pad.samples.value = texture;
  }
  const bytes = texture.image.data as Uint8Array;
  const live = region.valid && !region.stale;
  for (let index = 0; index < values.length; index++) {
    const value = values[index];
    const rgb = heatRgb(live ? value : null, min, max);
    const offset = index * 4;
    bytes[offset] = rgb >> 16;
    bytes[offset + 1] = (rgb >> 8) & 255;
    bytes[offset + 2] = rgb & 255;
    bytes[offset + 3] = region.layout?.[index] === 0 ? 0 : live && value !== null && (value === 0 || value <= min) ? 0 : 255;
  }
  texture.needsUpdate = true;
  pad.enabled.value = true;
  return true;
}

// A single force reading represents the whole tip, even on a link with a
// projection shader. Never expand it into an invented pressure distribution.
export function paintRegion(pad: ReturnType<typeof createPad>, materials: Set<THREE.Material> | undefined,
  region: Region, min: number, max: number) {
  if (pad && region.values.length > 1 && paintPad(pad, region, min, max)) return;
  if (pad) pad.enabled.value = false;
  if (!materials) return;
  const tint = heatRgb(regionPeak(region), min, max);
  for (const material of materials) {
    if ('color' in material && material.color instanceof THREE.Color) material.color.setHex(tint);
  }
}
