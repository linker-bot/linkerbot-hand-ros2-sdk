import { expect, it } from 'vitest';
import * as THREE from 'three';
import { createPad, paintPad, paintRegion } from './tactilePad';
import { heatRgb } from './data';
import type { Region } from './types';

it('keeps row-major hotspot motion even when the peak stays constant', () => {
  const link = new THREE.Group();
  const visual = new THREE.Mesh(new THREE.BoxGeometry(.01, .02, .03));
  visual.position.z = .015;
  link.add(visual);
  const pad = createPad(link, [visual], new THREE.Vector3(0, 1, 0))!;
  expect(link.children).toEqual([visual]);
  const sample = { rows: 2, columns: 3, valid: true, stale: false, values: [255, 0, 0, 0, 0, 0] } as Region;
  expect(paintPad(pad, sample, 0, 255)).toBe(true);
  const texture = pad.samples.value!;
  const pixels = texture.image.data as Uint8Array;
  const hot = pixels.slice(0, 4);
  const cold = pixels.slice(4, 8);
  expect(cold[3]).toBe(0);
  expect(hot[3]).toBe(255);
  expect(hot).not.toEqual(cold);
  paintPad(pad, { ...sample, values: [0, 0, 0, 0, 0, 255] }, 0, 255);
  expect(pixels.slice(20)).toEqual(hot);
  expect(pixels.slice(0, 4)).toEqual(cold);
  paintPad(pad, { ...sample, stale: true }, 0, 255);
  expect(pixels.slice(0, 4)).toEqual(pixels.slice(20));
});

it('switches from matrix projection to distal-link tint without retaining a stale hotspot', () => {
  const link = new THREE.Group();
  const visual = new THREE.Mesh(new THREE.BoxGeometry(.01, .02, .03), new THREE.MeshStandardMaterial());
  link.add(visual);
  const materials = new Set([visual.material]);
  const pad = createPad(link, [visual], new THREE.Vector3(0, 1, 0))!;
  const matrix = { rows: 2, columns: 2, valid: true, stale: false, values: [5, 0, 0, 0] } as Region;
  paintRegion(pad, materials, matrix, 0, 20);
  expect(pad.enabled.value).toBe(true);
  expect(visual.material.color.getHex()).toBe(0xffffff);
  const scalar = { ...matrix, field: 'fn', rows: 1, columns: 1, values: [16] };
  paintRegion(pad, materials, scalar, 0, 20);
  expect(pad.enabled.value).toBe(false);
  expect(visual.material.color.getHex()).toBe(heatRgb(16, 0, 20));
  for (const state of [{ stale: true }, { valid: false }, { values: [null] }]) {
    paintRegion(pad, materials, { ...scalar, ...state }, 0, 20);
    expect(visual.material.color.getHex()).toBe(heatRgb(null, 0, 20));
  }
  paintRegion(undefined, materials, { ...scalar, values: [0] }, 0, 20);
  expect(visual.material.color.getHex()).toBe(heatRgb(0, 0, 20));
});
