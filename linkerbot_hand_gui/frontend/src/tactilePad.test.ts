import { expect, it } from 'vitest';
import * as THREE from 'three';
import { createPad, paintPad } from './tactilePad';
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
