import { describe, expect, it } from 'vitest';
import { color, defaultTactileField, displayDevice, jointLabel, liveAngles, modelAsset, modelJointAngle, protocol, regionKey, regionPeak, sensorModel, tactileRegions, title } from './data';
import type { AngleData, Device, Joint, Meta, Region } from './types';
const meta: Meta = { sequence: '18446744073709551615', connection_generation: '4', collected_at: { sec: 0, nanosec: 0 } };
function device(): Device {
  return { generation: '4', description: { connection_generation: '4', model: 'O6',
    sensors: [{ sensor_name: 'thumb', sensor_type: 'TSSP_HWK', data_unit: 'N', data_range: 255, fields: [{ semantic: 'fn', unit: 'N', encoding: 'U8', element_count: 40, component_count: 1, rows: 10, columns: 4 }] }],
  }, streams: { force_fn: { age_s: 0, stale: false, data: { meta, sensors: [{ raw: Array(40).fill(0) }] } } } } as unknown as Device;
}
describe('model pose from raw feedback', () => {
  it('shares only fresh, verified feedback with the measured fill and model', () => {
    const d = device();
    d.description!.verified = true;
    d.description!.joints = [{} as Joint];
    d.connection = { angles_hz: 50 };
    d.target = [90];
    d.initial_angles = [15];
    expect(liveAngles(d)).toBeUndefined();
    d.streams.angles = { age_s: 0, stale: false, data: { meta, raw: [0] } };
    expect(liveAngles(d)?.raw).toEqual([0]);
    expect(liveAngles(displayDevice(d, false))).toBeUndefined();
    d.connection.angles_hz = 0;
    expect(liveAngles(d)).toBeUndefined();
    d.connection.angles_hz = 50;
    d.streams.angles.stale = true;
    expect(liveAngles(d)).toBeUndefined();
    d.streams.angles.stale = false;
    d.description!.connection_generation = '5';
    expect(liveAngles(d)).toBeUndefined();
  });
  const binding = { index: 0, joint: 'thumb_mcp', lower: 0.1, upper: 1.7, raw_minimum: 0, raw_maximum: 255 };
  it.each([[0, 0.1], [255, 1.7], [127.5, 0.9], [-1, 0.1], [256, 1.7]])('maps O30 raw %s to %s', (raw, expected) => {
    expect(modelJointAngle(binding, { raw: [raw], meta })).toBeCloseTo(expected);
  });
  it.each([null, NaN, Infinity])('ignores invalid raw %s', raw => {
    expect(modelJointAngle(binding, { raw: [raw], meta })).toBeUndefined();
  });
  it('derives percent only from the low-rate joint layout', () => {
    const model = { index: 0, joint: 'lh_index', lower: 0, upper: 1.5 };
    const joints = [{ percent_mapping: { supported: true, raw_at_zero: 255, raw_at_hundred: 0 } }] as Joint[];
    expect(modelJointAngle(model, { raw: [255], meta }, joints)).toBe(1.5);
    expect(modelJointAngle(model, { raw: [0], meta }, joints)).toBe(0);
    joints[0].percent_mapping.supported = false;
    expect(modelJointAngle(model, { raw: [0], meta }, joints)).toBeUndefined();
  });
});
describe('identity and layout', () => {
  it('uses a shared O6 download without replacing the O6B device identity', () => {
    const d = device();
    Object.assign(d.description!, { model: 'O6B', side: 'left', protocol: 'hop', transport: 'can_fd' });
    d.model = { available: false, asset: 'o6' };
    expect(modelAsset(d)).toBe('o6');
    expect(title(d)).toBe('O6B 左手');
    expect(protocol(d)).toBe('HOP CAN FD');
  });
  it('distinguishes A30 thumb joints and labels the independent yaw axes', () => {
    expect(['thumb_roll', 'thumb_yaw', 'thumb_cmc', 'thumb_mcp', 'thumb_ip', 'ring_yaw'].map(jointLabel))
      .toEqual(['拇指翻转', '拇指侧摆', '拇指腕掌', '拇指掌指', '拇指指间', '无名指侧摆']);
  });
  it.each([['legacy', 'L30-J', '京仪'], ['l30_z', 'L30-Z', '中嘉']])('identifies %s only after verification', (name, variant, vendor) => {
    const d = device();
    Object.assign(d.description!, { model: 'L30', protocol: name, transport: 'can_fd', side: 'not_applicable', verified: false });
    expect(title(d)).toBe('L30 侧别待确认');
    expect(protocol(d)).toBe('CAN FD');
    d.description!.verified = true;
    d.device_info = { reported_side: 'right', serial_number: '', sensor_variant: '' };
    expect(title(d)).toBe(`${variant} 右手`);
    expect(protocol(d)).toBe(`CAN FD / ${vendor}`);
  });
  it.each([['legacy', 'can', 'CAN'], ['legacy', 'can_fd', 'CAN FD'], ['HOP', 'can', 'HOP CAN'], ['HOP', 'can_fd', 'HOP CAN FD']])('shows %s on %s', (name, kind, expected) => {
    expect(protocol({ description: { protocol: name, transport: kind } } as unknown as Device)).toBe(expected);
  });
  it('gets sensor model from description without subscribing to native values', () => {
    expect(sensorModel(device())).toBe('TSSP_HWK');
  });
});
describe('single tactile value path', () => {
  it('uses high-rate SDK units per sensor and preserves an explicit unknown unit', () => {
    const d = device();
    d.streams.force_fn.data.units = ['mN'];
    expect(tactileRegions(d)[0].unit).toBe('mN');
    d.streams.force_fn.data.units = [''];
    expect(tactileRegions(d)[0].unit).toBe('raw');
    expect(d.description!.sensors[0].fields[0].unit).toBe('N');
  });
  it('renders the O6 matrix and a valid zero using only low-rate dimensions', () => {
    const regions = tactileRegions(device());
    expect(regions).toHaveLength(1);
    expect(regions[0]).toMatchObject({ rows: 10, columns: 4, unit: 'N', valid: true });
    expect(regionPeak(regions[0])).toBe(0);
    expect(regionKey(regions[0])).toBe('force_fn:fn');
    expect(defaultTactileField(regions, '')).toBe('force_fn:fn');
  });
  it('rejects old connection layouts and malformed matrices', () => {
    const d = device();
    d.streams.force_fn.data.meta = { ...meta, connection_generation: '3' };
    expect(tactileRegions(d)).toEqual([]);
    d.streams.force_fn.data.meta = meta;
    (d.streams.force_fn.data.sensors![0] as { raw: number[] }).raw = [1, 2];
    expect(tactileRegions(d)[0]).toMatchObject({ valid: false, rows: 0, columns: 0 });
  });
  it('preserves an absent sensor slot and invalid points without shifting names', () => {
    const d = device();
    const sensor = d.streams.force_fn.data.sensors![0] as { raw: (number | null)[] };
    sensor.raw = [];
    expect(regionPeak(tactileRegions(d)[0])).toBeNull();
    sensor.raw = Array(40).fill(3); sensor.raw[0] = null;
    expect(tactileRegions(d)[0].values[0]).toBeNull();
    expect(regionPeak(tactileRegions(d)[0])).toBe(3);
  });
  it('does not invent matrices for scalar resultants or three-axis vectors', () => {
    const d = device(); const layout = d.description!.sensors[0].fields[0];
    layout.rows = layout.columns = 0; layout.element_count = 1;
    (d.streams.force_fn.data.sensors![0] as { raw: number[] }).raw = [0];
    expect(tactileRegions(d)[0]).toMatchObject({ rows: 1, columns: 1 });
    layout.component_count = 3;
    (d.streams.force_fn.data.sensors![0] as { raw: number[] }).raw = [1, 2, 3];
    expect(tactileRegions(d)[0]).toMatchObject({ rows: 0, columns: 0 });
  });
  it('does not subscribe to or display duplicate native payloads', () => {
    const d = device(); d.streams.tactile_sensors = d.streams.force_fn;
    expect(tactileRegions(d)).toHaveLength(1);
  });
  it('does not apply a sensor-wide grid to a field with a different point count', () => {
    const d = device(), native = d.description!.sensors[0];
    native.rows = 10; native.columns = 4; native.layout = Array(40).fill(1);
    const layout = native.fields[0];
    layout.rows = layout.columns = 0; layout.element_count = 2;
    (d.streams.force_fn.data.sensors![0] as { raw: number[] }).raw = [3, 7];
    expect(tactileRegions(d)[0]).toMatchObject({ rows: 0, columns: 0, valid: true });
    expect(tactileRegions(d)[0].layout).toBeUndefined();
  });
  it('keeps offline last values without treating them as live', () => {
    const d = device(); d.ready = true;
    const offline = displayDevice(d, false);
    expect(offline.ready).toBe(false);
    expect(regionPeak(tactileRegions(offline)[0])).toBeNull();
    expect(offline.streams.force_fn.data).toBe(d.streams.force_fn.data);
    expect(d.streams.force_fn.stale).toBe(false);
  });
  it('keeps a fixed clipped color scale', () => {
    expect(color(255, 0, 255)).toBe(color(300, 0, 255));
    expect(color(null, 0, 255)).not.toBe(color(0, 0, 255));
  });
});

it('expands static occupancy only for rendering and retains packed raw values', async () => {
  const { regionCells } = await import('./data');
  const region = { rows: 2, columns: 3, layout: [0,1,0,1,0,1], values: [0,4,8], componentCount: 1 } as Region;
  expect(regionCells(region)).toEqual([null,0,null,4,null,8]);
  expect(region.values).toEqual([0,4,8]);
  expect(regionCells({ ...region, componentCount: 3, values: [3,4,0, 0,0,0, 0,0,8] })).toEqual([null,5,null,0,null,8]);
  expect(regionCells({ ...region, layout: undefined })).toBeUndefined();
});

it('renders stamped axis-major XYZ as per-point vectors without replacing nulls', () => {
  const d = device();
  d.description!.sensors[0].fields = [{ semantic: 'xyz', unit: 'raw', encoding: 'I16', element_count: 2, component_count: 3, rows: 0, columns: 0 }];
  d.streams.force_xyz = { age_s: 0, stale: false, data: {
    meta, header: { stamp: meta.collected_at, frame_id: '' },
    sensors: [{ raw: [3, null, 4, null, 0, null] }],
  } };
  const [region] = tactileRegions(d);
  expect(region.values).toEqual([3, 4, 0, null, null, null]);
  expect(regionPeak(region)).toBe(5);
});
