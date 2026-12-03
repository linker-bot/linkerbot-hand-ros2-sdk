import { describe, expect, it } from 'vitest';
import { color, defaultTactileField, displayDevice, protocol, regionKey, regionPeak, sensorModel, tactileRegions } from './data';
import type { Device, Meta } from './types';

const meta: Meta = { sequence: '18446744073709551615', connection_generation: '4', age_s: 0, valid: true, stale: false, origin: 1, within_declared_range: true, collected_at: { sec: 1, nanosec: 0 } };
function device(streams: Device['streams']): Device { return { streams } as Device; }
describe('device identity', () => {
  it.each([['legacy', 'can', 'CAN'], ['legacy', 'can_fd', 'CAN FD'], ['HOP', 'can', 'HOP CAN'], ['HOP', 'can_fd', 'HOP CAN FD']])('shows %s on %s', (name, kind, expected) => {
    expect(protocol({ capabilities: { identity: { protocol_name: name }, transport: { kind } } } as Device)).toBe(expected);
  });
  it('uses available sensor types from the current connection', () => {
    const current = device({ tactile_sensors: { stale: false, age_s: 0, data: { meta, sensors: ['TSSP_YC', 'TSSP_YC', 'HUAWEIKE'].map(sensor_type => ({ sensor_type, available: true } as never)) } } });
    current.generation = '4';
    expect(sensorModel(current)).toBe('TSSP_YC、HUAWEIKE');
    current.generation = '5';
    expect(sensorModel(current)).toBe('未提供');
  });
});
describe('tactile projection', () => {
  it('renders the full O6 HWK Fn pad even with rectangle fill disabled', () => {
    const values = Array.from({ length: 40 }, (_, index) => index);
    const sample = device({ tactile_sensors: { stale: false, age_s: 0, data: { meta, sensors: [{
      finger_name: 'thumb', available: true, sensor_type: 'TSSP_HWK', rectangle_fill: false,
      requested_rows: 10, maximum_rows: 10, requested_columns: 4, maximum_columns: 4,
      fields: [{ semantic: 'Fn', values, element_count: 40, component_count: 1, data_type: 'U8' }],
    } as never] } } });
    sample.capabilities = { identity: { model: 'O6' } } as Device['capabilities'];
    expect(tactileRegions(sample)[0]).toMatchObject({ rows: 10, columns: 4, values });
    values.pop();
    expect(tactileRegions(sample)[0]).toMatchObject({ rows: 0, columns: 0 });
  });
  it('keeps O30 Fn/Ft/Fd/Px as four scalar fields without making taxels', () => {
    const d = device({ tactile_sensors: { stale: false, age_s: 0, data: { meta, sensors: [{ finger_name: 'index', available: true, sensor_type: 'TASHAN_GATHER', selected_sensor: 0, data_unit: 'N', descriptor: 'Fn_F32_1;Ft_F32_1;Fd_U16_1;Px_U32_1', requested_rows: 6, requested_columns: 12, maximum_rows: 6, maximum_columns: 12, fields: ['Fn', 'Ft', 'Fd', 'Px'].map(semantic => ({ semantic, values: [0], element_count: 1, component_count: 1, data_type: 'F32' })) }] } } });
    const regions = tactileRegions(d);
    expect(regions.map(r => r.field)).toEqual(['Fn', 'Ft', 'Fd', 'Px']);
    expect(regions.every(r => r.rows === 1 && r.columns === 1 && r.unit === 'raw')).toBe(true);
    expect(regionPeak(regions[0])).toBe(0);
  });
  it('does not invent matrix dimensions or treat missing as zero', () => {
    const d = device({ tactile: { stale: false, age_s: 0, data: { meta, fingers: [{ finger_name: 'thumb', rows: 2, columns: 3, raw: [1, 2], has_online: true, online: false }] } } });
    const region = tactileRegions(d)[0];
    expect(region.valid).toBe(false); expect(regionPeak(region)).toBeNull();
  });
  it('uses per-field units only when the projected sample matches', () => {
    const d = device({
      tactile_sensors: { stale: false, age_s: 0, data: { meta, sensors: [{ finger_name: 'index', available: true, fields: [{ semantic: 'Fn', values: [1.2], element_count: 1, component_count: 1, data_type: 'F32' }] } as never] } },
      force_fn: { stale: false, age_s: 0, data: { meta, sensors: [{ sensor_name: 'index', present: true, raw: [1.2], valid_values: [true], unit: 'N' }] } },
    });
    expect(tactileRegions(d)[0].unit).toBe('N');
    d.streams.force_fn.data.meta = { ...meta, sequence: '5' };
    expect(tactileRegions(d)[0].unit).toBe('raw');
  });
  it('uses a fixed color scale, separates stale from valid zero, and clips overrange', () => {
    expect(color(255, 0, 255)).toBe(color(300, 0, 255));
    expect(color(null, 0, 255)).not.toBe(color(0, 0, 255));
  });
});


function descriptorAndForce(): Device {
  return device({
    tactile_sensors: { stale: true, age_s: 10, data: { meta: { ...meta, sequence: '1' }, sensors: [{
      finger_name: 'index', available: true, requested_rows: 1, requested_columns: 1,
      fields: [{ semantic: 'Fn', values: [1], element_count: 1, component_count: 1, data_type: 'F32' }],
    } as never] } },
    force_fn: { stale: false, age_s: 0, data: { meta: { ...meta, sequence: '2' }, sensors: [{
      sensor_name: 'index', present: true, raw: [99], valid_values: [true], unit: 'N',
    }] } },
  });
}

describe('sample sources and default selection', () => {
  it('keeps a fresh independent field selectable alongside an old descriptor', () => {
    const regions = tactileRegions(descriptorAndForce());
    expect(regions).toHaveLength(2);
    expect(regions.map(regionKey)).toEqual(['tactile_sensors:Fn', 'force_fn:fn']);
    expect(regionPeak(regions[0])).toBeNull();
    expect(regionPeak(regions[1])).toBe(99);
    expect(defaultTactileField(regions, '')).toBe('force_fn:fn');
    expect(defaultTactileField(regions, 'tactile_sensors:Fn')).toBe('tactile_sensors:Fn');
  });
  it('collapses only matching descriptor projections, not merely matching counters', () => {
    const d = descriptorAndForce();
    d.streams.tactile_sensors.stale = false;
    d.streams.tactile_sensors.data.meta = { ...meta };
    d.streams.force_fn.data.meta = { ...meta };
    (d.streams.force_fn.data.sensors![0] as { raw: number[] }).raw = [1];
    expect(tactileRegions(d)).toHaveLength(1);
    d.streams.force_fn.data.meta = { ...meta, collected_at: { sec: 2, nanosec: 0 } };
    expect(tactileRegions(d)).toHaveLength(2);
    expect(tactileRegions(d)[0].unit).toBe('raw');
    d.streams.force_fn.data.meta = { ...meta, connection_generation: '5' };
    expect(tactileRegions(d)).toHaveLength(2);
    d.streams.force_fn.data.meta = { ...meta, origin: 2 };
    expect(tactileRegions(d)).toHaveLength(2);
    const missingTime = { ...meta, collected_at: { sec: 0, nanosec: 0 } };
    d.streams.tactile_sensors.data.meta = missingTime;
    d.streams.force_fn.data.meta = missingTime;
    expect(tactileRegions(d)).toHaveLength(2);
  });
  it('does not drop different values or different validity under matching sample identifiers', () => {
    const d = descriptorAndForce();
    d.streams.tactile_sensors.data.meta = meta;
    d.streams.tactile_sensors.stale = false;
    d.streams.force_fn.data.meta = meta;
    expect(tactileRegions(d)).toHaveLength(2);
    (d.streams.force_fn.data.sensors![0] as { raw: number[] }).raw = [1];
    d.streams.force_fn.data.meta = { ...meta, valid: false };
    expect(tactileRegions(d)).toHaveLength(2);
  });
  it('prefers real matrices to vector aliases and preserves explicit selection', () => {
    const d = descriptorAndForce();
    d.streams.tactile = { stale: false, age_s: 0, data: { meta, fingers: [{
      finger_name: 'index', rows: 12, columns: 6, raw: Array(72).fill(0), has_online: true, online: true,
    }] } };
    const regions = tactileRegions(d);
    expect(defaultTactileField(regions, '')).toBe('tactile:matrix');
    expect(defaultTactileField(regions, 'force_fn:fn')).toBe('force_fn:fn');
    expect(regionPeak(regions[0])).toBe(0);
  });
  it('keeps descriptor matrices as the default without inventing scalar geometry', () => {
    const d = descriptorAndForce();
    const sensor = d.streams.tactile_sensors.data.sensors![0] as import('./types').Sensor;
    sensor.requested_rows = 10; sensor.requested_columns = 4;
    sensor.fields[0].values = Array(40).fill(0); sensor.fields[0].element_count = 40;
    d.streams.tactile_sensors.stale = false;
    const regions = tactileRegions(d);
    expect(defaultTactileField(regions, '')).toBe('tactile_sensors:Fn');
    expect(regions[0].rows).toBe(10);
    expect(regions[1].rows).toBe(0);
  });
});

describe('offline views', () => {
  it('invalidates every live stream without mutating or discarding the last sample', () => {
    const original = descriptorAndForce();
    original.ready = true;
    const offline = displayDevice(original, false);
    expect(offline.ready).toBe(false);
    expect(Object.values(offline.streams).every(s => s.stale)).toBe(true);
    expect(tactileRegions(offline).every(r => regionPeak(r) === null)).toBe(true);
    expect(offline.streams.force_fn.data).toBe(original.streams.force_fn.data);
    expect(original.streams.force_fn.stale).toBe(false);
    expect(displayDevice(original, true)).toBe(original);
    expect(regionPeak(tactileRegions(displayDevice(original, true))[1])).toBe(99);
  });
});
