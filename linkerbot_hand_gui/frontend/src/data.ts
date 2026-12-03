import type { Device, ForceSensor, Meta, Payload, Region, Sensor } from './types';

export const fingerNames: Record<string, string> = { thumb: '拇指', index: '食指', middle: '中指', ring: '无名指', pinky: '小指', palm: '手掌' };
const jointLabels: Record<string, string> = {
  thumb_flex: '拇指弯曲', thumb_abd: '拇指侧摆', thumb_roll: '拇指翻转', thumb_rotation: '拇指旋转',
  thumb_root: '拇指根部', thumb_tip: '拇指末节', wrist: '手腕', index: '食指弯曲',
  middle: '中指弯曲', ring: '无名指弯曲', pinky: '小指弯曲',
};
export function jointLabel(name: string): string {
  if (jointLabels[name]) return jointLabels[name];
  const [finger, ...parts] = name.split('_');
  const suffix = parts.join('_');
  const labels: Record<string, string> = { root: '根部', tip: '末节', abd: '侧摆', flex: '弯曲', mcp: '掌指', pip: '近指', dip: '远指', roll: '翻转' };
  return fingerNames[finger] && labels[suffix] ? fingerNames[finger] + labels[suffix] : name;
}
export function title(device: Device) {
  const identity = device.capabilities?.identity;
  const side = identity?.has_reported_side ? identity.reported_side : identity?.side;
  return `${identity?.model || '待识别设备'} ${side === 'left' ? '左手' : side === 'right' ? '右手' : '侧别待确认'}`;
}
export function finite(value: unknown): value is number { return typeof value === 'number' && Number.isFinite(value); }
export function format(value: unknown): string { return finite(value) ? Number(value.toFixed(3)).toString() : '—'; }
export function ageText(value: number | null | undefined) { return finite(value) ? `${Math.round(value * 1000)} ms` : '未收到'; }
export function protocol(device: Device) {
  const transport = device.capabilities?.transport.kind;
  const name = (device.capabilities?.identity.protocol_name || device.connection.protocol || '').trim().toUpperCase();
  const label = transport === 'can_fd' ? 'CAN FD' : transport === 'can' ? 'CAN' : transport || '—';
  if (!transport) return '—';
  if (name === 'HOP') return `HOP ${label}`;
  return name && name !== 'LEGACY' && name !== 'AUTO' ? `${label} / ${name}` : label;
}
export function sensorModel(device: Device) {
  const sample = device.streams.tactile_sensors?.data;
  const models = new Set<string>();
  if (sample?.meta.valid && sample.meta.connection_generation === device.generation) {
    for (const sensor of sample.sensors || []) {
      if ('sensor_type' in sensor && sensor.available && sensor.sensor_type) models.add(sensor.sensor_type);
    }
  }
  return [...models].join('、') || device.capabilities?.identity.sensor_variant || '未提供';
}
export function connection(device: Device): string {
  const transport = device.connection.transport;
  return transport ? [transport.channel ?? transport.port, transport.backend].filter(Boolean).join(' · ') || '未提供' : '读取中';
}
const heatStops = [[236, 240, 240], [255, 200, 116], [240, 106, 54], [192, 35, 45]];

export function heatRgb(value: number | null, minimum: number, maximum: number): number {
  if (!finite(value) || !(maximum > minimum)) return 0x9ca9ad;
  const t = Math.max(0, Math.min(1, (value - minimum) / (maximum - minimum)));
  const n = t * (heatStops.length - 1), i = Math.min(heatStops.length - 2, Math.floor(n)), f = n - i;
  let rgb = 0;
  for (let channel = 0; channel < 3; channel++) {
    const low = heatStops[i][channel], high = heatStops[i + 1][channel];
    rgb = (rgb << 8) | Math.round(low + (high - low) * f);
  }
  return rgb;
}

export function color(value: number | null, minimum: number, maximum: number): string {
  return '#' + heatRgb(value, minimum, maximum).toString(16).padStart(6, '0');
}

function sameSample(a?: Meta, b?: Meta) {
  return !!a && !!b && (a.collected_at.sec > 0 || a.collected_at.nanosec > 0)
    && a.sequence === b.sequence && a.connection_generation === b.connection_generation
    && a.origin === b.origin && a.collected_at.sec === b.collected_at.sec
    && a.collected_at.nanosec === b.collected_at.nanosec;
}

// Keep the stored last values intact; all live views share this offline policy.
export function displayDevice(device: Device, connected: boolean): Device {
  if (connected) return device;
  return { ...device, ready: false, streams: Object.fromEntries(
    Object.entries(device.streams).map(([name, stream]) => [name, { ...stream, stale: true }]),
  ) } as Device;
}

export function regionKey(region: Region): string { return `${region.source}:${region.field}`; }
export function defaultTactileField(regions: Region[], requested: string): string {
  if (regions.some(r => regionKey(r) === requested)) return requested;
  const usable = regions.filter(r => r.valid && !r.stale);
  const candidates = usable.length ? usable : regions;
  const chosen = candidates.find(r => ['matrix', 'fn', 'fns', 'force'].includes(r.field.toLowerCase())
    && r.rows > 0 && r.columns > 0 && r.values.length > 1 && r.rows * r.columns === r.values.length)
    || candidates.find(r => r.yuanChuPoints) || candidates.find(r => r.field.toLowerCase() === 'fn') || candidates[0];
  return chosen ? regionKey(chosen) : '';
}

export function tactileRegions(device: Device): Region[] {
  const result: Region[] = [];
  const matrix = device.streams.tactile;
  for (const item of matrix?.data.fingers || []) {
    const valid = matrix.data.meta.valid && (!item.has_online || item.online)
      && item.rows > 0 && item.columns > 0 && item.raw.length === item.rows * item.columns;
    result.push({ finger: item.finger_name, label: fingerNames[item.finger_name] || item.finger_name,
      field: 'matrix', source: 'tactile', values: item.raw, rows: item.rows, columns: item.columns,
      valid, stale: matrix.stale, unit: matrix.data.raw_unit || 'raw', meta: matrix.data.meta, note: '原始点阵' });
  }
  const descriptor = device.streams.tactile_sensors;
  for (const sensor of (descriptor?.data.sensors || []) as Sensor[]) {
    for (const item of sensor.fields) {
      const scalar = item.element_count === 1 && item.component_count === 1 && item.values.length === 1;
      const rows = sensor.requested_rows, columns = sensor.requested_columns;
      const fullO6Pad = device.capabilities?.identity.model.toUpperCase() === 'O6'
        && sensor.sensor_type === 'TSSP_HWK' && item.semantic.toLowerCase() === 'fn'
        && rows === sensor.maximum_rows && columns === sensor.maximum_columns;
      const shaped = (sensor.rectangle_fill !== false || fullO6Pad) && item.component_count === 1 && rows > 0 && columns > 0
        && rows * columns === item.element_count && item.values.length === item.element_count;
      const force = device.streams[`force_${item.semantic.toLowerCase()}`];
      const fieldSensor = (force?.data.sensors as ForceSensor[] | undefined)?.find(s => s.sensor_name === sensor.finger_name);
      // Descriptor-wide data_unit is not proof that every field uses N.
      // A projected per-field unit is usable only for the same physical sample.
      const unit = sameSample(force?.data.meta, descriptor.data.meta) ? fieldSensor?.unit || 'raw' : 'raw';
      result.push({ finger: sensor.finger_name, label: fingerNames[sensor.finger_name] || sensor.finger_name,
        sensorType: sensor.sensor_type, dataType: item.data_type.toUpperCase(),
        sensorRange: sensor.data_range, sensorUnit: sensor.data_unit,
        yuanChuPoints: sensor.sensor_type === 'TSSP_YC' && item.semantic.toLowerCase() === 'xyz'
          && item.element_count === 19 && item.component_count === 3 && item.values.length === 57,
        field: item.semantic, source: 'tactile_sensors', values: item.values, rows: shaped ? rows : scalar ? 1 : 0,
        columns: shaped ? columns : scalar ? 1 : 0, valid: sensor.available && descriptor.data.meta.valid && item.values.length > 0,
        stale: descriptor.stale, unit: item.semantic.toLowerCase() === 't' && device.capabilities?.identity.model.toUpperCase() === 'O30' ? '℃' : unit, meta: descriptor.data.meta,
        note: `${sensor.sensor_type} · ${item.data_type} · ${scalar ? '单值' : shaped ? '点阵' : '字段向量'} · ${sensor.descriptor}` });
    }
    if (!sensor.available || sensor.fields.length === 0) {
      result.push({ finger: sensor.finger_name, label: fingerNames[sensor.finger_name] || sensor.finger_name,
        field: 'unavailable', source: 'tactile_sensors', values: [], rows: 0, columns: 0, valid: false, stale: descriptor.stale,
        unit: 'raw', meta: descriptor.data.meta, note: '本次样本没有可用字段' });
    }
  }
  // Separate scalar queries remain separate samples, not copies of a descriptor.
  for (const [name, stream] of Object.entries(device.streams)) {
    if (!name.startsWith('force_')) continue;
    const field = name.slice(6);
    for (const sensor of ((stream.data as Payload).sensors || []) as ForceSensor[]) {
      // Only collapse a verified duplicate representation, never independent reads.
      const values = sensor.raw.map((v, i) => sensor.valid_values[Math.floor(i / (sensor.component_count || 1))] ? v : null);
      if (result.some(r => r.finger === sensor.sensor_name && r.field.toLowerCase() === field
        && sameSample(r.meta, stream.data.meta) && r.valid === (stream.data.meta.valid && sensor.present)
        && r.stale === stream.stale && r.values.length === values.length
        && r.values.every((v, i) => v === values[i]))) continue;
      const layout = device.capabilities?.identity.model.toUpperCase() === 'O6' && field === 'fn'
        && sensor.component_count === 1 && descriptor?.data.meta.connection_generation === stream.data.meta.connection_generation
        ? result.find(region => region.source === 'tactile_sensors' && region.field.toLowerCase() === field
          && region.finger === sensor.sensor_name && region.rows * region.columns === values.length && values.length > 1)
        : undefined;
      result.push({ finger: sensor.sensor_name, label: fingerNames[sensor.sensor_name] || sensor.sensor_name,
        field, source: name, values, rows: layout?.rows ?? 0, columns: layout?.columns ?? 0,
        valid: stream.data.meta.valid && sensor.present, stale: stream.stale,
        unit: sensor.unit || 'raw', meta: stream.data.meta, note: stream.data.meta.origin === 5 ? '命令缓存' : '独立字段样本' });
    }
  }
  const raw = device.streams.force;
  if (raw && raw.data.raw) {
    raw.data.raw.forEach((value, index) => {
      const finger = raw.data.channel_names?.[index] || `sensor_${index}`;
      result.push({ finger, label: fingerNames[finger] || finger, field: 'force', source: 'force', values: [value], rows: 1, columns: 1,
        valid: raw.data.meta.valid, stale: raw.stale, unit: raw.data.raw_unit || 'raw', meta: raw.data.meta, note: '原始力值' });
    });
  }
  return result;
}

export function regionPeak(region: Region): number | null {
  if (!region.valid || region.stale) return null;
  if (region.yuanChuPoints) {
    const magnitudes: number[] = [];
    for (let i = 0; i < region.values.length; i += 3) {
      const [x, y, z] = region.values.slice(i, i + 3);
      if (finite(x) && finite(y) && finite(z)) magnitudes.push(Math.hypot(x, y, z));
    }
    return magnitudes.length ? Math.max(...magnitudes) : null;
  }
  const values = region.values.filter(finite);
  return values.length ? Math.max(...values) : null;
}
