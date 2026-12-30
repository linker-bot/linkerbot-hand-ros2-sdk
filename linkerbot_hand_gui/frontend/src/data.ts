import type { AngleData, Device, DeviceInfo, ForceSensor, Joint, Model, Region } from './types';

export const fingerNames: Record<string, string> = { thumb: '拇指', index: '食指', middle: '中指', ring: '无名指', pinky: '小指', palm: '手掌' };
export const stallLabels = {
  stall_detection_times: '关节受力停止时间',
  stall_thresholds: '关节受力停止阈值',
  stall_hold_currents: '关节受力停止电流',
};
const jointLabels: Record<string, string> = {
  thumb_flex: '拇指弯曲', thumb_abd: '拇指侧摆', thumb_roll: '拇指翻转', thumb_rotation: '拇指旋转',
  thumb_root: '拇指根部', thumb_tip: '拇指末节', wrist: '手腕', index: '食指弯曲',
  middle: '中指弯曲', ring: '无名指弯曲', pinky: '小指弯曲',
};
export function jointLabel(name: string): string {
  if (jointLabels[name]) return jointLabels[name];
  const [finger, ...parts] = name.split('_');
  const suffix = parts.join('_');
  const labels: Record<string, string> = {
    root: '根部', tip: '末节', abd: '侧摆', flex: '弯曲', mcp: '掌指', pip: '近指', dip: '远指',
    roll: '翻转', yaw: '侧摆', cmc: '腕掌', ip: '指间',
  };
  return fingerNames[finger] && labels[suffix] ? fingerNames[finger] + labels[suffix] : name;
}
export function modelAsset(device: Device): string {
  return device.model.asset || device.description?.model.toLowerCase() || '';
}
function l30Variant(device: Device) {
  const info = device.description;
  if (info?.model !== 'L30' || !info.verified) return;
  if (info.protocol === 'legacy') return { name: 'L30-J', vendor: '京仪' };
  if (info.protocol === 'l30_z') return { name: 'L30-Z', vendor: '中嘉' };
}
export function title(device: Device) {
  const identity = device.description;
  const side = deviceInfo(device)?.reported_side || identity?.side;
  const model = l30Variant(device)?.name || identity?.model || '待识别设备';
  return `${model} ${side === 'left' ? '左手' : side === 'right' ? '右手' : '侧别待确认'}`;
}
export function finite(value: unknown): value is number { return typeof value === 'number' && Number.isFinite(value); }
export function modelJointAngle(binding: NonNullable<Model['binding']>[number], angles: AngleData, joints: Joint[] = []): number | undefined {
  let ratio: number;
  if (finite(binding.raw_minimum) && finite(binding.raw_maximum) && binding.raw_maximum > binding.raw_minimum) {
    const raw = angles.raw[binding.index];
    if (!finite(raw)) return;
    ratio = Math.max(0, Math.min(1, (raw - binding.raw_minimum) / (binding.raw_maximum - binding.raw_minimum)));
  } else {
    const raw = angles.raw[binding.index], mapping = joints[binding.index]?.percent_mapping;
    if (!finite(raw) || !mapping?.supported || mapping.raw_at_zero === mapping.raw_at_hundred) return;
    const percent = 100 * (raw - mapping.raw_at_zero) / (mapping.raw_at_hundred - mapping.raw_at_zero);
    ratio = (100 - Math.max(0, Math.min(100, percent))) / 100;
  }
  return binding.lower + ratio * (binding.upper - binding.lower);
}
export function format(value: unknown): string { return finite(value) ? Number(value.toFixed(3)).toString() : '—'; }
export function ageText(value: number | null | undefined) { return finite(value) ? `${Math.round(value * 1000)} ms` : '未收到'; }
export function protocol(device: Device) {
  const transport = device.description?.transport;
  const name = (device.description?.protocol || device.connection.protocol || '').trim().toUpperCase();
  const label = transport === 'can_fd' ? 'CAN FD' : transport === 'can' ? 'CAN' : transport || '—';
  if (!transport) return '—';
  if (device.description?.model === 'L30') {
    const variant = l30Variant(device);
    return variant ? `${label} / ${variant.vendor}` : label;
  }
  if (name === 'HOP') return `HOP ${label}`;
  return name && name !== 'LEGACY' && name !== 'AUTO' ? `${label} / ${name}` : label;
}
export function sensorModel(device: Device) {
  const models = new Set((device.description?.sensors || []).map(s => s.sensor_type).filter(s => s && s !== 'NO_SENSOR'));
  return [...models].join('、') || deviceInfo(device)?.sensor_variant || '未提供';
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

// Targets and historical samples never drive the measured fill or the 3D model.
export function liveAngles(device: Device) {
  const angles = device.streams.angles;
  if (!angles || angles.stale || angles.query_disabled || device.connection.angles_hz === 0 ||
      device.connection.polling_uncertain || !(Number(angles.data.meta.sequence) > 0) ||
      !device.description?.verified || angles.data.meta.connection_generation !== device.description.connection_generation ||
      angles.data.raw.length !== device.description.joints.length || !angles.data.raw.every(finite)) return undefined;
  return angles.data;
}

// Keep the stored last values intact; all live views share this offline policy.
export function displayDevice(device: Device, connected: boolean): Device {
  if (connected) return device;
  return { ...device, ready: false, manual_ready: false, streams: Object.fromEntries(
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
  const description = device.description;
  for (const [index, native] of (description?.sensors || []).entries()) {
    for (const layout of native.fields) {
      const stream = device.streams[`force_${layout.semantic}`];
      if (!stream || stream.data.meta.connection_generation !== description?.connection_generation) continue;
      const sensor = (stream.data.sensors || [])[index] as ForceSensor | undefined;
      if (!sensor) continue;
      const shapeValid = layout.element_count > 0 && layout.component_count > 0 && sensor.raw.length === layout.element_count * layout.component_count;
      const valid = shapeValid;
      const stampedXYZ = layout.semantic === 'xyz';
      const raw = stampedXYZ && shapeValid
        ? Array.from({ length: sensor.raw.length }, (_, i) =>
            sensor.raw[(i % layout.component_count) * layout.element_count + Math.floor(i / layout.component_count)])
        : sensor.raw;
      const values = raw;
      const scalar = layout.element_count === 1 && layout.component_count === 1;
      const wireRows = stream.data.rows ?? 0;
      const wireCols = stream.data.cols ?? 0;
      const wireLayout = stream.data.layout;
      const hasWireLayout = !!wireLayout?.length && wireLayout.length === wireRows * wireCols
        && wireLayout.filter(v => v === 1).length === layout.element_count;
      const occupancy = hasWireLayout ? wireLayout : native.layout;
      const rows = hasWireLayout ? wireRows : native.rows;
      const columns = hasWireLayout ? wireCols : native.columns;
      const pointLayout = !scalar && occupancy && rows && columns
        && occupancy.length === rows * columns && occupancy.every(v => v === 0 || v === 1)
        && occupancy.filter(v => v === 1).length === layout.element_count ? occupancy : undefined;
      const fieldMatrix = layout.rows > 0 && layout.columns > 0 && layout.rows * layout.columns === layout.element_count;
      result.push({ finger: native.sensor_name, label: fingerNames[native.sensor_name] || native.sensor_name,
        field: layout.semantic, source: `force_${layout.semantic}`, values,
        rows: shapeValid ? (scalar ? 1 : hasWireLayout ? wireRows : fieldMatrix ? layout.rows : pointLayout ? rows! : 0) : 0,
        columns: shapeValid ? (scalar ? 1 : hasWireLayout ? wireCols : fieldMatrix ? layout.columns : pointLayout ? columns! : 0) : 0,
        layout: pointLayout,
        componentCount: layout.component_count, vectorMagnitude: layout.semantic === 'xyz' && layout.component_count === 3,
        valid, stale: stream.stale, unit: (stream.data.units?.[index] ?? layout.unit) || 'raw', meta: stream.data.meta,
        sensorType: native.sensor_type, dataType: layout.encoding.toUpperCase(),
        sensorRange: native.data_range, sensorUnit: native.data_unit,
        yuanChuPoints: native.sensor_type === 'TSSP_YC' && layout.semantic === 'xyz' && values.length === 57,
        note: native.sensor_type || '原始字段样本',
      });
    }
  }
  return result;
}

// Expand only for rendering. The SDK/ROS values stay packed and unchanged.
export function regionCells(region: Region): (number | null)[] | undefined {
  const components = region.componentCount || (region.yuanChuPoints ? 3 : 1);
  const points = components === 3 ? Array.from({ length: region.values.length / 3 }, (_, i) => {
    const [x, y, z] = region.values.slice(3 * i, 3 * i + 3);
    return finite(x) && finite(y) && finite(z) ? Math.hypot(x, y, z) : null;
  }) : region.values;
  const size = region.rows * region.columns;
  if (region.layout && region.layout.length === size && region.layout.every(v => v === 0 || v === 1)
      && region.layout.filter(v => v === 1).length === points.length) {
    let index = 0;
    return region.layout.map(v => v ? points[index++] : null);
  }
  return size > 0 && size === points.length ? points : undefined;
}

export function regionPeak(region: Region): number | null {
  if (!region.valid || region.stale) return null;
  if (region.vectorMagnitude || region.yuanChuPoints) {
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

export function deviceInfo(device: Device): DeviceInfo | undefined {
  return device.device_info ?? undefined;
}
