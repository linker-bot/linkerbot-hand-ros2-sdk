import { finite, regionKey, regionPeak, tactileRegions } from './data';
import type { Device, Joint } from './types';

export type Trace = { key: string; field: string; finger: string; label: string; unit: string; matrix: boolean; vectorMagnitude?: boolean; sequence: string; points: { at: number; value: number | null }[] };
export function appendTactile(previous: Trace[], device: Device, now: number): Trace[] {
  const old = new Map(previous.map(trace => [trace.key, trace]));
  const regions = device.detail === false || !device.streams ? [] : tactileRegions(device);
  const result = new Map<string, Trace>();
  for (const trace of previous) {
    const points = trace.points.filter(p => p.at >= now - 10).slice(-220);
    if (points.length) result.set(trace.key, { ...trace, points });
  }
  for (const region of regions.slice(0, 64)) {
    const key = `${regionKey(region)}:${region.finger}`, before = old.get(key);
    const sequence = `${region.meta.connection_generation}:${region.meta.sequence}`;
    const value = regionPeak(region), points = result.get(key)?.points || [];
    // Display history: at most one point per new sample at Web display rate.
    // An invalid/disabled stream adds a gap, never a fictitious zero.
    if (before?.sequence !== sequence || (points.length > 0 && (value === null) !== (points.at(-1)?.value === null))) points.push({ at: now, value });
    result.set(key, { key, field: regionKey(region), finger: region.finger, label: region.label, unit: region.unit, vectorMagnitude: region.vectorMagnitude || region.yuanChuPoints, matrix: region.values.length>1 && region.rows>0 && region.columns>0 && region.rows*region.columns===region.values.length, sequence, points: points.slice(-220) });
  }
  return [...result.values()].slice(0, 64);
}
export const palette = ['#087f70', '#dc6b27', '#446bd4', '#a047a6', '#9c8012', '#b73950', '#377f9e', '#68743a'];
export function channelColor(index: number): string { return `hsl(${(index * 137.508) % 360} 64% 39%)`; }
export function toPercent(raw: number, joint: Joint): number | null {
  const m = joint.percent_mapping;
  return m?.supported && m.raw_at_hundred !== m.raw_at_zero ? ((raw-m.raw_at_zero)*100/(m.raw_at_hundred-m.raw_at_zero) || 0) : null;
}
export function fromPercent(percent: number, joint: Joint): number | null {
  const m = joint.percent_mapping;
  // Reject out-of-range input before rounding can turn it into a valid endpoint.
  if (!m?.supported || !finite(percent) || percent < 0 || percent > 100) return null;
  const raw = m.raw_at_zero + percent / 100 * (m.raw_at_hundred-m.raw_at_zero);
  return joint.raw_angle_range.integer_only ? Math.round(raw) : raw;
}
export function linePath(points: {at: number; value: number | null}[], from: number, to: number, lower: number, upper: number): string {
  let move = true;
  return points.map(point => {
    if (!finite(point.value)) { move = true; return ''; }
    const prefix = move ? 'M' : 'L'; move = false;
    return `${prefix}${(40 + (point.at-from)/Math.max(.001,to-from)*640).toFixed(2)},${(150-(point.value-lower)/Math.max(.001,upper-lower)*125).toFixed(2)}`;
  }).join(' ');
}

export function selectedJoints(joints: Joint[], finger: string) {
  return joints.map((joint,index)=>({joint,index})).filter(({joint})=>finger==='all'||joint.name.split('_')[0]===finger);
}

/** Keep snapshots from an old device or connection out of all live rate views. */
export function liveDiagnostics(device: Device) {
  const d = device.diagnostics, values = d?.values;
  if (device.detail === false || !values || !finite(d.age_s) || d.age_s < 0 || d.age_s > 3) return;
  if (String(values.connected).toLowerCase() === 'false' ||
      (values.connection_state != null && String(values.connection_state).toLowerCase() !== 'connected') ||
      String(values.identity_verified).toLowerCase() === 'false') return;
  if (values.connection_generation != null &&
      [device.description?.connection_generation, device.generation].some(generation =>
        generation != null && String(values.connection_generation) !== String(generation))) return;
  return d;
}

export function rateNumber(v: unknown) {
  const n = typeof v === 'string' && v.trim() ? Number(v) : v;
  return finite(n) && n >= 0 ? n : undefined;
}

export function commandLimit(device: Device) {
  const d = liveDiagnostics(device);
  if (device.detail === false || (!d && device.diagnostics?.source)) return;
  // A zero launch parameter requests automatic selection, not a zero Hz cap.
  const limit = rateNumber(d?.values?.command_rate_hz ?? device.connection?.command_rate_hz);
  return limit !== undefined && limit > 0 ? limit : undefined;
}

/** Backend completion rates only; never substitute requested settings. */
export function actualRates(device: Device): { angles: string; force: string; note: string } {
  const d=liveDiagnostics(device), values=d?.values;
  if(!d?.source || !values || !finite(d.age_s))
    return {angles:'—',force:'—',note:'等待有效通信诊断；不是请求设置频率'};
  const number=(v:unknown)=>finite(v)?v:typeof v==='string'&&v.trim()!==''?Number(v):NaN;
  const channels=Array.isArray(values.channels) ? values.channels as {channel:string;achieved_hz:number;requested_hz?:number}[] :
    Object.keys(values).filter(k=>/^channel_.+_achieved_hz$/.test(k)).map(k=>({channel:k.slice(8,-12),achieved_hz:number(values[k]),requested_hz:number(values[k.replace('_achieved_hz','_requested_hz')])}));
  const angle=channels.find(c=>c.channel==='angles');
  const tactile=channels.filter(c=>c.channel==='force'||c.channel.startsWith('force_')||c.channel==='tactile'||c.channel==='tactile_sensors');
  const enabled=tactile.filter(c=>finite(c.requested_hz)&&c.requested_hz>0);
  const force=(enabled.length?enabled:tactile).map(c=>c.achieved_hz).filter(finite);
  const show=(n:number)=>Number(n.toFixed(1)).toString();
  const lo=Math.min(...force),hi=Math.max(...force);
  return {angles:angle&&finite(angle.achieved_hz)?show(angle.achieved_hz):'—',force:force.length?(lo===hi?show(lo):`${show(lo)}–${show(hi)}`):'—',note:`角度为有效反馈率，含策略采纳的命令回传和主动查询；多触觉通道显示范围，不累加 · 诊断 ${d.age_s.toFixed(1)} 秒前更新`};
}
