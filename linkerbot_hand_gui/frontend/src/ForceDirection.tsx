import { finite, format, regionKey } from './data';
import { linePath, type Trace } from './trends';
import type { Region } from './types';

export function DirectionTrend({ region, history }: { region: Region; history?: Trace[] }) {
  const end = performance.now() / 1000;
  const trace = history?.find(t => t.field === regionKey(region) && t.finger === region.finger);
  const points = trace?.points.filter(p => p.at >= end - 10) || [];
  const values = points.map(p => p.value).filter(finite);
  const low = Math.min(...values), high = Math.max(...values);
  const margin = Math.max(1, (high - low) * 0.1);
  return <figure className="direction-trend"><figcaption>切向合力方向 · FdS</figcaption>
    {values.length > 0 ? <svg viewBox="0 0 700 180" role="img" aria-label={`${region.label}最近十秒方向原始码`}>
      <path d="M40 20 V150 H680" stroke="#bdcbd3" fill="none" />
      <path d={linePath(points, end - 10, end, low - margin, high + margin)} stroke="#754697" strokeWidth="3" fill="none" />
    </svg> : <p>等待方向样本</p>}
    <small>最近 10 秒 · 方向码 {region.valid && !region.stale ? format(region.values[0]) : '—'} · 角度标定待确认</small>
  </figure>;
}

export function XYDirection({ x, y }: { x: unknown; y: unknown }) {
  const valid = typeof x === 'number' && Number.isFinite(x) && typeof y === 'number' && Number.isFinite(y);
  const moving = valid && (x !== 0 || y !== 0);
  const angle = moving ? Math.atan2(y, x) * 180 / Math.PI : 0;
  return <figure className="xy-direction"><svg viewBox="-49 -49 98 98" width="96" height="96" role="img" aria-label="所选测点的 XY 切向力方向">
    <circle r="32" fill="#f0f7fb" stroke="#ccdce5"/><path d="M-32 0H32 M0 -32V32" stroke="#bfced6"/>
    <g fontSize="10" textAnchor="middle"><text x="40" y="4">+X</text><text y="-36">+Y</text></g>
    {moving && <path transform={`rotate(${-angle})`} d="M0 0H26 M19 -5L26 0L19 5" fill="none" stroke="#17688b" strokeWidth="3"/>}
    <circle r="2" fill="#173d50"/></svg><figcaption>测点切向方向<br/>{moving ? `${format((angle + 360) % 360)}°` : valid ? '切向力为零' : '无有效样本'}</figcaption></figure>;
}
