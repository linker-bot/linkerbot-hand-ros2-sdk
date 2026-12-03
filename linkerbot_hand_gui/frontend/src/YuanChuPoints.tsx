import { XYDirection } from './ForceDirection';
import { useState } from 'react';
import layout from '../../linkerbot_hand_gui/resources/yuanchu-points.json';
import { finite, format } from './data';
import type { Region } from './types';

// Point order and sensor-plane orientation from the branch's MIT-licensed tactile_plot.py.
export function YuanChuPoints({ region }: { region: Region }) {
  const [component, setComponent] = useState('Z');
  const [selected, setSelected] = useState(0);
  const live = region.valid && !region.stale;
  const points = layout.map(([row, col], i) => {
    const [x, y, z] = region.values.slice(3 * i, 3 * i + 3);
    const value = component === 'X' ? x : component === 'Y' ? y : component === 'Z' ? z :
      finite(x) && finite(y) && finite(z) ? Math.hypot(x, y, z) : null;
    return { row, col, x, y, z, value };
  });
  const scale = Math.max(0.001, ...points.map(p => Math.abs(p.value ?? 0)));
  const arrowScale = Math.max(0.001, ...points.map(p => Math.hypot(p.x ?? 0, p.y ?? 0)));
  const point = points[selected];
  return <div><label>着色分量 <select value={component} onChange={e => setComponent(e.target.value)}>
    {['X', 'Y', 'Z', '模长'].map(c => <option key={c}>{c}</option>)}
  </select></label><svg viewBox="-20 -20 280 200" aria-label="元触指尖 19 点，箭头为 XY 分量">
    {points.map((p, i) => {
      const v = live ? p.value : null;
      const fill = finite(v) ? `hsl(${v < 0 ? 220 : 15} 80% ${95 - 50 * Math.abs(v) / scale}%)` : '#aaa';
      const angle = Math.atan2(-(p.y ?? 0), p.x ?? 0) * 180 / Math.PI;
      const length = 17 * Math.hypot(p.x ?? 0, p.y ?? 0) / arrowScale;
      return <g key={i} transform={`translate(${40*p.col} ${40*p.row})`} onClick={() => setSelected(i)}>
        <circle r="12" fill={fill} stroke={selected === i ? '#101820' : '#aaa'}/><text textAnchor="middle" y="4" fontSize="10">{i+1}</text>
        {live && finite(p.x) && finite(p.y) && length > 0 && <path transform={`rotate(${angle})`} d={`M0 0 H${length} l-3 -2 m3 2 l-3 2`} fill="none" stroke="#164056"/>}</g>;
    })}</svg><label>测点 <select value={selected} onChange={e => setSelected(Number(e.target.value))}>{points.map((_, i) => <option key={i} value={i}>{i+1}</option>)}</select></label>
    <XYDirection x={live ? point.x : null} y={live ? point.y : null} />
    <p>X {format(live ? point.x : null)} · Y {format(live ? point.y : null)} · Z {format(live ? point.z : null)} {region.unit}</p>
    <small>蓝色为负，红色为正。点阵箭头向右为 +X、向上为 +Y，长度按本指当前帧缩放。</small></div>;
}
