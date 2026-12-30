import { useRef, useState } from 'react';
import { ageText, finite, format, jointLabel, regionPeak, stallLabels, tactileRegions } from './data';
import { faultSummary } from './faultSummary';
import { RateLimit } from './AngleRates';
import { liveDiagnostics } from './trends';
import type { Device, Send } from './types';

type Row = { key: string; label: string; rate?: string };
type Props = { device: Device; connected: boolean; send: Send; notify: (message: string) => void };
const telemetry: Row[] = [
  { key: 'angles', label: '角度', rate: 'angles_hz' },
  { key: 'faults', label: '关节故障', rate: 'faults_hz' },
  { key: 'measured_speeds', label: '实测速度', rate: 'speeds_hz' },
  { key: 'currents', label: '电流', rate: 'current_hz' },
  { key: 'torques', label: '力矩回读', rate: 'torques_hz' },
  { key: 'temperatures', label: '温度', rate: 'temperature_hz' },
  { key: 'voltages', label: '电压', rate: 'voltage_hz' },
  { key: 'joint_states', label: '关节位置' },
  { key: 'stall_protection', label: '关节受力停止' },
];

export function telemetryRows(device: Device) {
  const topics = device.interfaces?.topics ?? [];
  const rows = telemetry.filter(({ key, rate }) =>
    topics.includes(key) || (rate && Number(device.connection[rate]) > 0) ||
    (key === 'faults' && device.description?.streams.some(s => s.semantic === key) &&
      (device.description.model !== 'O30' || device.device_info?.protocol_version === '0.0.4')));
  const fields = new Set(topics.filter(key => key.startsWith('force_')));
  // Some drivers publish their first tactile field only after sensor discovery.
  for (const sensor of device.description?.sensors ?? []) {
    for (const field of sensor.fields) fields.add('force_' + field.semantic);
  }
  for (const [key, value] of Object.entries(device.connection)) {
    if (/^force_[a-z]+_hz$/.test(key) && key !== 'force_resume_hz' && Number(value) > 0)
      fields.add(key.slice(0, -3));
  }
  if (fields.size || Number(device.connection.force_hz) > 0 || device.description?.tactile_state === 'undiscovered') {
    rows.push({ key: 'force', label: '默认触觉', rate: 'force_hz' });
    for (const key of fields) rows.push({ key, label: '触觉 ' + key.slice(6).toUpperCase(), rate: key + '_hz' });
  }
  return rows;
}

function achieved(device: Device, key: string) {
  const d = liveDiagnostics(device);
  if (!d) return '—';
  const field = key.startsWith('force_');
  const description = device.description;
  const shared = description?.protocol === 'hop' ||
    (description?.protocol === 'legacy' && description.model === 'L20');
  const channel = field && (shared || key === 'force_fn') ? 'force' : key;
  // Compact diagnostics omit unrequested fields even when another field
  // triggers the same physical read. Older drivers report only channel metrics.
  const raw = (field ? d.values?.[key + '_achieved_hz'] : undefined) ??
    d.values?.['channel_' + channel + '_achieved_hz'];
  return raw == null || raw === '' ? '—' : format(Number(raw));
}

function SampleView({ device, row, connected }: { device: Device; row: Row; connected: boolean }) {
  const { key } = row;
  const sample = device.streams[key], data = sample?.data;
  const stale = !connected || sample?.stale || sample?.query_disabled;
  const status = !sample ? '等待样本' : sample.query_disabled ? '查询已关闭 · 历史样本' : stale ? '样本已过期' : '最新样本';
  const raw = data?.raw ?? data?.position;
  const names = device.interfaces?.channels[key] ?? [];
  const channel = (i: number, length: number) => jointLabel(names[i] ||
    (device.description?.joints.length === length && device.description.joints[i].name) || '通道 ' + (i + 1));
  const tactile = key.startsWith('force');
  const legacyFaults = key === 'faults' && !device.interfaces?.topics.includes(key);
  return <section className="surface telemetry-sample">
    <div className="surface-header"><h2>{row.label}</h2>
      {key !== 'force' && !legacyFaults && <span className={sample && !stale ? 'sample-current' : 'muted'}>
        {status}{sample && ' · ' + ageText(sample.age_s)}
      </span>}
    </div>
    {legacyFaults ? <p>{faultSummary(device, connected)}</p> :
      key === 'force' ? <p>按设备默认字段轮询。单击下方触觉字段查看各指数据，完整点阵和曲线见「触觉数据」。</p> :
      !data ? <p>{sample == null && row.rate && !device.connection[row.rate] ? '设置非零频率并应用后，等待设备反馈。' : '暂未收到设备数据。'}</p> :
      <div className={stale ? 'sample-history' : ''}>
        {raw && <dl>{raw.map((value, i) => <div key={i}><dt>{channel(i,raw.length)}</dt><dd>{format(value)} {data.unit}</dd></div>)}</dl>}
        {data.joints && <dl>{data.joints.map(j => <div key={j.joint_name}>
          <dt>{jointLabel(j.joint_name)}</dt>
          <dd className={j.codes.length ? 'error' : ''}>{j.codes.length ?
            j.codes.map((code,i) => <span key={code} title={code}>{j.descriptions[i] || code}</span>) :
            stale ? '样本未报故障' : '正常'}</dd>
        </div>)}</dl>}
        {key === 'stall_protection' && (['detection_times','thresholds','hold_currents'] as const).map((field, idx) => {
          const values = data[field];
          return values?.length ? <details key={field} open={idx === 0}>
            <summary>{stallLabels[`stall_${field}`]} · {data[`${field}_unit`] || '原值'}</summary>
            <dl>{values.map((v,i) => <div key={i}><dt>{channel(i,values.length)}</dt><dd>{format(v)}</dd></div>)}</dl>
          </details> : null;
        })}
        {tactile && <dl>{tactileRegions(device).filter(r => r.source === key).map(r =>
          <div key={r.finger}><dt>{r.label}{r.values.length > 1 ? ' · 峰值' : ''}</dt><dd>{format(regionPeak(r))} {r.unit}</dd></div>
        )}</dl>}
      </div>}
    {key === 'stall_protection' && <p>此处为设备快照。可读取的配置请在「参数与服务」手动查询。</p>}
    {key === 'joint_states' && <p>跟随角度轮询，显示设备原值。</p>}
  </section>;
}

export function rateChanges(device: Device, drafts: Record<string, string>, rows: Row[]) {
  const rates: Record<string, number> = {};
  for (const { rate } of rows) {
    if (!rate || !(rate in drafts) || !finite(device.connection[rate])) continue;
    const text = drafts[rate];
    if (!text.trim() || !Number.isFinite(Number(text)) || Number(text) < 0) throw new Error('请输入非负频率，0 表示关闭');
    rates[rate] = Number(text);
  }
  const enabled = (k: string) => Number(rates[k] ?? device.connection[k]) > 0;
  if (enabled('force_hz') && (enabled('force_fn_hz') || enabled('force_fns_hz')))
    throw new Error('默认触觉和 FN / FNS 不能同时开启，请将其中一方设为 0 后一起应用。');
  return rates;
}

type Submission = { epoch: string; rates: Record<string, number>; confirmed: boolean };

// The command result and the next state snapshot travel independently.
// Keep the accepted rates over old snapshots only; a new epoch wins.
export function pollingView(device: Pick<Device, 'epoch' | 'connection'>, submission: Submission | null) {
  const syncing = submission?.confirmed && submission.epoch === device.epoch;
  return {
    busy: submission !== null && (!submission.confirmed || syncing),
    connection: syncing ? { ...device.connection, ...submission.rates } : device.connection,
  };
}

export function TelemetryPanel({ device, connected, send, notify }: Props) {
  const [selected, select] = useState('');
  const [drafts, setDrafts] = useState<Record<string,string>>({});
  const [submission, setSubmission] = useState<Submission | null>(null);
  const inFlight = useRef(false);
  const { busy, connection } = pollingView(device, submission);
  const rows = telemetryRows(device);
  const row = rows.find(r => r.key === selected) ?? rows[0];
  const disabled = !connected || device.busy || !device.connection.polling_configurable || Boolean(device.connection.angle_echo_test);
  async function apply() {
    if (disabled || busy || inFlight.current) return;
    try {
      const rates = rateChanges(device, drafts, rows);
      if (!Object.keys(rates).length) return;
      const pending = { epoch: device.epoch, rates, confirmed: false };
      inFlight.current = true;
      setSubmission(pending);
      const result = await send(device, 'polling', { rates });
      setSubmission(result.ok ? { ...pending, confirmed: true } : null);
      if (result.ok) setDrafts(current => Object.fromEntries(
        Object.entries(current).filter(([key, text]) => !(key in rates) || text !== drafts[key])
      ));
      notify(result.ok ? '轮询频率已应用' : result.error || '驱动未确认设置，请核对状态');
    } catch (error) {
      setSubmission(null);
      notify(error instanceof Error ? error.message : '查询配置失败');
    } finally { inFlight.current = false; }
  }
  return <div className="telemetry-grid">
    <section className="surface telemetry-rates">
      <div className="surface-header"><h2>采样频率</h2><span className="muted">0 Hz 关闭轮询</span></div>
      <RateLimit device={device} connected={connected}
        target={drafts.angles_hz === undefined ? connection.angles_hz : Number(drafts.angles_hz)} />
      <div className="rate-grid rate-caption"><span>状态通道</span><span>请求 Hz</span><span>实测 Hz</span></div>
      {rows.map(r => {
        const key = r.rate, value = key && connection[key];
        return <div className={`rate-grid ${r === row ? 'selected' : ''}`} key={r.key}>
          <button type="button" title={r.rate} aria-pressed={r === row} onClick={() => select(r.key)}>
            <i className={Number(value) > 0 ? 'dot online' : 'dot'} />{r.label}
          </button>
          {key && finite(value) ? <>
            <input aria-label={r.label + '查询频率'} type="number" min={0} step="any" disabled={disabled} readOnly={busy}
              value={drafts[key] ?? String(value)} className={key in drafts ? 'edited' : ''}
              onFocus={() => select(r.key)}
              onChange={e => setDrafts({ ...drafts, [key]: e.target.value })} />
            <span>{connected ? achieved(device, r.key) : '—'}</span>
          </> : <span className="rate-follow">{r.key === 'joint_states' ? '跟随角度' : r.key === 'stall_protection' ? '配置快照' : '仅订阅'}</span>}
        </div>;
      })}
      {!row && <p>等待驱动声明可用通道…</p>}
      <div className="rate-actions">
        <button className="button primary" disabled={disabled || busy || !Object.keys(drafts).length}
          onClick={() => void apply()}>{busy ? '应用中…' : '应用轮询设置'}</button>
        <button className="button" disabled={busy || !Object.keys(drafts).length} onClick={() => setDrafts({})}>撤销编辑</button>
      </div>
      {Boolean(device.connection.angle_echo_test) && <p>请先关闭设备信息页的角度收发测试。</p>}
      {Boolean(device.connection.polling_uncertain) && <p role="alert">查询设置尚未确认，请核对状态。</p>}
      <p>只应用编辑过的通道，影响此设备的所有客户端。共享触觉查询按最高请求频率采样，关闭单项仍可能收到共享数据。</p>
    </section>
    {row && <SampleView key={row.key} device={device} row={row} connected={connected} />}
  </div>;
}
