import { Component, lazy, Suspense, useCallback, useEffect, useLayoutEffect, useMemo, useRef, useState } from 'react';
import { TactileFieldGuide } from './TactileFieldGuide';
import { DirectionTrend } from './ForceDirection';
import { YuanChuPoints } from './YuanChuPoints';
import { createRoot } from 'react-dom/client';
const ModelView = lazy(() => import('./ModelView'));
import { ageText, color, connection, defaultTactileField, displayDevice, finite, format, jointLabel, liveAngles, protocol, regionKey, regionPeak, regionCells, deviceInfo, sensorModel, tactileRegions, title } from './data';
import type { ReactNode } from 'react';
import type { Device, Joint, Region, Runtime, Result, Send } from './types';
import './style.css';
import logoUrl from './assets/linkerbot-logo.png';
import { mergeState } from './state';
import { LiveTargets } from './liveTargets';
import { AngleChart, TactileChart, ModelManager, Diagnostics, FrequencySettings } from './Panels';
import { CANSettings } from './CANSettings';
import { ServicePanel } from './ServicePanel';
import { TelemetryPanel } from './TelemetryPanel';
import './telemetry.css';
import { actualRates, fromPercent, toPercent } from './trends';

class ModelBoundary extends Component<{ children: ReactNode }, { failed: boolean }> {
  state = { failed: false };
  static getDerivedStateFromError() { return { failed: true }; }
  render() { return this.state.failed ? <section className="surface model-help">三维组件加载失败，控制与数据仍可使用。可关闭模型后重新打开。</section> : this.props.children; }
}

function useGateway() {
  const [devices, setDevices] = useState<Device[]>([]), [connected, setConnected] = useState(false);
  const [connectionError, setConnectionError] = useState('正在连接控制台');
  const [revision, setRevision] = useState(0);
  const [runtime, setRuntime] = useState<Runtime>({ backend: 'unknown', state: 'starting', diagnostics: [] });
  const socket = useRef<WebSocket | null>(null), nonce = useRef(''), counter = useRef(0);
  const watched = useRef<string | null>(null);
  const pending = useRef(new Map<number, { resolve: (result: Result) => void; timer: ReturnType<typeof setTimeout> }>());
  useEffect(() => {
    let alive = true, reconnect: ReturnType<typeof setTimeout>, attempt = 0, lastState = 0;
    const failPending = () => {
      for (const [request_id, item] of pending.current) { clearTimeout(item.timer); item.resolve({ ok: false, request_id, error: '连接中断；本次操作不重发' }); }
      pending.current.clear();
    };
    const connect = () => {
      const ws = new WebSocket(`${location.protocol === 'https:' ? 'wss:' : 'ws:'}//${location.host}/ws`);
      ws.onopen = () => { if (alive && socket.current === ws) lastState = performance.now(); };
      lastState = 0;
      socket.current = ws; nonce.current = '';
      ws.onmessage = event => {
        if (!alive || socket.current !== ws) return;
        let message;
        try { message = JSON.parse(event.data); } catch { ws.close(); return; }
        if (message.type === 'hello') {
          nonce.current = message.nonce;
          if (watched.current) ws.send(JSON.stringify({ nonce: nonce.current, action: 'watch', device: watched.current }));
        }
        if (message.type === 'state' && Array.isArray(message.devices)) {
          if (message.runtime) setRuntime(message.runtime);
          lastState = performance.now(); attempt = 0; setDevices(previous => message.protocol === 2 ? mergeState(previous, message.devices) : message.devices); setConnected(true); setConnectionError('');
        }
        if (message.type === 'result') {
          const item = pending.current.get(message.request_id);
          if (item) { clearTimeout(item.timer); pending.current.delete(message.request_id); item.resolve(message); }
        }
      };
      ws.onclose = () => {
        if (!alive || socket.current !== ws) return;
        nonce.current = ''; setConnected(false); setConnectionError('与控制台断开，正在重新连接'); failPending();
        reconnect = setTimeout(connect, Math.min(5000, 500 * 2 ** attempt++));
      };
      ws.onerror = () => ws.close();
    };
    connect();
    const timer = setInterval(() => {
      if (lastState && performance.now() - lastState > 2000) { setConnected(false); socket.current?.close(); }
    }, 500);
    return () => { alive = false; clearInterval(timer); clearTimeout(reconnect); socket.current?.close(); nonce.current = ''; failPending(); };
  }, [revision]);
  const send: Send = useCallback((device, action, fields = {}) => new Promise(resolve => {
    const ws = socket.current, request_id = ++counter.current;
    if (ws?.readyState !== WebSocket.OPEN || !nonce.current) { resolve({ ok: false, request_id, error: '控制台连接未就绪' }); return; }
    const timer = setTimeout(() => { pending.current.delete(request_id); resolve({ ok: false, request_id, error: '未收到发送结果，请检查状态；本次操作不重发' }); }, action === 'can_configuration' ? 15000 : ['polling','enable','disable','force_angle','service'].includes(action) ? 5000 : 2500);
    pending.current.set(request_id, { resolve, timer });
    ws.send(JSON.stringify({ nonce: nonce.current, request_id, device: device.id, epoch: device.epoch, generation: device.generation, action, ...fields }));
  }), []);
  const watch = useCallback((name: string) => {
    if (watched.current === name) return;
    watched.current = name;
    const ws = socket.current;
    if (ws?.readyState === WebSocket.OPEN && nonce.current) ws.send(JSON.stringify({ nonce: nonce.current, action: 'watch', device: name }));
  }, []);
  return { devices, connected, connectionError, runtime, send, watch, refresh: () => { setConnected(false); setRevision(r => r + 1); } };
}

function JointRow({ joint, actual, target, disabled, send, cancel, percent, epoch }: {
  epoch: string;
  percent: boolean; joint: Joint; actual: number | null; target: number | null; disabled: boolean; send: (value: number) => void; cancel: () => void;
}) {
  const [draft, setDraft] = useState<string | null>(null);
  useLayoutEffect(() => setDraft(null), [epoch, disabled, percent]);
  const rawRange = joint.raw_angle_range;
  const range = percent ? { minimum: 0, maximum: 100, integer_only: false, has_step: true, step: 0.1 } : rawRange;
  actual = percent && finite(actual) ? toPercent(actual,joint) : actual;
  target = percent && finite(target) ? toPercent(target,joint) : target;
  const transmit = (value: number) => {
    const raw = percent ? fromPercent(value, joint) : value;
    if (finite(raw)) send(raw);
  };
  const span = range.maximum - range.minimum;
  const fillPercent = finite(actual) && span > 0 && actual >= range.minimum && actual <= range.maximum
    ? 100 * (actual - range.minimum) / span : null;
  const commit = (input: HTMLInputElement) => {
    if (!input.reportValidity()) return;
    if (!disabled && draft !== null && finite(input.valueAsNumber)) transmit(input.valueAsNumber);
    setDraft(null);
  };
  return <div className="joint-row">
    <label htmlFor={`joint-${joint.index}`} title={`${joint.name} · ${range.minimum}…${range.maximum}`}><span className="channel-index">{String(joint.index + 1).padStart(2, '0')}</span>{jointLabel(joint.name)}</label>
    <div className="joint-track">
      <div className="feedback-rail" aria-hidden="true">
        {fillPercent !== null && <span className="feedback-fill" style={{ width: fillPercent + '%' }} />}
      </div>
      {/* A rounded percentage can trigger a second change on release. Only input represents a new edit. */}
      <input id={`joint-${joint.index}`} aria-label={`${jointLabel(joint.name)}目标滑块`} type="range" min={range.minimum} max={range.maximum} step={range.integer_only ? 1 : range.has_step ? range.step : 'any'} value={target ?? range.minimum} disabled={disabled}
        data-empty={target === null || undefined} onInput={e => { if (!disabled) transmit(e.currentTarget.valueAsNumber); }} onPointerCancel={cancel} />
    </div>
    <input aria-label={`${jointLabel(joint.name)}目标数值`} className="joint-number" type="number" min={range.minimum} max={range.maximum} step={range.integer_only ? 1 : 'any'} value={draft ?? (finite(target) ? format(target) : '')} placeholder="—" disabled={disabled}
      onChange={e => setDraft(e.target.value)} onKeyDown={e => { if (e.key === 'Enter') commit(e.currentTarget); if (e.key === 'Escape') setDraft(null); }} onBlur={() => setDraft(null)} />
    <output aria-label={`${jointLabel(joint.name)}当前反馈`} className="actual">{format(actual)}</output>
  </div>;
}

type ControlProps = {
  active: boolean; device: Device; connected: boolean; send: Send; notify: (text: string) => void;
  finger: string; percent: boolean; setFinger: (value: string) => void; setPercent: (value: boolean) => void;
};
type ForceMode = { enabled: boolean; error?: string };

function Controls({ active, device, connected, send, notify, finger, percent, setFinger, setPercent }: ControlProps) {
  const [mode, setMode] = useState<ForceMode>({ enabled: false });
  const [pausing, setPausing] = useState(false);
  const current = useRef(device); current.current = device;
  const mounted = useRef(false), blocked = useRef(false), pausingRef = useRef(false);
  const { enabled: forced, error: forceError } = mode;
  const available = device.interfaces?.services.includes('force_set_angles') ?? false;
  type Pose = 'open' | 'fist';
  type Edit = ({ index: number; value: number } | { pose: Pose }) & { forced: boolean; epoch: string };
  const [pending, setPending] = useState<Edit | null>(null);
  const [accepted, setAccepted] = useState<Result | null>(null);
  const feedback = liveAngles(device);
  const raw = device.streams.angles?.data.raw ?? device.initial_angles;
  const initial = raw?.length === device.description?.joints.length && raw?.every(finite) ? raw : null;
  const targets = accepted?.values ?? device.target;
  const [seed, setSeed] = useState(initial);
  // Seed once, and discard a previous baseline on release or takeover.
  useLayoutEffect(() => {
    if (targets || device.busy || !initial) setSeed(null);
    else if (!seed) setSeed(initial);
  }, [initial, seed, targets, device.busy]);
  const hasBaseline = !!(targets || initial);
  const queue = useRef<LiveTargets<Edit> | null>(null);
  const [switches, setSwitches] = useState<{ epoch: string; angles: boolean; force: boolean } | null>(null);
  const changing = switches?.epoch === device.epoch ? switches : null;
  const manualReady = device.manual_ready ?? device.ready;
  const disabled = !active || !connected || device.detail === false || !manualReady || !!changing || device.paused || device.busy || pausing || Boolean(device.connection.angle_echo_test) || (forced && (!available || Boolean(forceError)));
  blocked.current = disabled || pausingRef.current;
  const callbacks = useRef({ send, notify }); callbacks.current = { send, notify };
  useLayoutEffect(() => {
    mounted.current = true;
    const targets = new LiveTargets<Edit>(async edit => {
      const { forced, epoch, ...fields } = edit;
      if (!mounted.current || blocked.current || current.current.epoch !== epoch) return false;
      const before = current.current;
      const result = await callbacks.current.send(before, forced ? 'force_angle' : 'angle', fields);
      if (!mounted.current || before.epoch !== current.current.epoch) return false;
      setPending(latest => latest === edit || !result.ok ? null : latest);
      setAccepted(result.ok ? result : null);
      if (!result.ok) {
        const error = result.error || '发送失败，请重新操作';
        if (forced) { blocked.current = true; setMode({ enabled: true, error }); }
        callbacks.current.notify(error);
      }
      return result.ok && !blocked.current;
    });
    queue.current = targets;
    return () => { mounted.current = false; targets.close(); queue.current = null; };
  }, []);
  const cancel = () => { queue.current?.clear(); setPending(null); };
  // Invalidate old work without remounting the list or losing its scroll offset.
  useLayoutEffect(() => { cancel(); setAccepted(null); }, [device.epoch]);
  useLayoutEffect(cancel, [finger, percent]);
  useLayoutEffect(() => { if (disabled) cancel(); }, [disabled]);
  // A command reply may arrive before the WebSocket frame containing its target.
  useLayoutEffect(() => {
    if (accepted && (device.busy || device.paused ||
      accepted.values?.every((v, i) => v === device.target?.[i]) ||
      device.statuses.some(s => s.user_sequence === accepted.user_sequence && (s.stage === 4 || s.stage === 5)))) setAccepted(null);
  }, [accepted, device.target, device.statuses, device.busy, device.paused]);
  const edit = (index: number, value: number) => {
    if (blocked.current || !hasBaseline) return;
    const edit = { index, value, forced, epoch: device.epoch };
    setPending(edit);
    queue.current?.offer(edit);
  };
  const poseUnavailable = device.description?.pose_unavailable;
  const applyPose = (pose: Pose) => {
    if (!blocked.current && poseUnavailable === '') {
      setPending(null);
      queue.current?.offer({ pose, forced, epoch: device.epoch });
    }
  };
  const changeMode = async (enabled: boolean) => {
    if (pausingRef.current || (enabled && !available)) return;
    pausingRef.current = true; blocked.current = true; setPausing(true);
    await queue.current?.drain();
    if (!mounted.current) return;
    setMode({ enabled });
    pausingRef.current = false; setPausing(false);
  };
  const pause = async () => {
    if (pausingRef.current || !connected) return;
    pausingRef.current = true; blocked.current = true; setPausing(true);
    await queue.current?.drain();
    if (!mounted.current) return;
    const before = current.current;
    const result = await callbacks.current.send(before, before.paused ? 'resume' : 'pause');
    if (mounted.current) {
      pausingRef.current = false; setPausing(false);
      callbacks.current.notify(result.ok ? before.paused ? '已恢复发送，重新编辑才会发送' : '已暂停本控制台后续发送' : result.error || '操作失败');
    }
  };
  const deviceOperation = async (action: 'enable' | 'disable') => {
    if (pausingRef.current || !connected) return;
    pausingRef.current = true; blocked.current = true; setPausing(true);
    await queue.current?.drain();
    if (!mounted.current) return;
    const result = await callbacks.current.send(current.current, action);
    callbacks.current.notify(result.ok ? `${action === 'enable' ? '使能' : '失能'}命令已提交，请查看命令状态${action === 'disable' ? '；角度发送已暂停' : ''}` : result.error || '操作失败');
    if (mounted.current) { pausingRef.current = false; setPausing(false); }
  };
  const anglesEnabled = Number(device.connection.angles_hz) > 0;
  const forceEnabled = Object.entries(device.connection).some(([key, value]) => key !== 'force_resume_hz' && /^force(?:_[a-z]+)?_hz$/.test(key) && Number(value) > 0);
  const changePolling = async (angles: boolean, force: boolean) => {
    if (pausingRef.current || !connected) return;
    setSwitches({ epoch: device.epoch, angles, force });
    pausingRef.current = true; blocked.current = true; setPausing(true);
    await queue.current?.drain();
    if (!mounted.current) return;
    const before = current.current;
    const result = await callbacks.current.send(before, 'polling', { angles_enabled: angles, force_enabled: force });
    if (mounted.current) {
      if (!result.ok) setSwitches(null);
      pausingRef.current = false; setPausing(false);
      callbacks.current.notify(result.ok ? '查询设置已更新' : result.error || '查询设置失败');
    }
  };
  const queryDisabled = !connected || !device.connection.polling_configurable || pausing || !!changing || device.busy || Boolean(device.connection.angle_echo_test);
  if (!active) return null;
  return <section className="surface controls">
    <div className="surface-header joint-header">
      <h2>关节控制</h2>
      <span className="muted" id="joint-hint">{device.description?.joints.length || 0} 通道 · {poseUnavailable || '滑动实时发送'}</span>
      <div className="hand-poses" role="group" aria-label="整手动作" aria-describedby="joint-hint">
        整手
        <button type="button" className="button" disabled={disabled || poseUnavailable !== ''} onClick={() => applyPose('open')}>张开</button>
        <button type="button" className="button" disabled={disabled || poseUnavailable !== ''} onClick={() => applyPose('fist')}>握拳</button>
      </div>
    </div>
    <div className="joint-options"><div className="segmented" role="group" aria-label="手指筛选">{[['thumb','拇指'],['index','食指'],['middle','中指'],['ring','无名指'],['pinky','小指'],['all','全部']].map(([key,label])=><button type="button" key={key} aria-pressed={finger===key} onClick={()=>setFinger(key)}>{label}</button>)}</div><div className="segmented units" role="group" aria-label="角度显示单位"><button type="button" aria-pressed={percent} disabled={!device.description?.joints.every(j=>j.percent_mapping.supported)} onClick={()=>setPercent(true)}>Percent %</button><button type="button" aria-pressed={!percent} onClick={()=>setPercent(false)}>{device.description?.joints.every(j=>j.raw_angle_range.minimum===0&&j.raw_angle_range.maximum===255)?'Raw 0–255':'Raw 原始值'}</button></div></div>
    <div className="query-controls" aria-label="设备查询开关">
      <label><input type="checkbox" aria-label="角度查询" checked={changing?.angles ?? anglesEnabled} disabled={queryDisabled || Number(device.connection.angles_resume_hz) === 0} onChange={e => void changePolling(e.target.checked, forceEnabled)} />角度查询</label>
      <label><input type="checkbox" aria-label="触觉查询" checked={changing?.force ?? forceEnabled} disabled={queryDisabled || Number(device.connection.force_resume_hz) === 0 || (!forceEnabled && !device.description?.sensors.some(s => s.fields.length) && device.description?.tactile_state !== 'undiscovered')} onChange={e => void changePolling(anglesEnabled, e.target.checked)} />触觉查询</label>
      <span>{!device.connection.polling_configurable ? '等待查询设置' : device.connection.polling_uncertain ? '查询设置未确认，请核对或重新设置' : !anglesEnabled ? '已停查 · 实测与模型暂停更新' : '关闭查询不影响手动控制'}</span>
    </div>
    {(device.interfaces?.services.includes("enable") || device.interfaces?.services.includes("disable")) && <div className="device-operations" role="group" aria-label="设备使能控制">
      {device.interfaces.services.includes("enable") && <button className="button" disabled={!connected || device.detail === false || pausing || device.busy} onClick={() => void deviceOperation('enable')}>使能</button>}
      {device.interfaces.services.includes("disable") && <button className="button danger" disabled={!connected || device.detail === false || pausing || device.busy} onClick={() => void deviceOperation('disable')}>失能</button>}
      <span className="muted">手动操作 · 结果见命令状态；失能后恢复控制需重新使能并恢复发送</span>
    </div>}
    {(available || forced || device.description?.model === 'O30') &&
      <div className={`force-mode ${forced ? 'active' : ''}`}>
        <label><input type="checkbox" role="switch" checked={forced}
          disabled={pausing || (!forced && (disabled || !available))}
          onChange={e => void changeMode(e.target.checked)} />强制执行角度</label>
        <span>{!available ? '强制角度服务不可用' : forced ? '每次先清错，确认后发送角度' : '当前使用普通角度指令'}</span>
        {forceError && <span role="alert" className="error">已停止：{forceError}。请关闭开关后重新选择。</span>}
      </div>}
    <div className="joint-head"><span>控制通道</span><span className="joint-legend"><span>目标</span><span>实测</span></span><span>目标</span><span>实测</span></div>
    <div className="joint-list">
      {(device.description?.joints || []).map((joint, index) => {
        if (finger !== "all" && joint.name.split("_")[0] !== finger) return null;
        const target = pending && 'index' in pending && pending.index === index
          ? pending.value : targets?.[index] ?? seed?.[index] ?? null;
        return <JointRow key={joint.name} epoch={device.epoch} joint={joint} percent={percent}
          actual={feedback?.raw[index] ?? null} target={target}
          disabled={disabled || !hasBaseline || (percent && !joint.percent_mapping.supported)}
          send={value => edit(index, value)} cancel={cancel} />;
      })}
      {!device.description && <p className="empty-inline">等待设备信息</p>}
    </div>
    <div className="controls-footer"><span>{!connected ? '连接已断开' : device.paused ? '发送已暂停' : device.busy ? '另一浏览器正在控制' : !hasBaseline ? '请先开启角度查询' + (poseUnavailable === '' ? '或选择整手预设' : '') : !manualReady ? '等待设备就绪和有效反馈' : '滑动实时发送 · 数值回车发送'}</span>
      <button className={`button ${device.paused ? '' : 'danger'}`} onClick={() => void pause()} disabled={!connected || pausing || Boolean(device.connection.angle_echo_test)}>{device.paused ? '恢复发送' : '暂停发送'}</button></div>
  </section>;
}

function RegionCard({ region, summary, history, minimum, maximum }: { history: Device['tactile_history']; region: Region; summary: Region[]; minimum: number; maximum: number }) {
  const peak = regionPeak(region), cells = regionCells(region), shaped = !!cells;
  const status = !region.valid ? '无可用数据' : region.stale ? '数据已过期' : '有效样本';
  const direction = [region, ...summary].find(s => s.field.toLowerCase() === 'fds' && s.values.length === 1);
  return <article className="surface sensor-card">
    <div className="sensor-heading"><strong>{region.label} · {region.field}</strong><span className={`badge ${region.valid && !region.stale ? 'good' : 'warm'}`}>{status}</span></div>
    {region.yuanChuPoints ? <YuanChuPoints region={region} /> : region.values.length === 1 ? <div className="scalar" style={{ borderColor: color(peak, minimum, maximum) }}>{format(region.values[0])}<small>{region.unit}</small></div>
      : shaped && region.values.length <= 4096 ? <div className="taxels" style={{ gridTemplateColumns: `repeat(${region.columns}, minmax(0, 1fr))` }} role="img" aria-label={`${region.label} ${region.rows} 行 ${region.columns} 列点阵`}>
        {cells!.map((value, index) => <span key={index} style={{ visibility: region.layout?.[index] === 0 ? 'hidden' : undefined, background: color(region.valid && !region.stale ? value : null, minimum, maximum) }} title={`[${Math.floor(index / region.columns)}, ${index % region.columns}] ${format(value)} ${region.unit}${finite(value) && (value > maximum || value < minimum) ? ' · 超出色阶' : ''}`} />)}</div>
      : <div className="vector">{region.values.length ? region.values.map(format).join(', ') : '—'}</div>}
    {direction && <DirectionTrend region={direction} history={history} />}
    {summary.length > 0 && <dl className="finger-summary">{summary.map(s => <div key={s.field}><dt>{s.field}</dt><dd>{s.valid && !s.stale ? format(s.values[0]) : '—'} {s.unit}</dd></div>)}</dl>}
    <div className="sample-meta"><span>{region.yuanChuPoints ? '19 个三轴测点' : shaped ? `${region.rows} × ${region.columns}` : `${region.values.length} 个值`}</span><span>{region.unit}</span></div>
    <p className="muted sensor-note" title={region.note}>{region.note}</p>
    <TactileFieldGuide region={region} summary={summary} />
  </article>;
}

const stages: Record<number, string> = { 0: '未确认', 1: 'ACCEPTED', 2: 'DISPATCHED', 3: 'ACKNOWLEDGED', 4: 'FAILED', 5: 'SUPERSEDED' };
function StatusPanel({ device }: { device: Device }) {
  return <section className="surface status-panel"><div className="surface-header"><h2>命令状态</h2><span className="muted">本控制台 · 最近 64 条变化</span></div><div className="events">
    {!device.statuses.length && <p className="empty-inline">尚无本控制台的命令状态</p>}
    {[...device.statuses].reverse().map((status, index) => <div className="event" key={`${status.user_sequence}:${status.stage}:${index}`}><span className="mono">#{status.user_sequence}</span><strong className={status.stage === 0 || status.stage === 4 ? 'error' : ''}>{stages[status.stage] || status.stage}</strong><span>{status.error_message || `已发送 ${status.sent_frames} 帧`}</span></div>)}
    <p className="event-note">命令发送或协议确认不表示机械到位，请以当前反馈判断。</p></div></section>;
}

function DeviceWorkspace({ device, connected, send, notify }: { device: Device; connected: boolean; send: Send; notify: (text: string) => void }) {
  const [tab, setTab] = useState('control'), [field, setField] = useState(''), [heat, setHeat] = useState(true);
  const [finger,setFinger]=useState('all'),[percent,setPercent]=useState(false);
  const [minimum, setMinimum] = useState(0), [maximum, setMaximum] = useState(255);
  const preference = `hand-web:model:${device.description?.model || 'unknown'}`;
  const [showModel, setShowModel] = useState(() => { try { return localStorage.getItem(preference) !== 'hidden'; } catch { return true; } });
  const [modelHelp, setModelHelp] = useState(false), [refreshing, setRefreshing] = useState(false);
  const modelVisible = showModel && device.model.available;
  const toggleModel = () => { setShowModel(!showModel); try { localStorage.setItem(preference, showModel ? 'hidden' : 'shown'); } catch { /* storage may be disabled */ } };
  const helpModels = () => setModelHelp(!modelHelp);
  const refreshModels = async () => {
    setRefreshing(true);
    try { const response = await fetch('/api/models/refresh', { method: 'POST' }); if (!response.ok) throw new Error(); const result = await response.json(); notify(result.ok ? '模型目录已刷新' : result.error); }
    catch { notify('模型刷新失败，请稍后重试'); } finally { setRefreshing(false); }
  };
  device = displayDevice(device, connected && device.detail !== false);
  const regions = tactileRegions(device), fields = [...new Set(regions.map(regionKey))];
  const selected = defaultTactileField(regions, field);
  const picked = regions.filter(r => regionKey(r) === selected && (finger==='all' || r.finger===finger));
  const semantic = picked[0]?.field.toLowerCase() || '';
  const units = [...new Set(picked.map(r => r.unit))];
  const scaleKey = `${selected}:${units.join(',')}`;
  const lastScale = useRef(scaleKey);
  useEffect(() => { if (lastScale.current !== scaleKey) { setMinimum(0); setMaximum(units.length === 1 && units[0] === 'N' ? 20 : 255); lastScale.current = scaleKey; } }, [scaleKey]);
  // Fd/Px and mixed units remain numeric; they are not pressure intensity.
  const heatAllowed = ['matrix', 'fn', 'fns', 'force'].includes(semantic) && units.length <= 1;
  return <>
    <div className="main-tabs" role="tablist" aria-label="设备功能">
      {[['control', '关节控制'], ['telemetry', '状态与轮询'], ['services', '参数与服务'], ['tactile', '触觉数据'], ['diagnostics', '通信诊断'], ['info', '设备信息']].map(([key, label]) => <button key={key} role="tab" id={`tab-${key}`} aria-controls={`panel-${key}`} aria-selected={tab === key} className={tab === key ? 'active' : ''} onClick={() => setTab(key)}>{label}</button>)}
      <span className="tab-status">角度样本 {!connected ? '连接中断 · 保留历史数据' : device.detail === false ? '正在加载设备详情' : device.connection.angles_hz === 0 ? '查询已关闭 · 保留历史数据' : ageText(device.streams.angles?.age_s)}</span>
    </div>
    <div className="model-options"><span>
      {device.model.asset && device.model.asset !== device.description?.model.toLowerCase() && `共用 ${device.model.asset.toUpperCase()} 模型 · `}
      {device.model.available ? '模型已安装' : device.model.reason || '模型未安装'}
    </span>
      <label><input type="checkbox" checked={modelVisible} disabled={!device.model.available} onChange={toggleModel} />显示模型区域</label>
      <button className="button" onClick={() => void helpModels()}>获取模型</button>
      <button className="button" disabled={refreshing} onClick={() => void refreshModels()}>{refreshing ? '校验中…' : '刷新模型'}</button>
    </div>
    {modelHelp && <ModelManager device={device} notify={notify} />}
    {tab === 'tactile' && <div className="view-options"><div className="segmented" role="group" aria-label="触觉手指筛选">{[['thumb','拇指'],['index','食指'],['middle','中指'],['ring','无名指'],['pinky','小指'],['palm','手掌'],['all','全部']].map(([key,label])=><button key={key} aria-pressed={finger===key} onClick={()=>setFinger(key)}>{label}</button>)}</div></div>}
    {(tab === 'tactile' || (tab === 'control' && modelVisible)) && <div className="tactile-toolbar"><label>触觉字段 <select value={selected} aria-label="触觉着色字段" onChange={e => setField(e.target.value)} disabled={!fields.length}>{fields.length ? fields.map(f => { const r = regions.find(r => regionKey(r) === f)!; const duplicate = regions.some(other => other.field.toLowerCase() === r.field.toLowerCase() && other.source !== r.source); return <option key={f} value={f}>{r.field}{duplicate ? ` · ${r.source === 'tactile_sensors' ? '描述符' : '独立查询'}` : ''}</option>; }) : <option>尚无样本</option>}</select></label>
      <label>色阶 <input aria-label="色阶下限" type="number" value={minimum} onChange={e => { const v = Number(e.target.value); if (finite(v) && v < maximum) setMinimum(v); }} /></label><span>—</span><input aria-label="色阶上限" type="number" value={maximum} onChange={e => { const v = Number(e.target.value); if (finite(v) && v > minimum) setMaximum(v); }} /><span>{units.join(' / ') || 'raw'}</span><span className="heat-gradient" />
      <label className="heat-toggle"><input type="checkbox" checked={heat && heatAllowed} disabled={!heatAllowed} onChange={e => setHeat(e.target.checked)} />模型着色</label>
    </div>}
    <div hidden={tab !== 'control'} id="panel-control" role="tabpanel" aria-labelledby="tab-control">
      <div className={`overview-grid ${modelVisible ? '' : 'without-model with-angle-chart'}`}>{tab === 'control' && modelVisible && <ModelBoundary key={device.model.urdf_url + ':' + device.model.revision}><Suspense fallback={<section className="surface">加载三维组件…</section>}><ModelView device={device} regions={picked} heat={heat && heatAllowed} minimum={minimum} maximum={maximum} /></Suspense></ModelBoundary>}<Controls active={tab === 'control'} finger={finger} percent={percent} setFinger={setFinger} setPercent={setPercent} key={[device.id,device.generation,deviceInfo(device)?.serial_number,connected].join(':')} device={device} connected={connected} send={send} notify={notify} />{tab === 'control' && !modelVisible && <AngleChart device={device} percent={percent} finger={finger} />}</div>
      {tab === 'control' && <div className="lower-grid">{modelVisible && <AngleChart device={device} percent={percent} finger={finger} />}<StatusPanel device={device} /></div>}
    </div>
    {tab === 'tactile' && <div id="panel-tactile" role="tabpanel" aria-labelledby="tab-tactile"><TactileChart device={device} selected={selected} finger={finger} /><div className="sensor-grid">{picked.map((r, i) => <RegionCard history={device.tactile_history} key={`${r.finger}:${r.field}:${i}`} region={r} summary={regions.filter(s => s.finger === r.finger && s.values.length === 1 && (
        (r.yuanChuPoints && ['xs','ys','zs','t'].includes(s.field.toLowerCase())) ||
        (r.field.toLowerCase() === 'fn' && ['HUAWEIKE','TSSP_HWK'].includes(r.sensorType || '') && ['fns','fts','fds'].includes(s.field.toLowerCase()))))} minimum={minimum} maximum={maximum} />)}</div>{!regions.length && <section className="surface empty-state"><h2>尚未收到触觉样本</h2><p>请检查传感器连接与查询频率；没有数值本身不代表设备错误。</p></section>}<p className="footnote">点阵按实际布局的行列绘制。每指标量只显示单值，不还原压力分布。灰色表示数据缺失或过期，零值保持有效。</p></div>}
    {tab === 'telemetry' && <div id="panel-telemetry" role="tabpanel" aria-labelledby="tab-telemetry">
      <TelemetryPanel key={String(connected)} device={device} connected={connected} send={send} notify={notify} />
    </div>}
    {tab === 'services' && <div id="panel-services" role="tabpanel" aria-labelledby="tab-services">
      <ServicePanel device={device} connected={connected} send={send} notify={notify} />
      <StatusPanel device={device} />
    </div>}
    {tab === 'diagnostics' && <Diagnostics device={device} connected={connected} />}
    {tab === 'info' && device.interfaces?.services.includes('can_configuration') && !device.connection.angle_echo_test && <CANSettings key={`${device.id}:${device.epoch}:${device.generation}`} device={device} connected={connected} send={send} />}
    {<div hidden={tab !== 'info'} id="panel-info" role="tabpanel" aria-labelledby="tab-info"><FrequencySettings key={device.epoch} device={device} connected={connected} send={send} notify={notify} /><section className="surface info-panel device-details"><h2>驱动与设备信息</h2><dl className="device-info-grid">
      {[
        ['设备端点', device.id], ['当前协议', protocol(device)],
        ['产品编码', deviceInfo(device)?.product_code || '未提供'], ['协议版本', deviceInfo(device)?.protocol_version || '未提供'],
        ['设备序列号', deviceInfo(device)?.serial_number || '未提供'], ['传感器型号', sensorModel(device)],
        ['APP 程序版本', deviceInfo(device)?.firmware_version?.text || '未提供'], ['机械结构版本', deviceInfo(device)?.mechanical_version?.text || '未提供'],
        ['连接代次', device.generation ?? '尚无有效样本'], ['模型来源', device.model.revision || '该型号暂缺官方模型'],
      ].map(([label, value]) => <div key={label}><dt>{label}</dt><dd>{value}</dd></div>)}
      </dl><p className="footnote">可在「状态与轮询」逐项修改频率；刷新状态只更新当前设备视图，SDK 模式重新扫描需重启服务。暂停发送仅阻止本控制台的新目标，无法撤回已发送指令。</p></section></div>}
  </>;
}

function App() {
  const gateway = useGateway(), [active, setActive] = useState(''), [collapsed, setCollapsed] = useState(false), [search, setSearch] = useState('');
  const [notice, setNotice] = useState(''), noticeTimer = useRef<ReturnType<typeof setTimeout> | null>(null);
  const notify = useCallback((text: string) => { setNotice(text); if (noticeTimer.current) clearTimeout(noticeTimer.current); noticeTimer.current = setTimeout(() => setNotice(''), 5000); }, []);
  useEffect(() => () => { if (noticeTimer.current) clearTimeout(noticeTimer.current); }, []);
  const device = gateway.devices.find(d => d.id === active) || gateway.devices[0];
  useEffect(() => { if (device) gateway.watch(device.id); }, [device?.id, gateway.watch]);
  const choose = (next: Device) => { if (device && device.id !== next.id) void gateway.send(device, 'release'); setActive(next.id); };
  const matches = gateway.devices.filter(d => `${title(d)} ${d.id} ${connection(d)}`.toLowerCase().includes(search.toLowerCase()));
  const measured = device ? actualRates(device) : null;
  return <>
    <a className="skip" href="#workspace">跳到设备控制区</a>
    <header className="topbar"><button className="icon-button" aria-label={collapsed ? '展开设备工作区' : '收起设备工作区'} aria-expanded={!collapsed} aria-controls="device-sidebar" onClick={() => setCollapsed(!collapsed)}><svg viewBox="0 0 24 24" aria-hidden="true"><path d="M4 5h16v14H4zM9 5v14M13 9h4M13 13h4" /></svg></button><div className="brand"><img src={logoUrl} alt="LinkerBot" /><span>灵巧手控制台</span></div><span className={`connection-state ${gateway.connected ? 'online' : ''}`} role="status">{gateway.connected ? `${gateway.runtime.backend === 'ros2' ? 'ROS 2' : '控制台'} 已连接` : gateway.connectionError}</span></header>
    <div className={`layout ${collapsed ? 'collapsed' : ''}`}>
      {!collapsed && <aside className="sidebar" id="device-sidebar"><div className="sidebar-title"><h2>设备工作区</h2><span className="count">{gateway.devices.length}</span></div><input className="search" aria-label="搜索设备" placeholder="搜索型号、通道或节点" value={search} onChange={e => setSearch(e.target.value)} /><nav aria-label="已发现的手"><div className="device-list">{matches.map(item => <button className={`device-item ${device?.id === item.id ? 'active' : ''}`} key={item.id} onClick={() => choose(item)} aria-pressed={device?.id === item.id}><span className="device-mark">{item.description?.model || '?'}</span><span><strong>{title(item)}</strong><small>{connection(item)}</small><small className="mono">{item.id}</small></span><span className={`dot ${(item.manual_ready ?? item.ready) && gateway.connected ? 'online' : ''}`} /></button>)}</div></nav>{!matches.length && <p className="empty-inline">{gateway.devices.length ? '没有匹配设备' : '等待已验证的设备信息'}</p>}<p className="sidebar-note">在同一 ROS 域内自动列出驱动，以完整节点路径区分。</p></aside>}
      <main id="workspace" className="main">
        <div className="breadcrumb">工作空间 / 灵巧手 / {device ? title(device) : '等待设备'}</div>
        <div className="page-heading"><div className="heading-title"><h1>{device ? title(device) : '连接你的灵巧手'}</h1><p className="mono">{device?.id || '设备连接后，会出现在左侧工作区'}</p></div>
          {device && <div className="heading-metadata"><div><label>连接接口</label><strong>{connection(device)}</strong></div><div><label>实际协议</label><strong>{protocol(device)}</strong></div><div><label>控制通道</label><strong>{device.description?.joints.length ?? '—'} 个</strong></div><div><label>角度 / 触觉实际频率</label><strong title={measured?.note}>{gateway.connected ? measured?.angles : '—'} / {gateway.connected ? measured?.force : '—'} Hz</strong></div></div>}
          <button className="button refresh" onClick={gateway.refresh}>刷新状态</button></div>
        {gateway.runtime.error && <p className="notice" role="alert">{gateway.runtime.error}</p>}
        {!!gateway.runtime.diagnostics.length && <details className="footnote"><summary>连接诊断（{gateway.runtime.diagnostics.length}）</summary>{gateway.runtime.diagnostics.map((text, i) => <p key={i}>{text}</p>)}</details>}
        {Boolean(device?.connection.error) && <p className="notice" role="alert">{String(device?.connection.error)}</p>}
        {device ? <DeviceWorkspace key={`${device.id}:${device.generation}`} device={device} connected={gateway.connected} send={gateway.send} notify={notify} /> : <section className="surface empty-state"><div className="empty-symbol" aria-hidden="true">↗</div><h2>{gateway.runtime.state === 'discovering' ? '正在识别已连接的手' : '等待 ROS 2 驱动'}</h2><p>启动 ROS 2 驱动后，控制台会自动显示设备。</p><code>ros2 launch linkerbot_hand_ros multi_hand.launch.py discover:=true</code><p className="muted">控制台与驱动使用相同的 ROS_DOMAIN_ID。</p></section>}
      </main>
    </div>
    {notice && <div className="toast" role="status">{notice}</div>}
  </>;
}

createRoot(document.getElementById('root')!).render(<App />);
