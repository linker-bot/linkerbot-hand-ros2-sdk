import { useLayoutEffect, useRef, useState } from 'react';
import { deviceInfo } from './data';
import type { Device } from './types';

export interface CANState {
  mode: string; active_mode: string; brs: boolean; saved: boolean; message: string; can_switch_mode: boolean;
}

interface Props {
  device: Device;
  connected: boolean;
  send: (device: Device, action: string, fields: Record<string, unknown>) => Promise<{ok: boolean; error?: string; can?: CANState}>;
}

type Draft = Pick<CANState, 'mode' | 'brs'>;

export async function saveCAN(
  state: CANState, target: Draft,
  request: (operation: string, fields?: Record<string, unknown>) => Promise<CANState>,
  isCurrent: () => boolean,
) {
  let confirmed = state;
  const modeChanged = state.mode !== target.mode;
  const brsChanged = state.brs !== target.brs;
  async function apply(operation: string, fields?: Record<string, unknown>) {
    if (!isCurrent()) throw new Error('连接或设备已变化，后续写入已停止');
    const result = await request(operation, fields);
    if (result.mode !== (fields?.mode ?? confirmed.mode) || result.brs !== (fields?.brs ?? confirmed.brs))
      throw new Error('设备配置已变化，回读值与目标不符');
    confirmed = result;
  }
  if (brsChanged && !target.brs) await apply('brs', {brs: false, save: !modeChanged});
  if (modeChanged) await apply('mode', {mode: target.mode, save: !(brsChanged && target.brs)});
  if (brsChanged && target.brs) await apply('brs', {brs: true, save: true});
  if (!modeChanged && !brsChanged) await apply('save');
  return confirmed;
}

export function CANSettings(props: Props) {
  const {device, connected} = props;
  const key = [device.id, device.epoch, device.generation, deviceInfo(device)?.serial_number, connected].join(':');
  return <CANSession key={key} {...props}/>;
}

function CANSession({device, connected, send}: Props) {
  const [state, setState] = useState<CANState>();
  const [busy, setBusy] = useState(false);
  const [message, setMessage] = useState('');
  const pending = useRef(false);
  const [draft, setDraft] = useState<Draft>();
  const canWrite = useRef(false);
  const blocked = !connected || device.detail === false || Boolean(device.connection.angle_echo_test);
  const writable = !blocked && !device.busy && Boolean(device.description?.verified && deviceInfo(device)?.serial_number);
  useLayoutEffect(() => {
    canWrite.current = writable;
    return () => { canWrite.current = false; };
  }, [writable]);
  async function run(action: 'read' | 'save') {
    if (pending.current || blocked || (action === 'save' && (!writable || !state))) return;
    pending.current = true;
    setBusy(true);
    try {
      async function request(operation: string, fields: Record<string, unknown> = {}) {
        const result = await send(device, 'can_configuration', {operation, ...fields,
          serial_number: deviceInfo(device)?.serial_number || ''});
        if (!result.ok || !result.can) throw new Error(result.error || '设备未确认');
        return result.can;
      }
      const confirmed = action === 'save' && state
        ? await saveCAN(state, draft ?? state, request, () => canWrite.current)
        : await request('read');
      setState(confirmed);
      setDraft(undefined);
      setMessage(action === 'save' ? (confirmed.saved ? '已保存到 Flash' : '设备未确认保存') : '');
    } catch (error) {
      setState(undefined);
      setDraft(undefined);
      setMessage(`${error instanceof Error ? error.message : '请求失败'}。请重新读取设备配置。`);
    } finally { pending.current = false; setBusy(false); }
  }
  const selected = draft ?? state;
  const changed = selected && state && (selected.mode !== state.mode || selected.brs !== state.brs);
  const disabled = busy || !writable || !state;
  const showBrsHint = !disabled && state?.can_switch_mode && selected?.mode === 'can_fd' && selected.brs;
  return <section className="surface info-panel"><h2>CAN 通信配置</h2>
    <p>设备配置模式　{state ? (state.mode === 'can_fd' ? 'CAN FD' : 'CAN') : '待读取'}　 ·　 BRS　{state ? (state.mode === 'can' ? '不适用' : state.brs ? '已开启' : '已关闭') : '待读取'}</p>
    {state && state.active_mode !== state.mode && <p className="notice">
      当前通信仍使用 {state.active_mode === 'can_fd' ? 'CAN FD' : '经典 CAN'}，与配置模式不同。{state.message}
    </p>}
    <div className="frequency-form"><button className="button" disabled={busy || blocked} onClick={() => void run('read')}>读取设备配置</button>
      <button className="button can-brs" disabled={disabled || selected?.mode !== 'can_fd'} onClick={() => selected && setDraft({...selected, brs: !selected.brs})}>{selected?.brs ? '关闭' : '开启'} BRS</button>
      <span className="can-mode-control" tabIndex={showBrsHint ? 0 : undefined} aria-describedby={showBrsHint ? 'can-mode-hint' : undefined}>
        <button className="button can-mode" disabled={disabled || !state?.can_switch_mode || selected?.brs} onClick={() => selected && setDraft({...selected, mode: selected.mode === 'can_fd' ? 'can' : 'can_fd'})}>切换为 {selected?.mode === 'can_fd' ? 'CAN' : 'CAN FD'}</button>
        {showBrsHint && <span id="can-mode-hint" role="tooltip">切换为经典 CAN 前，请先关闭 BRS。</span>}
      </span>
      <button className="button can-save" disabled={disabled} onClick={() => void run('save')}>保存当前配置到 Flash</button></div>
    {changed ? <p role="status">待保存　{selected.mode === 'can_fd' ? `CAN FD · BRS ${selected.brs ? '开启' : '关闭'}` : '经典 CAN'}，点击保存后生效。</p> : message && <p role="status">{message}</p>}</section>;
}
