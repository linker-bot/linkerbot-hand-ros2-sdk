import { useEffect, useRef, useState } from 'react';
import type { Device } from './types';

export interface CANState {
  mode: string; active_mode: string; brs: boolean; saved: boolean; message: string; can_switch_mode: boolean;
}

interface Props {
  device: Device;
  connected: boolean;
  send: (device: Device, action: string, fields: Record<string, unknown>) => Promise<{ok: boolean; error?: string; can?: CANState}>;
}

export function CANSettings({device, connected, send}: Props) {
  const [state, setState] = useState<CANState>();
  const [busy, setBusy] = useState(false);
  const [message, setMessage] = useState('');
  const pending = useRef(false);
  const [draft, setDraft] = useState<Pick<CANState, 'mode' | 'brs'>>();
  async function run(action: 'read' | 'save') {
    if (pending.current) return;
    pending.current = true;
    setBusy(true);
    try {
      async function request(operation: string, fields: Record<string, unknown> = {}) {
        const result = await send(device, 'can_configuration', {operation, ...fields,
          serial_number: device.capabilities?.identity.serial_number || ''});
        if (!result.ok || !result.can) throw new Error(result.error || '设备未确认');
        return result.can;
      }
      let confirmed: CANState;
      if (action === 'save' && draft && state && (draft.mode !== state.mode || draft.brs !== state.brs)) {
        const modeChanged = state.mode !== draft.mode;
        const enableBrsLast = draft.brs && !state.brs;
        if (state.brs && !draft.brs) confirmed = await request('brs', {brs: false, save: !modeChanged});
        else confirmed = state;
        if (modeChanged) confirmed = await request('mode', {mode: draft.mode, save: !enableBrsLast});
        if (enableBrsLast) confirmed = await request('brs', {brs: true, save: true});
      } else {
        confirmed = await request(action);
      }
      setState(confirmed);
      setDraft(undefined);
      setMessage(action === 'save' ? (confirmed.saved ? '已保存到 Flash' : '设备未确认保存') : '');
    } catch (error) {
      setState(undefined);
      setDraft(undefined);
      setMessage(`${error instanceof Error ? error.message : '请求失败'}。请重新读取设备配置。`);
    } finally { pending.current = false; setBusy(false); }
  }
  useEffect(() => { if (connected) void run('read'); else setState(undefined); }, [connected]);
  const selected = draft ?? state;
  const changed = selected && state && (selected.mode !== state.mode || selected.brs !== state.brs);
  const disabled = busy || !connected || !state || !device.capabilities?.identity.serial_number;
  const showBrsHint = !disabled && state?.can_switch_mode && selected?.mode === 'can_fd' && selected.brs;
  return <section className="surface info-panel"><h2>CAN 通信配置</h2>
    <p>设备配置模式　{state ? (state.mode === 'can_fd' ? 'CAN FD' : 'CAN') : '待读取'}　 ·　 BRS　{state ? (state.mode === 'can' ? '不适用' : state.brs ? '已开启' : '已关闭') : '待读取'}</p>
    <div className="frequency-form"><button className="button" disabled={busy || !connected} onClick={() => void run('read')}>读取设备配置</button>
      <button className="button can-brs" disabled={disabled || selected?.mode !== 'can_fd'} onClick={() => selected && setDraft({...selected, brs: !selected.brs})}>{selected?.brs ? '关闭' : '开启'} BRS</button>
      <span className="can-mode-control" tabIndex={showBrsHint ? 0 : undefined} aria-describedby={showBrsHint ? 'can-mode-hint' : undefined}>
        <button className="button can-mode" disabled={disabled || !state?.can_switch_mode || selected?.brs} onClick={() => selected && setDraft({...selected, mode: selected.mode === 'can_fd' ? 'can' : 'can_fd'})}>切换为 {selected?.mode === 'can_fd' ? 'CAN' : 'CAN FD'}</button>
        {showBrsHint && <span id="can-mode-hint" role="tooltip">切换为经典 CAN 前，请先关闭 BRS。</span>}
      </span>
      <button className="button can-save" disabled={disabled} onClick={() => void run('save')}>保存当前配置到 Flash</button></div>
    {changed ? <p role="status">待保存　{selected.mode === 'can_fd' ? `CAN FD · BRS ${selected.brs ? '开启' : '关闭'}` : '经典 CAN'}，点击保存后生效。</p> : message && <p role="status">{message}</p>}</section>;
}
