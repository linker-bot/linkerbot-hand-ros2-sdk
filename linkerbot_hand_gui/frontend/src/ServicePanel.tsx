import { useEffect, useRef, useState } from 'react';
import { fingerNames, finite, jointLabel } from './data';
import type { Device, Range, Send } from './types';
import './servicePanel.css';

type Props = { device: Device; connected: boolean; send: Send; notify: (message: string) => void };
type Reply = Record<string, unknown>;
type Item = { label: string; semantic: string; read?: string; write?: string; topic?: boolean };

const reports = [
  ['get_device_info', '设备信息'], ['get_sensor_info', '传感器信息'], ['get_stall_protection', '堵转保护总览'],
];
const stall = {
  stall_detection_times: '堵转判定时间', stall_thresholds: '堵转阈值', stall_hold_currents: '堵转维持电流',
};
const parameters = {
  ...stall, stall_hold_torques: '堵转维持力矩', current_limits: '电流上限', torques_limits: '力矩上限',
  voltage_limits: '电压限制', temperature_limits: '温度限制', angles: '设定角度', speeds: '速度',
  accelerations: '加速度', torques: '力矩', motion_times: '运动时间', limit_compensations: '限位补偿',
  position_kp: '位置比例增益 Kp', position_kd: '位置微分增益 Kd', torque_kd: '力矩微分增益 Kd',
};
const operations = [
  ['clear_faults', '清除全部故障', '将向所有关节发送清错指令。'],
  ['save_parameters', '保存参数', '将设备当前参数写入非易失存储，不包含未提交的编辑。'],
  ['recover', '恢复连接', '将尝试恢复设备通信并重新核对设备身份。'],
  ['calibrate', '校准设备', '校准可能驱动关节运动，请先确认手部可自由活动。'],
];

export function serviceItems({ services, writers }: NonNullable<Device['interfaces']>): Item[] {
  const items: Item[] = reports.filter(([read]) => services.includes(read))
    .map(([read, label]) => ({ semantic: read, label, read }));
  for (const [semantic, label] of Object.entries(parameters)) {
    const configured = ['angles', 'speeds', 'accelerations', 'torques'].includes(semantic);
    const getter = 'get_' + (configured ? 'configured_' : '') + semantic;
    const read = services.includes(getter) ? getter
      : semantic in stall && services.includes('get_stall_protection') ? 'get_stall_protection' : undefined;
    const topic = ['speeds', 'current_limits', 'torques_limits', 'torques'].includes(semantic);
    const write = topic ? writers[semantic]?.length && semantic
      : semantic !== 'angles' && services.includes('set_' + semantic) && 'set_' + semantic;
    if (write || (read && read !== 'get_stall_protection')) {
      items.push({ semantic, label, read, write: write || undefined, topic });
    }
  }
  return items;
}

function inRange(input: string, range: Range) {
  const value = Number(input);
  return input.trim() !== '' && finite(value) && value >= range.minimum && value <= range.maximum
    && (!range.integer_only || Number.isInteger(value));
}

export function rawValues(inputs: string[], ranges: Range[]) {
  if (!ranges.length || inputs.length !== ranges.length ||
      !ranges.every((range, i) => inRange(inputs[i] ?? '', range))) return;
  return inputs.map(Number);
}

function fields(value: unknown): Reply {
  return value && typeof value === 'object' ? value as Reply : {};
}

function array(value: unknown): unknown[] {
  return Array.isArray(value) ? value : [];
}

function unit(value: unknown) {
  return typeof value === 'string' && value ? value : '原始值';
}

const infoLabels = {
  model: '型号', side: '配置侧别', reported_side: '上报侧别', serial_number: '序列号',
  product_code: '产品编码', sensor_variant: '传感器版本', protocol_name: '协议名称', protocol_version: '协议版本',
  firmware_version: '固件版本', mechanical_version: '机械版本', pcb_version: 'PCB 版本',
  control_board_version: '控制板版本', adapter_board_version: '转接板版本', bootloader_version: '引导程序版本',
  power_supply_range: '供电范围', microcontroller_uid: '微控制器 UID', build_time: '构建时间', supported_interfaces: '支持接口',
};

function DeviceInfo({ info }: { info: Reply }) {
  return <dl className="service-info">{Object.entries(infoLabels).map(([key, label]) => {
    const value = fields(info[key]).text ?? info[key];
    return <div key={key}><dt>{label}</dt><dd>{typeof value === 'string' && value ? value : '未提供'}</dd></div>;
  })}</dl>;
}

function Sensors({ sensors }: { sensors: unknown[] }) {
  if (!sensors.length) return <p>未返回传感器信息</p>;
  return <div className="service-sensors">{sensors.map((sensor, i) => {
    const s = fields(sensor), name = String(s.sensor_name), layout = array(s.layout);
    const rows = Number(s.rows), columns = Number(s.columns), units = array(s.units);
    return <article key={i}>
      <strong>{fingerNames[name] || name} · {s.sensor_type === 'NO_SENSOR' ? '无传感器' : String(s.sensor_type || '型号未知')}</strong>
      <p>{array(s.fields).map((f, j) => String(f) + (units[j] ? ' (' + units[j] + ')' : '')).join('、') || '未提供可读字段'}</p>
      {rows > 0 && columns > 0 && layout.length === rows * columns ? <details>
        <summary>触点布局 {rows} × {columns}</summary>
        <p className="muted">● 有触点　· 无触点</p>
        <pre>{Array.from({length: rows}, (_, row) => layout.slice(row * columns, (row + 1) * columns)
          .map(cell => cell === 1 ? '●' : '·').join(' ')).join('\n')}</pre>
      </details> : <p className="muted">未提供触点布局</p>}
    </article>;
  })}</div>;
}

function channel(device: Device, semantic: string, size: number, index: number) {
  const names = device.interfaces?.channels[semantic];
  const joints = device.description?.joints;
  const name = names?.length ? (names.length === size ? names[index] : undefined)
    : joints?.length === size ? joints[index].name : undefined;
  return name ? jointLabel(name) : '通道 ' + (index + 1);
}

function telemetryKey({ read, semantic }: Item) {
  return read?.startsWith('get_configured_') ? read.slice(4) : semantic;
}

// RawCommandSpec carries ranges in command order but no channel names. The
// joint-vector writers must never borrow a reordered telemetry label or value.
export function channelMismatch(device: Device, item: Item, sampleCount?: number) {
  const ranges = device.interfaces?.writers[item.semantic];
  const names = item.read ? device.interfaces?.channels[telemetryKey(item)] : undefined;
  const joints = device.description?.joints;
  if (!item.write || !ranges?.length) return false;
  if (sampleCount !== undefined && sampleCount !== ranges.length) return true;
  if (!names?.length) return false;
  return names.length !== ranges.length ||
    (joints?.length === ranges.length && names.some((name, i) => name !== joints[i].name));
}

function StallOverview({ response, device }: { response: Reply; device: Device }) {
  const columns = Object.entries(stall).map(([semantic, label]) => {
    const key = semantic.slice(6);
    return { semantic, label, data: array(response[key]), unit: unit(response[key + '_unit']) };
  }).filter(column => column.data.length);
  if (!columns.length) return <p>未返回堵转保护参数</p>;
  return <div className="service-scroll"><table><thead><tr>{columns.map(c =>
    <th key={c.semantic}>{c.label} · {c.unit}</th>)}</tr></thead>
    <tbody>{Array.from({length: Math.max(...columns.map(c => c.data.length))}, (_, i) =>
      <tr key={i}>{columns.map(c => <td key={c.semantic}>{i < c.data.length &&
        <>{channel(device, c.semantic, c.data.length, i)}　<strong>{String(c.data[i] ?? '—')}</strong></>}</td>)}</tr>)}</tbody>
  </table></div>;
}

type Run = (name: string, label: string, values?: number[], topic?: boolean) => Promise<Reply | undefined>;

function Parameter({ item, device, disabled, run }: { item: Item; device: Device; disabled: boolean; run: Run }) {
  const { semantic, read, write, topic, label } = item;
  const ranges = write ? device.interfaces?.writers[semantic] ?? [] : [];
  const [response, setResponse] = useState<Reply>();
  const [draft, setDraft] = useState(() => ranges.map(() => ''));
  const [fill, setFill] = useState('');
  const field = read === 'get_stall_protection' ? semantic.slice(6) : 'raw';
  const samples = array(response?.[field]);
  const units = unit(response?.[field === 'raw' ? 'unit' : field + '_unit']);
  const count = Math.max(ranges.length, samples.length);
  const telemetry = telemetryKey(item);
  const mismatch = channelMismatch(device, item, response ? samples.length : undefined);
  const copied = samples.every(finite) ? samples.map(String) : [];
  const writable = Boolean(write && ranges.length);
  const values = rawValues(draft, ranges);
  const all = ranges.map(() => fill);
  const blockWrite = disabled || !device.description?.verified || (topic && device.paused) || mismatch;
  const source = response?.message === 'local command cache; no device query performed' ? '本地命令缓存'
    : response?.message === 'last device command response; no device query performed' ? '上次命令响应' : '设备查询结果';
  async function query() {
    if (read) setResponse(await run(read, label));
  }
  return <>
    <div className="service-row">
      {read && <button className="button" disabled={disabled} title={read} onClick={() => void query()}>查询{label}</button>}
      {writable && <>
        {read && <button className="button" disabled={disabled || mismatch || !rawValues(copied, ranges)}
          onClick={() => setDraft(copied)}>采用查询值</button>}
        <label>统一值 <input type="number" step="any" disabled={disabled} value={fill} onChange={e => setFill(e.target.value)}/></label>
        <button className="button" disabled={disabled || !rawValues(all, ranges)} onClick={() => setDraft(all)}>填充全部</button>
        <button className="button" disabled={blockWrite || !values} title={write} onClick={() => {
          if (write && values && window.confirm(device.id + '：确认提交' + label + '（' + values.length + ' 个通道）？\n' + values.join('、'))) {
            void run(write, label, values, topic);
          }
        }}>{topic ? '发送一次' : '提交修改'}</button>
      </>}
    </div>
    {write && !writable && <p className="error">缺少设备声明的通道范围，无法写入。</p>}
    {writable && <p className="muted">按协议原始值填写全部 {ranges.length} 路。{topic ? '每次点击只发布一条命令。' : '填充后需提交修改。'}提交后请查看命令状态，查询结果不会自动刷新。</p>}
    {topic && write && device.paused && <p className="error">角度发送已暂停，请先在关节控制页恢复发送。</p>}
    {mismatch && <p className="error">读写通道数量或顺序不一致，已禁止提交。</p>}
    {response && <p className="muted">{source} · 上次手动读取</p>}
    {semantic === 'get_device_info' ? response && <DeviceInfo info={fields(response.info)}/>
      : semantic === 'get_sensor_info' ? response && <Sensors sensors={array(response.sensors)}/>
      : semantic === 'get_stall_protection' ? response && <StallOverview response={response} device={device}/>
      : count > 0 ? <div className="service-scroll"><table><thead><tr>
        <th>通道</th>{read && <th>上次读取 · {units}</th>}{writable && <><th>允许范围</th><th>目标原始值</th></>}
      </tr></thead><tbody>{Array.from({length: count}, (_, i) => {
        const range = ranges[i], value = draft[i] ?? '';
        const name = channel(device, read ? telemetry : '', count, i);
        return <tr key={i}><td>{i + 1}　{name}</td>{read && <td>{String(samples[i] ?? '—')}</td>}
          {writable && <><td>{range && (range.minimum + ' … ' + range.maximum + (range.integer_only ? ' · 整数' : ''))}</td>
            <td>{range && <input type="number" aria-label={label + ' ' + (i + 1) + ' ' + name} disabled={disabled}
              aria-invalid={Boolean(value && !inRange(value, range))} min={range.minimum} max={range.maximum}
              step={range.integer_only ? 1 : range.has_step ? range.step : 'any'} value={value}
              onChange={e => setDraft(draft.map((v, index) => index === i ? e.target.value : v))}/>}</td></>}
        </tr>;
      })}</tbody></table></div> : response && <p>未返回通道数据</p>}
  </>;
}

export function ServicePanel(props: Props) {
  const { device, connected } = props;
  return <ServiceSession key={[device.id, device.generation, device.epoch, connected].join(':')} {...props}/>;
}

function ServiceSession({ device, connected, send, notify }: Props) {
  const [selected, setSelected] = useState('');
  const [pending, setPending] = useState('');
  const [error, setError] = useState('');
  const inFlight = useRef(false), active = useRef(false);
  useEffect(() => {
    active.current = true;
    return () => { active.current = false; };
  }, []);

  const items = device.interfaces ? serviceItems(device.interfaces) : [];
  const actions = operations.filter(([name]) => device.interfaces?.services.includes(name));
  const item = items.find(entry => entry.semantic === selected) ?? items[0];
  const blocked = !connected || device.detail === false ? '等待连接设备'
    : device.busy ? '另一浏览器正在控制该设备'
    : device.connection.angle_echo_test ? '请先关闭角度收发测试' : '';
  const disabled = Boolean(blocked || pending);
  const run: Run = async (name, label, values, topic) => {
    if (disabled || inFlight.current) return;
    inFlight.current = true;
    setPending(label);
    setError('');
    try {
      const result = await send(device, topic ? 'command' : 'service', values ? { name, values } : { name });
      // Recovery can renew the device epoch before its service reply arrives.
      if (!active.current && name !== 'recover') return;
      const data = result.response;
      if (!result.ok || data?.success === false || data?.accepted === false) {
        throw new Error(result.error || String(data?.message || data?.error_code || '设备未确认'));
      }
      if (name.startsWith('get_')) {
        if (!data) throw new Error('未收到查询结果');
        return data;
      }
      if (name === 'recover') notify(device.id + '：设备恢复操作已完成');
      else {
        const sequence = data?.user_sequence ?? result.user_sequence;
        const id = sequence ? ' · 序号 ' + sequence : data?.command_id ? ' · 命令 ' + data.command_id : '';
        notify(label + '已提交' + id + '，请查看命令状态确认执行结果');
      }
    } catch (e) {
      const message = label + '：' + (e instanceof Error ? e.message : '请求失败，未自动重试');
      if (active.current) setError(message);
      else if (name === 'recover') notify(device.id + '：' + message);
    } finally {
      inFlight.current = false;
      if (active.current) setPending('');
    }
  };

  return <section className="surface service-panel">
    <div className="surface-header"><h2>参数与服务</h2><span className="muted">仅手动查询</span></div>
    <div className="service-body">
      {!items.length && !actions.length && <p className="muted">当前设备暂无可用服务</p>}
      {blocked && <p className="muted">{blocked}</p>}
      {!device.description?.verified && <p className="muted">身份尚未验证，仅可查询或恢复连接。</p>}
      {item && <>
        <label className="service-select">查询与设置
          <select value={item.semantic} disabled={Boolean(pending)}
            onChange={e => { setSelected(e.target.value); setError(''); }}>
            {items.map(entry => <option key={entry.semantic} value={entry.semantic}>
              {entry.label} · {[entry.read && '查询', entry.write && (entry.topic ? '单次发送' : '修改')].filter(Boolean).join(' / ')}
            </option>)}
          </select>
        </label>
        <Parameter key={JSON.stringify([item.semantic, item.read, item.write, device.interfaces?.writers[item.semantic],
          device.interfaces?.channels[telemetryKey(item)], item.write && device.device_info?.serial_number])}
          item={item} device={device} disabled={disabled} run={run}/>
      </>}
      {pending && <p role="status">{pending} · 等待响应…</p>}
      {error && <p role="alert" className="error">{error}</p>}
      {actions.length > 0 && <div className="service-row service-actions">
        <h2>设备操作</h2>
        {actions.map(([name, label, detail]) => <button key={name} title={detail}
          className={name === 'calibrate' ? 'button danger' : 'button'}
          disabled={disabled || (name !== 'recover' && !device.description?.verified)}
          onClick={() => { if (window.confirm(device.id + '：确认' + label + '？\n' + detail)) void run(name, label); }}>
          {label}
        </button>)}
      </div>}
    </div>
  </section>;
}
