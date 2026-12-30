import { finite, format } from './data';
import { commandLimit, liveDiagnostics, rateNumber } from './trends';
import type { Device } from './types';

type Props = { device: Device; connected: boolean };

export function RateLimit({ device, connected, target }: Props & { target?: number }) {
  const limit = connected ? commandLimit(device) : undefined;
  const exceeds = finite(limit) && finite(target) && target > limit;
  return <p className={exceeds ? 'rate-limit exceeded' : 'rate-limit'}>
    命令下发上限 / Command limit：<strong>{format(limit)} Hz</strong>
    {exceeds && <span role="status" title="Angle target exceeds the command limit. Polling may run faster.">角度目标超过下发上限。查询可以更快，发送受启动参数 command_rate_hz 限制。</span>}
  </p>;
}

export function AngleRates({ device, connected }: Props) {
  const d = connected ? liveDiagnostics(device) : undefined;
  const rates = d?.angle_rates;
  const superseded = String(d?.values?.command_angle_target_superseded ?? '');
  const running = device.connection?.angle_echo_test &&
    String(d?.values?.['angle_echo_test.running']).toLowerCase() === 'true';
  const confirmed = running ? d?.values?.['angle_echo_test.achieved_hz'] : undefined;
  const hz = (value: unknown) => {
    const n = rateNumber(value);
    return n === undefined ? '—' : `${Number(n.toFixed(1))} Hz`;
  };
  return <div className="angle-rates">
    <RateLimit device={device} connected={connected} target={device.connection?.angles_hz} />
    <dl aria-label="角度收发统计">
      {[
        ['实际下发', 'Dispatched', hz(rates?.dispatch_hz)],
        ['命令反馈', 'Command feedback', hz(rates?.feedback_hz)],
        ['主动查询（含补查）', 'Active reads', hz(rates?.read_hz)],
        ['累计覆盖', 'Superseded', /^\d+$/.test(superseded) ? superseded : '—'],
        ['测试命令确认', 'Test completed', hz(confirmed)],
      ].map(([name, english, value]) => <div key={name}>
        <dt>{name}<small lang="en">{english}</small></dt>
        <dd>{value}</dd>
      </div>)}
    </dl>
    <p className="muted">前三项按相邻诊断估算，统计本驱动所有客户端。覆盖指尚未下发就被新目标替换。测试确认是本次测试的平均频率；缺少有效数据时显示「—」。</p>
  </div>;
}
