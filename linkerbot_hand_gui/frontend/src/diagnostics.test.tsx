import { renderToStaticMarkup } from 'react-dom/server';
import { expect, it, vi } from 'vitest';
import { Diagnostics, FrequencySettings } from './Panels';
import { AngleRates, RateLimit } from './AngleRates';
import type { Device } from './types';

function angleDevice() {
  return {
    generation: '8',
    connection: { angles_hz: 500, command_rate_hz: 0, angle_echo_test: true },
    diagnostics: {
      source: 'ros2', age_s: .2,
      angle_rates: { dispatch_hz: 241.2, feedback_hz: 240.8, read_hz: 239.4 },
      values: {
        connection_generation: '8', connected: 'True', command_rate_hz: '250',
        command_angle_target_superseded: '127', channel_angles_achieved_hz: '480.2',
        'angle_echo_test.achieved_hz': '241.1', 'angle_echo_test.running': 'true',
      },
    },
  } as unknown as Device;
}

it('keeps the fixed-pose test stoppable while showing live angle feedback', () => {
  const device = angleDevice();
  device.connection.angle_echo_configurable = true;
  const send = vi.fn();
  const render = () => renderToStaticMarkup(
    <FrequencySettings device={device} connected send={send} notify={vi.fn()} />
  );
  const html = render();
  expect(html).toContain('自适应固定姿态收发测试');
  expect(html).toContain('每条确认后再发下一条');
  expect(html).toContain('角度平均目标 500 Hz');
  expect(html).toContain('角度总反馈 480.2 Hz');
  expect(html).toContain('checked=""');
  expect(html).not.toContain('disabled=""');
  device.diagnostics!.values!.channel_angles_achieved_hz = '490.5';
  expect(render()).toContain('角度总反馈 490.5 Hz');
  expect(send).not.toHaveBeenCalled();
});

it('separates dispatch, command samples, reads, replacements and test completions', () => {
  const device = angleDevice();
  const html = renderToStaticMarkup(<AngleRates device={device} connected />);
  for (const value of ['241.2 Hz', '240.8 Hz', '239.4 Hz', '>127<', '241.1 Hz', '250 Hz', '超过下发上限'])
    expect(html).toContain(value);
  expect(html).not.toContain('480.2');
  const edit = renderToStaticMarkup(<RateLimit device={device} connected target={250} />);
  expect(edit).not.toContain('超过下发上限');
});

it('does not substitute an automatic sentinel or requested rate for missing observations', () => {
  const device = angleDevice();
  delete device.diagnostics;
  const render = () => renderToStaticMarkup(<AngleRates device={device} connected />);
  expect(render()).not.toContain('0 Hz');
  expect(render()).not.toContain('超过下发上限');
  device.connection.command_rate_hz = 300;
  expect(render()).toContain('300 Hz');
  expect(render()).toContain('超过下发上限');
});

it('hides previous test results, disconnected and stale rates, and mismatched generations', () => {
  const device = angleDevice();
  const render = (connected = true) => renderToStaticMarkup(<AngleRates device={device} connected={connected} />);
  expect(render(false)).not.toContain('241.2 Hz');
  device.diagnostics!.values!['angle_echo_test.running'] = 'false';
  expect(render()).not.toContain('241.1 Hz');
  device.diagnostics!.age_s = 3.2;
  expect(render()).not.toContain('241.2 Hz');
  device.diagnostics!.age_s = .1;
  device.diagnostics!.values!.connection_state = 'reconnecting';
  expect(render()).not.toContain('241.2 Hz');
  device.diagnostics!.values!.connection_state = 'connected';
  device.generation = '9';
  expect(render()).not.toContain('241.2 Hz');
  expect(render()).not.toContain('>127<');
});

it('shows a paused SDK channel and leaves an unknown bus counter unavailable', () => {
  const device = { diagnostics: { values: { transport: { bus_errors: null }, channels: [{ channel: 'angles', requested_hz: 100, achieved_hz: 0, timeouts: 3, missed_deadlines: 0, paused: true }] } } } as unknown as Device;
  const html = renderToStaticMarkup(<Diagnostics device={device}/>);
  expect(html).toContain('已暂停');
  expect(html).toContain('未提供');
});

it('parses the ROS paused flag without treating the string False as true', () => {
  const values = { channel_angles_requested_hz: '100', channel_angles_achieved_hz: '99', channel_angles_timeouts: '0', channel_angles_missed_deadlines: '0', channel_angles_paused: 'False' };
  const device = { diagnostics: { values } } as unknown as Device;
  expect(renderToStaticMarkup(<Diagnostics device={device}/>)).not.toContain('已暂停');
  values.channel_angles_paused = 'True';
  expect(renderToStaticMarkup(<Diagnostics device={device}/>)).toContain('已暂停');
});

it('shows decoded device faults alongside transport counters', () => {
  const device = { diagnostics: { values: { transport_bus_errors: '0' } }, faults: { message: '设备报告故障', values: { thumb: 'over_current: 过流' }, age_s: .2 } } as unknown as Device;
  const html = renderToStaticMarkup(<Diagnostics device={device}/>);
  expect(html).toContain('over_current: 过流');
  expect(html).toContain('总线错误');
});

it.each([
  [false, 5, false, 0, 0.2, '连接已断开'],
  [true, 0, false, 0, 0.2, '查询已关闭'],
  [true, 5, true, 0, 0.2, '查询设置未确认'],
  [true, 5, false, 0, 3.1, '诊断已过期'],
  [true, 5, false, 3, 0.2, '诊断已过期'],
  [true, 5, false, 0, undefined, '等待有效故障诊断'],
] as const)('rejects cached normal status: connected=%s rate=%s uncertain=%s level=%s age=%s',
  (connected, faults_hz, polling_uncertain, level, age_s, reason) => {
    const device = { connection: { faults_hz, polling_uncertain }, faults: { message: '设备正常', level, age_s } } as unknown as Device;
    const html = renderToStaticMarkup(<Diagnostics device={device} connected={connected} />);
    expect(html).toContain(reason);
    expect(html).not.toContain('设备正常');
  });

it('keeps a fresh normal diagnosis visible for a connected legacy driver', () => {
  const device = { connection: {}, faults: { message: '设备正常', level: 0, age_s: 0.1 } } as unknown as Device;
  expect(renderToStaticMarkup(<Diagnostics device={device} />)).toContain('设备正常');
});
