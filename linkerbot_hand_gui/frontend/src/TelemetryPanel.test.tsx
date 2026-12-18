import { renderToStaticMarkup } from 'react-dom/server';
import { expect, it, vi } from 'vitest';
import { rateChanges, telemetryRows, TelemetryPanel } from './TelemetryPanel';
import type { Device } from './types';

it('submits only edited, available rates and allows swapping tactile plans atomically', () => {
  const device = {
    connection: { current_hz: 10, force_hz: 20, force_fn_hz: 0, speeds_hz: 0, command_rate_hz: 250 },
    interfaces: { topics: ['currents', 'force_fn', 'stall_protection', 'joint_states'] },
  } as unknown as Device;
  const rows = telemetryRows(device);
  expect(rateChanges(device, { current_hz: '0', command_rate_hz: '30', speeds_hz: '9' }, rows)).toEqual({ current_hz: 0 });
  expect(() => rateChanges(device, { force_fn_hz: '12' }, rows)).toThrow(/不能同时开启/);
  expect(rateChanges(device, { force_hz: '0', force_fn_hz: '12' }, rows)).toEqual({ force_hz: 0, force_fn_hz: 12 });
  expect(() => rateChanges(device, { current_hz: '' }, rows)).toThrow();
});

it('displays decoded simultaneous faults and never labels stale samples as normal', () => {
  const send = vi.fn();
  const device = {
    connection: { faults_hz: 5 }, interfaces: { topics: ['faults'], channels: {} },
    streams: { faults: { stale: true, data: { joints: [
      { joint_name: 'thumb_roll', codes: ['hand_layer_stall', 'actuator_layer_stall'], descriptions: ['手层堵转', '执行器层堵转'] },
      { joint_name: 'index', codes: [], descriptions: [] },
    ] } } },
  } as unknown as Device;
  const html = renderToStaticMarkup(<TelemetryPanel device={device} send={send} notify={vi.fn()} connected />);
  expect(html).toContain('手层堵转');
  expect(html).toContain('执行器层堵转');
  expect(html).toContain('样本已过期');
  expect(html).not.toContain('正常');
  expect(send).not.toHaveBeenCalled();
  device.streams.faults.stale = false;
  const offline = renderToStaticMarkup(<TelemetryPanel device={device} send={send} notify={vi.fn()} connected={false} />);
  expect(offline).not.toContain('正常');
  expect(offline).toContain('样本已过期');
});

it('does not show cached diagnostics as current after stopping fault polls', () => {
  const device = {
    connection: { faults_hz: 0 }, interfaces: { topics: [], channels: {} },
    description: { model: 'L6', streams: [{ semantic: 'faults' }] },
    streams: {}, faults: { message: '正常', age_s: 0.1, level: 0 },
  } as unknown as Device;
  const html = renderToStaticMarkup(<TelemetryPanel device={device} send={vi.fn()} notify={vi.fn()} connected />);
  expect(html).toContain('查询已关闭');
  expect(html).not.toContain('正常');
});

it('uses the shared CAN read for L20 fields when compact diagnostics omit them', () => {
  const device = {
    connection: { force_fns_hz: 0 }, interfaces: { topics: ['force_fns'], channels: {} }, streams: {},
    description: { model: 'L20', protocol: 'legacy', streams: [] },
    diagnostics: { age_s: 0.2, values: { channel_force_achieved_hz: '12.5' } },
  } as unknown as Device;
  const render = () => renderToStaticMarkup(<TelemetryPanel device={device} send={vi.fn()} notify={vi.fn()} connected />);
  expect(render()).toContain('12.5');
  device.description!.protocol = 'modbus_rtu';
  expect(render()).not.toContain('12.5');
});
