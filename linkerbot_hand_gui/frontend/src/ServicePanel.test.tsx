import { renderToStaticMarkup } from 'react-dom/server';
import { expect, it, vi } from 'vitest';
import { ServicePanel, channelMismatch, rawValues, serviceItems } from './ServicePanel';
import type { Device, Range } from './types';

const byte: Range = { minimum: 0, maximum: 255, integer_only: true, has_step: false, step: 0 };

it('never pairs a reordered or incomplete set of query values with the joint writer', () => {
  const names = ['thumb_roll', 'index_root'];
  const interfaces = {
    services: ['get_configured_speeds'], topics: [], writers: { speeds: [byte, byte] },
    channels: { configured_speeds: [...names] },
  };
  const device = { interfaces, description: { joints: names.map(name => ({name})) } } as unknown as Device;
  const [item] = serviceItems(interfaces);
  expect(channelMismatch(device, item, 2)).toBe(false);
  expect(channelMismatch(device, item, 1)).toBe(true);
  interfaces.channels.configured_speeds.reverse();
  expect(channelMismatch(device, item, 2)).toBe(true);
  interfaces.channels.configured_speeds.pop();
  expect(channelMismatch(device, item)).toBe(true);
});

it('pairs declared services with writes and never infers a command from a state topic', () => {
  const items = serviceItems({
    services: ['get_stall_protection', 'set_stall_hold_currents', 'get_stall_thresholds',
      'get_configured_speeds', 'set_accelerations', 'get_configured_angles', 'force_set_angles', 'enable'],
    topics: ['torques', 'current_limits'],
    writers: { speeds: [byte], accelerations: [byte], stall_hold_currents: [byte], position_kp: [byte] },
    channels: {},
  });
  expect(items.filter(item => item.write).map(item => item.write).sort()).toEqual(
    ['set_accelerations', 'set_stall_hold_currents', 'speeds']);
  expect(items.find(item => item.semantic === 'speeds')).toMatchObject({ read: 'get_configured_speeds', topic: true });
  expect(items.find(item => item.semantic === 'stall_hold_currents')?.read).toBe('get_stall_protection');
  expect(items.find(item => item.semantic === 'stall_thresholds')?.read).toBe('get_stall_thresholds');
  expect(items.find(item => item.semantic === 'angles')?.write).toBeUndefined();
});

it('rejects an incomplete or invalid target instead of converting blanks to zero or clipping a joint', () => {
  const ranges = [byte, { ...byte, minimum: -2, maximum: 2, integer_only: false }];
  expect(rawValues(['255', '-1.25'], ranges)).toEqual([255, -1.25]);
  expect(rawValues(['0', '0'], ranges)).toEqual([0, 0]);
  for (const input of [[''], ['', '1'], [' ', '1'], ['1.5', '0'], ['1', '3'], ['256', '1'],
    ['1', 'Infinity'], ['1', '2', '3']]) expect(rawValues(input, ranges)).toBeUndefined();
  expect(rawValues([], [])).toBeUndefined();
});

it('renders only the offered operations and leaves recovery available without verified identity or angle feedback', () => {
  const device = {
    id: '/hand', connection: {}, ready: false, description: { verified: false },
    interfaces: { services: ['recover', 'clear_faults', 'get_device_info'], topics: [], channels: {}, writers: {} },
  } as unknown as Device;
  const send = vi.fn();
  const html = renderToStaticMarkup(<ServicePanel device={device} connected send={send} notify={vi.fn()}/>);
  expect(html).toMatch(/<button[^>]*disabled[^>]*>清除全部故障/);
  expect(html).toMatch(/<button(?![^>]*disabled)[^>]*>恢复连接/);
  expect(html).toMatch(/<button(?![^>]*disabled)[^>]*>查询设备信息/);
  expect(html).not.toContain('校准设备');
  expect(send).not.toHaveBeenCalled();
});
