import type { Device } from './types';
import { appendTactile } from './trends';

// Protocol 2 always sends a complete endpoint list. Static metadata is omitted
// until it changes; only the selected endpoint carries live detail/history.
export type StateDevice = Pick<Device, 'id'> & Partial<Device> & { history_reset?: boolean };
export function mergeState(previous: Device[], incoming: StateDevice[]): Device[] {
  const old = new Map(previous.map(device => [device.id, device]));
  return incoming.map(update => {
    const before = old.get(update.id);
    const sameConnection = before?.epoch === update.epoch && before?.generation === update.generation;
    const delta = update.history || [];
    const history = update.detail === false ? [] : update.history_reset || !sameConnection
      ? delta : delta.length ? [...(before?.history || []), ...delta] : before?.history || [];
    const merged = {
      ...update,
      description: update.description === undefined ? before?.description ?? null : update.description,
      interfaces: update.interfaces === undefined ? before?.interfaces : update.interfaces,
      device_info: update.device_info === undefined ? before?.device_info ?? null : update.device_info,
      connection: update.connection ?? before?.connection ?? {},
      model: update.model ?? before?.model ?? { available: false },
      history: history.length > 240 ? history.slice(-240) : history,
    } as Device;
    merged.tactile_history = appendTactile(sameConnection && update.detail !== false ? before?.tactile_history || [] : [], merged, performance.now()/1000);
    return merged;
  });
}
