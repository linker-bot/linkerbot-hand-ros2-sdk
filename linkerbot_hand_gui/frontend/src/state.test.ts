import { describe, expect, it } from 'vitest';
import { mergeState, type StateDevice } from './state';
import type { Device } from './types';
const sample = (sequence: string) => ({meta: {sequence}, raw: [0]}) as Device['history'][number];
const initial = (): StateDevice => ({id: 'left', epoch: 'a', generation: '1', detail: true,
  capabilities: {revision: 'v1'} as Device['capabilities'], connection: {angles_hz: 50},
  model: {available: true}, streams: {}, statuses: [], target: [1], ready: true,
  history_reset: true, history: [sample('1')]});

describe('shared state protocol', () => {
  it('retains omitted metadata and merges history once without mutating the input', () => {
    const first = mergeState([], [initial()]);
    const second = mergeState(first, [{id: 'left', epoch: 'a', generation: '1', detail: true,
      streams: {}, history: [sample('2')], target: null}]);
    expect(second[0].capabilities?.revision).toBe('v1');
    expect(second[0].connection.angles_hz).toBe(50);
    expect(second[0].model.available).toBe(true);
    expect(second[0].target).toBeNull();
    expect(second[0].history.map(s => s.meta.sequence)).toEqual(['1', '2']);
    expect(first[0].history).toHaveLength(1);
    const idle = mergeState(second, [{id: 'left', epoch: 'a', generation: '1', detail: true, history: []}]);
    expect(idle[0].history).toBe(second[0].history);
    expect(idle[0].history).toHaveLength(2);
  });
  it('resets bounded history on overflow, new identity or full-window recovery', () => {
    let devices = mergeState([], [initial()]);
    devices = mergeState(devices, [{id: 'left', epoch: 'a', generation: '1', detail: true,
      history: Array.from({length: 300}, (_, i) => sample(String(i + 2)))}]);
    expect(devices[0].history).toHaveLength(240);
    expect(devices[0].history[0].meta.sequence).toBe('62');
    devices = mergeState(devices, [{id: 'left', epoch: 'b', generation: '2', detail: true, history: [sample('1')]}]);
    expect(devices[0].history).toHaveLength(1);
    devices = mergeState(devices, [{id: 'left', epoch: 'b', generation: '2', detail: true, history_reset: true, history: [sample('4')]}]);
    expect(devices[0].history.map(s => s.meta.sequence)).toEqual(['4']);
  });
  it('clears unselected details and removes disappeared devices without restoring old targets', () => {
    const first = mergeState([], [initial()]);
    const overview = mergeState(first, [{id: 'left', epoch: 'a', generation: '1', detail: false,
      streams: {}, statuses: [], target: null, history: []}]);
    expect(overview[0].history).toEqual([]);
    expect(overview[0].streams).toEqual({});
    expect(overview[0].target).toBeNull();
    expect(mergeState(overview, [])).toEqual([]);
    const returned = mergeState([], [{id: 'left', epoch: 'c', generation: '1', detail: false, capabilities: null}]);
    expect(returned[0].capabilities).toBeNull();
    expect(returned[0].model.available).toBe(false);
  });
});

it('clears tactile history when the same endpoint reuses its generation', () => {
  const first = mergeState([], [initial()]);
  first[0].tactile_history = [{key:'thumb', points:[{at:performance.now()/1000, value:5}]} as NonNullable<Device['tactile_history']>[number]];
  const [next] = mergeState(first, [{id:'left', epoch:'restarted', generation:'1', detail:true}]);
  expect(next.tactile_history).toEqual([]);
  expect(next.capabilities).toBe(first[0].capabilities);
});
