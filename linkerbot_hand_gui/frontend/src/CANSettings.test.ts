import { expect, it, vi } from 'vitest';
import { saveCAN } from './CANSettings';

const can = { mode: 'can', active_mode: 'can', brs: false, saved: false, can_switch_mode: true, message: '' };
const fd = { ...can, mode: 'can_fd', active_mode: 'can_fd' };

it('switches to FD before enabling BRS and only persists the last step', async () => {
  const request = vi.fn().mockResolvedValueOnce(fd).mockResolvedValueOnce({ ...fd, brs: true, saved: true });
  await saveCAN(can, {mode: 'can_fd', brs: true}, request, () => true);
  expect(request.mock.calls).toEqual([
    ['mode', {mode: 'can_fd', save: false}], ['brs', {brs: true, save: true}],
  ]);
});

it('never switches to classic CAN after losing the session or failing to confirm BRS off', async () => {
  const start = { ...fd, brs: true };
  let active = true;
  const disconnected = vi.fn(async () => { active = false; return fd; });
  await expect(saveCAN(start, can, disconnected, () => active)).rejects.toThrow('后续写入已停止');
  expect(disconnected.mock.calls).toEqual([['brs', {brs: false, save: false}]]);
  const mismatch = vi.fn(async () => start);
  await expect(saveCAN(start, can, mismatch, () => true)).rejects.toThrow('回读值与目标不符');
  expect(mismatch).toHaveBeenCalledTimes(1);
});
