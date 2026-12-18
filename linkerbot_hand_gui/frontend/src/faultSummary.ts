import { finite } from './data';
import type { Device } from './types';

/** Only a current diagnostic may describe the device as fault-free. */
export function faultSummary(device: Device, connected: boolean) {
  const faults = device.faults;
  if (!connected) return '连接已断开 · 故障诊断仅供历史参考';
  if (device.connection?.faults_hz === 0) return '查询已关闭 · 故障诊断仅供历史参考';
  if (device.connection?.polling_uncertain) return '查询设置未确认 · 故障诊断仅供历史参考';
  if (!faults?.message || !finite(faults.age_s)) return '等待有效故障诊断';
  if (faults.level === 3 || faults.age_s > 3) return '诊断已过期 · 故障诊断仅供历史参考';
  return faults.message;
}
