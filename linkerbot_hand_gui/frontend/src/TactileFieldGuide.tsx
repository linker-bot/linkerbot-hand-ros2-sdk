import type { Region } from './types';

const meanings: Record<string, string> = {
  fn: '法向力。沿接触面垂直方向受力。点阵中的每个值对应一个位置，可用来观察按压集中在哪里。',
  fns: '法向合力。传感器给出的整指接触区法向结果，可用来观察整体按压力的变化。',
  ft: '切向力。沿接触面方向的受力，例如沿指腹推物体时产生的力。',
  fts: '切向合力。整个接触区沿表面受力的大小，方向由 FdS 单独给出。',
  fd: '切向力方向。读数描述沿接触面的受力朝向。角度换算和零方向需由传感器标定确定。',
  fds: '切向合力方向。与 FtS 配对读取，分别表示整指切向受力的朝向和大小。协议未给出统一的角度换算和零方向。',
  px: '接近感应。观察物体靠近指尖时的响应，换算距离需要该型号的标定曲线。',
  xyz: '逐点三轴力。每个测点依次给出 X、Y、Z 三个分量，正负表示沿对应传感器轴的两个方向。',
  t: '传感器温度。O30 协议以摄氏度（℃）上报，直接读取。',
  matrix: '触觉点阵。每格对应一个采样位置，可用于比较接触分布。',
  force: '驱动上报的原始力读数，每个值对应一个传感器通道。',
};
for (const axis of ['X', 'Y', 'Z']) {
  meanings[axis.toLowerCase()] = `沿传感器 ${axis} 轴的力分量，正负表示方向。`;
  meanings[`${axis.toLowerCase()}s`] = `整个接触区沿传感器 ${axis} 轴的合力，正负表示方向。`;
}
const ranges: Record<string, string> = {
  U8: '0～255', I8: '−128～127', U16: '0～65,535', I16: '−32,768～32,767',
  U32: '0～4,294,967,295', I32: '−2,147,483,648～2,147,483,647',
  F32: '有限值约 −3.40×10³⁸～3.40×10³⁸',
};

export function TactileFieldGuide({ region, summary }: { region: Region; summary: Region[] }) {
  if (region.field === 'unavailable') return null;
  return <details className="field-guide"><summary>字段含义与数值范围</summary>
    <dl>{[region, ...summary].map(item => <div key={item.field}>
      <dt>{item.field}</dt><dd>{meanings[item.field.toLowerCase()] || '当前协议尚未定义此字段的含义。'}<br />
        {item.dataType && ranges[item.dataType] ? `${item.dataType} 编码范围 ${ranges[item.dataType]}` : '编码范围未提供'}
      </dd></div>)}</dl>
    {region.sensorRange !== undefined && <p>传感器上报的量程值 {region.sensorRange}（0x28），上报单位 {region.sensorUnit || '未提供'}（0x20）。</p>}
    <p>编码范围表示协议能传输的数值。各字段的物理上下限和换算系数需查对应型号的标定资料。raw 表示原始读数，色阶只影响颜色。</p>
  </details>;
}
