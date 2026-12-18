import { useEffect, useRef, useState } from 'react';
import type { Device } from './types';
import { finite, format, jointLabel } from './data';
import { faultSummary } from './faultSummary';
import { channelColor, linePath, palette, toPercent, selectedJoints, actualRates } from './trends';

export function AngleChart({ device, percent = false, finger = 'all' }: { device: Device; percent?: boolean; finger?:string }) {
  const channels = selectedJoints(device.description?.joints || [],finger);
  const joints=channels.map(c=>c.joint);
  const samples = device.history;
  const stamp = (s: Device['history'][number]) => s.meta.collected_at.sec+s.meta.collected_at.nanosec/1e9;
  const end = samples.length ? stamp(samples[samples.length-1]) : 0;
  const first = samples.length ? stamp(samples[0]) : 0;
  const lower = percent ? 0 : Math.min(...joints.map(j=>j.raw_angle_range.minimum),0);
  const upper = percent ? 100 : Math.max(...joints.map(j=>j.raw_angle_range.maximum),1);
  return <section className="surface chart angle-chart"><div className="surface-header"><h2>{finger==='all' ? '全部关节角度反馈' : '所选手指角度反馈'}</h2><span className="muted">{percent ? 'Percent %' : `Raw ${lower}–${upper}`}</span></div>
    <svg viewBox="0 0 700 180" role="img" aria-label={finger==='all'?'全部关节角度曲线':'所选手指角度曲线'}><text x="3" y="25">{upper}</text><text x="3" y="150">{lower}</text><line x1="40" y1="150" x2="680" y2="150" stroke="#dce5e5"/>{channels.map(({joint,index})=><path key={joint.name} stroke={channelColor(index)} fill="none" strokeWidth="1.7" d={linePath(samples.map(s=>({at:stamp(s),value:finite(s.raw[index]) ? percent ? toPercent(s.raw[index] as number,joint) : s.raw[index] : null})),first,end,lower,upper)} />)}</svg>
    <div className="chart-legend">{channels.map(({joint,index})=><span key={joint.name}><i style={{background:channelColor(index)}}/>{jointLabel(joint.name)}</span>)}</div>
    <p className="chart-caption">设备实际返回值 · {format(end-first)} 秒 · {samples.length} 个显示样本{device.connection.angles_hz===0 ? ' · 查询已关闭，保留历史' : ''}</p>
  </section>;
}

export function TactileChart({ device, selected, finger }: {device:Device;selected:string;finger:string}) {
  const traces=(device.tactile_history || []).filter(t=>t.field===selected && (finger==='all'||t.finger===finger));
  const now=performance.now()/1000, points=traces.flatMap(t=>t.points).filter(p=>p.at>=now-10);
  const values=points.map(p=>p.value).filter(finite), lower=Math.min(0,...values), upper=Math.max(1,...values);
  const matrix=selected.endsWith(':matrix') || traces.some(t=>t.matrix);
  const units=[...new Set(traces.map(t=>t.unit))];
  return <section className="surface chart tactile-chart"><div className="surface-header"><h2>{matrix ? '点阵峰值原始值' : traces.some(t => t.vectorMagnitude) ? '每指最大三轴模长' : `触觉 ${selected.split(':')[1] || ''}`} · 最近 10 秒</h2><span className="muted">{units.join(' / ') || 'raw'}</span></div>
    <svg viewBox="0 0 700 180" role="img" aria-label="最近十秒触觉曲线"><text x="3" y="25">{format(upper)}</text><text x="3" y="150">{format(lower)}</text><line x1="40" y1="150" x2="680" y2="150" stroke="#dce5e5"/>{traces.map((trace,index)=><path key={trace.key} d={linePath(trace.points.filter(p=>p.at>=now-10),now-10,now,lower,upper)} stroke={palette[index%palette.length]} fill="none" strokeWidth="2" />)}<text x="40" y="174">−10 s</text><text x="650" y="174">现在</text></svg>
    <div className="chart-legend">{traces.map((trace,index)=><span key={trace.key}><i style={{background:palette[index%palette.length]}}/>{trace.label}</span>)}</div>
    <p className="chart-caption">点阵取每指最大有效值，标量保持原值 · 页面观察历史，非总线全量记录 · 缺失或停止查询显示断点</p>
  </section>;
}

export function Diagnostics({device, connected = true}:{device:Device; connected?:boolean}) {
  const d=device.diagnostics, values=d?.values || {};
  const transport=(values.transport || {}) as Record<string,unknown>;
  const metric=(name:string)=>transport[name] ?? values[`transport_${name}`];
  const channels=(values.channels || Object.keys(values).filter(k=>/^channel_.+_requested_hz$/.test(k)).map(k=>{
    const name=k.slice(8,-13), prefix=`channel_${name}_`;
    return {channel:name,requested_hz:Number(values[prefix+'requested_hz']),achieved_hz:Number(values[prefix+'achieved_hz']),timeouts:Number(values[prefix+'timeouts']),missed_deadlines:Number(values[prefix+'missed_deadlines']),paused:String(values[prefix+'paused']).toLowerCase()==='true'};
  })) as {channel:string;requested_hz:number;achieved_hz:number;timeouts:number;missed_deadlines:number;paused?:boolean}[];
  return <section className="surface info-panel"><h2>通信诊断</h2><p className="muted">{d?.source ? `${d.source} · 更新于 ${format(d.age_s)} 秒前` : '等待后端诊断'} {d?.age_s && d.age_s>3 ? ' · 数据已过期' : ''}</p>
    <dl>{[['发送帧',metric('tx_frames')],['接收帧',metric('rx_frames')],['发送字节',metric('tx_bytes')],['接收字节',metric('rx_bytes')],['传输路径丢弃帧',metric('dropped_frames')],['总线错误',metric('bus_errors')],['路由未命中',metric('route_misses')],['连续错误',values.consecutive_errors],['最近错误',typeof values.recent_error==='object' ? JSON.stringify(values.recent_error) : values.recent_error_message ?? values.recent_error]].map(([label,value])=><div className="diagnostic-metric" key={String(label)}><dt>{String(label)}</dt><dd>{value===undefined || value===null || value==='none' ? '未提供' : String(value)}</dd></div>)}</dl>
    {channels.length>0 && <div className="diagnostic-channels">{channels.map(c=><p key={c.channel}>{c.channel}：请求 {format(c.requested_hz)} Hz / 完成 {format(c.achieved_hz)} Hz · 超时 {c.timeouts} · 错过调度 {c.missed_deadlines}{c.paused ? ' · 已暂停：主动读取或重新应用查询频率后重试' : ''}</p>)}</div>}
    {device.faults?.message && <div className="diagnostic-channels"><h3>设备故障</h3><p>{faultSummary(device, connected)}</p><dl>{Object.entries(device.faults.values || {}).filter(([key])=>!['sequence','collected_at.sec','collected_at.nanosec'].includes(key)).map(([key,value])=><div key={key}><dt>{jointLabel(key)}</dt><dd>{value}</dd></div>)}</dl></div>}
    <details><summary>当前诊断数据</summary><pre>{JSON.stringify(values,null,2)}</pre></details><p className="footnote">完整调试计数按需设置驱动参数 diagnostics_verbose=true。累计计数来自后端；共享传输可能包含同通道其他设备，丢弃计数不等于总线丢帧率。未提供的指标不填零。</p>
  </section>;
}

export function ModelManager({device,notify}:{device:Device;notify:(text:string)=>void}) {
  const [info,setInfo]=useState<{directory:string;choices:{model:string;bytes:number}[];installation:{state:string;model?:string;downloaded:number;total:number;error:string}}|null>(null);
  const [busy,setBusy]=useState(false),[error,setError]=useState('');
  const model=device.description?.model.toLowerCase() || '';
  useEffect(()=>{const controller=new AbortController();let alive=true;let timer:ReturnType<typeof setTimeout>;
    const read=async()=>{try{const r=await fetch('/api/models',{signal:controller.signal});if(!r.ok)throw new Error('读取模型目录失败');const value=await r.json();if(alive){setInfo(value);timer=setTimeout(read,['queued','downloading','validating'].includes(value.installation.state)?500:2500);}}catch(e){if(alive){setError(String(e));timer=setTimeout(read,3000);}}};void read();return()=>{alive=false;controller.abort();clearTimeout(timer)};
  },[]);
  const choice=info?.choices.find(c=>c.model===model), status=info?.installation;
  const active=busy || !!status&&['queued','downloading','validating'].includes(status.state);
  const install=async()=>{setBusy(true);setError('');try{const r=await fetch('/api/models/install',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({model})});if(!r.ok)throw new Error(await r.text());notify('开始下载模型，完成后自动加载');}catch(e){setError(String(e))}finally{setBusy(false)}};
  return <section className="surface model-help"><strong>{device.description?.model} 模型资源</strong><p>{choice ? `完整左右手及依赖 · ${(choice.bytes/1048576).toFixed(1)} MB` : '该型号暂未提供可下载模型'}</p><button className="button" disabled={!choice||active} onClick={()=>void install()}>{active ? '正在安装…' : device.model.available ? '重新下载安装' : '下载安装模型'}</button>{status&&<p role="status">{status.model?.toUpperCase()} {status.state==='complete'?'安装完成':status.state==='failed'?'下载失败':active?`下载 ${format(status.downloaded/1048576)} / ${format(status.total/1048576)} MB`:''}</p>}{(error||status?.error)&&<p className="error">{error||status?.error}，可重新点击下载。</p>}<p className="muted">保存到上位机电脑：{info?.directory || '读取中…'}。下载期间控制和查询可继续使用。</p></section>;
}

export function FrequencySettings({device,connected,send,notify}:{device:Device;connected:boolean;send:(d:Device,a:string,f?:Record<string,unknown>)=>Promise<{ok:boolean;error?:string}>;notify:(s:string)=>void}) {
  const [busy,setBusy]=useState(false);
  const [testing,setTesting]=useState(false);
  const current=useRef({device,send,notify});current.current={device,send,notify};
  const renewal=useRef<Promise<void>|null>(null);
  useEffect(()=>{if(!connected)setTesting(false)},[connected,device.generation]);
  useEffect(()=>{
    if(!testing||!connected)return;
    let active=true;
    const timer=setInterval(()=>{
      if(renewal.current)return;
      const c=current.current;
      renewal.current=(async()=>{
        const r=await c.send(c.device,'angle_echo_test',{enabled:true});
        if(!r.ok&&active){
          setTesting(false);c.notify(r.error||'收发测试续租失败，已停止');
          await c.send(current.current.device,'angle_echo_test',{enabled:false});
        }
      })().finally(()=>{renewal.current=null});
    },1000);
    return ()=>{active=false;clearInterval(timer)};
  },[testing,connected]);
  const echo=Boolean(device.connection.angle_echo_test);
  const supported=device.description?.angle_command_feedback;
  const toggleEcho=async(enabled:boolean)=>{
    setBusy(true);if(!enabled)setTesting(false);
    try{
      await renewal.current;
      const r=await send(current.current.device,'angle_echo_test',{enabled});
      if(r.ok)setTesting(enabled);
      notify(r.ok?(enabled?'当前角度收发测试已开启':'收发测试已停止，恢复纯查询'):r.error||'设置失败');
    }finally{setBusy(false)}
  };
  const echoError=device.diagnostics?.values?.['angle_echo_test.error'];
  const measured=actualRates(device);

  return <section className="surface info-panel"><h2>角度收发测试</h2><label className="actual-frequency"><input type="checkbox" aria-label="自适应当前角度收发测试" checked={echo} disabled={busy||!connected||device.busy||!device.connection.angle_echo_configurable||(!echo&&(!supported||!device.ready||device.paused))} onChange={e=>void toggleEcho(e.target.checked)}/> 自适应当前角度收发测试</label><p className="muted">默认关闭。开启后持续发送最新实测角度并使用回传；最多一条命令在途，不积压目标。测试目标频率跟随已应用的角度请求频率 {format(device.connection.angles_hz)} Hz；实际完成频率取决于 SDK 调度及设备回传。仅设备声明角度命令返回实测状态时可开启。ADAPTIVE 策略会在需要时补充角度查询。此操作会发送真实位置命令；手动控制需先关闭测试。断连或离开本设备后，5 秒续租到期即停止继续发送；不保存 Flash。</p>{echo&&<p className="muted">测试命令确认：{format(Number(device.diagnostics?.values?.['angle_echo_test.achieved_hz']))} Hz；下方角度总频率包括命令回传和自适应补充查询。</p>}{Boolean(echoError)&&<p className="error">收发测试：{String(echoError)}</p>}<p className="actual-frequency" title={measured.note}>实际完成频率：角度 {connected?measured.angles:'—'} Hz / 触觉 {connected?measured.force:'—'} Hz</p><p className="muted">请求设置：角度 {format(device.connection.angles_hz)} Hz / 默认触觉 {format(device.connection.force_hz)} Hz</p><p className="muted">查询频率请在「状态与轮询」中设置。</p>{Boolean(device.connection.polling_uncertain)&&<p className="error">上次查询设置未确认，请重新设置或等待后端确认。</p>}</section>;
}
