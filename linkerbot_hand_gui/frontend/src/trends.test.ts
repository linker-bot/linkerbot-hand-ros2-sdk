import { describe,it,expect } from 'vitest';
import { appendTactile, fromPercent, toPercent, linePath, selectedJoints, actualRates } from './trends';
import type { Device,Joint } from './types';
const joint={raw_angle_range:{integer_only:true},percent_mapping:{supported:true,raw_at_zero:255,raw_at_hundred:0}} as Joint;
const device=(seq:string,stale=false)=>({detail:true,description:{connection_generation:'1',model:'O6',sensors:[{sensor_name:'thumb',fields:[{semantic:'fn',unit:'raw',encoding:'U8',element_count:2,component_count:1,rows:1,columns:2}]}]},streams:{force_fn:{stale,data:{meta:{sequence:seq,connection_generation:'1'},sensors:[{raw:[0,5]}]}}}} as unknown as Device);
describe('display histories and units',()=>{
 it.each([-0.1,100.1,NaN,Infinity])('rejects invalid percent %s before integer rounding',value=>{
   expect(fromPercent(value,joint)).toBeNull();
 });
 it('maps inverted percent endpoints back to integer raw commands',()=>{expect(toPercent(255,joint)).toBe(0);expect(toPercent(0,joint)).toBe(100);expect(fromPercent(25,joint)).toBe(191)});
 it('records one peak per new sequence and creates a gap when queries stop',()=>{const one=appendTactile([],device('1'),0);expect(one[0].points[0].value).toBe(5);expect(appendTactile(one,device('1'),1)[0].points).toHaveLength(1);const off=appendTactile(one,device('1',true),2);expect(off[0].points.at(-1)?.value).toBeNull();const two=appendTactile(off,device('2'),3);expect(two[0].points).toHaveLength(3);expect(appendTactile(two,{detail:false} as Device,14)).toEqual([])});
 it('breaks graph paths on invalid readings instead of drawing zero',()=>{expect(linePath([{at:0,value:1},{at:1,value:null},{at:2,value:2}],0,2,0,3).match(/M/g)).toHaveLength(2)});
});

describe('finger selection and actual query rates',()=>{
 it('retains original indexes for noncontiguous finger joints',()=>{
  const joints=['thumb_root','index','thumb_tip','pinky'].map(name=>({name})) as Joint[];
  expect(selectedJoints(joints,'thumb').map(c=>c.index)).toEqual([0,2]);
  expect(selectedJoints(joints,'all')).toHaveLength(4);
 });
 it('uses SDK completion rates instead of requested connection values',()=>{
  const d={connection:{angles_hz:100,force_hz:50},diagnostics:{source:'sdk',age_s:.4,values:{channels:[{channel:'angles',achieved_hz:47.24},{channel:'force',achieved_hz:19.84}]}}} as unknown as Device;
  expect(actualRates(d).angles).toBe('47.2');expect(actualRates(d).force).toBe('19.8');
  d.diagnostics!.age_s=4;expect(actualRates(d).angles).toBe('—');
 });
 it('reads ROS metrics and never sums force channels or fills absent values',()=>{
  const d={diagnostics:{source:'ros2',age_s:1,values:{channel_angles_achieved_hz:'49.7',channel_force_achieved_hz:'29.5',channel_force_ft_achieved_hz:'10.2'}}} as unknown as Device;
  expect(actualRates(d).angles).toBe('49.7');expect(actualRates(d).force).toBe('10.2–29.5');
  expect(actualRates({connection:{angles_hz:50}} as Device).angles).toBe('—');
 });
});

it('resumes a valid reading after a gap with the same sequence', () => {
  const valid = appendTactile([], device('1'), 0);
  const gap = appendTactile(valid, device('1', true), 1);
  const restored = appendTactile(gap, device('1'), 2);
  expect(restored[0].points.map(point => point.value)).toEqual([5, null, 5]);
});
