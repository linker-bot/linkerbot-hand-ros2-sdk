import { useEffect, useLayoutEffect, useRef, useState } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { OBJLoader } from 'three/addons/loaders/OBJLoader.js';
import URDFLoader, { type URDFRobot } from 'urdf-loader';
import { createPad, paintPad } from './tactilePad';
import type { Device, Region } from './types';
import { color, finite, regionPeak } from './data';

function dispose(object: THREE.Object3D) {
  object.traverse(child => {
    if (!(child instanceof THREE.Mesh) && !(child instanceof THREE.LineSegments)) return;
    child.geometry.dispose();
    const materials = Array.isArray(child.material) ? child.material : [child.material];
    for (const material of materials) {
      for (const value of Object.values(material)) if (value instanceof THREE.Texture) value.dispose();
      material.dispose();
    }
  });
}

export default function ModelView({ device, regions, minimum, maximum, heat }: {
  device: Device; regions: Region[]; minimum: number; maximum: number; heat: boolean;
}) {
  const stage = useRef<HTMLDivElement>(null);
  const latest = useRef({ device, regions, minimum, maximum, heat });
  latest.current = { device, regions, minimum, maximum, heat };
  const reset = useRef<() => void>(() => {});
  const wake = useRef<() => void>(() => {});
  const [message, setMessage] = useState('加载 URDF 与网格…');
  const [failed, setFailed] = useState(false);
  const url = device.model.urdf_url;

  // OrbitControls removes document listeners via canvas.getRootNode().
  // Dispose while React still has the canvas attached to that document.
  useLayoutEffect(() => {
    const host = stage.current;
    if (!host || !url) return;
    let alive = true, frame = 0, robot: URDFRobot | null = null;
    let renderer: THREE.WebGLRenderer;
    setMessage('加载 URDF 与网格…'); setFailed(false);
    try { renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false }); }
    catch { setMessage('浏览器无法创建三维视图，请检查 WebGL 支持'); setFailed(true); return; }
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.setClearColor('#f6f9f9'); renderer.outputColorSpace = THREE.SRGBColorSpace;
    host.appendChild(renderer.domElement);
    renderer.domElement.setAttribute('aria-label', 'URDF 三维模型，鼠标拖动旋转，滚轮缩放');
    const scene = new THREE.Scene();
    const camera = new THREE.PerspectiveCamera(38, 1, 0.001, 20);
    camera.up.set(0, 0, 1); camera.position.set(0.4, -0.5, 0.3);
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true; controls.minDistance = 0.07; controls.maxDistance = 2;
    scene.add(new THREE.HemisphereLight(0xffffff, 0x88959d, 2.5));
    const light = new THREE.DirectionalLight(0xffffff, 3); light.position.set(1, -2, 2); scene.add(light);
    const grid = new THREE.GridHelper(1, 20, '#dbe5e4', '#e6eded'); grid.rotation.x = Math.PI / 2; grid.position.z = -0.02; scene.add(grid);
    const manager = new THREE.LoadingManager();
    const originals = new Map<THREE.Material, THREE.Color>();
    const regionMaterials = new Map<string, Set<THREE.Material>>();
    const pads = new Map<string, NonNullable<ReturnType<typeof createPad>>>();
    let previousPose = '', previousHeat = '', dirty = true;
    let applied: typeof latest.current | null = null;
    const schedule = () => {
      if (alive && !frame && !document.hidden) frame = requestAnimationFrame(animate);
    };
    wake.current = schedule;
    const cameraChanged = () => { dirty = true; schedule(); };
    controls.addEventListener('change', cameraChanged);
    const visibility = () => {
      if (document.hidden) { cancelAnimationFrame(frame); frame = 0; }
      else { dirty = true; schedule(); }
    };
    document.addEventListener('visibilitychange', visibility);
    const fit = () => {
      if (!robot) return;
      robot.updateMatrixWorld(true);
      const box = new THREE.Box3().setFromObject(robot), center = box.getCenter(new THREE.Vector3());
      const size = box.getSize(new THREE.Vector3()).length();
      if (!Number.isFinite(size) || size === 0) return;
      controls.target.copy(center);
      const vertical = THREE.MathUtils.degToRad(camera.fov);
      const horizontal = 2 * Math.atan(Math.tan(vertical / 2) * camera.aspect);
      const distance = size / (2 * Math.sin(Math.min(vertical, horizontal) / 2)) * 1.1;
      camera.position.copy(center).add(new THREE.Vector3(1.4, -1.9, 0.8).normalize().multiplyScalar(distance));
      controls.update(); dirty = true; schedule();
    };
    reset.current = fit;
    let meshFailed = false;
    manager.onError = () => { meshFailed = true; if (alive) { setMessage('部分模型资源加载失败'); setFailed(true); } };
    manager.onLoad = () => {
      if (!alive || !robot) return;
      // URDF parsing finishes before asynchronous meshes. Clone only once
      // those meshes exist, including materials shared by several links.
      const replaced = new Set<THREE.Material>();
      robot.traverse(object => {
        if (!(object instanceof THREE.Mesh)) return;
        const clone = (material: THREE.Material) => {
          replaced.add(material);
          const copy = material.clone();
          if ('color' in copy && copy.color instanceof THREE.Color) originals.set(copy, copy.color.clone());
          return copy;
        };
        object.material = Array.isArray(object.material) ? object.material.map(clone) : clone(object.material);
      });
      // Clones retain the textures, but the replaced material GPU programs
      // can be released once all shared references have been replaced.
      for (const material of replaced) material.dispose();
      for (const [finger, name] of Object.entries(latest.current.device.model.tactile_links || {})) {
        const materials = new Set<THREE.Material>();
        for (const visual of robot.links[name]?.children.filter(child => 'isURDFVisual' in child) || []) {
          visual.traverse(object => {
            if (object instanceof THREE.Mesh) for (const material of Array.isArray(object.material) ? object.material : [object.material]) materials.add(material);
          });
        }
        regionMaterials.set(finger, materials);
        const link = robot.links[name];
        const joint = link?.parent;
        if (link && joint && 'axis' in joint && joint.axis instanceof THREE.Vector3) {
          const pad = createPad(link, link.children.filter(child => 'isURDFVisual' in child), joint.axis);
          if (pad) pads.set(finger, pad);
        }
      }
      previousPose = previousHeat = ''; applied = null; dirty = true;
      fit(); if (!meshFailed) setMessage('');
    };
    const loader = new URDFLoader(manager);
    loader.parseCollision = false;
    loader.loadMeshCb = (path, meshManager, done) => {
      const extension = path.split('?')[0].split('.').pop()?.toLowerCase();
      const deliver = (object: THREE.Object3D) => { if (alive) done(object); else dispose(object); };
      const fail = (error: unknown) => {
        meshFailed = true;
        if (alive) { setMessage('部分模型资源加载失败'); setFailed(true); done(new THREE.Group(), error instanceof Error ? error : new Error(String(error))); }
      };
      if (extension === 'glb' || extension === 'gltf') {
        new GLTFLoader(meshManager).load(path, gltf => deliver(gltf.scene), undefined, fail);
      } else if (extension === 'stl') {
        new STLLoader(meshManager).load(path, geometry => deliver(new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({ color: '#bac4cb', metalness: 0.15, roughness: 0.55 }))), undefined, fail);
      } else if (extension === 'obj') {
        new OBJLoader(meshManager).load(path, deliver, undefined, fail);
      } else fail(new Error(`不支持的网格类型 ${extension}`));
    };
    loader.load(url, loaded => {
      if (!alive) { dispose(loaded); return; }
      robot = loaded;
      scene.add(robot); fit();
    }, undefined, error => { if (alive) { setMessage(`URDF 加载失败：${String(error)}`); setFailed(true); } });
    const observer = new ResizeObserver(() => {
      const { width, height } = host.getBoundingClientRect();
      if (width < 1 || height < 1) return;
      renderer.setSize(width, height, false); camera.aspect = width / height; camera.updateProjectionMatrix(); dirty = true; schedule();
    });
    observer.observe(host);
    function animate() {
      frame = 0;
      if (!alive || document.hidden) return;
      const current = latest.current;
      if (robot && current !== applied) {
        applied = current;
        const angles = current.device.streams.angles;
        const pose = JSON.stringify([angles?.data.raw, angles?.data.percent, angles?.data.percent_valid, angles?.data.meta.valid, angles?.stale, angles?.data.meta.origin, current.device.epoch, current.device.model.binding]);
        if (pose !== previousPose && angles?.data.meta.valid && !angles.stale && [1, 2, 3, 4].includes(angles.data.meta.origin)) {
          dirty = true;
          for (const binding of current.device.model.binding || []) {
            const raw = angles.data.raw[binding.index];
            if (finite(binding.raw_minimum) && finite(binding.raw_maximum) && binding.raw_maximum > binding.raw_minimum) {
              if (finite(raw)) {
                const ratio = Math.max(0, Math.min(1, (raw - binding.raw_minimum) / (binding.raw_maximum - binding.raw_minimum)));
                robot.setJointValue(binding.joint, binding.lower + ratio * (binding.upper - binding.lower));
              }
              continue;
            }
            const percent = angles.data.percent[binding.index];
            if (!angles.data.percent_valid[binding.index] || !finite(percent)) continue;
            const ratio = (100 - Math.max(0, Math.min(100, percent))) / 100;
            robot.setJointValue(binding.joint, binding.lower + ratio * (binding.upper - binding.lower));
          }
        }
        previousPose = pose;
        const heatState = current.heat ? JSON.stringify([current.minimum, current.maximum,
          current.regions.map(r => [r.finger, r.rows, r.columns, r.valid, r.stale, r.values])]) : 'off';
        if (heatState !== previousHeat) {
          for (const pad of pads.values()) pad.enabled.value = false;
          for (const [material, original] of originals) {
            if ('color' in material && material.color instanceof THREE.Color) material.color.copy(original);
          }
          if (current.heat) for (const region of current.regions) {
            const pad = pads.get(region.finger);
            if (pad && paintPad(pad, region, current.minimum, current.maximum)) continue;
            if (current.device.capabilities?.identity.model.toUpperCase() === 'O6') continue;
            const peak = regionPeak(region);
            for (const material of regionMaterials.get(region.finger) || []) {
              if ('color' in material && material.color instanceof THREE.Color) material.color.set(color(peak, current.minimum, current.maximum));
            }
          }
          previousHeat = heatState; dirty = true;
        }
      }
      controls.update();
      if (dirty && !document.hidden) { renderer.render(scene, camera); dirty = false; }
    }
    schedule();
    return () => {
      alive = false; cancelAnimationFrame(frame); observer.disconnect();
      controls.removeEventListener('change', cameraChanged);
      // Three r181 disconnect() omits the keyup listener installed while Ctrl is held.
      const controlUp = (controls as OrbitControls & { _interceptControlUp?: EventListener })._interceptControlUp;
      if (controlUp) renderer.domElement.getRootNode().removeEventListener('keyup', controlUp, true);
      controls.dispose();
      document.removeEventListener('visibilitychange', visibility); wake.current = () => {};
      for (const pad of pads.values()) pad.samples.value?.dispose();
      dispose(scene); renderer.dispose(); renderer.forceContextLoss(); host.removeChild(renderer.domElement);
      reset.current = () => {};
    };
  }, [url]);

  // Data changes wake one frame; controls schedule only while damping changes.
  useEffect(() => { wake.current(); });

  return <section className="surface model-surface">
    <div className="surface-header"><h2>URDF 三维视图</h2><button className="button subtle" onClick={() => reset.current()}>复位视角</button></div>
    <div className="model-stage" ref={stage}>
      {!url && <div className="model-message"><strong>暂无匹配模型</strong><span>{device.model.reason}</span></div>}
      {url && message && <div className={`model-message ${failed ? 'error' : ''}`} role="status">{message}</div>}
      {url && !message && <span className="stage-caption">拖动旋转 · 滚轮缩放</span>}
      {url && device.streams.angles?.stale && <span className="stage-stale">角度反馈已过期 · 保留最后姿态</span>}
    </div>
    <div className="model-footer"><span>{device.model.pose_note || '关节控制与触觉查询可独立使用'}</span>{heat && <span>{device.model.tactile_note}</span>}</div>
  </section>;
}
