import * as THREE from 'three';
import {OrbitControls} from 'three/examples/jsm/controls/OrbitControls.js';

function coordinateLabel(text, color) {
 const canvas = document.createElement('canvas');
 canvas.width = 256;
 canvas.height = 64;
 const context = canvas.getContext('2d');
 context.font = '28px Segoe UI';
 context.fillStyle = color;
 context.fillText(text, 5, 42);
 const texture = new THREE.CanvasTexture(canvas);
 const sprite = new THREE.Sprite(new THREE.SpriteMaterial({map: texture, depthTest: false}));
 sprite.scale.set(0.28, 0.07, 1);
 return sprite;
}

export function showRobotArm(model, arm) {
 model?.traverse(mesh => {
  if (!mesh.isMesh) return;
  let link = mesh.parent;
  while (link && !link.isURDFLink) link = link.parent;
  mesh.visible = !!link?.name.startsWith(`openarm_${arm}_`);
 });
}

export function robotTcpPose(model, arm) {
 model.updateMatrixWorld(true);
 const tcp = model.links[`openarm_${arm}_hand_tcp`];
 if (!tcp) throw Error('模型缺少夹爪 TCP');
 const position = tcp.getWorldPosition(new THREE.Vector3());
 const quaternion = tcp.getWorldQuaternion(new THREE.Quaternion());
 const {x, y, z, w} = quaternion;
 return {position, orientation: {x, y, z, w}};
}

export function createRobotWorkspace(container) {
 const axisHelpers = [];
 const scene = new THREE.Scene();
 scene.background = new THREE.Color(0x292f32);
 const camera = new THREE.PerspectiveCamera(40, 1, 0.01, 30);
 camera.up.set(0, 0, 1);
 const renderer = new THREE.WebGLRenderer({antialias: true});
 renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
 renderer.outputColorSpace = THREE.SRGBColorSpace;
 container.append(renderer.domElement);
 const controls = new OrbitControls(camera, renderer.domElement);
 controls.enableDamping = true;

 function resetView() {
  camera.position.set(1.45, 1.53, 1.26);
  controls.target.set(0, 0, 0.43);
  controls.update();
 }
 resetView();
 scene.add(new THREE.HemisphereLight(0xffffff, 0x6b8190, 1.5));
 const light = new THREE.DirectionalLight(0xffffff, 1.8);
 light.position.set(2, 1, 4);
 scene.add(light);
 const grid = new THREE.GridHelper(3, 30, 0x6c7b80, 0x414c51);
 grid.rotation.x = Math.PI / 2;
 scene.add(grid);
 const axes = new THREE.Group();
 axes.name = 'world-coordinate-axes';
 scene.add(axes);
 axisHelpers.push(axes);

 const directions = [
  [new THREE.Vector3(1, 0, 0), 1.1, 0xc34b45],
  [new THREE.Vector3(0, 1, 0), 1.1, 0x25854b],
  [new THREE.Vector3(0, 0, 1), 1.2, 0x267ad1]
 ];
 for (const [direction, length, color] of directions) {
  const material = new THREE.MeshBasicMaterial({color, depthTest: false, depthWrite: false, transparent: true, opacity: 0.85});
  const negative = 0.22, head = 0.065;
  const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.0035, 0.0035, length + negative - head, 8), material);
  shaft.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), direction);
  shaft.position.copy(direction).multiplyScalar((length - head - negative) / 2);
  shaft.renderOrder = 10;
  axes.add(shaft);
  const arrow = new THREE.Mesh(new THREE.ConeGeometry(0.018, head, 16), material);
  arrow.quaternion.copy(shaft.quaternion);
  arrow.position.copy(direction).multiplyScalar(length - head / 2);
  arrow.renderOrder = 10;
  axes.add(arrow);
 }

 const labels = [
  ['X', '#b44b46', [1.16, 0, 0]],
  ['Y', '#398457', [0, 1.16, 0]],
  ['Z', '#367abe', [0, 0, 1.26]],
  ['world (0,0,0)', '#526c7f', [0, 0, -0.06]]
 ];
 for (const [text, color, position] of labels) {
  const sprite = coordinateLabel(text, color);
  sprite.position.set(...position);
  sprite.renderOrder = 11;
  scene.add(sprite);
  axisHelpers.push(sprite);
 }

 const targetMarker = new THREE.Mesh(new THREE.SphereGeometry(0.006), new THREE.MeshBasicMaterial({color: 0x149ac9}));
 targetMarker.visible = false;
 scene.add(targetMarker);
 const trail = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({color: 0x168cbd}));
 trail.visible = false;
 scene.add(trail);
 new ResizeObserver(() => {
  const width = container.clientWidth, height = container.clientHeight;
  renderer.setSize(width, height, false);
  camera.aspect = width / height;
  camera.updateProjectionMatrix();
 }).observe(container);

 function createGhost(robot, color) {
  const model = robot.clone();
  const material = new THREE.MeshBasicMaterial({color, transparent: true, opacity: 0.24, depthWrite: false, depthTest: false});
  model.traverse(object => {
   if (object.isMesh) {
    object.material = material;
    object.renderOrder = 4;
   }
   if (object.type === 'AxesHelper') object.visible = false;
  });
  scene.add(model);
  return model;
 }

 function addTcpAxes(robot) {
  for (const arm of ['left', 'right']) {
   const tcp = robot.links[`openarm_${arm}_hand_tcp`];
   if (!tcp) continue;
   const helper = new THREE.AxesHelper(0.1);
   tcp.add(helper);
   axisHelpers.push(helper);
  }
 }

 function drawTrail(plan, ghost, actual) {
  showRobotArm(ghost, plan.side);
  const points = [];
  const trajectory = plan.trajectory.joint_trajectory;
  for (const point of trajectory.points) {
   ghost.setJointValues(actual);
   trajectory.joint_names.forEach((name, index) => ghost.setJointValue(name, point.positions[index]));
   ghost.updateMatrixWorld(true);
   points.push(ghost.links[`openarm_${plan.side}_hand_tcp`].getWorldPosition(new THREE.Vector3()));
  }
  trail.geometry.dispose();
  trail.geometry = new THREE.BufferGeometry().setFromPoints(points);
  trail.visible = true;
 }

 function render({plan, ghost, actual, previewTime, now}) {
  if (plan && ghost && plan.source !== 'jog') {
   const trajectory = plan.trajectory.joint_trajectory;
   const points = trajectory.points;
   const duration = points.at(-1).time_from_start.sec + points.at(-1).time_from_start.nanosec / 1e9;
   const time = ((now - previewTime) / 1000) % (duration + 1);
   let index = points.findIndex(point => point.time_from_start.sec + point.time_from_start.nanosec / 1e9 >= time);
   if (index < 0) index = points.length - 1;
   const end = points[index], start = points[Math.max(0, index - 1)];
   const startTime = start.time_from_start.sec + start.time_from_start.nanosec / 1e9;
   const endTime = end.time_from_start.sec + end.time_from_start.nanosec / 1e9;
   const alpha = endTime > startTime ? THREE.MathUtils.clamp((time - startTime) / (endTime - startTime), 0, 1) : 1;
   ghost.setJointValues(actual);
   trajectory.joint_names.forEach((name, joint) => ghost.setJointValue(name, THREE.MathUtils.lerp(start.positions[joint], end.positions[joint], alpha)));
  }
  controls.update();
  renderer.render(scene, camera);
 }

 return {scene, axisHelpers, targetMarker, trail, resetView, createGhost, addTcpAxes, drawTrail, render,
  compile() { renderer.compile(scene, camera); }};
}
