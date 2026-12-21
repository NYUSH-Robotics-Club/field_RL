// Run with node tests/test_cross_ui.mjs (Node 22.15+).
import assert from 'node:assert/strict';
import {registerHooks} from 'node:module';
import test from 'node:test';
import {carLabel, hitLabel, matchStatus, powerReadings} from '../web/cross.js';

// Resolve the browser import map to the bundled copy of Three.js.
const hooks = registerHooks({
  resolve(name, context, next) {
    if (name === 'three') name = '/vendor/three.module.js';
    if (name.startsWith('/vendor/')) name = new URL('../web' + name, import.meta.url).href;
    return next(name, context);
  },
});
import fs from 'node:fs';
const {Arena, teams, splitUpperMesh, crossRobot} = await import('../web/arena.js');
const {startControlLoop} = await import('../web/lab.js');
const {GLTFLoader} = await import('../web/vendor/GLTFLoader.js');
const T = await import('three');
hooks.deregister();

test('desktop input polls every 16 ms without forcing inactive controls', t => {
  t.mock.timers.enable({apis: ['setInterval']});
  const calls = [];
  const timer = startControlLoop((force = false) => calls.push(force));
  t.mock.timers.tick(15);
  assert.deepEqual(calls, []);
  t.mock.timers.tick(1);
  assert.deepEqual(calls, [false]);
  t.mock.timers.tick(144);
  assert.deepEqual(calls, Array(10).fill(false));
  clearInterval(timer);
});

test('team numbering, respawn and power readings', () => {
  const cars = [0, 0, 0, 1, 1, 1].map(team => ({team}));
  assert.equal(carLabel(cars, 5), '蓝03');
  assert.equal(hitLabel(cars, {shooter: 0, target: 3, damage: 20, plate: 'front'}),
    '红01 → 蓝01 · front −20');
  assert.equal(matchStatus({dead: true, respawn_s: 2.6}), '已阵亡 · 2.6 秒后复活');
  assert.equal(matchStatus({dead: false}), '');
  assert.deepEqual(powerReadings({power_w: 0, power_limit_w: 80,
    drive: {power_buffer_j: 42, power_buffer_max_j: 60}}),
    {watts: '0.0 / 80 W', buffer: '42.0 / 60 J', limited: false});
});

test('world meshes, team paint and reload remain independent of the renderer', async t => {
  // Only canvas drawing and file loading need stand-ins for a scene graph test.
  const context = {fillRect() {}, fillText() {}, createRadialGradient: () => ({addColorStop() {}})};
  globalThis.document = {createElement: () => ({getContext: () => context})};
  t.after(() => { delete globalThis.document });
  t.mock.method(GLTFLoader.prototype, 'loadAsync', async () => ({scene: new T.Group()}));
  const arena = Object.assign(Object.create(Arena.prototype), {scene: new T.Scene(), world: new T.Group()});
  await arena.load('ul1');
  arena.cross = {material: new T.MeshStandardMaterial(),
    parts: [{part: 'Team', full: new T.BoxGeometry(), lite: new T.BoxGeometry()}]};
  const cars = [0, 1].map(i => ({i, team: i, p: [0,0,0], q: [1,0,0,0], referee: {}, projectiles: []}));
  const state = {cars, field: 'ul1', chassis: {hubs: Array(4).fill([0,0,0])}, referee: {hits: []}};
  const frame = t => arena.update({...state, t});
  frame(0);
  assert.equal(arena.shots[0].length, 0);
  const paint = arena.cars[0].getObjectByName('Team').material;
  const leds = arena.cars[0].getObjectByName('ArmorLED');
  const number = arena.cars[0].getObjectByName('ArmorNumber');
  const blue = arena.cars[1].getObjectByName('ArmorLED').material;
  assert.equal(leds.count, 8);
  assert.equal(number.count, 4);
  assert.equal(number.material.map, arena.cars[1].getObjectByName('ArmorNumber').material.map);
  assert.equal(leds.material.color.getHex(), 0xff2e44);
  assert.equal(leds.material.emissiveIntensity, 1.5);
  assert.equal(blue.color.getHex(), 0x1f9bff);
  assert.equal(blue.emissive.getHex(), 0x1284ff);
  assert.equal(blue.emissiveIntensity, 1.6);
  cars[0].projectiles = Array.from({length: 16}, (_, i) => [i, i/4, i+1]);
  cars[1].projectiles = [[1,2,3]];
  frame(.05);
  const mesh = arena.shots[0][15];
  assert.deepEqual(mesh.position.toArray(), [15, 3.75, 16]);
  assert.equal(mesh.material.color.getHex(), 0xb8ff1a);
  assert.equal(mesh.material.emissive.getHex(), 0x96ff00);
  cars[0].projectiles = [];
  state.referee.hits.push({t: .08, target: 0});
  frame(.1);
  assert.ok(arena.shots[0].every(m => !m.visible));
  assert.ok(arena.shots[1][0].visible);
  assert.ok(paint.emissive.getHex());
  assert.equal(leds.material.emissive.getHex(), 0xffe29a);
  assert.equal(leds.material.emissiveIntensity, 2.4);
  cars[0].referee.dead = true;
  frame(.11); // Still inside the hit window.
  assert.equal(paint.color.getHex(), 0x383d46);
  assert.equal(paint.emissive.getHex(), 0);
  assert.equal(leds.material.color.getHex(), 0x262b33);
  assert.equal(leds.material.emissive.getHex(), 0);
  assert.equal(number.material.emissive.getHex(), 0);
  frame(.3);
  assert.equal(paint.emissive.getHex(), 0);
  assert.ok(!paint.color.equals(new T.Color(teams[0])));
  cars[0].referee.dead = false;
  frame(.35);
  assert.equal(leds.material.emissive.getHex(), 0xff1f38);
  assert.ok(paint.color.equals(new T.Color(teams[0])));
  state.referee.hits.push({t: .36, target: 0});
  frame(.38);
  assert.ok(paint.emissive.getHex());
  frame(.02);
  assert.equal(paint.emissive.getHex(), 0);
  await arena.load('ul1');
  assert.equal(arena.shots.length, 0);
  assert.equal(arena.hitUntil.length, 0);
  assert.equal(arena.scene.getObjectById(mesh.id), undefined);

  cars[0].profile = 'sample';
  cars[1].profile = 'heavy';
  frame(.4);
  const bars = arena.cars.map(c => c.children.find(obj =>
    obj.isInstancedMesh && obj.count === 8 && obj.material.isMeshBasicMaterial).material);
  const colors = () => bars.map(m => '#' + m.color.getHexString());
  assert.deepEqual(colors(), teams);
  cars[0].referee.dead = cars[1].referee.offline = true;
  frame(.42);
  assert.deepEqual(colors(), ['#1f2126', '#1f2126']);
  cars[0].referee.dead = cars[1].referee.offline = false;
  frame(.44);
  assert.deepEqual(colors(), teams);
});

test('articulated turret hierarchy, launcher head mount, and head-mounted FPV camera', async t => {
  const context = {fillRect() {}, fillText() {}, createRadialGradient: () => ({addColorStop() {}})};
  globalThis.document = {createElement: () => ({getContext: () => context})};
  t.after(() => { delete globalThis.document });
  const assembly = JSON.parse(fs.readFileSync(new URL('../local-models/cross-turret-assembly.json', import.meta.url), 'utf8'));
  const asset = {
    material: new T.MeshStandardMaterial(),
    assembly,
    parts: [
      {part: 'Frame', full: new T.BoxGeometry(), lite: new T.BoxGeometry()},
      {part: 'Team', full: new T.BoxGeometry(), lite: new T.BoxGeometry()},
      {part: 'Turret_yaw', full: new T.BoxGeometry(), lite: new T.BoxGeometry()},
      {part: 'Turret_lift', full: new T.BoxGeometry(), lite: new T.BoxGeometry()},
      {part: 'Turret_head', full: new T.BoxGeometry(), lite: new T.BoxGeometry()},
      {part: 'Turret_launcher', full: new T.BoxGeometry(), lite: new T.BoxGeometry()},
    ],
  };
  const chassis = {
    hubs: Array(4).fill([0, 0, 0]),
    turret_assembly: assembly,
    gimbal: {
      big_anchor: [0, 0, 0.02],
      small_anchor: [-0.03, 0, 0.167],
      launcher_mount: [-0.186, 0.006, -0.09],
      axes: {yaw: {axis: [0, 0, 1]}, big: {axis: [0, -1, 0]}, small: {axis: [0, 1, 0]}},
    },
    launcher: {
      chain: [0.075, 0.255], height: 0.09, frame_bottom: 0.035, deck: 0.035, mount: [0, 0],
      half: 0.01, magazine: [0.09, 0, 0.09], nip: [0.248, 0, 0.09], muzzle: [0.39, 0, 0.09],
      link_count: 16, link_length: 0.01125, link_width: 0.016, link_thickness: 0.004,
      sprocket_radius: 0.024, friction_radius: 0.03, friction_y: 0.0382, friction_half: 0.012,
      projectile_radius: 0.0084,
    },
  };
  const carObj = crossRobot(asset, {team: 0}, '01', chassis);
  // Verify parts are parented to the true articulated joints, NOT frozen on base.
  assert.equal(carObj.getObjectByName('Turret_yaw').parent, carObj.turret.yawGroup);
  assert.equal(carObj.getObjectByName('Turret_lift').parent, carObj.turret.liftGroup);
  assert.equal(carObj.getObjectByName('Turret_head').parent, carObj.turret.headGroup);
  assert.equal(carObj.getObjectByName('Turret_launcher').parent, carObj.turret.headGroup);
  // The CAD version retains just the transient effect at the legacy mount.
  const mountGroup = carObj.turret.headGroup.children.find(c => c.isGroup);
  assert.ok(mountGroup);
  assert.ok(Math.abs(mountGroup.position.x - (-0.186)) < 1e-6);
  assert.deepEqual(mountGroup.children.map(o=>o.name), ['Flash']);
  const fallback = crossRobot({...asset, parts: asset.parts.slice(0,2)}, {team: 0}, '01', chassis);
  assert.ok(fallback.getObjectByName('Flash').parent.children.length > chassis.launcher.link_count);

  // Check world height drops by > 0.11 m and stays level when big=small=1.1669 rad (retracted).
  carObj.updateWorldMatrix(true, true);
  const pExt = new T.Vector3();
  carObj.turret.headGroup.getWorldPosition(pExt);
  carObj.syncLauncher({gimbal: {joints: {yaw: 0.5, big: 1.166934, small: 1.166934}}}, 0.016);
  carObj.updateWorldMatrix(true, true);
  const pRet = new T.Vector3();
  const qRet = new T.Quaternion();
  carObj.turret.headGroup.getWorldPosition(pRet);
  carObj.turret.headGroup.getWorldQuaternion(qRet);
  assert.ok(pExt.z - pRet.z > 0.11, `expected head drop > 0.11 m, got ${pExt.z - pRet.z}`);
  const upWorld = new T.Vector3(0, 0, 1).applyQuaternion(qRet);
  assert.ok(Math.abs(upWorld.z - 1) < 1e-5, `folded head should stay level, got up.z=${upWorld.z}`);

  // Verify Arena.draw view===1 camera tracks headGroup yaw & fold!
  const arena = Object.assign(Object.create(Arena.prototype), {
    scene: new T.Scene(), world: new T.Group(), hall: new T.Group(),
    camera: new T.PerspectiveCamera(57, 1.5, 0.026, 150),
    render: {render() {}},
    cars: [carObj], cross: asset, field: 'ul1', ready: true, view: 1,
    orbit: 0, pitch: 0, dist: 1.93, operatorLens: null, software: false,
  });
  arena.world.add(carObj);
  carObj.position.set(0, 0, 0.1388);
  const state = {
    field: 'ul1',
    cars: [{i: 0, team: 0, p: [0, 0, 0.1388], q: [1, 0, 0, 0],
      drive: {gimbal: {joints: {yaw: 0, big: 0, small: 0}}}}],
  };
  arena.draw(state, 0, 0.016);
  const camExtZ = arena.camera.position.z;
  const dirExt = new T.Vector3(0, 0, -1).applyQuaternion(arena.camera.quaternion);
  state.cars[0].drive.gimbal.joints = {yaw: Math.PI / 2, big: 1.166934, small: 1.166934};
  arena.draw(state, 0, 0.016);
  const camRetZ = arena.camera.position.z;
  const dirRet = new T.Vector3(0, 0, -1).applyQuaternion(arena.camera.quaternion);
  assert.ok(camExtZ - camRetZ > 0.11, `camera must drop with retracted head: ${camExtZ} -> ${camRetZ}`);
  assert.ok(dirExt.x > 0.99 && dirRet.y > 0.99, `camera must rotate with turret yaw: ext=${dirExt.toArray()} ret=${dirRet.toArray()}`);

  arena.view=0;
  arena.draw(state,0,.016);
  const follow=arena.camera.getWorldDirection(new T.Vector3());
  assert.ok(follow.y>.8&&Math.abs(follow.x)<1e-5,'Follow uses turret yaw, independent of fold');

  // Legacy replay frames without drive.gimbal.joints must reset turret pose to neutral (0), not keep live pose.
  carObj.syncLauncher({}, 0.016, false);
  carObj.updateWorldMatrix(true, true);
  const pReset = new T.Vector3();
  carObj.turret.headGroup.getWorldPosition(pReset);
  assert.ok(Math.abs(pReset.z - (0.1388 + 0.167)) < 1e-5, `legacy replay must reset head pose, got z=${pReset.z}`);
});

test('splitUpperMesh matches Python 1:1 on real cross.glb and assembly load fails loudly', async t => {
  const raw = fs.readFileSync(new URL('../local-models/cross.glb', import.meta.url));
  const jsonLen = raw.readUInt32LE(12);
  const gltf = JSON.parse(raw.subarray(20, 20 + jsonLen).toString('utf8'));
  const binBase = 20 + jsonLen + 8;
  const acc = i => {
    const a = gltf.accessors[i], v = gltf.bufferViews[a.bufferView];
    const off = binBase + (v.byteOffset || 0) + (a.byteOffset || 0);
    const w = {SCALAR: 1, VEC2: 2, VEC3: 3, VEC4: 4}[a.type];
    const Ctor = {5126: Float32Array, 5125: Uint32Array, 5123: Uint16Array, 5121: Uint8Array}[a.componentType];
    return new Ctor(raw.buffer, raw.byteOffset + off, a.count * w);
  };
  const node = gltf.nodes.find(n => n.name === 'Surface_cad1ee');
  const prim = gltf.meshes[node.mesh].primitives[0];
  const geo = new T.BufferGeometry();
  geo.setAttribute('position', new T.BufferAttribute(acc(prim.attributes.POSITION), 3));
  geo.setIndex(new T.BufferAttribute(acc(prim.indices), 1));
  const mesh = new T.Mesh(geo, new T.MeshBasicMaterial());
  mesh.updateMatrixWorld(true);
  const def = JSON.parse(fs.readFileSync(new URL('../local-models/cross-turret-assembly.json', import.meta.url), 'utf8'));
  const buckets = splitUpperMesh(mesh, def);
  const counts = Object.fromEntries([...buckets].map(([k, v]) => [k, v.length / 3]));
  assert.deepEqual(counts, {frame: 191713, yaw: 49248, lift: 59100, head: 261098, launcher: 1680});

  // Loading cross without assembly JSON must reject instead of silently welding turret into Frame.
  globalThis.location = {hash: ''};
  globalThis.fetch = async () => ({ok: false, status: 500});
  t.after(() => { delete globalThis.location; delete globalThis.fetch; });
  t.mock.method(GLTFLoader.prototype, 'loadAsync', async () => ({scene: new T.Group()}));
  const arena = Object.assign(Object.create(Arena.prototype), {scene: new T.Scene(), world: new T.Group()});
  await assert.rejects(() => arena.load('ul1', 'cross'), /无法读取上装装配定义/);
});

test('actual UL3 scene uses one CAD mesh per part and stays inside its draw budget', async t => {
  const context = {fillRect() {}, fillText() {}, createRadialGradient: () => ({addColorStop() {}})};
  globalThis.document = {createElement: () => ({getContext: () => context})};
  globalThis.location = {hash: ''};
  const read = name => fs.readFileSync(new URL('..'+name, import.meta.url));
  const assembly = JSON.parse(read('/local-models/cross-turret-assembly.json'));
  globalThis.fetch = async () => ({ok: true, json: async () => assembly});
  t.after(() => {delete globalThis.document;delete globalThis.location;delete globalThis.fetch});
  t.mock.method(GLTFLoader.prototype, 'loadAsync', async function(name) {
    const raw = read(name);
    return this.parseAsync(raw.buffer.slice(raw.byteOffset, raw.byteOffset+raw.byteLength), '');
  });
  const arena = Object.assign(Object.create(Arena.prototype), {
    scene: new T.Scene(), world: new T.Group(), view: 0,
    camera: new T.PerspectiveCamera(57, 1.5, .026, 150), render: {render() {}},
  });
  await arena.load('ul3', 'cross');
  const floor=arena.scene.getObjectByName('CAD_49596b');
  assert.ok(floor.material.map.generateMipmaps);
  assert.equal(floor.material.map.wrapS,T.RepeatWrapping);
  assert.equal(floor.material.map,arena.scene.getObjectByName('CAD_314357').material.map);
  assert.equal(floor.geometry.attributes.uv.count,floor.geometry.attributes.position.count);
  const {parts, fullCost, midCost, liteCost} = arena.cross;
  for(const level of ['full','mid','lite']){
    const count = parts.reduce((sum,p) => sum+p[level].attributes.position.count, 0);
    t.diagnostic(level+' vertices='+count+' triangles='+arena.cross[level+'Cost']);
    for(const p of parts) {
      assert.ok(p[level].index.count > 0, p.part);
      p[level].computeBoundingBox();
      assert.ok(Number.isFinite(p[level].boundingBox.max.x));
      const vertices = p[level].attributes.position;
      if(p.part==='Frame'){
        assert.ok(Math.abs(p[level].boundingBox.max.x-.300)<.0001);
        // The tall fixed front cover must be on the +X side at all LODs.
        let front=0,rear=0;
        for(let i=0;i<vertices.count;i++){
          if(vertices.getZ(i)<.055||Math.abs(vertices.getY(i))>.12)continue;
          if(vertices.getX(i)>.15)front++;
          if(vertices.getX(i)<-.15)rear++;
        }
        assert.ok(front>0);
        assert.equal(rear,0);
      }
      if(p.part.startsWith('Wheel')){
        const sign=Number(p.part.at(-1))%2 ? -1 : 1;
        for(let degrees=0;degrees<360;degrees++){
          const a=degrees*Math.PI/180, c=Math.cos(a), s=Math.sin(a);
          let radius=0;
          for(let j=0;j<vertices.count;j++){
            const radial=(vertices.getX(j)+sign*vertices.getY(j))*Math.SQRT1_2;
            radius=Math.max(radius,radial*s-vertices.getZ(j)*c);
          }
          assert.ok(Math.abs(radius-.0765)<.0022, p.part+' '+level+' radius='+radius);
        }
      }
    }
  }
  assert.ok(fullCost > liteCost && fullCost+5*liteCost < 130000);
  assert.ok(fullCost>=48000&&fullCost<=55000);
  assert.ok(midCost>=20000&&midCost<=25000);
  assert.ok(liteCost>=9000&&liteCost<=10000);
  assert.ok(fullCost+2*midCost+3*liteCost<=129000);
  const chassis = JSON.parse(read('/local-models/cross-model.json')).chassis;
  chassis.launcher = {projectile_count: 16};
  const cars = Array.from({length:6}, (_,i) => ({
    i, team:i<3?0:1, p:[i===5?-.7:i,.1*i,.14], q:[1,0,0,0], drive:{}, projectiles:[],
  }));
  const zones = [
    {x:-2.5,y:.8,w:1.2,h:1.2,owner:'red'},
    {x:0,y:0,w:3,h:3,owner:null},
    {x:2.5,y:-.8,w:1.2,h:1.2,owner:'blue'},
  ];
  const state = {t:0, field:'ul3', chassis, cars, zones};
  arena.update(state);
  const [left,center,right]=arena.zoneFrames;
  assert.ok(Math.abs(left.position.z-.204)<1e-6);
  assert.ok(Math.abs(center.position.z-.014)<1e-6);
  assert.equal(left.material.color.getHex(),0xff2e44);
  assert.equal(center.material.color.getHex(),0x60e5ff);
  assert.equal(right.material.color.getHex(),0x1f9bff);
  zones[1].active=['red','blue'];
  arena.update(state);
  assert.equal(arena.contested[0],center);
  assert.equal(center.material.depthWrite,false);
  const car = arena.cars[0];
  for(const [name,roughness,metalness] of [['Frame',.56,.14],['Wheel0',.88,.02],['Carrier0',.42,.42]]){
    const m=car.getObjectByName(name).material;
    assert.equal(m.roughness,roughness);
    assert.equal(m.metalness,metalness);
  }
  const shadows=arena.cars.map(obj=>obj.children.find(o=>o.material?.transparent).material.map);
  assert.ok(shadows.every(map=>map===arena.cross.shadowMap));
  const fx = car.getObjectByName('HeadEffects');
  assert.equal(fx.children.length,1);
  assert.equal(fx.children[0].name,'Flash');
  assert.equal(fx.children[0].visible,false);
  assert.ok(fx.position.clone().add(fx.children[0].position).distanceTo(new T.Vector3(.204,.006,0))<1e-8);
  const countScene = () => {
    let triangles = 0;
    arena.scene.traverseVisible(m => {
      if(m.isMesh)triangles += (m.geometry.index?.count??m.geometry.attributes.position.count)/3*(m.isInstancedMesh?m.count:1);
    });
    return triangles;
  };
  for(const view of [0,1,2]){
    arena.setView(view);
    arena.draw(state,0,.016);
    const count = countScene();
    const expected=[
      ['full','mid','lite','lite','lite','mid'],
      ['lite','full','mid','mid','mid','lite'],
      Array(6).fill('lite'),
    ];
    assert.deepEqual(arena.cars.map(c=>c.level),expected[view]);
    assert.equal(car.visible,view!==1);
    t.diagnostic('view '+view+' triangles before frustum culling='+count);
    assert.ok(count<150000);
  }
  assert.equal(car.setDetail(false,2.21,false),false);
  assert.equal(car.setDetail(false,2.05,false),false);
  assert.equal(car.setDetail(false,1.8,false),true);
  assert.equal(car.setDetail(false,1.41,true),false);
  assert.equal(car.setDetail(true,8,true),true);
  const step = (t,ids,points) => {
    state.t=t;cars[0].projectile_ids=ids;cars[0].projectiles=points;
    arena.update(state);
  };
  step(.02,[0,3],[[0,0,0],[3,0,0]]);
  step(.04,[3],[[3.3,0,0]]);
  const mesh=arena.shots[0][3];
  assert.equal(arena.shots[0][0].visible,false);
  assert.equal(mesh.trail.visible,true);
  assert.equal(mesh.from.x,3);
  assert.equal(mesh.to.x,3.3);
  const clock=t.mock.method(performance,'now',()=>arena.frameStart+10);
  arena.draw(state,0,.01);
  assert.ok(Math.abs(mesh.position.x-3.15)<1e-6);
  clock.mock.restore();
  step(.01,[3],[[4,0,0]]);
  assert.equal(mesh.trail.visible,false);
  assert.equal(mesh.position.x,4);

  // Include all transient geometry and the optional sports ball in the budget.
  arena.setView(0);
  state.ball={p:[1,1,1], q:[1,0,0,0], r:.13};
  for(const t of [.03,.05]){
    state.t=t;
    for(const c of cars){
      c.projectile_ids=Array.from({length:16},(_,i)=>i);
      c.projectiles=c.projectile_ids.map(i=>[i+t,0,0]);
    }
    arena.update(state);
  }
  for(const view of [0,1,2]){
    arena.setView(view);
    arena.draw(state,0,.016);
    for(const c of arena.cars)c.getObjectByName('Flash').visible=true;
    t.diagnostic('UL3 view '+view+' with all transient meshes='+countScene());
    assert.ok(countScene()<150000);
  }
  arena.software=true;
  arena.setView(0);
  zones[1].owner='blue';zones[1].active=['blue'];
  arena.update(state);
  arena.draw(state,0,.016);
  assert.ok(arena.cars.every(c=>c.level==='lite'));
  assert.equal(arena.zoneFrames[1],center);
  assert.equal(center.material.color.getHex(),0x1f9bff);
  assert.equal(arena.contested.length,0);
});

test('operator projection, horizon and articulated poses use one presentation clock', async t => {
  const context = {fillRect() {}, fillText() {}, createRadialGradient: () => ({addColorStop() {}})};
  globalThis.document = {createElement: () => ({getContext: () => context})};
  t.after(() => { delete globalThis.document });
  t.mock.method(GLTFLoader.prototype, 'loadAsync', async () => ({scene: new T.Group()}));
  let now=1000;
  t.mock.method(performance,'now',()=>now);
  const arena=Object.assign(Object.create(Arena.prototype),{
    scene:new T.Scene(),world:new T.Group(),camera:new T.PerspectiveCamera(57,1.6,.026,150),
    render:{render() {}},
  });
  await arena.load('ul1');
  arena.cross={material:new T.MeshStandardMaterial(),parts:[
    {part:'Wheel0',full:new T.BoxGeometry(),lite:new T.BoxGeometry()},
  ]};
  const drive={slides:[0],angles:[0],gimbal:{joints:{yaw:0,big:0,small:0}}};
  const car={i:0,p:[0,0,.14],q:[1,0,0,0],team:0,drive};
  const state={t:0,field:'ul1',chassis:{hubs:Array(4).fill([0,0,0])},cars:[car]};
  const lens={K:[820,820,400,250],width:800,height:500};
  arena.setView(1);
  arena.setOperator(lens);
  arena.update(state);
  const obj=arena.cars[0],wheel=obj.getObjectByName('Wheel0').parent;
  const {yawGroup,liftGroup,headGroup}=obj.turret;
  const close=(x,y)=>assert.ok(Math.abs(x-y)<1e-6,x+' vs '+y);
  const draw=()=>arena.draw(state,0,.016);
  now+=40;
  state.t=.04;
  car.p[0]=.6;
  car.q=[Math.cos(.2),Math.sin(.2),0,0];
  drive.slides[0]=.018;drive.angles[0]=4;
  Object.assign(drive.gimbal.joints,{yaw:.8,big:.6,small:.2});
  arena.update(state);
  now+=20;
  arena.update(state); // Repeat delivery must not restart interpolation.
  draw();
  const checkMidpoint=()=>{
    close(obj.position.x,.3);close(obj.rotation.x,.2);
    close(wheel.parent.position.z,.009);close(wheel.quaternion.w,Math.cos(1));
    close(yawGroup.rotation.z,.4);close(liftGroup.rotation.y,-.3);close(headGroup.rotation.y,.1);
  };
  checkMidpoint();
  draw();checkMidpoint(); // Same timestamp, independent of render cadence.
  const cam=arena.camera;
  assert.equal(cam.fov,62);
  close(cam.projectionMatrix.elements[5],1/Math.tan(31*Math.PI/180));
  const forward=new T.Vector3(1,0,0).transformDirection(headGroup.matrixWorld);
  close(cam.getWorldDirection(new T.Vector3()).distanceTo(forward),0);
  close(new T.Vector3(1,0,0).applyQuaternion(cam.quaternion).z,0);
  assert.deepEqual(cam.up.toArray(),[0,0,1]);
  arena.setOperator({...lens,calibratedLens:true});
  draw();close(cam.projectionMatrix.elements[5],2*820/500);
  arena.setOperator(lens);
  draw();close(cam.projectionMatrix.elements[5],1/Math.tan(31*Math.PI/180));

  for(const [time,x,mode,paused] of [[.08,2,'drive',false],[.12,2.3,'replay',false],
      [.04,2.1,'replay',false],[.08,2.5,'replay',true]]){
    now+=40;
    Object.assign(state,{t:time,mode,paused});
    car.p[0]=x;drive.gimbal.joints.yaw=x;drive.slides[0]=x*.005;
    arena.update(state);draw();
    close(obj.position.x,x);close(yawGroup.rotation.z,x);close(wheel.parent.position.z,x*.005);
  }
});

test('draw keeps the last valid pose for partial cars and updates other cars', () => {
  const arena = Object.assign(Object.create(Arena.prototype), {
    ready: true, field: 'ul1', view: 2, hall: {}, camera: new T.PerspectiveCamera(),
    cars: [new T.Group(), new T.Group()], render: {render() {}},
  });
  const p = [1, 2, 3], q = [0, 1, 0, 0];
  for (const partial of [null, {q}, {p}, {p: {}, q}, {p, q: 'oops'},
      {p: [1, 2], q}, {p, q: [1, 0, 0]}, {p, q: [1, null, 0, 0]}]) {
    const cars = [partial && {i: 0, ...partial}, {i: 1, p, q}];
    arena.draw({field: 'ul1', paused: true, cars}, 0, .016);
    assert.deepEqual(arena.cars[0].position.toArray(), [0, 0, 0]);
    assert.deepEqual(arena.cars[0].quaternion.toArray(), [0, 0, 0, 1]);
    assert.deepEqual(arena.cars[1].position.toArray(), p);
  }
});
