import * as T from 'three';
import {GLTFLoader} from '/vendor/GLTFLoader.js';

export const fields={ul3:[12,8,'RMUL 2027 · 3V3'],ul1:[5,5,'RMUL 2027 · 1V1'],uc:[28,16,'RMUC 2027']};
export const teams=['#fa4255','#258cff'];
const cyan='#60e5ff', V=T.Vector3, PI=Math.PI, Z=new V(0,0,1);
const basic=color=>new T.MeshBasicMaterial({color});
const standard=color=>new T.MeshStandardMaterial({color,roughness:.65,metalness:.16});
const projectilePaint=standard(0xe9e9ee);
const add=(group,mesh,x=0,y=0,z=0)=>{mesh.position.set(x,y,z);group.add(mesh);return mesh;};
const make=(group,geo,mat,...xyz)=>add(group,new T.Mesh(geo,mat),...xyz);
function texture(w,h,paint){
  const el=document.createElement('canvas'); el.width=w;el.height=h;paint(el.getContext('2d'),w,h);
  const t=new T.CanvasTexture(el);t.colorSpace=T.SRGBColorSpace;t.anisotropy=4;return t;
}
function label(text,ink='#fff',w=512,h=128){
  return new T.MeshBasicMaterial({transparent:true,depthWrite:false,side:T.DoubleSide,map:texture(w,h,(c,x,y)=>{
    c.font='italic 900 '+Math.round(.78*y)+'px Arial';c.fillStyle=ink;c.textAlign='center';c.textBaseline='middle';
    c.fillText(text,x/2,y*.55,x*.96);
  })});
}
// Batch repeated details into single draw calls. All transforms here are local.
function blocks(group){
  const sets=new Map();
  function box(mat,x,y,z,w,d,h,rx=0,ry=0,rz=0){
    if(!sets.has(mat))sets.set(mat,[]);
    const q=new T.Quaternion().setFromEuler(new T.Euler(rx,ry,rz));
    sets.get(mat).push(new T.Matrix4().compose(new V(x,y,z),q,new V(w,d,h)));
  }
  box.done=()=>{for(const [mat,matrices] of sets){
    const mesh=new T.InstancedMesh(new T.BoxGeometry(),mat,matrices.length);
    matrices.forEach((m,i)=>mesh.setMatrixAt(i,m));group.add(mesh);
  }};
  return box;
}
function stage(w,h){
  const hall=new T.Group(),box=blocks(hall);
  const slab=standard(0x182434),floor=standard(0x202c3b),truss=standard(0x374658),dark=standard(0x0d1724);
  const white=basic(0xdbefff),line=basic(0x42758b),sides=teams.map(basic);
  const X=w/2+6,Y=h/2+6;
  box(floor,0,0,-.6,2*X+1,2*Y+1,.12);
  box(slab,0,0,-.32,w+.62,h+.62,.5);
  const billboard=label('RM SIM     /     2027','#b3c8dc',1024,128);
  for(let side=0;side<4;side++){
    const length=side%2?Y:X,dist=side%2?X:Y,angle=side*PI/2;
    const panel=add(hall,new T.Group());panel.rotation.z=angle;
    const b=blocks(panel);
    b(dark,0,dist,3.4,length*2+.3,.4,8);
    for(let j=0;j<5;j++){
      b(slab,0,dist-3.6+j*.68,j*.34-.11,length*2,.75,.75);
      b(truss,0,dist-3.97+j*.68,j*.34+.25,length*2,.03,.055);
    }
    for(let j=0;j<8;j++){
      const x=((j+.5)/4-1)*length;
      const color=sides[side===1?0:side===3?1:+(side===2?x<0:x>0)];
      b(truss,x,dist-.28,3.92,.16,.25,7.5);
      b(color,x,dist-.42,3.86,.055,.055,2.6);
      b(color,x,dist-3.68,.68,length/4-.05,.05,.056);
      b(color,x,dist-4.06,.23,length/4-.05,.05,.075);
      b(white,x,dist-4.05,-.14,length/4-.38,.06,.03);
      b(slab,x,dist-.32,5.57,length/4-.11,.34,.48);
      b(white,x,dist-.53,5.52,length/4-.35,.045,.085);
      for(let k=-1;k<2;k++)b(color,x+k*.29,dist-.54,5.86,.15,.1,.34,0,-.46);
    }
    for(const x of [-length/2,length/2]){
      b(dark,x,dist-.63,3.4,5.7,.25,1.03);
      const sign=make(panel,new T.PlaneGeometry(4.5,.52),billboard,x,dist-.78,3.4);
      sign.rotation.x=PI/2;
    }
    b(slab,0,dist-4.01,-.11,2*length,.05,.8);
    b(line,0,dist-.3,6.4,2*length,.1,.07);
    b.done();
  }
  for(let j=-3;j<=3;j++){
    box(truss,j*X/3,0,7.1,.21,Y*2,.27);
    for(let k=-2;k<=2;k++)box(white,j*X/3,k*Y*.39,6.95,.15,Y*.26,.04);
  }
  box(dark,0,0,7.51,X*2,Y*2,.2);box.done();return hall;
}
function robot(c,number){
  const base=new T.Group(),paint=standard(teams[c.team]),carbon=standard(0x172130),steel=standard(0x85909d);
  const tire=standard(0x10151d),rim=standard(0x455464),light=basic(0xb7f5ff),rear=basic(0xffad52);
  const b=blocks(base);
  b(carbon,0,0,-.026,.535,.297,.078);
  b(steel,0,0,.018,.48,.295,.024);
  b(carbon,0,0,.04,.399,.242,.042);
  b(paint,-.03,0,.067,.288,.218,.022);
  for(const side of [-1,1]){
    b(carbon,-.043,.095*side,.079,.23,.009,.004);
    for(let j=0;j<4;j++)b(rear,-.12+.014*j,.095*side,.082,.009,.01,.002);
  }
  b(carbon,.15,0,.073,.078,.13,.032);
  b(steel,.157,0,.145,.037,.045,.118);
  b(carbon,.156,0,.198,.056,.091,.047);
  b(rim,.126,0,.198,.009,.066,.023);
  b(rear,.12,.018,.198,.005,.019,.007);
  b(light,.185,0,.2,.005,.053,.014);
  for(const s of [-1,1]){
    b(paint,0,s*.16,.009,.208,.033,.092);
    b(rim,0,s*.178,.01,.174,.009,.057);
    b(paint,0,s*.184,.009,.153,.006,.039);
    b(paint,s*.252,0,.003,.042,.29,.079);
    b(carbon,s*.273,0,-.037,.018,.297,.034);
    b(paint,0,s*.127,.052,.481,.038,.024);
    b(carbon,s*.23,0,.048,.049,.199,.021);
    for(const u of [-1,1]){
      b(s>0?light:rear,s*.274,u*.09,.024,.006,.071,.018);
      b(carbon,s*.195,u*.159,.024,.145,.074,.029);
      const wheel=add(base,new T.Group(),s*.195,u*.167,-.08);
      make(wheel,new T.CylinderGeometry(.064,.064,.11,20),tire);
      make(wheel,new T.CylinderGeometry(.047,.047,.009,16),rim,0,u*.058,0);
      make(wheel,new T.CylinderGeometry(.026,.026,.015,12),steel,0,u*.063,0);
      make(wheel,new T.CylinderGeometry(.014,.014,.019,12),paint,0,u*.065,0);
      for(let j=0;j<14;j++){
        const a=j*PI/7;
        b(rim,s*.195+Math.sin(a)*.066,u*.167,-.08+Math.cos(a)*.066,.015,.108,.009,0,a,.22*s*u);
      }
    }
    for(let j=0;j<4;j++)b(steel,s*.222,(j-1.5)*.039,.06,.025,.017,.004);
  }
  b.done();
  make(base,new T.PlaneGeometry(.14,.104),label(number,'white',192,128),-.035,0,.079).rotation.z=-PI/2;
  shadow(base,-.142);
  return base;
}
function shadow(base,z){
  const shade=texture(128,128,c=>{
    const g=c.createRadialGradient(64,64,18,64,64,64);g.addColorStop(0,'#000b');g.addColorStop(1,'#0000');
    c.fillStyle=g;c.fillRect(0,0,128,128);
  });
  return make(base,new T.PlaneGeometry(.83,.66),new T.MeshBasicMaterial({transparent:true,map:shade,depthWrite:false}),0,0,z);
}

// Body and mesh coordinates are already in metres, forward/left/up. Both
// carrier and wheel batches have a local origin at the corresponding hub.
const crossAxes=[-1,1,-1,1].map(x=>new V(x,1,0).normalize()); // RF LF LR RR
// Merge colour batches for each independently moving part. At full detail
// every source triangle is retained. Only the distant copy clusters vertices.
function crossGeometry(meshes,cell){
  const points=[],colors=[],triangles=[],count=[];
  const v=new V();
  for(const mesh of meshes){
    const {index,attributes:{position}}=mesh.geometry;
    const {r,g,b}=mesh.material.color;
    const ids=new Uint32Array(position.count),cells=new Map();
    for(let i=0;i<position.count;i++){
      v.fromBufferAttribute(position,i).applyMatrix4(mesh.matrixWorld);
      // Keep boundaries between colours and moving parts. The integer key
      // spans over ten metres on each axis for this sub-metre chassis.
      const key=cell&&(Math.round(v.x/cell)*1024+Math.round(v.y/cell))*1024+Math.round(v.z/cell);
      let id=cell?cells.get(key):undefined;
      if(id===undefined){
        id=points.length/3;
        if(cell)cells.set(key,id);
        points.push(v.x,v.y,v.z);colors.push(r,g,b);count.push(1);
      }else{
        const n=++count[id],j=id*3;
        points[j]+=(v.x-points[j])/n;
        points[j+1]+=(v.y-points[j+1])/n;
        points[j+2]+=(v.z-points[j+2])/n;
      }
      ids[i]=id;
    }
    const I=index?.array;
    for(let i=0;i<(I?.length??position.count);i+=3){
      const a=ids[I?I[i]:i],b=ids[I?I[i+1]:i+1],c=ids[I?I[i+2]:i+2];
      if(a!==b&&b!==c&&a!==c)triangles.push(a,b,c);
    }
  }
  const geo=new T.BufferGeometry();
  geo.setAttribute('position',new T.Float32BufferAttribute(points,3));
  geo.setAttribute('color',new T.Float32BufferAttribute(colors,3));
  geo.setIndex(triangles);
  return geo;
}
async function loadCross(loader){
  const key=new URLSearchParams(location.hash.slice(1)).get('key');
  const query=key?'?key='+encodeURIComponent(key):'';
  const {scene}=await loader.loadAsync('/local-models/cross.glb'+query);
  scene.updateMatrixWorld(true);
  const groups=new Map();
  scene.traverse(mesh=>{
    if(!mesh.isMesh)return;
    const part=mesh.name.startsWith('Surface_')?'Frame':mesh.name.split('_')[0];
    if(!/^(Frame|Team|Wheel[0-3]|Carrier[0-3])$/.test(part))return;
    if(!groups.has(part))groups.set(part,[]);
    groups.get(part).push(mesh);
  });
  if(!groups.has('Frame')||crossAxes.some((_,i)=>!groups.has('Wheel'+i))){
    dispose(scene);throw new Error('过洞底盘模型缺少车架或车轮');
  }
  try{
    const material=new T.MeshStandardMaterial({flatShading:true,side:T.DoubleSide,
      vertexColors:true,roughness:.81,metalness:.06});
    const parts=Array.from(groups,([part,meshes])=>({
      part,full:crossGeometry(meshes,0),lite:crossGeometry(meshes,.01)
    }));
    return {material,parts};
  }finally{dispose(scene)}
}
// The launcher is welded to the chassis: a magazine, a chain below it and
// the two friction wheels at the nip. The chain follows the drive sprocket.
function buildLauncher(info){
  const group=new T.Group();
  const frame=standard(0x49535f), steel=standard(0x9aa3ad), wheel=standard(0xc08a2e);
  const [x0,x1]=info.chain, height=info.height, bottom=info.frame_bottom;
  const half=info.half, run=x1-x0, mid=(x0+x1)/2, top=height+info.projectile_radius+.006;
  // The mount bracket lifts the launcher over the front armor module.
  if(info.mount&&info.deck!==undefined&&bottom>info.deck){
    const [m0,m1]=info.mount;
    make(group,new T.BoxGeometry(m1-m0,half*2+.008,bottom-info.deck),frame,
      (m0+m1)/2,0,(bottom+info.deck)/2);
  }
  for(const sign of [1,-1])
    make(group,new T.BoxGeometry(run+.012,.004,top-bottom),frame,mid,sign*(half+.002),(top+bottom)/2);
  make(group,new T.BoxGeometry(run+.012,half*2+.008,.004),frame,mid,0,bottom+.002);
  const [mx,,mz]=info.magazine;
  make(group,new T.BoxGeometry(.036,half*2+.012,.034),steel,mx,0,mz+.008);
  const links=[];
  for(let i=0;i<info.link_count;i++)
    links.push(make(group,new T.BoxGeometry(info.link_length,info.link_width,info.link_thickness),steel,
      x0,0,height-info.projectile_radius-info.link_thickness/2));
  const sprocket=add(group,new T.Group(),x0,0,height-info.projectile_radius-info.link_thickness-info.sprocket_radius);
  make(sprocket,new T.CylinderGeometry(info.sprocket_radius,info.sprocket_radius,.016,20),steel).rotation.x=PI/2;
  const pivots=[1,-1].map(sign=>{
    const pivot=add(group,new T.Group(),info.nip[0],sign*info.friction_y,height);
    make(pivot,new T.CylinderGeometry(info.friction_radius,info.friction_radius,info.friction_half*2,24),wheel).rotation.x=PI/2;
    return pivot;
  });
  return {group,links,sprocket,pivots,run,info};
}
function crossRobot(asset,car,number,launcher){
  const base=new T.Group(),paint=asset.material.clone(),layers=[];
  paint.vertexColors=false;paint.color.set(teams[car.team]);
  const hubs=crossAxes.map(()=>add(base,new T.Group()));
  const wheels=hubs.map(hub=>add(hub,new T.Group()));
  for(const {part,full,lite} of asset.parts){
    const i=Number(part.at(-1)),material=part==='Team'?paint:asset.material;
    const parent=part.startsWith('Wheel')?wheels[i]:part.startsWith('Carrier')?hubs[i]:base;
    const near=make(parent,full,material),far=make(parent,lite,material);
    near.name=part;far.name=part+'_lite';far.visible=false;
    layers.push({near,far});
  }
  let detailed=true;
  base.setDetail=(focus,distance,software)=>{
    // Keep the observed car detailed even in overview. Hysteresis prevents
    // the other cars oscillating between levels as the chase camera moves.
    const next=focus||distance<(software?2.6:4.5)*(detailed?1:.87);
    if(next===detailed)return;
    detailed=next;
    for(const {near,far} of layers){near.visible=detailed;far.visible=!detailed}
  };
  // The Gen 1 observation cabin is not part of this robot, so the cross
  // body is rendered straight from the CAD meshes.
  const rig=launcher?buildLauncher(launcher):null;
  if(rig)base.add(rig.group);
  let spin=0;
  base.syncLauncher=(drive,dt)=>{
    if(!rig)return;
    const l=drive?.launcher;
    if(l){
      for(let i=0;i<rig.links.length;i++)
        rig.links[i].position.x=rig.info.chain[0]+((l.chain_phase+i*rig.info.link_length)%rig.run);
      rig.sprocket.rotation.y=l.chain_phase/rig.info.sprocket_radius;
      spin+=(l.friction_rpm||0)*PI/30*dt;
      rig.pivots[0].rotation.z=spin;
      rig.pivots[1].rotation.z=-spin;
    }
  };
  const shade=shadow(base,-.138);
  base.syncDrive=(centres,drive)=>{
    let z=0;
    for(let i=0;i<4;i++){
      const p=hubs[i].position.fromArray(centres[i]);
      p.z+=drive?.slides?.[i]??0;
      z+=p.z;
      wheels[i].quaternion.setFromAxisAngle(crossAxes[i],drive?.angles?.[i]??0);
    }
    // Keep the shading just above the contact plane of the 76.5 mm wheels.
    shade.position.z=z/4-.073;
  };
  return base;
}
function dispose(group){
  group.traverse(obj=>{obj.geometry?.dispose();if(obj.isInstancedMesh)obj.dispose();
    if(obj.material)for(const m of [obj.material].flat()){m.map?.dispose();m.dispose()}
  });
  group.removeFromParent();
}

export class Arena{
  constructor(el){
    const probe=document.createElement('canvas').getContext('webgl2',{powerPreference:'high-performance'});
    const info=probe?.getExtension('WEBGL_debug_renderer_info');
    const cpuOnly=info&&/swiftshader|llvmpipe|software|softpipe/i.test(probe.getParameter(info.UNMASKED_RENDERER_WEBGL));
    probe?.getExtension('WEBGL_lose_context')?.loseContext();
    this.render=new T.WebGLRenderer({antialias:!cpuOnly,powerPreference:'high-performance'});
    const canvas=this.render.domElement;el.append(canvas);
    const gl=this.render.getContext(),debug=gl.getExtension('WEBGL_debug_renderer_info');
    this.software=!!debug&&/swiftshader|llvmpipe|software|softpipe/i.test(gl.getParameter(debug.UNMASKED_RENDERER_WEBGL));
    this.scene=new T.Scene();this.scene.background=new T.Color(0x142032);
    this.scene.fog=new T.FogExp2(0x283957,.022);
    this.camera=new T.PerspectiveCamera(57,1,.026,150);this.camera.up.set(0,0,1);
    add(this.scene,new T.HemisphereLight(0xe1eeff,0x9badc0,1.85),0,0,10);
    add(this.scene,new T.DirectionalLight(0xfff3dc,1.86),4,-6,13);
    add(this.scene,new T.DirectionalLight(0xc2dcff,.87),-5,5,4);
    this.world=add(this.scene,new T.Group());this.cars=[];
    this.sourceMesh=false;this.operatorLens=null;this.view=0;this.resetEye();
    let drag;
    canvas.onpointerdown=e=>{if(e.button!==0)return;drag=[e.clientX,e.clientY];canvas.setPointerCapture(e.pointerId)};
    canvas.onpointermove=e=>{if(!drag||this.view===2||this.operatorLens)return;
      this.orbit-=(e.clientX-drag[0])*.006;
      this.pitch=T.MathUtils.clamp(this.pitch+(e.clientY-drag[1])*.005,-.35,.94);drag=[e.clientX,e.clientY]};
    canvas.onlostpointercapture=()=>drag=null;
    canvas.ondblclick=()=>this.resetEye();
    canvas.onwheel=e=>{if(!this.view)this.dist=T.MathUtils.clamp(this.dist+e.deltaY*.002,1,4)};
    new ResizeObserver(()=>{
      const w=el.clientWidth,h=el.clientHeight;if(!w||!h)return;
      this.render.setPixelRatio(this.software ? Math.min(1, 840/w) : Math.min(devicePixelRatio,1.5));
      this.render.setSize(w,h,false);this.camera.aspect=w/h;this.camera.updateProjectionMatrix();
    }).observe(el);
  }
  setOperator(lens){
    this.operatorLens=lens;
    this.camera.updateProjectionMatrix();this.resetEye();
  }
  // Calibrated rectified pinhole, centre-cropped to the display aspect.
  operatorProjection(){
    const {K,width,height}=this.operatorLens;
    const [fx,fy,x,y]=K,c=this.camera,n=c.near;
    const w=Math.min(width,height*c.aspect),h=w/c.aspect;
    const cx=x+.5-(width-w)/2,cy=y+.5-(height-h)/2;
    c.projectionMatrix.makePerspective(-cx*n/fx,(w-cx)*n/fx,cy*n/fy,-(h-cy)*n/fy,n,c.far);
    c.projectionMatrixInverse.copy(c.projectionMatrix).invert();
  }
  resetEye(){this.orbit=this.pitch=0;this.dist=1.93}
  setView(view){this.view=view;this.resetEye()}
  async load(field,profile='sample'){
    this.field=field;this.profile=profile;this.ready=false;this.cars=[];this.ball=null;
    this.cross=null;
    const ticket=this.ticket={};
    dispose(this.world);this.world=add(this.scene,new T.Group());
    const loader=new GLTFLoader();
    let model;
    if(this.sourceMesh&&field==='uc')model=await loader.loadAsync('/fields/uc-source.glb');
    if(!model&&this.software&&field==='uc'){
      try{model=await loader.loadAsync('/fields/uc-lite.glb')}
      catch{console.warn('Reduced UC asset unavailable. Loading regular geometry.')}
    }
    this.lite=!!model&&!this.sourceMesh;
    if(model)model.scene.traverse(obj=>{
      if(obj.isMesh&&obj.material){
        const old=obj.material;
        obj.material=new T.MeshLambertMaterial({color:old.color,emissive:old.emissive,flatShading:true,vertexColors:old.vertexColors,side:old.side});
        old.dispose();
      }
    });
    if(!model)model=await loader.loadAsync('/fields/'+field+'.glb');
    model.scene.traverse(obj=>{if(obj.name.startsWith('TrainingPaint_'))obj.visible=false});
    if(this.ticket!==ticket){dispose(model.scene);return false}
    if(profile==='cross'){
      let asset;
      try{asset=await loadCross(loader)}
      catch(err){dispose(model.scene);if(this.ticket!==ticket)return false;throw err}
      if(this.ticket!==ticket){dispose(model.scene);return false}
      this.cross=asset;
    }
    const [w,h]=fields[field];this.hall=stage(w,h);this.world.add(this.hall);this.world.add(model.scene);
    this.ready=true;this.resetEye();return true;
  }
  update(state){
    if(!this.ready||this.field!==state.field)return;
    if(this.cross&&state.chassis?.hubs?.length!==4)return;
    if(state.ball&&!this.ball){
      const material=new T.MeshStandardMaterial({roughness:.68,emissive:0x9cfa0c,emissiveIntensity:.32,
        map:texture(512,256,(c,w,h)=>{
          c.fillStyle='#a4ff12';c.fillRect(0,0,w,h);
          for(let n=0;n<8;n++){
            c.fillStyle=n%2?'#b8ff14':'#e3ff46';c.fillRect(n*64,0,60,h);
            c.fillStyle='#273448';c.fillRect(n*64,0,4,h);
          }
          c.fillStyle='#28394c';c.fillRect(0,124,w,8);
        })});
      material.emissiveMap=material.map;
      this.ball=make(this.world,new T.SphereGeometry(state.ball.r,36,24),material);
    }
    if(this.ball){
      this.ball.visible=!!state.ball;
      if(state.ball){
        this.ball.position.fromArray(state.ball.p);
        const [w,x,y,z]=state.ball.q;this.ball.quaternion.set(x,y,z,w);
      }
    }
    state.cars.forEach((car,i)=>{
      if(!this.cars[i]){
        const n=String(i%Math.ceil(state.cars.length/2)+1).padStart(2,'0');
        this.cars[i]=add(this.world,this.cross?crossRobot(this.cross,car,n,state.chassis?.launcher):robot(car,n));
        this.cars[i].position.fromArray(car.p);
        const [w,x,y,z]=car.q;this.cars[i].quaternion.set(x,y,z,w);
      }
      if(this.cross)this.cars[i].syncDrive(state.chassis.hubs,car.drive);
    });
    if(this.cross){
      // The projectile leaves the chassis, so it lives in the world.
      const radius=state.chassis?.launcher?.projectile_radius||.0084;
      state.cars.forEach((car,i)=>{
        const shots=car.projectiles||[];
        if(!this.shots)this.shots=[];
        if(!this.shots[i])this.shots[i]=shots.map(()=>make(this.world,new T.SphereGeometry(radius,16,12),projectilePaint));
        shots.forEach((p,j)=>this.shots[i][j]?.position.fromArray(p));
      });
    }
  }
  draw(state,index,dt){
    if(!this.ready||!this.cars.length||this.field!==state.field)return;
    const smooth=1-Math.exp(-Math.min(dt,.15)*55);
    for(const car of state.cars){
      const obj=this.cars[car.i],p=new V(...car.p),[w,x,y,z]=car.q,alpha=obj.position.distanceToSquared(p)>1?1:smooth;
      obj.position.lerp(p,alpha);obj.quaternion.slerp(new T.Quaternion(x,y,z,w).normalize(),alpha);
      obj.visible=!(this.view===1&&index===car.i);
    }
    const focus=this.cars[index]||this.cars[0],cam=this.camera;
    const fov=[57,65,40][this.view];
    if(cam.fov!==fov){cam.fov=fov;cam.updateProjectionMatrix()}
    const [w,h]=fields[this.field];
    this.hall.visible=this.view!==2;
    if(this.view===2){
      const height=Math.max(h*1.45,w*1.18/cam.aspect)/(2*Math.tan(PI/9));
      cam.far=Math.max(150,height+20);cam.updateProjectionMatrix();cam.position.set(0,0,height);cam.up.set(0,1,0);cam.lookAt(0,0,0);
    }else if(this.view===1){
      const dir=new V(1,0,0).applyAxisAngle(new V(0,1,0),PI*8/180+this.pitch).applyAxisAngle(Z,this.orbit).applyQuaternion(focus.quaternion);
      cam.position.copy(focus.position).add(new V(.16,0,.21).applyQuaternion(focus.quaternion));
      cam.up.copy(Z).applyQuaternion(focus.quaternion);cam.lookAt(dir.add(cam.position));
    }else{
      const dir=new V(1,0,0).applyQuaternion(focus.quaternion);dir.z=0;dir.normalize().applyAxisAngle(Z,this.orbit);
      const elev=.51+this.pitch;
      cam.position.copy(focus.position).addScaledVector(dir,-this.dist*Math.cos(elev));cam.position.z+=this.dist*Math.sin(elev)+.17;
      cam.up.copy(Z);cam.lookAt(focus.position.clone().addScaledVector(dir,.74).addScaledVector(Z,.035));
    }
    if(this.operatorLens)this.operatorProjection();
    if(this.cross)state.cars.forEach((car,i)=>{
      const obj=this.cars[i];
      if(!obj)return;
      obj.setDetail(obj===focus,cam.position.distanceTo(obj.position),this.software);
      obj.syncLauncher(car.drive,dt);
    });
    this.render.render(this.scene,cam);
  }
}
