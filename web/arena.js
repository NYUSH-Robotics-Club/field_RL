import * as T from 'three';
import {GLTFLoader} from '/vendor/GLTFLoader.js';
import {mountRune} from './rune.js';
import {roomQuery,customProfile} from './vehicles.js';

export const fields={ul3:[12,8,'RMUL 2027 · 3V3'],ul1:[5,5,'RMUL 2027 · 1V1'],uc:[28,16,'RMUC 2027']};
export const teams=['#fa4255','#258cff'];
const cyan='#60e5ff', V=T.Vector3, PI=Math.PI, Y=new V(0,1,0), Z=new V(0,0,1);
const basic=color=>new T.MeshBasicMaterial({color});
const standard=color=>new T.MeshStandardMaterial({color,roughness:.65,metalness:.16});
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
function studioEnvironment(renderer){
  const room=new T.Scene(),generator=new T.PMREMGenerator(renderer);
  try{
    room.background=new T.Color(0x283241);
    make(room,new T.PlaneGeometry(22,18),basic(0x727b88),0,0,-3);
    const light=basic(0xfff7ee),rim=basic(0xbddaff);
    light.color.multiplyScalar(6);
    rim.color.multiplyScalar(3);
    for(const side of [-1,1]){
      make(room,new T.PlaneGeometry(6,1.2),light,0,side*2.8,5).rotation.x=PI;
      make(room,new T.PlaneGeometry(1,7),rim,side*5,0,2).rotation.y=-side*PI/2;
    }
    return generator.fromScene(room,0,.1,30,{size:64});
  }finally{
    generator.dispose();
    dispose(room);
  }
}
function matTexture(){
  // One tile per metre. Bake diffuse grain and a narrow bevel into the mip chain.
  const size=256,data=new Uint8Array(size*size*4);
  let seed=17;
  for(let y=0,i=0;y<size;y++)for(let x=0;x<size;x++,i+=4){
    seed=(Math.imul(1664525,seed)+1013904223)>>>0;
    const edge=Math.min(x,y);
    const shade=238+(seed>>>28)-(edge<2?24:edge===2?-3:0);
    data[i]=data[i+1]=data[i+2]=shade;
    data[i+3]=255;
  }
  const t=new T.DataTexture(data,size,size);
  t.colorSpace=T.SRGBColorSpace;
  t.wrapS=t.wrapT=T.RepeatWrapping;
  t.generateMipmaps=true;
  t.minFilter=T.LinearMipmapLinearFilter;t.magFilter=T.LinearFilter;
  t.anisotropy=4;t.needsUpdate=true;
  return t;
}
function dressField(scene){
  let mat;
  scene.traverse(obj=>{
    if(obj.name.startsWith('TrainingPaint_'))obj.visible=false;
    // The field exports are in metres, with separate base, ramp, deck and centre batches.
    if(!obj.isMesh||!/^CAD_(49596b|34495c|66798c|314357)$/.test(obj.name))return;
    const p=obj.geometry.attributes.position,uv=new Float32Array(p.count*2);
    for(let i=0;i<p.count;i++){
      uv[2*i]=p.getX(i);uv[2*i+1]=p.getY(i);
    }
    obj.geometry.setAttribute('uv',new T.BufferAttribute(uv,2));
    obj.material.map=mat??=matTexture();
    if(obj.material.isMeshStandardMaterial)obj.material.roughness=.88;
  });
}
// Four concentric rectangles form a bright core with a feather on both sides.
function zoneFrame(zone,field){
  const positions=[],colors=[],indices=[];
  for(const offset of [-.05,-.012,.012,.05]){
    const w=zone.w/2+offset,h=zone.h/2+offset;
    positions.push(-w,-h,0,w,-h,0,w,h,0,-w,h,0);
    for(let i=0;i<4;i++)colors.push(1,1,1,Math.abs(offset)>.02?0:1);
  }
  for(let row=0;row<3;row++)for(let i=0;i<4;i++){
    const a=row*4+i,b=row*4+(i+1)%4;
    indices.push(a,a+4,b+4,a,b+4,b);
  }
  const geo=new T.BufferGeometry();
  geo.setAttribute('position',new T.Float32BufferAttribute(positions,3));
  geo.setAttribute('color',new T.Float32BufferAttribute(colors,4));
  geo.setIndex(indices);
  const material=new T.MeshBasicMaterial({vertexColors:true,transparent:true,depthWrite:false,
    polygonOffset:true,polygonOffsetFactor:-1,polygonOffsetUnits:-1,toneMapped:false});
  const frame=new T.Mesh(geo,material);
  // UL3's centre mat is 10 mm high, and the two side pads sit on 200 mm decks.
  const floor=zone.z??(field==='ul3'?(Math.abs(zone.x)>1.5 ? .2 : .01):0);
  frame.position.set(zone.x,zone.y,floor+.004);
  return frame;
}
function stage(w,h){
  const hall=new T.Group(),box=blocks(hall);
  const slab=standard(0x182434),floor=standard(0x202c3b),truss=standard(0x374658),dark=standard(0x0d1724);
  const white=basic(0xa5b9ce),line=basic(0x36586b),sides=[basic(0x983343),basic(0x295f9a)];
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
function robot(c,number,shadowMap){
  const base=new T.Group(),paint=standard(teams[c.team]),carbon=standard(0x172130),steel=standard(0x85909d);
  const tire=standard(0x10151d),rim=standard(0x455464),light=basic(0xb7f5ff),rear=basic(0xffad52);
  const led=basic(teams[c.team]),white=basic(0xffffff);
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
    // Four visual panels on the outer skin, centred on the simulator decals.
    b(carbon,s*.281,0,0,.007,.144,.058);
    b(carbon,0,s*.19,0,.144,.007,.058);
    b(white,s*.286,0,0,.003,.032,.042);
    b(white,0,s*.195,0,.032,.003,.042);
    for(const u of [-.0675,.0675]){
      b(led,s*.286,u,0,.003,.009,.055);
      b(led,u,s*.195,0,.009,.003,.055);
    }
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
  shadow(base,-.142,shadowMap);
  base.setTeamPaint=(dead,hit)=>{
    paint.color.set(dead?0x383d46:teams[c.team]);
    paint.emissive.set(!dead&&hit?0xffc68a:0);
    led.color.set(dead?0x1f2126:teams[c.team]);
  };
  base.cost=0;
  base.traverse(o=>{
    if(o.isMesh)base.cost+=(o.geometry.index?.count??o.geometry.attributes.position.count)*(o.count??1)/3;
  });
  return base;
}
function contactShadow(hubs){
  return texture(128,128,c=>{
    function patch(x,y,r,ink){
      const g=c.createRadialGradient(x,y,r*.18,x,y,r);
      g.addColorStop(0,ink);g.addColorStop(1,'#0000');
      c.fillStyle=g;c.fillRect(x-r,y-r,r*2,r*2);
    }
    patch(64,64,64,'#000b');
    if(hubs){
      // 128 px over a 0.8 m quad, with the texture origin in the upper left.
      for(const [x,y] of hubs)patch(64+160*x,64-160*y,16,'#000b');
    }else for(const x of [28,100])for(const y of [28,100])patch(x,y,18,'#000e');
  });
}
function shadow(base,z,map){
  return make(base,new T.PlaneGeometry(.8,.8),new T.MeshBasicMaterial({transparent:true,map,depthWrite:false}),0,0,z);
}
function armor(base,asset,team,number){
  const paint=asset.material.clone();
  paint.vertexColors=false;
  const led=new T.MeshStandardMaterial({roughness:.3,metalness:.04});
  const plates=asset.plates??=new Map();
  if(!plates.has(number))plates.set(number,texture(128,96,(c,w,h)=>{
    c.fillStyle='#0a1018';c.fillRect(0,0,w,h);
    c.fillStyle='white';c.textAlign='center';c.textBaseline='middle';
    c.font='900 74px Arial';c.fillText(number,w/2,h*.54,w*.92);
  }));
  const map=plates.get(number);
  const digits=new T.MeshStandardMaterial({map,emissiveMap:map,roughness:.65});
  const panels=new T.InstancedMesh(new T.BoxGeometry(.022,.14,.106),paint,4);
  const bars=new T.InstancedMesh(new T.BoxGeometry(.006,.011,.087),led,8);
  const signs=new T.InstancedMesh(new T.PlaneGeometry(.098,.074),digits,4);
  panels.name='ArmorHousing';bars.name='ArmorLED';signs.name='ArmorNumber';
  base.add(panels,bars,signs);
  // The four 141 mm CAD modules end at radius .292 m. Face local +X outwards.
  const turn=new T.Matrix4(),local=new T.Matrix4(),normal=new V(1,0,0);
  for(let i=0;i<4;i++){
    turn.makeRotationZ(i*PI/2);
    panels.setMatrixAt(i,local.makeTranslation(.282,0,-.04).premultiply(turn));
    for(let j=0;j<2;j++){
      bars.setMatrixAt(i*2+j,local.makeTranslation(.296,j ? .058 : -.058,-.04).premultiply(turn));
    }
    local.makeBasis(Y,Z,normal).setPosition(.294,0,-.04);
    signs.setMatrixAt(i,local.premultiply(turn));
  }
  let status;
  base.setTeamPaint=(dead,hit)=>{
    const next=dead?'dead':hit?'hit':'normal';
    if(status===next)return;
    status=next;
    paint.color.set(dead?0x383d46:teams[team]);
    paint.emissive.set(!dead&&hit?0xffc68a:0);
    paint.emissiveIntensity=.08;
    led.color.set(dead?0x262b33:team?0x1f9bff:0xff2e44);
    led.emissive.set(dead?0:hit?0xffe29a:team?0x1284ff:0xff1f38);
    led.emissiveIntensity=dead?0:hit?2.4:team?1.6:1.5;
    digits.color.set(dead?0x383d46:0xffffff);
    digits.emissive.set(dead?0:team?0xc0ebff:0xffd5d9);
  };
  base.setTeamPaint(false,false);
  return paint;
}

// Wheel and carrier coordinates are relative to their hub.
const crossAxes=[-1,1,-1,1].map(x=>new V(x,1,0).normalize()); // RF LF LR RR

// A grid alone leaves many tiny edges straddling cell boundaries and
// coincident faces on thin CAD sheets. Collapse only connected neighbours
// into a retained vertex (no transitive drift), then compact the buffers.
function compactGeometry(points,colors,triangles,radius,rim){
  const count=points.length/3;
  const parent=new Int32Array(count).fill(-1);
  const limit=radius*radius;
  function assign(a,b,c){
    if(parent[a]>=0)return parent[a];
    const i=3*a;
    let best=limit,chosen=a;
    for(const neighbour of [parent[b],parent[c]]){
      if(neighbour<0)continue;
      if(rim?.[a]&&!rim[neighbour])continue;
      const j=3*neighbour;
      const dx=points[i]-points[j],dy=points[i+1]-points[j+1],dz=points[i+2]-points[j+2];
      const distance=dx*dx+dy*dy+dz*dz;
      if(distance<best){chosen=neighbour;best=distance}
    }
    parent[a]=chosen;
    return chosen;
  }
  const seen=new Set(),ids=new Int32Array(count).fill(-1);
  const xyz=[],rgb=[],faces=[];
  function emit(a){
    if(ids[a]<0){
      ids[a]=xyz.length/3;
      const i=3*a;
      xyz.push(points[i],points[i+1],points[i+2]);
      rgb.push(colors[i],colors[i+1],colors[i+2]);
    }
    faces.push(ids[a]);
  }
  for(let t=0;t<triangles.length;t+=3){
    const a=triangles[t],b=triangles[t+1],c=triangles[t+2];
    const x=assign(a,b,c),y=assign(b,c,a),z=assign(c,a,b);
    if(x===y||y===z||z===x)continue;
    // Both sides are rendered, so opposite windings also share one face.
    const lo=Math.min(x,y,z),hi=Math.max(x,y,z);
    const key=(lo*count+(x+y+z-lo-hi))*count+hi;
    if(seen.has(key))continue;
    seen.add(key);
    emit(x);emit(y);emit(z);
  }
  const geo=new T.BufferGeometry();
  geo.setAttribute('position',new T.Float32BufferAttribute(xyz,3));
  geo.setAttribute('color',new T.Float32BufferAttribute(rgb,3));
  geo.setIndex(faces);
  // Keep the first switch to each detail level free of a vertex scan.
  geo.computeBoundingSphere();
  return geo;
}

function crossGeometry(meshes,cell,edge,transform,axle){
  const points=[],colors=[],triangles=[],count=[];
  const rim=axle?[]:null;
  const v=new V();
  for(const item of meshes){
    const mesh=item.mesh??item;
    const {index,attributes:{position}}=mesh.geometry;
    const {r,g,b}=mesh.material.color;
    const I=item.indices??index?.array;
    const triLen=I?.length??position.count;
    const ids=new Int32Array(position.count).fill(-1),cells=new Map();
    const mapVertex=vi=>{
      if(ids[vi]>=0)return ids[vi];
      v.fromBufferAttribute(position,vi).applyMatrix4(mesh.matrixWorld);
      transform(v);
      // Preserve the outer tread through both simplification passes. Averaging
      // it into the hub would lift the visible wheel off the ground as it spins.
      const radial=axle?v.lengthSq()-v.dot(axle)**2:0;
      const tread=radial>.074**2?radial:0;
      const key=(Math.round(v.x/cell)*1024+Math.round(v.y/cell))*1024+Math.round(v.z/cell);
      let id=cells.get(key);
      if(id===undefined){
        id=points.length/3;
        cells.set(key,id);
        points.push(v.x,v.y,v.z);colors.push(r,g,b);count.push(1);
        if(rim)rim.push(tread);
      }else if(rim&&(tread||rim[id])){
        if(tread>rim[id]){
          rim[id]=tread;
          v.toArray(points,3*id);
        }
      }else{
        const n=++count[id],j=id*3;
        points[j]+=(v.x-points[j])/n;
        points[j+1]+=(v.y-points[j+1])/n;
        points[j+2]+=(v.z-points[j+2])/n;
      }
      ids[vi]=id;
      return id;
    };
    for(let i=0;i<triLen;i+=3){
      const a=mapVertex(I?I[i]:i),b=mapVertex(I?I[i+1]:i+1),c=mapVertex(I?I[i+2]:i+2);
      if(a!==b&&b!==c&&a!==c)triangles.push(a,b,c);
    }
  }
  return compactGeometry(points,colors,triangles,edge,rim);
}
// Canonical connected-component splitter matching tools/turret_assembly.py.
export function splitUpperMesh(mesh,assembly){
  const {index,attributes:{position}}=mesh.geometry;
  const nVerts=position.count;
  const I=index?.array;
  const nIdx=I?.length??nVerts;
  const parent=new Int32Array(nVerts);
  for(let i=0;i<nVerts;i++)parent[i]=i;
  const find=x=>{
    while(parent[x]!==x){parent[x]=parent[parent[x]];x=parent[x]}
    return x;
  };
  for(let i=0;i<nIdx;i+=3){
    const a=find(I?I[i]:i),b=find(I?I[i+1]:i+1),c=find(I?I[i+2]:i+2);
    if(a!==b)parent[b]=a;
    const r=find(I?I[i]:i);
    if(r!==c)parent[c]=r;
  }
  const order=new Map();
  const triCount=nIdx/3;
  const triCid=new Int32Array(triCount);
  const lo=[],hi=[];
  const v=new V();
  for(let t=0;t<triCount;t++){
    const i0=I?I[t*3]:t*3,i1=I?I[t*3+1]:t*3+1,i2=I?I[t*3+2]:t*3+2;
    const root=find(i0);
    let cid=order.get(root);
    if(cid===undefined){
      cid=order.size;order.set(root,cid);
      lo.push([Infinity,Infinity,Infinity]);hi.push([-Infinity,-Infinity,-Infinity]);
    }
    triCid[t]=cid;
    for(const vi of [i0,i1,i2]){
      v.fromBufferAttribute(position,vi).applyMatrix4(mesh.matrixWorld);
      const l=lo[cid],h=hi[cid];
      if(v.x<l[0])l[0]=v.x; if(v.y<l[1])l[1]=v.y; if(v.z<l[2])l[2]=v.z;
      if(v.x>h[0])h[0]=v.x; if(v.y>h[1])h[1]=v.y; if(v.z>h[2])h[2]=v.z;
    }
  }
  const tol=1e-6;
  const parts=assembly.parts||{};
  const assigned=new Map();
  const names=Object.keys(parts).sort((a,b)=>(parts[a].priority??100)-(parts[b].priority??100));
  for(const name of names){
    const spec=parts[name],rule=spec.rule;
    for(let cid=0;cid<lo.length;cid++){
      if(assigned.has(cid))continue;
      let hit=false;
      if(rule.type==='box'){
        const [b0,b1]=rule.box;
        hit=lo[cid][0]>=b0[0]-tol&&hi[cid][0]<=b1[0]+tol&&
            lo[cid][1]>=b0[1]-tol&&hi[cid][1]<=b1[1]+tol&&
            lo[cid][2]>=b0[2]-tol&&hi[cid][2]<=b1[2]+tol;
      }else if(rule.type==='z_range'){
        hit=lo[cid][2]>=rule.z_min-tol&&hi[cid][2]<=rule.z_max+tol;
      }else if(rule.type==='always'){
        hit=true;
      }
      if(hit)assigned.set(cid,name);
    }
    for(const cid of spec.add||[])assigned.set(cid,name);
    for(const cid of spec.remove||[])if(assigned.get(cid)===name)assigned.delete(cid);
  }
  const buckets=new Map();
  for(let t=0;t<triCount;t++){
    const part=assigned.get(triCid[t])||'frame';
    let list=buckets.get(part);
    if(!list){list=[];buckets.set(part,list)}
    const i0=I?I[t*3]:t*3,i1=I?I[t*3+1]:t*3+1,i2=I?I[t*3+2]:t*3+2;
    list.push(i0,i1,i2);
  }
  return buckets;
}
async function loadCross(loader,assemblyHint=null){
  const query=roomQuery();
  let assembly=assemblyHint;
  if(!assembly){
    if(typeof fetch!=='function')throw new Error('缺少上装装配定义');
    const resp=await fetch('/local-models/cross-turret-assembly.json'+query);
    if(!resp.ok)throw new Error('无法读取上装装配定义 ('+resp.status+')');
    assembly=await resp.json();
  }
  const {scene}=await loader.loadAsync('/local-models/cross.glb'+query);
  scene.updateMatrixWorld(true);
  const launcherNodes=new Set(assembly?.parts?.launcher?.mesh_nodes||[]);
  const upperNode=assembly?.source?.upper_node||'Surface_cad1ee';
  const groups=new Map();
  const push=(part,entry)=>{if(!groups.has(part))groups.set(part,[]);groups.get(part).push(entry)};
  scene.traverse(mesh=>{
    if(!mesh.isMesh)return;
    if(assembly&&mesh.name===upperNode){
      const buckets=splitUpperMesh(mesh,assembly);
      for(const [name,indices] of buckets){
        const part=name==='frame'?'Frame':'Turret_'+name;
        push(part,{mesh,indices});
      }
      return;
    }
    if(assembly&&launcherNodes.has(mesh.name)){
      push('Turret_launcher',{mesh});
      return;
    }
    const part=mesh.name.startsWith('Surface_')?'Frame':mesh.name.split('_')[0];
    if(!/^(Frame|Team|Wheel[0-3]|Carrier[0-3])$/.test(part))return;
    push(part,{mesh});
  });
  if(!groups.has('Frame')||crossAxes.some((_,i)=>!groups.has('Wheel'+i))){
    dispose(scene);throw new Error('过洞底盘模型缺少车架或车轮');
  }
  const tree=Object.fromEntries((assembly?.tree||[]).map(n=>[n.id,n]));
  const cadYaw=assembly?.source?.cad_yaw_offset_rad??0;
  // Frame and hub-local batches share the same CAD basis as the moving parts.
  if(cadYaw&&Math.abs(Math.abs(cadYaw)-PI)>1e-8){
    dispose(scene);throw new Error('底盘模型朝向必须为 0 或 ±π');
  }
  const sign=cadYaw?-1:1;
  const pivots={
    Turret_yaw:tree.yaw?.joint?.pivot_m??[0,0,-.03],
    Turret_lift:tree.lift?.joint?.pivot_m??[0,0,.02],
    Turret_head:tree.head?.joint?.pivot_m??[-.03,0,.167],
    Turret_launcher:tree.head?.joint?.pivot_m??[-.03,0,.167],
  };
  const makeTransform=part=>{
    const [px,py,pz]=pivots[part]??[0,0,0];
    return v=>v.set(sign*v.x-px,sign*v.y-py,v.z-pz);
  };
  try{
    const finish=(roughness,metalness)=>new T.MeshStandardMaterial({
      flatShading:true,side:T.DoubleSide,vertexColors:true,roughness,metalness});
    const material=finish(.56,.14),rubber=finish(.88,.02),metal=finish(.42,.42);
    rubber.color.set(0x737881);
    const parts=Array.from(groups,([part,meshes])=>{
      if(cadYaw&&/^(Wheel|Carrier)/.test(part)){
        part=part.slice(0,-1)+((Number(part.at(-1))+2)%4);
      }
      const tx=makeTransform(part);
      const axle=part.startsWith('Wheel')?crossAxes[Number(part.at(-1))]:null;
      const structural=part.startsWith('Carrier')||part==='Turret_lift'||part==='Turret_yaw';
      return {part,material:axle?rubber:structural?metal:material,
        full:crossGeometry(meshes,.0045,.0049,tx,axle),
        mid:crossGeometry(meshes,.0072,.0085,tx,axle),
        lite:crossGeometry(meshes,.012,.0155,tx,axle)};
    });
    const cost=level=>parts.reduce((n,p)=>n+p[level].index.count/3,0);
    return {material,parts,assembly,fullCost:cost('full'),midCost:cost('mid'),liteCost:cost('lite')};
  }finally{dispose(scene)}
}
function flashEffect(group,x,y,z){
  const mat=new T.MeshBasicMaterial({color:0xd8ff4a,transparent:true,opacity:.9,depthWrite:false});
  const flash=make(group,new T.SphereGeometry(.022,12,8),mat,x,y,z);
  flash.name='Flash';flash.visible=false;
  return flash;
}
// Only legacy models need a procedural mesh.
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
  const flash=flashEffect(group,info.muzzle[0]+.012,0,height);
  return {group,links,sprocket,pivots,flash,run,info};
}
export function crossRobot(asset,car,number,chassis){
  const launcher=chassis?.launcher??(chassis?.chain?chassis:null);
  const gimbal=chassis?.gimbal??null;
  const assembly=asset.assembly??chassis?.turret_assembly??null;
  const tree=Object.fromEntries((assembly?.tree||[]).map(n=>[n.id,n]));
  const base=new T.Group(),paint=armor(base,asset,car.team,number),layers=[];
  const hubs=crossAxes.map(()=>add(base,new T.Group()));
  const wheels=hubs.map(hub=>add(hub,new T.Group()));
  // Articulated 3-axis turret hierarchy: chassis -> yaw -> lift (big pitch) -> head (small pitch) -> launcher.
  const yawPivot=tree.yaw?.joint?.pivot_m??[0,0,-.03];
  const liftPivot=tree.lift?.joint?.pivot_m??gimbal?.big_anchor??[0,0,.02];
  const headPivot=tree.head?.joint?.pivot_m??gimbal?.small_anchor??[-.03,0,.167];
  const yawAxis=new V(...(tree.yaw?.joint?.axis??gimbal?.axes?.yaw?.axis??[0,0,1])).normalize();
  const liftAxis=new V(...(tree.lift?.joint?.axis??gimbal?.axes?.big?.axis??[0,-1,0])).normalize();
  const headAxis=new V(...(tree.head?.joint?.axis??gimbal?.axes?.small?.axis??[0,1,0])).normalize();
  const yawGroup=add(base,new T.Group(),yawPivot[0],yawPivot[1],yawPivot[2]);
  yawGroup.name='TurretYaw';
  const liftGroup=add(yawGroup,new T.Group(),liftPivot[0]-yawPivot[0],liftPivot[1]-yawPivot[1],liftPivot[2]-yawPivot[2]);
  liftGroup.name='TurretLift';
  const headGroup=add(liftGroup,new T.Group(),headPivot[0]-liftPivot[0],headPivot[1]-liftPivot[1],headPivot[2]-liftPivot[2]);
  headGroup.name='TurretHead';
  base.turret={yawGroup,liftGroup,headGroup,yawAxis,liftAxis,headAxis};

  for(const batch of asset.parts){
    const {part,full}=batch;
    const i=Number(part.at(-1)),material=part==='Team'?paint:batch.material??asset.material;
    const parent=part.startsWith('Wheel')?wheels[i]
      :part.startsWith('Carrier')?hubs[i]
      :part==='Turret_yaw'?yawGroup
      :part==='Turret_lift'?liftGroup
      :(part==='Turret_head'||part==='Turret_launcher')?headGroup
      :base;
    const mesh=make(parent,full,material);
    mesh.name=part;
    layers.push({mesh,batch});
  }
  base.level='full';
  base.setLevel=level=>{
    if(level===base.level)return;
    base.level=level;
    for(let i=0;i<layers.length;i++){
      const {mesh,batch}=layers[i];
      mesh.geometry=batch[level]??batch.lite;
    }
  };
  // Retain distance hysteresis for standalone cars without a scene budget.
  base.setDetail=(focus,distance,software,available=true)=>{
    const near=distance<(software?1.4:2.2)*(base.level==='lite' ? .87 : 1);
    base.setLevel(focus?'full':available&&near?'mid':'lite');
    return base.level!=='lite';
  };
  const hasHead=asset.parts.some(({part})=>part==='Turret_head');
  const rig=launcher&&!hasHead?buildLauncher(launcher):null;
  let flash=rig?.flash;
  if(launcher&&hasHead){
    const effects=new T.Group();
    effects.name='HeadEffects';
    if(gimbal?.launcher_mount)effects.position.fromArray(gimbal.launcher_mount);
    headGroup.add(effects);
    const tip=new V(.204,.006,0).sub(effects.position);
    flash=flashEffect(effects,tip.x,tip.y,tip.z);
  }else if(rig){
    if(gimbal?.launcher_mount){
      rig.group.position.fromArray(gimbal.launcher_mount);
      headGroup.add(rig.group);
    }else base.add(rig.group);
  }
  let spinL=0,spinR=0,flashTime=0,prevAmmo=null,prevInFlight=0;
  base.resetLauncherFx=()=>{flashTime=0;prevAmmo=null;prevInFlight=0;if(flash)flash.visible=false};
  const target=new T.Quaternion();
  function joint(group,axis,start,end,blend){
    group.quaternion.setFromAxisAngle(axis,start??0);
    group.quaternion.slerp(target.setFromAxisAngle(axis,end??0),blend);
  }
  base.syncLauncher=(drive,dt,paused=false,blend=1,prev=drive)=>{
    const joints=drive?.gimbal?.joints,from=prev?.gimbal?.joints;
    if(!joints||paused)blend=1;
    joint(yawGroup,yawAxis,from?.yaw,joints?.yaw,blend);
    joint(liftGroup,liftAxis,from?.big,joints?.big,blend);
    joint(headGroup,headAxis,from?.small,joints?.small,blend);
    if(!flash)return;
    const l=drive?.launcher;
    if(!l){base.resetLauncherFx();return}
    if(rig){
      for(let i=0;i<rig.links.length;i++)
        rig.links[i].position.x=rig.info.chain[0]+((l.chain_phase+i*rig.info.link_length)%rig.run);
      rig.sprocket.rotation.y=l.chain_phase/rig.info.sprocket_radius;
      if(!paused){
        // Both friction-wheel hinge axes in MuJoCo point along -Z.
        const rpm1=l.friction1_rpm??l.friction_rpm??0;
        const rpm2=l.friction2_rpm??-rpm1;
        spinL-=rpm1*PI/30*dt;
        spinR-=rpm2*PI/30*dt;
        rig.pivots[0].rotation.z=spinL;
        rig.pivots[1].rotation.z=spinR;
      }
    }
    const fired=(prevAmmo!=null&&l.ammo!=null&&l.ammo<prevAmmo)||(l.in_flight>prevInFlight);
    prevAmmo=l.ammo??prevAmmo;
    prevInFlight=l.in_flight??0;
    flashTime=paused ? 0 : fired ? .06 : Math.max(0,flashTime-dt);
    flash.visible=flashTime>0;
  };
  const shade=shadow(base,-.138,asset.shadowMap??=contactShadow());
  base.syncDrive=(centres,drive,blend=1,prev=drive)=>{
    let z=0;
    for(let i=0;i<4;i++){
      const p=hubs[i].position.fromArray(centres[i]);
      p.z+=T.MathUtils.lerp(prev?.slides?.[i]??0,drive?.slides?.[i]??0,blend);
      z+=p.z;
      // Wheel angles accumulate across revolutions, so retain the full travel.
      const angle=T.MathUtils.lerp(prev?.angles?.[i]??0,drive?.angles?.[i]??0,blend);
      wheels[i].quaternion.setFromAxisAngle(crossAxes[i],angle);
    }
    // Keep the shading just above the contact plane of the 76.5 mm wheels.
    shade.position.z=z/4-.073;
  };
  return base;
}
// The Sentry export is already in vehicle FLU metres, one indexed primitive
// per node. Prepare shared buffers once, before building any seat instances.
function prepareArticulated(asset,chassis,software){
  const heavy=!!chassis.arm;
  const {scene,parts}=asset;
  scene.updateMatrixWorld();
  for(const mesh of scene.children){
    const {name,geometry}=mesh;
    const {position,color}=geometry.attributes,index=geometry.index.array;
    const spec=name==='Frame'?null:chassis.wheels[Number(name.at(-1))];
    const axis=name.startsWith('Wheel')?new V().fromArray(spec.spin_axis).normalize():null;
    const rim=axis?new Uint8Array(position.count):null;
    const points=position.array,rgb=new Float32Array(points.length),v=new V();
    for(let i=0;i<position.count;i++){
      v.fromBufferAttribute(color,i).toArray(rgb,3*i);
      if(axis){
        v.fromBufferAttribute(position,i);
        rim[i]=v.lengthSq()-v.dot(axis)**2>(spec.radius_m-.0015)**2;
      }
    }
    function batch(part,indices){
      const full=compactGeometry(points,rgb,indices,heavy ? .0057 : .0038,rim);
      // The thin perimeter rails disappear if their opposite edges merge.
      const keep=part==='Rails';
      parts.push({part,full,mid:keep?full:compactGeometry(points,rgb,indices,.013,rim),
        lite:keep?full:compactGeometry(points,rgb,indices,heavy ? .041 : .029,rim)});
    }
    if(heavy&&name==='Frame'){
      const frame=[],paint=[];
      for(let j=0;j<index.length;j+=3){
        const i=index[j];
        const plate=color.getX(i)<.025&&color.getZ(i)<.045&&
          (Math.abs(position.getX(i))>.24||Math.abs(position.getY(i))>.24);
        (plate?paint:frame).push(i,index[j+1],index[j+2]);
      }
      batch(name,frame);batch('Team',paint);
    }else if(name==='Frame'){
      // Tint the ivory side panels and collar, retaining CAD colours elsewhere.
      // Split vertices above the deck collar (z >= 0.155 m) into Upper so the
      // turret assembly rotates smoothly with the gimbal yaw joint while Frame
      // stays fixed to the chassis.
      const frame=[],paint=[],rails=[],upper=[];
      for(let j=0;j<index.length;j+=3){
        const i0=index[j],i1=index[j+1],i2=index[j+2];
        const zAvg=(position.getZ(i0)+position.getZ(i1)+position.getZ(i2))/3;
        const ivory=color.getX(i0)>.7&&color.getZ(i0)>.7;
        const gold=color.getX(i0)>.8&&color.getZ(i0)<.1;
        const cap=position.getZ(i0)>=.206&&position.getZ(i1)>=.206&&position.getZ(i2)>=.206;
        const group=zAvg>=.155?upper:gold?rails:ivory&&!cap?paint:frame;
        group.push(i0,i1,i2);
      }
      batch(name,frame);batch('Team',paint);batch('Rails',rails);
      if(upper.length)batch('Upper',upper);
    }else if(name.startsWith('Carrier')&&spec.steering_pivot_xy_m){
      // Classify whole connected solids in vehicle coordinates. The 42 mm
      // drive plates, fork and adapters fit inside the bearing. The outboard
      // axle assembly sits below the slides. The yoke, guides, bearing shell
      // and steering motor housing must stay aligned with the frame.
      const [x,y]=spec.steering_pivot_xy_m;
      const groups=splitUpperMesh(mesh,{parts:{
        fork:{rule:{type:'box',box:[[x-.043,y-.043,-.15],[x+.043,y+.043,.011]]}},
        axle:{rule:{type:'z_range',z_min:-.15,z_max:-.055}},
      }});
      batch(name,groups.get('frame'));
      batch('Fork'+name.at(-1),groups.get('fork').concat(groups.get('axle')));
    }else batch(name,index);
  }
  dispose(scene);asset.scene=null;
  for(const level of ['full','mid','lite']){
    asset[level+'Cost']=parts.reduce((sum,p)=>sum+p[level].index.count/3,0);
  }
  const coat={flatShading:true,side:T.DoubleSide};
  const material=options=>software?new T.MeshLambertMaterial({...coat,...options}):
    new T.MeshStandardMaterial({...coat,roughness:.6,metalness:.16,...options});
  asset.body=material({vertexColors:true});
  // Software rendering has no environment map. Lift the shaded CAD surfaces.
  if(software){
    asset.body.color.multiplyScalar(1.55);
    asset.body.emissive.setHex(0x15191d);
  }
  asset.paint=teams.map(color=>material({color,emissive:color,emissiveIntensity:.22}));
  asset.numbers=new Map();
  asset.shadowMap=contactShadow(chassis.hubs);
}

function armOverlay(base,arm){
  const root=add(base,new T.Group());
  root.name='HeavyWorkspace';
  base.workspaceOverlay=root;
  const line=new T.LineBasicMaterial({color:cyan,transparent:true,opacity:.32,depthWrite:false});
  const [approach,nominal]=arm.workspace.paths.stow.slice(-2);
  function wire(cells){
    const points=[];
    const edge=(p,q)=>points.push(new V(...p),new V(...q));
    for(const cell of cells){
      if(cell.kind==='segment'){
        edge(cell.start,cell.end);
        continue;
      }
      const [a,b,c]=cell.low,[x,y,z]=cell.high;
      const face=u=>[[u,b,c],[u,y,cell.lip_z??c],[u,y,z],[u,b,z]];
      const l=face(a),h=face(x);
      for(let i=0;i<4;i++){
        edge(l[i],l[(i+1)%4]);edge(h[i],h[(i+1)%4]);edge(l[i],h[i]);
      }
    }
    const mesh=add(root,new T.LineSegments(new T.BufferGeometry().setFromPoints(points),line));
    // Move the pickup and approach vertices to the per-seat route. Keep
    // the crossing height and the dock fixed for both floor and UL3.
    const pickup=points.flatMap((p,i)=>p.equals(new V(...nominal))||p.equals(new V(...approach))?[i]:[]);
    return {mesh,points,pickup};
  }
  const layers=Object.entries(arm.workspace.cells).map(([key,cells])=>[key,wire(cells)]);
  const marker=make(root,new T.SphereGeometry(.010,12,8),basic(cyan));
  const ring=make(root,new T.TorusGeometry(.032,.002,6,32),basic(0xffbd63),...arm.workspace.paths.dock.at(-1));
  return state=>{
    root.visible=!!state;
    if(!state)return;
    for(const [key,{mesh,points,pickup}] of layers){
      mesh.visible=state.workspace_mode===key;
      if(!mesh.visible||!pickup.length||!state.stow_tip)continue;
      const [x,y,z]=state.stow_tip,position=mesh.geometry.attributes.position;
      for(const i of pickup){
        const p=points[i];
        position.setXYZ(i,p.x+x-nominal[0],p.y+y-nominal[1],p.z+z-nominal[2]);
      }
      position.needsUpdate=true;
      mesh.geometry.computeBoundingSphere();
    }
    marker.position.fromArray(state.target_m);
    marker.material.color.set(state.workspace_clamped?0xff9f43:cyan);
    ring.material.color.set(state.dock_aligned?0x52ff94:0xffbd63);
  };
}

function mountArm(base,parents,arm){
  let overlay;
  base.showArm=state=>{
    if(state?.target_m&&arm.workspace)overlay??=armOverlay(base,arm);
    overlay?.(state);
  };
  let pivot=base;
  const bar=arm.four_bar;
  const joints=arm.joints.map(j=>{
    if(j.node==='Gripper'){
      parents.WristCoupler=add(pivot,new T.Group(),bar.crank_m,0,0);
      pivot=parents.ArmWrist=add(parents.ForearmRoll,new T.Group(),pivot.position.x+bar.ground_m,0,0);
    }
    pivot=add(pivot,new T.Group(),...j.pivot_m);
    parents[j.node]=pivot;
    return {pivot,axis:new V(...j.axis),key:j.name};
  });
  // Aim from the J7 flange at the calibrated p72 pad centre.
  const mount=arm.workspace?.wrist_camera;
  const eye=base.wristCamera=new T.PerspectiveCamera(mount?.vertical_fov_deg??78,1,.002,3);
  eye.name='HeavyWristCamera';
  eye.position.fromArray(mount?.position_m??[-.036,.009,-.081]);
  eye.up.copy(Z);
  eye.lookAt(...arm.tcp_m);
  parents.Gripper.add(eye);
  const ring=base.wristRing=make(base,new T.TorusGeometry(.006,.00038,8,48),
    new T.MeshBasicMaterial({transparent:true,depthTest:false,depthWrite:false}));
  ring.rotation.set(0,arm.grasp_pitch_rad,arm.service_yaw_rad,'ZYX');
  ring.renderOrder=100;
  ring.visible=false;
  const head=parents.DetachHead=add(base,new T.Group(),...arm.stow_m);
  const inv=new T.Quaternion(),orientation=new T.Quaternion();
  const a=parents.JawA=add(pivot,new T.Group(),...arm.jaw_pivots_m.JawA);
  const b=parents.JawB=add(pivot,new T.Group(),...arm.jaw_pivots_m.JawB);
  const lerp=T.MathUtils.lerp;
  return (to,t,from=to)=>{
    for(const [i,{pivot,axis,key}] of joints.entries()){
      const end=to?.joints[key]??arm.standby_rad[i];
      const angle=lerp(from?.joints[key]??end,end,t);
      pivot.quaternion.setFromAxisAngle(axis,angle);
      if(pivot===parents.WristCrank){
        const x=bar.crank_m*Math.cos(angle)-bar.ground_m,y=bar.crank_m*Math.sin(angle);
        const r=Math.hypot(x,y),d=bar.rocker_m;
        const rocker=Math.atan2(y,x)+bar.branch*Math.acos((r*r+d*d-bar.coupler_m**2)/(2*d*r));
        parents.ArmWrist.rotation.z=rocker-Math.PI/2;
        parents.WristCoupler.rotation.z=Math.atan2(d*Math.sin(rocker)-y,d*Math.cos(rocker)-x)-angle;
      }
    }
    if(to?.stow_tip&&to.dock_tip&&to.ee_m){
      const distance=p=>Math.hypot(...p.map((x,i)=>x-to.ee_m[i]));
      const aim=distance(to.stow_tip)<distance(to.dock_tip)?to.stow_tip:to.dock_tip;
      ring.position.fromArray(aim);
      ring.material.color.set(distance(aim)<=arm.workspace.capture_m?0x52ff94:0xffbd63);
    }
    const p=to?.head_pose_local??arm.stow_m,q=from?.head_pose_local??p;
    head.position.set(lerp(q[0],p[0],t),lerp(q[1],p[1],t),lerp(q[2],p[2],t));
    head.quaternion.setFromAxisAngle(Z,arm.service_yaw_rad);
    if(to?.stage_world&&!to.head_mounted&&!to.holding_head){
      // Invert the interpolated base, so even sub-frame turns leave the
      // module resting on the field, with its original world orientation.
      inv.copy(base.quaternion).invert();
      head.position.fromArray(to.stage_world).sub(base.position).applyQuaternion(inv);
      const [w,x,y,z]=to.stage_quat;
      head.quaternion.copy(inv).multiply(orientation.set(x,y,z,w));
    }
    a.rotation.x=arm.finger_angle_rad*lerp(from?.clamp??0,to?.clamp??0,t);
    b.rotation.x=-a.rotation.x;
  };
}

function articulatedRobot(asset,car,number,chassis){
  const base=new T.Group(),parents={Frame:base,Team:base,Rails:base};
  const syncArm=chassis.arm?mountArm(base,parents,chassis.arm):null;
  const gimbal=chassis?.gimbal??null;
  const yawPivot=gimbal?.yaw_pivot??[0,0,.165];
  const pitchPivot=gimbal?.pitch_pivot??[0,0,.255];
  const yawAxis=new V(...(gimbal?.axes?.yaw?.axis??[0,0,1])).normalize();
  const pitchAxis=new V(...(gimbal?.axes?.pitch?.axis??[0,-1,0])).normalize();
  const yawGroup=add(base,new T.Group(),yawPivot[0],yawPivot[1],yawPivot[2]);
  yawGroup.name='TurretYaw';
  const upperOffset=add(yawGroup,new T.Group(),-yawPivot[0],-yawPivot[1],-yawPivot[2]);
  parents.Upper=upperOffset;
  const headGroup=add(yawGroup,new T.Group(),
    pitchPivot[0]-yawPivot[0],pitchPivot[1]-yawPivot[1],pitchPivot[2]-yawPivot[2]);
  headGroup.name='TurretHead';
  if(gimbal)base.turret={yawGroup,headGroup,yawAxis,pitchAxis};

  if(syncArm){
    parents.YawCradle=yawGroup;
    parents.PitchCradle=headGroup;
  }
  let flash=null;
  if(chassis?.launcher){
    const tip=gimbal?.muzzle_tip??[.2,0,0];
    if(!chassis.arm){
      const barrelMat=standard(0x282f37);
      const barrel=make(headGroup,new T.CylinderGeometry(.0095,.011,.17,12),barrelMat,tip[0]-.085,tip[1],tip[2]);
      barrel.rotation.z=PI/2;
      barrel.name='TurretBarrel';
    }
    flash=flashEffect(headGroup,tip[0]+.012,tip[1],tip[2]);
  }

  const corners=chassis.wheels.map((spec,i)=>{
    const hub=chassis.hubs[i],pivot=spec.steering_pivot_xy_m;
    // Vertices are hub-local. Replace the GLB translation with exactly one
    // slide, then rotate the offset from the steering pivot to the axle.
    const slide=add(base,new T.Group(),...hub);
    const steer=pivot?add(slide,new T.Group(),pivot[0]-hub[0],pivot[1]-hub[1]):null;
    const axle=steer?add(steer,new T.Group(),hub[0]-pivot[0],hub[1]-pivot[1]):slide;
    parents['Carrier'+i]=slide;
    parents['Fork'+i]=parents['Wheel'+i]=axle;
    return {slide,steer,axis:new V().fromArray(spec.spin_axis).normalize()};
  });
  const teamColor=new T.Color(teams[car.team]);
  const teamMat=asset.paint[car.team].clone();
  const meshes=asset.parts.map(({part,lite})=>{
    const mesh=make(parents[part],lite,part==='Team'?teamMat:asset.body);
    mesh.name=part;
    if(part.startsWith('Wheel'))corners[Number(part.at(-1))].wheel=mesh;
    return mesh;
  });
  let paintState='';
  base.setTeamPaint=(dead,hit)=>{
    const next=dead?'dead':hit?'hit':'live';
    if(next===paintState)return;
    paintState=next;
    if(dead){teamMat.color.setHex(0x3a4149);teamMat.emissive.setHex(0x000000);teamMat.emissiveIntensity=0}
    else if(hit){teamMat.color.setHex(0xffffff);teamMat.emissive.setHex(0xffffff);teamMat.emissiveIntensity=.85}
    else{teamMat.color.copy(teamColor);teamMat.emissive.copy(teamColor);teamMat.emissiveIntensity=.22}
  };
  // Side panels slope back by 15 degrees. Share each seat number across teams.
  if(!asset.numbers.has(number))asset.numbers.set(number,label(number,'white',192,128));
  const badges=new T.InstancedMesh(new T.PlaneGeometry(.098,.073),asset.numbers.get(number),4);
  for(let i=0;i<4;i++){
    const m=new T.Matrix4().makeRotationX(PI*5/12).setPosition(0,-.246,.02);
    if(chassis.arm){
      const plate=chassis.armor.plates[i],normal=new V(...plate.normal),up=new V(...plate.up);
      m.makeBasis(new V().crossVectors(up,normal),up,normal);
      m.setPosition(new V(...plate.center).addScaledVector(normal,.012));
      badges.setMatrixAt(i,m);
    }else badges.setMatrixAt(i,m.premultiply(new T.Matrix4().makeRotationZ(i*PI/2)));
  }
  base.add(badges);
  base.setLevel=level=>{
    if(base.level===level)return;
    base.level=level;
    for(let i=0;i<meshes.length;i++)meshes[i].geometry=asset.parts[i][level];
  };
  const shade=shadow(base,chassis.ground_z_m+.004,asset.shadowMap);
  if(syncArm){
    const chassisParts=[badges,shade,...meshes.filter(m=>m.name!=='DetachHead')];
    base.showChassis=visible=>{for(const part of chassisParts)part.visible=visible};
  }
  base.syncDrive=(hubs,drive,blend=1,prev=drive)=>{
    syncArm?.(drive.arm,blend,prev.arm);
    let travel=0;
    for(let i=0;i<4;i++){
      const {slide,steer,axis,wheel}=corners[i];
      const dz=T.MathUtils.lerp(prev.travel[i],drive.travel[i],blend);
      slide.position.z=hubs[i][2]+dz;
      travel+=dz;
      if(steer)steer.rotation.z=T.MathUtils.lerp(prev.steer[i],drive.steer[i],blend);
      wheel.quaternion.setFromAxisAngle(axis,T.MathUtils.lerp(prev.angle[i],drive.angle[i],blend));
    }
    shade.position.z=chassis.ground_z_m+.004+travel/4;
  };
  let flashTime=0,prevAmmo=null,prevInFlight=0;
  base.resetLauncherFx=()=>{flashTime=0;prevAmmo=null;prevInFlight=0;if(flash)flash.visible=false};
  const target=new T.Quaternion();
  base.syncLauncher=(drive,dt,paused=false,blend=1,prev=drive)=>{
    const joints=drive?.gimbal?.joints,from=prev?.gimbal?.joints;
    const t=!joints||paused?1:blend;
    yawGroup.quaternion.setFromAxisAngle(yawAxis,from?.yaw??0)
      .slerp(target.setFromAxisAngle(yawAxis,joints?.yaw??0),t);
    headGroup.quaternion.setFromAxisAngle(pitchAxis,from?.pitch??0)
      .slerp(target.setFromAxisAngle(pitchAxis,joints?.pitch??0),t);
    if(syncArm&&drive?.arm?.head_mounted){
      // Keep the p286 datum fixed in the pitch frame even between snapshots.
      const head=parents.DetachHead;
      head.quaternion.copy(yawGroup.quaternion).multiply(headGroup.quaternion);
      head.position.fromArray(chassis.arm.dock_m).sub(new V(...pitchPivot))
        .applyQuaternion(headGroup.quaternion).add(new V(...pitchPivot)).applyQuaternion(yawGroup.quaternion);
    }
    if(!flash)return;
    const l=drive?.launcher;
    if(!l){base.resetLauncherFx();return}
    const fired=(prevAmmo!=null&&l.ammo!=null&&l.ammo<prevAmmo)||(l.in_flight>prevInFlight);
    prevAmmo=l.ammo??prevAmmo;
    prevInFlight=l.in_flight??0;
    flashTime=paused?0:fired?.06:Math.max(0,flashTime-dt);
    flash.visible=flashTime>0;
  };
  return base;
}

// The importer writes a closed GLB subset in FLU metres. Wheel and carrier
// meshes are hub-local. Store one GPU buffer per part across all seats.
async function loadCustom(loader,profile){
  const id=profile.slice('custom:'.length);
  if(!/^[a-z0-9][a-z0-9_-]{0,31}$/.test(id))throw Error('CAD 车型 ID 无效');
  const {scene}=await loader.loadAsync('/local-models/custom/'+id+'/model.glb'+roomQuery());
  const parts=[];
  scene.traverse(o=>{
    if(o.isMesh)parts.push({part:o.name,full:o.geometry,material:o.material});
  });
  const names=new Set(parts.map(p=>p.part));
  if(['Frame','Wheel0','Wheel1','Wheel2','Wheel3'].some(name=>!names.has(name))){
    dispose(scene);throw Error('CAD 模型缺少车架或轮组');
  }
  const body=standard(0x73889d),tire=standard(0x19232e),fork=standard(0xc0cad4);
  for(const material of [body,tire,fork])material.flatShading=true;
  for(const m of new Set(parts.map(p=>p.material)))m.dispose();
  for(const p of parts)p.material=p.part==='Frame'?body:p.part.startsWith('Wheel')?tire:fork;
  return {parts,material:fork};
}

function customRobot(asset,car,number,chassis){
  const base=new T.Group();
  const camera=chassis.sensors?.CAMERA_MAIN??{pos_m:[.12,0,.26],quat_wxyz:[1,0,0,0]};
  const [w,x,y,z]=camera.quat_wxyz;
  base.cameraMount=add(base,new T.Group(),...camera.pos_m);
  base.cameraMount.quaternion.set(x,y,z,w).normalize();
  const corners=chassis.wheels.map(wheel=>({
    slide:add(base,new T.Group(),...wheel.hub_m),
    axis:new V(...wheel.spin_axis).normalize(),
    ground:wheel.hub_m[2]-wheel.radius_m
  }));
  base.cost=0;
  for(const {part,full,material} of asset.parts){
    const corner=corners[Number(part.at(-1))];
    const mesh=make(corner?.slide??base,full,material);
    mesh.name=part;
    if(part.startsWith('Wheel'))corner.wheel=mesh;
    base.cost+=full.index.count/3;
  }
  const frame=base.getObjectByName('Frame').geometry;
  if(!frame.boundingBox)frame.computeBoundingBox();
  const center=frame.boundingBox.getCenter(new V()),top=frame.boundingBox.max.z;
  const paint=standard(teams[car.team]);
  const plate=make(base,new T.BoxGeometry(.115,.152,.009),paint,center.x,center.y,top+.005);
  plate.name='Team';
  make(plate,new T.PlaneGeometry(.124,.094),label(number,'white',192,128),0,0,.005).rotation.z=-PI/2;
  base.setTeamPaint=(dead,hit)=>{
    paint.color.set(dead?0x383d46:teams[car.team]);
    paint.emissive.set(!dead&&hit?0xffc68a:0);
  };
  const shade=shadow(base,0,asset.shadowMap??=contactShadow(chassis.hubs));
  shade.name='Shadow';
  base.syncDrive=(hubs,drive,blend=1,prev=drive)=>{
    let floor=0;
    for(let i=0;i<4;i++){
      const {slide,wheel,ground,axis}=corners[i];
      const dz=T.MathUtils.lerp(prev.travel[i],drive.travel[i],blend);
      slide.position.z=hubs[i][2]+dz;
      slide.rotation.z=T.MathUtils.lerp(prev.steer[i],drive.steer[i],blend);
      wheel.quaternion.setFromAxisAngle(axis,T.MathUtils.lerp(prev.angle[i],drive.angle[i],blend));
      floor+=ground+dz;
    }
    shade.position.z=.004+floor/4;
  };
  return base;
}

// A retained CAD asset owns its LODs and shared materials, even the levels
// currently attached to a car. Per-seat paints and effects belong to the world.
function* sharedResources(asset){
  yield asset.shadowMap;
  yield asset.material;
  yield asset.body;
  yield* asset.paint??[];
  yield* asset.plates?.values()??[];
  for(const label of asset.numbers?.values()??[]){
    yield label;yield label.map;
  }
  for(const part of asset.parts){
    yield part.material;
    yield part.full;yield part.mid;yield part.lite;
  }
}

function dispose(group,assets=[],keep=[]){
  const resources=new Set();
  group.traverse(obj=>{
    if(obj.geometry)resources.add(obj.geometry);
    if(obj.isInstancedMesh)resources.add(obj);
    if(obj.material)for(const m of [obj.material].flat()){
      if(m.map)resources.add(m.map);
      resources.add(m);
    }
  });
  // Inactive LOD buffers aren't attached to the scene graph.
  for(const asset of assets){
    if(!asset)continue;
    if(asset.scene)dispose(asset.scene);
    for(const resource of sharedResources(asset))resources.add(resource);
  }
  for(const asset of keep)for(const resource of sharedResources(asset))resources.delete(resource);
  for(const resource of resources)resource?.dispose();
  group.removeFromParent();
}

function validPose(car){
  const p=car?.p,q=car?.q;
  return Array.isArray(p)&&Array.isArray(q)&&Number.isFinite(p[0])&&Number.isFinite(p[1])&&
    Number.isFinite(p[2])&&Number.isFinite(q[0])&&Number.isFinite(q[1])&&Number.isFinite(q[2])&&Number.isFinite(q[3]);
}
function drivePose(sentry){
  if(sentry)return {angle:new Float64Array(4),travel:new Float64Array(4),steer:new Float64Array(4),gimbal:{joints:{}}};
  return {slides:new Float64Array(4),angles:new Float64Array(4),gimbal:{joints:{}}};
}
function copyDrive(out,drive){
  if(out.steer){
    out.arm=drive?.arm;
    for(let i=0;i<4;i++){
      out.angle[i]=drive?.angle?.[i]??0;
      out.travel[i]=drive?.travel?.[i]??0;
      out.steer[i]=drive?.steer?.[i]??0;
    }
    const src=drive?.gimbal?.joints,joints=out.gimbal.joints;
    joints.yaw=src?.yaw??0;joints.pitch=src?.pitch??0;
    out.launcher=drive?.launcher;
    return;
  }
  for(let i=0;i<4;i++){
    out.slides[i]=drive?.slides?.[i]??0;
    out.angles[i]=drive?.angles?.[i]??0;
  }
  const src=drive?.gimbal?.joints,joints=out.gimbal.joints;
  joints.yaw=src?.yaw??0;joints.big=src?.big??0;joints.small=src?.small??0;
  out.launcher=drive?.launcher;
}
function snapshot(obj,car,snap,sentry,t){
  // Keep a bounded set of detached poses. Recycle the oldest once full.
  const poses=obj.poses??=[];
  const previous=poses.at(-1);
  const pose=poses.length===6?poses.shift():{
    pos:new V(),quat:new T.Quaternion(),drive:obj.syncDrive?drivePose(sentry):null};
  pose.t=t;
  pose.pos.fromArray(car.p);
  const q=car.q;
  pose.quat.set(q[1],q[2],q[3],q[0]).normalize();
  if(obj.syncDrive)copyDrive(pose.drive,car.drive);
  obj.currDrive=pose.drive;
  if(!previous||snap||previous.pos.distanceToSquared(pose.pos)>1){
    poses.length=0;
    obj.position.copy(pose.pos);obj.quaternion.copy(pose.quat);
    obj.resetLauncherFx?.();
  }
  poses.push(pose);
}
function viewScratch(){
  return {dir:new V(),target:new V(),pos:new V(),quat:new T.Quaternion(),
    frustum:new T.Frustum(),projection:new T.Matrix4(),bounds:new T.Sphere(new V(),.4),ranked:[]};
}

export class Arena{
  constructor(el){
    const probe=document.createElement('canvas').getContext('webgl2',{powerPreference:'high-performance'});
    const info=probe?.getExtension('WEBGL_debug_renderer_info');
    const cpuOnly=info&&/swiftshader|llvmpipe|software|softpipe/i.test(probe.getParameter(info.UNMASKED_RENDERER_WEBGL));
    probe?.getExtension('WEBGL_lose_context')?.loseContext();
    this.render=new T.WebGLRenderer({antialias:!cpuOnly,powerPreference:'high-performance'});
    this.render.toneMapping=T.NeutralToneMapping??T.ACESFilmicToneMapping;
    this.render.toneMappingExposure=1.06;
    const canvas=this.render.domElement;el.append(canvas);
    const gl=this.render.getContext(),debug=gl.getExtension('WEBGL_debug_renderer_info');
    this.software=!!debug&&/swiftshader|llvmpipe|software|softpipe/i.test(gl.getParameter(debug.UNMASKED_RENDERER_WEBGL));
    this.scene=new T.Scene();this.scene.background=new T.Color(0x142032);
    this.scene.fog=new T.FogExp2(0x283957,.022);
    this.camera=new T.PerspectiveCamera(57,1,.026,150);this.camera.up.set(0,0,1);
    add(this.scene,new T.HemisphereLight(0xd8e8ff,0x3b4858,.95),0,0,10);
    add(this.scene,new T.DirectionalLight(0xfff4e0,2.35),5,-7,14);
    add(this.scene,new T.DirectionalLight(0x9bc4ff,.65),-6,6,5);
    if(!this.software){
      this.environment=studioEnvironment(this.render);
      this.scene.environment=this.environment.texture;
    }
    this.scratch=viewScratch();
    this.world=add(this.scene,new T.Group());this.cars=[];
    this.sourceMesh=false;this.operatorLens=null;this.view=0;this.resetEye();
    let drag;
    canvas.onpointerdown=e=>{if(e.button!==0)return;drag=[e.clientX,e.clientY];canvas.setPointerCapture(e.pointerId)};
    canvas.onpointermove=e=>{if(!drag||this.view>=2||this.operatorLens)return;
      this.orbit-=(e.clientX-drag[0])*.006;
      this.pitch=T.MathUtils.clamp(this.pitch+(e.clientY-drag[1])*.005,-.35,.94);drag=[e.clientX,e.clientY]};
    canvas.onlostpointercapture=()=>drag=null;
    canvas.ondblclick=()=>this.resetEye();
    canvas.onwheel=e=>{if(!this.view)this.dist=T.MathUtils.clamp(this.dist+e.deltaY*.002,1,4)};
    new ResizeObserver(()=>{
      const w=el.clientWidth,h=el.clientHeight;if(!w||!h)return;
      const dpr=this.software ? Math.min(1,840/w) : Math.min(devicePixelRatio,1.5);
      if(this.render.getPixelRatio()!==dpr)this.render.setPixelRatio(dpr);
      this.render.setSize(w,h,false);this.camera.aspect=w/h;this.camera.updateProjectionMatrix();
    }).observe(el);
  }
  setOperator(lens){
    this.operatorLens=lens;
    // The O shortcut passes an ordinary camera profile. Only opt-in calibration
    // should replace the comfortable spectator projection with its intrinsics.
    this.calibratedLens=lens?.calibratedLens===true?lens:lens?.calibratedLens||null;
    if(this.view===1)this.camera.fov=62;
    this.camera.updateProjectionMatrix();this.resetEye();
  }
  // Calibrated rectified pinhole, centre-cropped to the display aspect.
  operatorProjection(){
    const {K,width,height}=this.calibratedLens;
    const fx=K[0],fy=K[1],x=K[2],y=K[3],c=this.camera,n=c.near;
    const w=Math.min(width,height*c.aspect),h=w/c.aspect;
    const cx=x+.5-(width-w)/2,cy=y+.5-(height-h)/2;
    c.projectionMatrix.makePerspective(-cx*n/fx,(w-cx)*n/fx,cy*n/fy,-(h-cy)*n/fy,n,c.far);
    c.projectionMatrixInverse.copy(c.projectionMatrix).invert();
  }
  resetEye(){this.orbit=this.pitch=0;this.dist=this.sentry?1.75:1.93}
  setView(view){this.view=view;this.resetEye()}
  async load(field,profile='sample',seatProfiles,hasHeavy=true){
    const required=new Set(seatProfiles?.length?seatProfiles:[profile]);
    if(!hasHeavy)required.delete('heavy');
    const customProfiles=[...required].filter(customProfile);
    const keep=[],drop=[];
    for(const name of ['cross','sentry','heavy',...(this.customProfiles??[])]){
      const asset=this[name];
      if(asset&&field===this.field&&required.has(name)){
        keep.push(asset);required.delete(name);
      }else{
        if(asset)drop.push(asset);
        if(customProfile(name))delete this[name];
        else this[name]=null;
      }
    }
    this.lineup=seatProfiles?.join()??'';
    this.customProfiles=customProfiles;
    this.updateRune=null;
    this.field=field;this.profile=profile;this.ready=false;this.cars=[];this.ball=null;
    this.shots=[];this.shotShapes=new Map();this.shotPaint=null;
    this.lastFrame=null;this.frameSpan=0;this.hitUntil=[];this.snap=true;
    this.shadowMap=null;
    this.trailPaint=null;
    this.zoneFrames=[];this.contested=[];
    this.scratch??=viewScratch();
    this.scratch.ranked.length=0;
    const ticket=this.ticket={};
    dispose(this.world,drop,keep);this.world=add(this.scene,new T.Group());
    const loader=new GLTFLoader();
    let model;
    if(this.sourceMesh&&field==='uc')model=await loader.loadAsync('/fields/uc-source.glb');
    if(!model&&this.software&&field==='uc'){
      try{model=await loader.loadAsync('/fields/uc-lite.glb')}
      catch{console.warn('Reduced UC asset unavailable. Loading regular geometry.')}
    }
    const lite=!!model&&!this.sourceMesh;
    if(model)model.scene.traverse(obj=>{
      if(obj.isMesh&&obj.material){
        const old=obj.material;
        obj.material=new T.MeshLambertMaterial({color:old.color,emissive:old.emissive,flatShading:true,vertexColors:old.vertexColors,side:old.side});
        old.dispose();
      }
    });
    if(!model)model=await loader.loadAsync('/fields/'+field+'.glb');
    dressField(model.scene);
    if(this.ticket!==ticket){dispose(model.scene);return false}
    // One asset per active CAD profile. Nothing is installed until all jobs
    // settle, so a failed or superseded load can release all of its resources.
    const assets={};
    const results=await Promise.allSettled([...required].map(async name=>{
      if(name==='sentry'||name==='heavy'){
        const {scene}=await loader.loadAsync('/local-models/'+name+'.glb'+roomQuery());
        assets[name]={scene,parts:[]};
      }else if(name==='cross')assets.cross=await loadCross(loader);
      else if(customProfile(name))assets[name]=await loadCustom(loader,name);
    }));
    const error=results.find(r=>r.status==='rejected');
    if(this.ticket!==ticket||error){
      dispose(model.scene,Object.values(assets));
      if(this.ticket!==ticket)return false;
      throw error.reason;
    }
    this.lite=lite;
    Object.assign(this,assets);
    const [w,h]=fields[field];this.hall=stage(w,h);this.world.add(this.hall);this.world.add(model.scene);
    if(field==='uc')this.updateRune=mountRune(model.scene);
    this.ready=true;this.resetEye();return true;
  }
  updateZones(zones){
    const frames=this.zoneFrames,count=zones?.length??0;
    if(frames.length!==count){
      for(const frame of frames)dispose(frame);
      frames.length=this.contested.length=0;
      for(let i=0;i<count;i++){
        const frame=zoneFrame(zones[i],this.field);
        frames.push(frame);this.world.add(frame);
      }
    }
    for(let i=0;i<count;i++){
      const zone=zones[i],frame=frames[i];
      const status=zone.active?.length===2?'contested':zone.owner??'neutral';
      if(frame.status===status)continue;
      if(frame.status==='contested')this.contested.splice(this.contested.indexOf(frame),1);
      frame.status=status;
      if(status==='contested')this.contested.push(frame);
      frame.material.color.set(status==='contested'?0xffb243:status==='red'?0xff2e44:status==='blue'?0x1f9bff:cyan);
    }
  }
  update(state){
    if(!this.ready||this.field!==state.field)return;
    if(this.sentry){
      const spec=state.chassisByProfile?.sentry??state.chassis;
      if(spec?.hubs?.length!==4||spec.wheels?.length!==4)return;
      if(this.sentry.scene)prepareArticulated(this.sentry,spec,this.software);
    }
    const heavy=state.chassisByProfile?.heavy??(state.profile==='heavy'?state.chassis:null);
    if(this.heavy?.scene&&heavy?.arm)prepareArticulated(this.heavy,heavy,this.software);
    if(this.cross&&(state.chassisByProfile?.cross??state.chassis)?.hubs?.length!==4)return;
    this.updateRune?.(state);
    this.updateZones(state.zones);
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
    const last=this.lastFrame,now=performance.now();
    const span=Number.isFinite(state.t)&&Number.isFinite(last?.t)?state.t-last.t:(now-this.frameStart)/1000;
    this.snap=!last||state.paused||last.paused||span<0||span>.12||
      last.roundId!==state.roundId||now-last.received>180||
      (last.mode==='replay')!==(state.mode==='replay');
    const sameFrame=!this.snap&&span===0;
    if(!sameFrame){
      // Track the previous interval's end through small packet timing variations.
      // Re-anchor immediately on a stall, seek or reset.
      const drift=now-(this.frameStart+1000*this.frameSpan);
      this.frameStart=!this.snap&&this.frameSpan&&Math.abs(drift)<8?now-.85*drift:now;
      this.frameSpan=this.snap?0:span;
      // Remote playback follows simulation time. Adjust speed gradually to
      // absorb jitter without rewinding or extrapolating through a stall.
      if(this.snap||!Number.isFinite(last.t)){
        this.remoteStart=state.t;this.remoteSpeed=1;this.jitter=0;
      }else{
        const elapsed=(now-last.received)/1000;
        this.jitter+=.15*(Math.abs(span-elapsed)-this.jitter);
        const delay=Math.min(.08,1/60+2*this.jitter);
        const cursor=Math.min(last.t,this.remoteStart+elapsed*this.remoteSpeed);
        this.remoteStart=Math.max(cursor,state.t-.08);
        this.remoteSpeed=T.MathUtils.clamp(1+6*(state.t-this.remoteStart-delay),.8,1.2);
      }
    }
    const armed=!!(this.cross||state.referee||(this.sentry&&state.chassis?.launcher));
    if(this.snap)this.hitUntil.length=0;
    else if(armed&&state.referee?.hits){
      for(const hit of state.referee.hits){
        if(hit.t>last.t&&hit.t<=state.t)this.hitUntil[hit.target]=hit.t+.16;
      }
    }
    if(!sameFrame)this.lastFrame={t:state.t,mode:state.mode,paused:state.paused,roundId:state.roundId,received:now};
    state.cars.forEach((car,i)=>{
      if(!validPose(car)){
        if(this.cars[i])this.cars[i].missingPose=true;
        return;
      }
      const profile=car.profile??state.profile??(this.cross?'cross':this.profile);
      const chassis=state.chassisByProfile?.[profile]??state.chassis;
      if(!this.cars[i]){
        const n=String(i%Math.ceil(state.cars.length/2)+1).padStart(2,'0');
        const model=profile==='heavy'&&heavy?.arm&&this.heavy?articulatedRobot(this.heavy,car,n,heavy):
          profile==='sentry'?articulatedRobot(this.sentry,car,n,chassis):
          profile==='cross'?crossRobot(this.cross,car,n,chassis):
          customProfile(profile)?customRobot(this[profile],car,n,chassis):robot(car,n,this.shadowMap??=contactShadow());
        model.profile=profile;
        this.cars[i]=add(this.world,model);
      }
      const obj=this.cars[i];
      obj.showArm?.(i===this.armSeat?car.drive?.arm:null);
      if(!sameFrame||!obj.poses||obj.missingPose)snapshot(obj,car,this.snap||obj.missingPose,profile==='sentry'||profile==='heavy'||customProfile(profile),state.t);
      obj.missingPose=false;
      if(!armed)return;
      const ref=car.referee;
      obj.setTeamPaint?.(ref?.dead||ref?.offline||ref?.ejected,state.t<this.hitUntil[i]);
      if(sameFrame||!obj.syncDrive)return;
      // World-space meshes are shared across successive snapshots, including empty ones.
      const points=car.projectiles||[],ids=car.projectile_ids;
      const pool=this.shots[i]??=[];
      for(const mesh of pool){mesh.wasVisible=mesh.visible;mesh.visible=false}
      for(let j=0;j<points.length;j++){
        const slot=ids?.[j]??j;
        if(!Number.isInteger(slot)||slot<0||slot>=(chassis?.launcher?.projectile_count??points.length))continue;
        while(pool.length<=slot){
          const radius=chassis?.launcher?.projectile_radius??.0085;
          if(!this.shotShapes.has(radius))this.shotShapes.set(radius,{
            ball:new T.SphereGeometry(radius,8,5),
            trail:new T.CylinderGeometry(radius*.7,0,1,6,1,true).translate(0,-.5,0)
          });
          const shape=this.shotShapes.get(radius);
          this.shotPaint??=new T.MeshStandardMaterial({color:0xb8ff1a,emissive:0x96ff00});
          this.trailPaint??=new T.MeshBasicMaterial({color:0xd2ff49,transparent:true,opacity:.6,depthWrite:false});
          const mesh=make(this.world,shape.ball,this.shotPaint);
          mesh.trail=make(mesh,shape.trail,this.trailPaint);
          mesh.visible=false;
          mesh.from=new V();mesh.to=new V();mesh.delta=new V();
          pool.push(mesh);
        }
        const mesh=pool[slot];
        mesh.visible=true;
        mesh.from.copy(mesh.to);
        mesh.to.fromArray(points[j]);
        const delta=mesh.delta.subVectors(mesh.to,mesh.from);
        const length=delta.length();
        // Legacy recordings lack persistent identities. Never join two
        // unrelated samples, including after a seek or a recycled slot.
        mesh.trail.visible=!!ids&&mesh.wasVisible&&!this.snap&&length>.001&&length<1.5;
        if(mesh.trail.visible){
          mesh.trail.quaternion.setFromUnitVectors(mesh.up,delta.normalize());
          mesh.trail.scale.y=Math.min(.16,length);
        }else mesh.from.copy(mesh.to);
        mesh.position.copy(mesh.from);
      }
    });
  }
  selectDetail(focus,cam){
    const {ranked,frustum,projection,bounds}=this.scratch;
    const operator=this.view===1,low=this.software||this.view===2;
    if(operator&&!low){
      cam.updateMatrixWorld();
      frustum.setFromProjectionMatrix(projection.multiplyMatrices(cam.projectionMatrix,cam.matrixWorldInverse));
    }
    // Reserve 21k for the hall, field, lighting details, ball and all pooled effects.
    const costs=obj=>this[obj.profile]??this.cross??this.sentry;
    let budget=129000,count=0;
    for(let i=0;i<this.cars.length;i++){
      const obj=this.cars[i];
      if(!obj)continue;
      if(!obj.setLevel){if(obj.visible)budget-=obj.cost;continue}
      const {fullCost,liteCost}=costs(obj);
      if(!obj.visible||low){
        obj.setLevel(obj.profile==='heavy'&&(this.view===0||this.view===3)&&obj===focus?'full':obj.profile==='sentry'&&this.view===0&&obj===focus?'mid':'lite');
        continue;
      }
      if(obj===focus){obj.setLevel('full');budget-=fullCost;continue}
      budget-=liteCost;
      if(operator){
        bounds.center.copy(obj.position);
        if(!frustum.intersectsSphere(bounds)){obj.setLevel('lite');continue}
      }
      // Insertion sort into reusable storage. A small bias avoids flicker at ties.
      obj.distance=cam.position.distanceToSquared(obj.position)*(obj.level==='lite'?1:.96);
      let j=count++;
      while(j&&ranked[j-1].distance>obj.distance){ranked[j]=ranked[j-1];j--}
      ranked[j]=obj;
    }
    for(let i=0;i<count;i++){
      const obj=ranked[i];
      const {fullCost,midCost,liteCost}=costs(obj);
      if(operator&&i===0&&budget>=fullCost-liteCost){
        obj.setLevel('full');budget-=fullCost-liteCost;
      }else if((operator||i<2)&&budget>=midCost-liteCost){
        obj.setLevel('mid');budget-=midCost-liteCost;
      }else obj.setLevel('lite');
    }
  }
  drawWrist(focus,inset){
    const eye=focus.wristCamera,renderer=this.render;
    const {clientWidth:w,clientHeight:h}=renderer.domElement;
    const width=inset?Math.min(360,Math.round(w*.32),Math.round(h*.58)):w;
    const height=inset?Math.round(width*9/16):h;
    if(!width||!height)return;
    if(eye.aspect!==width/height){
      eye.aspect=width/height;
      eye.updateProjectionMatrix();
    }
    // No second context or render target. Auto-clear is confined to the
    // scissor. Keep the large workspace marker out of the macro view.
    const overlay=focus.workspaceOverlay,visible=overlay?.visible;
    if(overlay)overlay.visible=false;
    focus.wristRing.visible=!!focus.currDrive?.arm?.stow_tip;
    try{
      if(inset){
        renderer.setViewport(w-width-16,16,width,height);
        renderer.setScissor(w-width-16,16,width,height);
        renderer.setScissorTest(true);
      }
      renderer.render(this.scene,eye);
    }finally{
      if(inset){
        renderer.setScissorTest(false);
        renderer.setViewport(0,0,w,h);
        renderer.setScissor(0,0,w,h);
      }
      focus.wristRing.visible=false;
      if(overlay)overlay.visible=visible;
    }
  }
  draw(state,index,dt){
    if(!this.ready||!this.cars.length||this.field!==state.field)return;
    const focus=this.cars[index]||this.cars[0],cam=this.camera;
    if(!focus)return;
    const {dir,target,pos,quat}=this.scratch??=viewScratch();
    const now=performance.now();
    const remoteTime=this.remoteStart+(now-this.lastFrame?.received)/1000*this.remoteSpeed;
    const blend=state.paused||!this.frameSpan?1:T.MathUtils.clamp((now-this.frameStart)/(1000*this.frameSpan),0,1);
    for(let i=0;i<this.cars.length;i++){
      const obj=this.cars[i],car=state.cars[i];
      if(!obj)continue;
      const cockpit=this.view===1&&obj===focus;
      const loose=car?.drive?.arm?.stage_world&&!car.drive.arm.head_mounted;
      obj.visible=!cockpit||!!loose;
      obj.showChassis?.(!cockpit);
      if(obj.missingPose)continue;
      let amount=blend,drive=car?.drive,fromDrive;
      if(obj.poses){
        const poses=obj.poses;
        let j=poses.length-1;
        const remote=obj!==focus&&Number.isFinite(remoteTime)&&!state.paused;
        if(remote)while(j>1&&poses[j-1].t>remoteTime)j--;
        const to=poses[j],from=poses[j-1]??to;
        if(remote&&to.t>from.t)amount=T.MathUtils.clamp((remoteTime-from.t)/(to.t-from.t),0,1);
        obj.position.lerpVectors(from.pos,to.pos,amount);
        obj.quaternion.slerpQuaternions(from.quat,to.quat,amount);
        drive=to.drive;fromDrive=from.drive;
      }else if(validPose(car)){
        // Direct draws without timestamped snapshots still accept partial frames.
        const q=car.q;
        pos.fromArray(car.p);quat.set(q[1],q[2],q[3],q[0]).normalize();
        const alpha=state.paused||obj.position.distanceToSquared(pos)>1?1:1-Math.exp(-Math.min(dt,.15)*55);
        obj.position.lerp(pos,alpha);obj.quaternion.slerp(quat,alpha);
      }
      if(!obj.syncDrive)continue;
      const chassis=state.chassisByProfile?.[obj.profile]??state.chassis;
      if(chassis?.hubs)obj.syncDrive(chassis.hubs,drive,amount,fromDrive);
      obj.syncLauncher?.(drive,dt,!!state.paused,amount,fromDrive);
      const pool=this.shots?.[i];
      if(pool)for(let j=0;j<pool.length;j++){
        const mesh=pool[j];
        if(mesh.visible)mesh.position.lerpVectors(mesh.from,mesh.to,blend);
      }
    }
    if(this.contested?.length){
      const pulse=.5+.5*Math.sin(now*.008);
      for(let i=0;i<this.contested.length;i++){
        this.contested[i].material.color.setRGB(1,.44+.56*pulse,.055+.945*pulse);
      }
    }
    const fov=this.view===2?40:this.view===1?62:57;
    this.hall.visible=this.view!==2;
    if(this.view===3&&focus.wristCamera){
      this.selectDetail(focus,focus.wristCamera);
      this.drawWrist(focus,false);
      return;
    }
    let far=150;
    if(this.view===2){
      const field=fields[this.field];
      const height=Math.max(field[1]*1.45,field[0]*1.18/cam.aspect)/(2*Math.tan(PI/9));
      far=Math.max(150,height+20);
      cam.position.set(0,0,height);cam.up.set(0,1,0);cam.lookAt(0,0,0);
    }else if(this.view===1){
      const parked=focus.profile==='heavy'&&!focus.currDrive?.arm?.head_mounted;
      const head=parked?null:focus.cameraMount??focus.turret?.headGroup;
      dir.set(1,0,0);
      if(head){
        head.updateWorldMatrix(true,false);
        head.matrixWorld.decompose(pos,quat,target);
        if(!this.operatorLens)dir.applyAxisAngle(Y,this.pitch).applyAxisAngle(Z,this.orbit);
        if(focus.cameraMount)cam.position.copy(pos);
        else cam.position.set(.05,0,.045).applyQuaternion(quat).add(pos);
      }else{
        quat.copy(focus.quaternion);
        dir.applyAxisAngle(Y,(parked?0:PI*8/180)+this.pitch).applyAxisAngle(Z,this.orbit);
        cam.position.set(parked?.24:.16,0,parked?.20:.21).applyQuaternion(quat).add(focus.position);
      }
      // Follow the head's forward axis while keeping the horizon level over bumps.
      cam.up.copy(Z);
      if(focus.cameraMount)cam.up.applyQuaternion(quat);
      cam.lookAt(dir.applyQuaternion(quat).add(cam.position));
    }else{
      // Use the same interpolated yaw as the visible turret, without pitch or roll.
      // Detached Heavy is parked at the service angle and drives chassis-forward.
      dir.set(1,0,0);
      if(focus.turret&&(focus.profile!=='heavy'||focus.currDrive?.arm?.head_mounted))
        dir.applyQuaternion(focus.turret.yawGroup.quaternion);
      dir.applyQuaternion(focus.quaternion);dir.z=0;dir.normalize().applyAxisAngle(Z,this.orbit);
      const elev=.51+this.pitch;
      cam.position.copy(focus.position).addScaledVector(dir,-this.dist*Math.cos(elev));cam.position.z+=this.dist*Math.sin(elev)+.17;
      // Reduce look-ahead when zooming in so the taller vehicle and both
      // contact patches stay above the driving hints.
      const heavy=focus.profile==='heavy'&&!!this.heavy;
      const ahead=heavy?T.MathUtils.clamp((this.dist-1.25)*.64,0,.58):focus.profile==='sentry'?T.MathUtils.clamp((this.dist-1)*.56,.06,.74):.74;
      cam.up.copy(Z);cam.lookAt(target.copy(focus.position).addScaledVector(dir,ahead).addScaledVector(Z,heavy ? .23:focus.profile==='sentry' ? .07 : .035));
    }
    if(cam.fov!==fov||cam.far!==far){cam.fov=fov;cam.far=far;cam.updateProjectionMatrix()}
    if(this.view===1&&this.calibratedLens)this.operatorProjection();
    if(this.cross||this.sentry||this.heavy)this.selectDetail(focus,cam);
    this.render.render(this.scene,cam);
    if(this.wristPip&&this.view===0&&focus.wristCamera)this.drawWrist(focus,true);
  }
}
