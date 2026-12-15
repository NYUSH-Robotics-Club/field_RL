// Display-only decoration for the two faces already modelled in the UC GLBs.
import * as T from 'three';

const TAU=Math.PI*2, HUB_Z=2.599;
const AXIS=new T.Vector3(Math.SQRT1_2,-Math.SQRT1_2,0);
const PAINT=/^CAD_(2079ef|f24852|49596b|364353|263747|d7e5ee)$/;

// UC is batched by paint. The two rotor slabs are separated from the stationary
// bridge by an air gap in all three exports. Partition their triangle indices
// once, sharing vertex buffers and materials with the rest of the field.
function splitRotor(mesh,rotor){
  const g=mesh.geometry,p=g.attributes.position,indices=g.index.array;
  const moving=new Uint8Array(p.count);
  for(let i=0;i<p.count;i++){
    if(Math.abs(p.getZ(i)-HUB_Z)>.95)continue;
    const x=p.getX(i),y=p.getY(i),depth=Math.abs(x-y)*Math.SQRT1_2;
    if(depth>.25&&depth<.51&&Math.abs(x+y)*Math.SQRT1_2<.95)moving[i]=1;
  }
  let count=0;
  for(let i=0;i<indices.length;i+=3){
    if(!moving[indices[i]]||!moving[indices[i+1]]||!moving[indices[i+2]])continue;
    for(let j=i;j<i+3;j++){
      const tmp=indices[count];indices[count++]=indices[j];indices[j]=tmp;
    }
  }
  if(!count)return;
  const part=new T.BufferGeometry();
  for(const [name,attribute] of Object.entries(g.attributes))part.setAttribute(name,attribute);
  part.setIndex(g.index);
  part.setDrawRange(0,count);
  g.setDrawRange(count,indices.length-count);
  const body=new T.Mesh(part,mesh.material);
  body.position.z=-HUB_Z;
  rotor.add(body);
}

// Bake the diffuser, segmented rim and individual LEDs once per face. All five
// panels on that face share the same map, including its mip levels.
function panelMap(blue){
  const el=document.createElement('canvas');
  el.width=256;el.height=512;
  const c=el.getContext('2d');
  c.translate(128,512);c.scale(.512,-.512);
  const tint=blue?'#168aff':'#ff183e',hot=blue?'#96f9ff':'#ffd8bd';
  c.lineCap='round';
  function glow(color,width){
    c.shadowColor=tint;c.shadowBlur=width;
    c.strokeStyle=c.fillStyle=color;
  }
  function line(points,width){
    c.lineWidth=width;c.beginPath();
    for(const [x,y] of points)c.lineTo(x,y);
    c.stroke();
  }
  function arc(r,start,end,width){
    c.lineWidth=width;c.beginPath();c.arc(0,700,r,start,end);c.stroke();
  }
  // The smoked panel sits inside the existing metal frame.
  c.fillStyle='#061326';
  c.beginPath();c.arc(0,700,153,0,TAU);c.fill();
  c.beginPath();
  for(const [x,y] of [[-57,169],[-178,329],[-165,520],[0,550],[165,520],[178,329],[57,169]])c.lineTo(x,y);
  c.fill();
  glow(tint,10);
  arc(127,0,TAU,23);
  for(let i=0;i<12;i++){
    const a=i*TAU/12;
    glow(hot,5);arc(131,a+.045,a+.475,10);
    glow(tint,3);arc(148,a+.095,a+.425,4);
  }
  // Dot matrix with brighter diagonal ribbons.
  glow(tint,4);
  for(let y=-6;y<=6;y++)for(let x=-6;x<=6;x++){
    if(x*x+y*y>41)continue;
    c.fillStyle=(x+y+12)%6<2?hot:tint;
    c.beginPath();c.arc(x*16,700+y*16,6.5,0,TAU);c.fill();
  }
  for(const side of [-1,1]){
    const rail=[[side*62,190],[side*169,333],[side*156,507]];
    glow(tint,9);line(rail,13);
    glow(hot,4);line(rail,4);
  }
  for(let i=0;i<4;i++){
    const w=51+17*i,y=227+i*72;
    const stripe=[[-w,y],[0,y+48],[w,y]];
    glow(tint,10);line(stripe,31);
    glow(hot,4);line(stripe,11);
  }
  const map=new T.CanvasTexture(el);
  map.colorSpace=T.SRGBColorSpace;map.anisotropy=4;
  return map;
}

// Keep the illuminated centre badge legible even in the reduced mesh.
function badge(blue){
  const el=document.createElement('canvas');
  el.width=el.height=192;
  const c=el.getContext('2d'),tint=blue?'#32baff':'#ff445a';
  c.fillStyle='#0b192c';c.fillRect(0,0,192,192);
  c.shadowColor=c.strokeStyle=tint;c.lineWidth=7;c.shadowBlur=12;
  c.beginPath();c.arc(96,96,82,0,TAU);c.stroke();
  c.fillStyle='#effaff';c.font='italic 900 136px Arial';c.fillText('R',44,144);
  const map=new T.CanvasTexture(el);
  map.colorSpace=T.SRGBColorSpace;
  return new T.Mesh(new T.CircleGeometry(.079,40),new T.MeshBasicMaterial({map,toneMapped:false}));
}

export function mountRune(scene){
  const rotor=new T.Group();
  rotor.name='UC Power Rune';
  rotor.position.z=HUB_Z;
  scene.traverse(obj=>{if(obj.isMesh&&PAINT.test(obj.name))splitRotor(obj,rotor)});
  scene.add(rotor);
  const panels=[],plane=new T.PlaneGeometry(.5,1).translate(0,.5,0);
  for(const side of [1,-1]){
    const face=new T.Group(),map=panelMap(side===1);
    face.rotation.set(Math.PI/2,0,Math.PI/4+(side===1?0:Math.PI),'ZXY');
    face.position.copy(AXIS).multiplyScalar(side*.348);
    rotor.add(face);
    const cap=badge(side===1);
    cap.rotation.copy(face.rotation);
    cap.position.copy(AXIS).multiplyScalar(side*.499);
    cap.position.z=HUB_Z;
    scene.add(cap);
    for(let i=0;i<5;i++){
      const plate=new T.Mesh(plane,new T.MeshBasicMaterial({
        map,transparent:true,depthWrite:false,toneMapped:false,
      }));
      plate.rotation.z=side*i*TAU/5;
      face.add(plate);panels.push(plate);
    }
  }
  return ({t=0,powerRune})=>{
    // Use interactive Big Rune angle when available; fall back to passive clock.
    const angle=typeof powerRune?.angle==='number'?powerRune.angle:(t%10)*TAU/10;
    rotor.quaternion.setFromAxisAngle(AXIS,angle);
    panels.forEach((panel,i)=>{
      const idx=i%5;
      const isActive=powerRune?.interactive&&powerRune.activeIndex===idx;
      const isOn=Boolean(powerRune?.panels?.[idx]);
      panel.material.color.setScalar(isActive?1.35:isOn?0.85:.055);
    });
  };
}
