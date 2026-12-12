import * as T from 'three';
import {mergeGeometries} from '/vendor/BufferGeometryUtils.js';

// Fixed cosmetic bodywork. Dimensions below are in millimetres. The meshes
// have no connection to the simulation's collisions, inertia or sensors.
const V=T.Vector3, PI=Math.PI;
const steel=0xa1afbf, slate=0x506073, trim=0x242d40, rubber=0x101823;
const team='team',lamp='lamp';
const across=[PI/2,0,0], front=[0,PI/2,0];

function contour(x,y,w,h,r){
  const p=new T.Shape(),l=x-w/2,b=y-h/2,t=b+h,a=l+w;
  p.moveTo(l+r,b);p.lineTo(a-r,b);p.quadraticCurveTo(a,b,a,b+r);
  p.lineTo(a,t-r);p.quadraticCurveTo(a,t,a-r,t);
  p.lineTo(l+r,t);p.quadraticCurveTo(l,t,l,t-r);
  p.lineTo(l,b+r);p.quadraticCurveTo(l,b,l+r,b);
  p.closePath();
  return p;
}
function build(){
  const layers={body:[],team:[],lamp:[]};
  function part(g,m,x,y,z,angles){
    if(g.index)g=g.toNonIndexed();
    if(angles)g.applyMatrix4(new T.Matrix4().makeRotationFromEuler(new T.Euler(...angles)));
    g.translate(x,y,z);g.scale(.001,.001,.001);
    g.deleteAttribute('uv');
    if(typeof m==='number'){
      const color=new T.Color(m),rgb=new Float32Array(g.getAttribute('position').count*3);
      for(let i=0;i<rgb.length;i+=3)color.toArray(rgb,i);
      g.setAttribute('color',new T.BufferAttribute(rgb,3));
      layers.body.push(g);
    }else layers[m].push(g);
  }
  function plate(shape,m,x,y,z,thickness,bevel,angles){
    const depth=thickness-2*bevel;
    const g=new T.ExtrudeGeometry(shape,{depth,curveSegments:4,bevelEnabled:bevel>0,
      bevelSize:bevel,bevelThickness:bevel,bevelSegments:bevel>4?4:2});
    part(g.translate(0,0,-depth/2),m,x,y,z,angles);
  }
  function panel(m,x,y,z,w,h,d,r,b=0,angles){
    plate(contour(0,0,w-2*b,h-2*b,r-b),m,x,y,z,d,b,angles);
  }
  function pin(m,x,y,z,r,h,angles){
    part(new T.CylinderGeometry(r,r,h,12).rotateX(PI/2),m,x,y,z,angles);
  }

  // Two open side brackets surround the electronics tray. The top of the
  // existing board is z=146, with the fairing underside at z=154.
  panel(slate,0,0,-35,244,246,8,18,2);
  panel(trim,0,0,-29,196,202,6,13,1);
  // Static stand-offs beneath the two exposed rear-left shelves.
  for(const [x,y,bottom,top] of [[-207,89,-56,66],[-212,145,-34,43]]){
    pin(steel,x,y,(bottom+top)/2,4.5,top-bottom);
    pin(slate,x,y,bottom+3,7,7);
    pin(trim,x,y,top-2,7,5);
  }
  for(const s of [-1,1]){
    const y=s*112;
    panel(rubber,2,y,-25,236,32,12,7,2);
    const rib=contour(0,0,211,171,23);
    rib.holes.push(contour(0,0,158,128,20));
    plate(rib,trim,0,y,65,15,3,across);
    const edge=contour(0,0,202,163,21);
    edge.holes.push(contour(0,0,175,139,21));
    plate(edge,steel,0,s*120,65,3,1,across);
    panel(team,0,s*122,139,96,7,2,3,0,across);
    for(const x of [-92,92]){
      pin(slate,x,s*122,134,5,3,across);
      pin(slate,x,s*122,-4,5,3,across);
    }
    panel(steel,0,y,151,230,24,10,6,2);
  }
  panel(slate,90,26,121,166,146,7,7,1);
  panel(steel,86,0,119,28,224,8,4,1);
  panel(rubber,5,0,161,340,286,14,27,4);
  panel(slate,5,0,171,330,286,10,28,3);

  // Swept cheek panels wrap a graphite waist, with the lift-off seam below
  // the upper cover. The white marks indicate the forward end in plan view.
  panel(trim,-3,0,204,306,278,62,33,10);
  panel(team,-4,0,233,310,297,62,43,15);
  panel(trim,-3,0,263,270,242,6,30,2);
  panel(team,-3,0,268,263,235,9,27,3);
  for(const s of [-1,1]){
    const side=s*139;
    panel(team,-5,side,197,222,31,12,10,4,across);
    panel(rubber,-33,s*146,205,136,23,7,9,2,across);
    for(let i=0;i<5;i++)panel(slate,-81+i*21,s*150,205,9,15,2,2,0,[PI/2,.38,0]);
    panel(lamp,81,s*146,202,38,6,3,3,0,across);
    panel(trim,-4,s*95,273,172,13,3,6,1);
    panel(lamp,55,s*95,275,39,5,1,2);
    for(const x of [-74,77])pin(steel,x,s*95,275,3,1);
    panel(lamp,93,s*23,273.5,9,59,1,3,0,[0,0,s*.52]);
  }

  // Rear number recess, continuous metal lip and two split light signatures.
  panel(rubber,-157,0,210,58,232,12,15,4,front);
  panel(slate,-163,0,210,48,102,5,10,2,front);
  panel(trim,-166,0,210,42,95,3,8,1,front);
  panel(steel,-159,0,179,5,194,6,2,1,front);
  for(const s of [-1,1]){
    panel(lamp,-164,s*82,218,7,44,3,3,0,front);
    panel(team,-164,s*88,204,6,32,3,3,0,front);
  }

  // Flush fixed viewing window, centred on the existing desktop camera.
  panel(rubber,148,0,210,57,210,12,19,5,front);
  panel(0x33455a,154,0,210,45,84,8,17,3,front);
  const tilt=[0,PI/2+8*PI/180,0];
  pin(0x071321,158,0,210,18,4,tilt);
  pin(0x286383,160,0,210,13,2,tilt);
  pin(0x0c213f,161,0,210,10,2,tilt);
  pin(0x90deed,163,-4,215,3,1,tilt);
  for(const s of [-1,1])panel(lamp,155,s*73,210,6,36,3,3,0,front);
  return Object.fromEntries(Object.entries(layers).map(([k,geos])=>[k,mergeGeometries(geos)]));
}

// Share the three static batches between seats. The two number decals use
// the same small canvas texture. Neither brackets nor lens have joint nodes.
export function addCabin(base,asset,color,numberMaterial){
  const g=asset.cabin??=build();
  base.add(new T.Mesh(g.body,new T.MeshStandardMaterial({vertexColors:true,metalness:.33,roughness:.52})),
    new T.Mesh(g.team,new T.MeshStandardMaterial({color,metalness:.12,roughness:.33})),
    new T.Mesh(g.lamp,new T.MeshBasicMaterial({color:0xd5f9ff})));
  const top=new T.Mesh(new T.PlaneGeometry(.15,.123),numberMaterial);
  top.position.set(-.018,0,.2735);top.rotation.z=-PI/2;
  const back=new T.Mesh(new T.PlaneGeometry(.079,.043),numberMaterial);
  back.position.set(-.168,0,.210);
  back.quaternion.setFromRotationMatrix(new T.Matrix4().makeBasis(new V(0,-1,0),new V(0,0,1),new V(-1,0,0)));
  base.add(top,back);
}
