/** Offscreen pinhole camera with lens warp and pixel-only calibration check. */
import * as T from 'three';
import {AR} from './vendor/aruco/aruco.js';

// Mirrored from profiles/camera/catalog.json to avoid an extra startup request.
// K = [fx, fy, cx, cy] in source pixels, D = [k1,k2,p1,p2,k3].
export const cameraProfiles = [
  {
    "id": "cs060-lab", "name": "MV-CS060-10UC-PRO · 实测内参",
    "width": 3072, "height": 2048, "fps": 59.6, "scale": 8, "mono": false,
    "K": [2353.4900310205526, 2353.791586915198, 1558.1839337545653, 1002.4372547609587],
    "D": [-0.12326106979028288, 0.13330433015089754, 0.0005714131181938798, 0.00009119470301523553, -0.027926865237518406]
  },
  {
    "id": "ca013-mono", "name": "MV-CA013-A0GM · 黑白 4 mm 示例",
    "width": 1280, "height": 1024, "fps": 92.8, "scale": 4, "mono": true,
    "K": [833.3333333333334, 833.3333333333334, 639.5, 511.5],
    "D": [0, 0, 0, 0, 0]
  },
  {
    "id": "ca013-color", "name": "MV-CA013-A0GC · 彩色 8 mm 示例",
    "width": 1280, "height": 1024, "fps": 92.8, "scale": 4, "mono": false,
    "K": [1666.6666666666667, 1666.6666666666667, 639.5, 511.5],
    "D": [0, 0, 0, 0, 0]
  }
];

const markerId = 42;
const pad = 24; // Extra sensor border for distortion, in preview pixels.
const deg = T.MathUtils.RAD2DEG;
const clamp = T.MathUtils.clamp;

function calibrationBoard(dictionary) {
  const side = dictionary.markSize + 2;
  const pixels = new Uint8Array(side * side * 4).fill(255);
  const bits = dictionary.codeList[markerId];
  for (let y = 1; y < side - 1; y++) {
    for (let x = 1; x < side - 1; x++) {
      const border = x === 1 || x === side-2 || y === 1 || y === side-2;
      if (border || bits[(y-2)*(side-4) + x-2] === '0') {
        const i = (y*side + x)*4;
        pixels.fill(0, i, i+3);
      }
    }
  }
  const map = new T.DataTexture(pixels, side, side);
  map.flipY = true;
  map.needsUpdate = true;
  const material = new T.MeshBasicMaterial({map, fog:false, toneMapped:false});
  return new T.Mesh(new T.PlaneGeometry(.14,.14), material);
}

// readRenderTargetPixels returns rows from the bottom. Bake the vertical flip
// into this pass so the result is a top-left-origin ImageData buffer.
const vertexShader = `
void main() {
  gl_Position = vec4(position.xy, 0.0, 1.0);
}`;
const fragmentShader = `
uniform sampler2D pinhole;
uniform vec2 focal, principal, extent, tangential;
uniform vec3 radial;
uniform float guardPx, mono, exposure, noise, seed;
vec2 unwarp(vec2 distorted) {
  vec2 p = distorted;
  for (int i = 0; i < 5; ++i) {
    float r2 = dot(p, p);
    float gain = 1. + r2 * (radial.x + r2 * (radial.y + r2 * radial.z));
    vec2 tang = 2. * p * dot(p, tangential.yx) + r2 * tangential.yx;
    p = (distorted - tang) / gain;
  }
  return p;
}
float grain(vec2 xy) {
  vec3 v = fract(vec3(xy, seed) * vec3(.1031, .11369, .13787));
  v += dot(v, v.yzx + 19.19);
  return fract((v.x + v.y) * v.z);
}
void main() {
  vec2 p = (gl_FragCoord.xy - principal) / focal;
  vec2 uv = (unwarp(p) * focal + principal + guardPx) / extent;
  vec3 c = texture2D(pinhole, vec2(uv.x, 1. - uv.y)).rgb;
  if (mono > .5) c = vec3(dot(c, vec3(.2126, .7152, .0722)));
  c = clamp(c * exposure, 0., 1.);
  c = mix(c * 12.92, 1.055 * pow(c, vec3(1./2.4)) - .055, step(vec3(.0031308),c));
  float n = grain(gl_FragCoord.xy) + grain(gl_FragCoord.yx + 17.) - 1.;
  gl_FragColor = vec4(clamp(c + n * noise / 255., 0., 1.), 1.);
}`;

export class CameraLab {
  constructor(arena, canvas) {
    this.arena = arena;
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d', {alpha:false});
    this.eye = new T.PerspectiveCamera();
    this.sensor = new T.WebGLRenderTarget(1,1);
    this.output = new T.WebGLRenderTarget(1,1,{depthBuffer:false});
    this.screen = new T.Scene();
    this.ortho = new T.OrthographicCamera(-1,1,1,-1,0,2);
    this.uniforms = {
      pinhole:{value:this.sensor.texture}, focal:{value:new T.Vector2()},
      principal:{value:new T.Vector2()}, extent:{value:new T.Vector2()},
      radial:{value:new T.Vector3()}, tangential:{value:new T.Vector2()},
      guardPx:{value:pad}, mono:{value:0}, exposure:{value:1}, noise:{value:0}, seed:{value:0}
    };
    this.quad = new T.Mesh(new T.PlaneGeometry(2,2), new T.ShaderMaterial({
      vertexShader, fragmentShader, uniforms:this.uniforms, depthTest:false, depthWrite:false
    }));
    this.quad.frustumCulled = false;
    this.screen.add(this.quad);
    this.detector = new AR.Detector({dictionaryName:'ARUCO_MIP_36h12', maxHammingDistance:0});
    this.board = calibrationBoard(this.detector.dictionary);
  }

  configure(profile) {
    const {scale, K, mono} = profile;
    const border = profile.nativeBorder || pad;
    this.uniforms.guardPx.value = border;
    const w = this.canvas.width = profile.width / scale;
    const h = this.canvas.height = profile.height / scale;
    const fx = K[0]/scale, fy = K[1]/scale;
    const cx = (K[2]+.5)/scale, cy = (K[3]+.5)/scale;
    const u = this.uniforms;
    u.focal.value.set(fx,fy);
    u.principal.value.set(cx,cy);
    u.extent.value.set(w+2*border,h+2*border);
    u.mono.value = Number(mono);
    this.sensor.setSize(w+2*border,h+2*border);
    this.output.setSize(w,h);
    this.image = this.ctx.createImageData(w,h);
    this.bytes = new Uint8Array(this.image.data.buffer);
    this.hfov = (Math.atan(cx/fx) + Math.atan((w-cx)/fx))*deg;
    const n = this.eye.near = .025;
    this.eye.far = 150;
    this.eye.projectionMatrix.makePerspective(
      -(cx+border)*n/fx, (w-cx+border)*n/fx, (cy+border)*n/fy, -(h-cy+border)*n/fy,
      n, this.eye.far
    );
    this.eye.projectionMatrixInverse.copy(this.eye.projectionMatrix).invert();
    this.profile = profile;
  }

  frame(seatIndex, profileId=cameraProfiles[0].id, board=true, options={}) {
    const {arena, eye, uniforms:u} = this;
    const vehicle = arena.cars[seatIndex];
    if (!arena.ready || !vehicle) return null;
    const start = performance.now();
    const profile = typeof profileId === 'object' && profileId ? profileId :
      cameraProfiles.find(p => p.id === profileId) || cameraProfiles[0];
    if (options.native) this.configure({...profile,scale:1,nativeBorder:pad*profile.scale});
    else if (profile !== this.profile) this.configure(profile);
    const {exposure=1, noise=1, distortion=1} = options;
    const [k1,k2,p1,p2,k3] = profile.D;
    const weight = clamp(distortion,0,1);
    u.radial.value.set(k1,k2,k3).multiplyScalar(weight);
    u.tangential.value.set(p1,p2).multiplyScalar(weight);
    u.exposure.value = clamp(exposure,0,4);
    u.noise.value = 3 * clamp(noise,0,10);
    u.seed.value = (u.seed.value + 1) % 4096;

    // The camera mount is independent of spectator orbit controls.
    const dir = new T.Vector3(1,0,0);
    let orientation = vehicle.quaternion;
    if (vehicle.cameraMount) {
      vehicle.cameraMount.getWorldPosition(eye.position);
      orientation = vehicle.cameraMount.getWorldQuaternion(new T.Quaternion());
    } else {
      eye.position.set(.16,0,.21).applyQuaternion(orientation).add(vehicle.position);
      dir.applyAxisAngle(new T.Vector3(0,1,0),8/deg);
    }
    eye.up.set(0,0,1).applyQuaternion(orientation);
    eye.lookAt(dir.applyQuaternion(orientation).add(eye.position));
    if (profile.mount) {
      const [roll,pitch,yaw] = profile.mount.rpy_deg;
      eye.position.add(new T.Vector3(...profile.mount.translation_m).applyQuaternion(eye.quaternion));
      eye.rotateZ(yaw/deg).rotateY(pitch/deg).rotateX(roll/deg);
    }
    const renderer = arena.render;
    const previous = renderer.getRenderTarget();
    const visible = arena.cars.map(c=>c.visible);
    const hallVisible = arena.hall.visible;
    const {width,height} = this.image;
    const anchored = board === 'fixed' && this.anchor === vehicle;
    this.anchor = board === 'fixed' ? vehicle : null;
    try {
      arena.cars.forEach(c=>{c.visible = c !== vehicle});
      arena.hall.visible = true;
      if (board) {
        // In fixed mode keep the world transform from the first exposure.
        // Normal depth testing applies, so nearer objects can hide the board.
        if (!anchored) {
          this.board.position.set(.018, .006, -.42).applyQuaternion(eye.quaternion).add(eye.position);
          this.board.quaternion.copy(eye.quaternion);
          this.board.rotateY(.14);
        }
        arena.scene.add(this.board);
      }
      renderer.setRenderTarget(this.sensor);
      renderer.render(arena.scene,eye);
      renderer.setRenderTarget(this.output);
      renderer.render(this.screen,this.ortho);
      renderer.readRenderTargetPixels(this.output,0,0,width,height,this.bytes);
    } finally {
      this.board.removeFromParent();
      arena.cars.forEach((c,i)=>{c.visible = visible[i]});
      arena.hall.visible = hallVisible;
      renderer.setRenderTarget(previous);
    }
    this.ctx.putImageData(this.image,0,0);
    const found = options.native ? null : this.detector.detect(this.image).find(m=>m.id===markerId);
    return {
      width,height, id:found?.id ?? null, hfov:this.hfov,
      corners:found?.corners ?? [], elapsed:performance.now()-start
    };
  }

  dispose() {
    this.anchor = null;
    this.sensor.dispose();
    this.output.dispose();
    this.quad.geometry.dispose();
    this.quad.material.dispose();
    this.board.removeFromParent();
    this.board.geometry.dispose();
    this.board.material.map.dispose();
    this.board.material.dispose();
  }
}
