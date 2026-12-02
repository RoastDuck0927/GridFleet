import * as THREE from "three";
import { OrbitControls } from "./vendor/OrbitControls.js";

const host=document.getElementById("view3d");
let renderer,scene,camera,controls,layoutKey="",pallets=new Map(),robots=new Map();
const colors={floor:0x122432,aisle:0x243d4b,storage:0x304957,port:0x3d6984,vehicle:0x79d1c5,pallet:0xc99761,crate:0xe8bb82};
const material=color=>new THREE.MeshStandardMaterial({color,roughness:.78,metalness:.08});
const materials=Object.fromEntries(Object.entries(colors).map(([key,value])=>[key,material(value)]));
function box(w,h,d,mat,x,y,z){const item=new THREE.Mesh(new THREE.BoxGeometry(w,h,d),mat);item.position.set(x,y,z);return item}
function label(text,color="#deefef"){
 const c=document.createElement("canvas");c.width=128;c.height=64;const x=c.getContext("2d");
 x.fillStyle=color;x.font="bold 34px sans-serif";x.textAlign="center";x.textBaseline="middle";x.fillText(text,64,32);
 const sprite=new THREE.Sprite(new THREE.SpriteMaterial({map:new THREE.CanvasTexture(c),transparent:true,depthTest:false}));sprite.scale.set(.7,.35,1);return sprite;
}
function pallet(id){
 const group=new THREE.Group();
 for(const x of [-.26,.26])for(const z of [-.26,.26])group.add(box(.14,.16,.14,materials.pallet,x,.08,z));
 group.add(box(.78,.08,.78,materials.pallet,0,.20,0));group.add(box(.67,.48,.67,materials.crate,0,.48,0));
 const text=label(id.toUpperCase(),"#3f3025");text.position.set(0,.78,0);group.add(text);return group;
}
function vehicle(id){
 const group=new THREE.Group();group.add(box(.76,.14,.76,materials.vehicle,0,.10,0));
 group.add(box(.55,.04,.55,materials.aisle,0,.19,0));
 const text=label(String(Number(id.split("-").pop())),"#dffaf7");text.position.set(0,1.05,0);group.add(text);
 group.userData.cargo=null;return group;
}
function reset(data){
 while(scene.children.length){const child=scene.children[0];scene.remove(child)}
 scene.background=new THREE.Color(0x101f2d);scene.add(new THREE.HemisphereLight(0xd7f0ef,0x40505d,2));
 const sun=new THREE.DirectionalLight(0xffffff,2.2);sun.position.set(4,14,8);scene.add(sun);
 const rows=data.map.rows,cols=data.map.cols;scene.add(box(cols+.16,.12,rows+.16,materials.floor,cols/2,-.08,rows/2));
 for(let r=0;r<rows;r++)for(let c=0;c<cols;c++){
  const kind=data.map.grid[r][c],mat=kind==="S"?materials.storage:kind==="A"?materials.aisle:materials.port;
  scene.add(box(.97,.025,.97,mat,c+.5,.005,r+.5));
  if("IOC".includes(kind)){scene.add(box(.73,.12,.73,materials.port,c+.5,.09,r+.5));const text=label(kind,"#c8e8f5");text.position.set(c+.5,.55,r+.5);scene.add(text)}
 }
 pallets=new Map();robots=new Map();layoutKey=JSON.stringify(data.map);
 camera.position.set(cols*.97+2,Math.max(rows,cols)*1.15,rows*1.55+2);controls.target.set(cols/2,0,rows/2);controls.update();
}
function sync(data,frame){
 if(!renderer)return;
 if(layoutKey!==JSON.stringify(data.map))reset(data);
 for(const mesh of pallets.values())mesh.visible=false;
 for(const item of frame.pallets){let mesh=pallets.get(item.id);if(!mesh){mesh=pallet(item.id);pallets.set(item.id,mesh);scene.add(mesh)}mesh.position.set(item.col+.5,0,item.row+.5);mesh.visible=true}
 for(const item of (frame.ports||[])){const facility=data.map.facilities.find(f=>f.id===item.port);if(!facility)continue;let mesh=pallets.get(item.id);if(!mesh){mesh=pallet(item.id);pallets.set(item.id,mesh);scene.add(mesh)}mesh.position.set(facility.col+.5,0,facility.row+.5);mesh.visible=true}
 for(const item of frame.robots){let mesh=robots.get(item.id);if(!mesh){mesh=vehicle(item.id);robots.set(item.id,mesh);scene.add(mesh)}mesh.position.set(item.col,0,item.row);
  if(mesh.userData.cargoId!==item.cargo){if(mesh.userData.cargo)mesh.remove(mesh.userData.cargo);mesh.userData.cargo=null;mesh.userData.cargoId=item.cargo;
   if(item.cargo){const load=pallet(item.cargo);load.position.y=.08;mesh.add(load);mesh.userData.cargo=load}}
 }
}
try{
 renderer=new THREE.WebGLRenderer({antialias:true,alpha:false});renderer.setPixelRatio(Math.min(window.devicePixelRatio||1,2));
 renderer.outputColorSpace=THREE.SRGBColorSpace;host.appendChild(renderer.domElement);
 scene=new THREE.Scene();camera=new THREE.PerspectiveCamera(42,1,.1,200);controls=new OrbitControls(camera,renderer.domElement);
 controls.enableDamping=true;controls.minDistance=5;controls.maxDistance=45;controls.maxPolarAngle=Math.PI*.48;
 let lastWidth=0,lastHeight=0;
 const resize=()=>{const w=host.clientWidth,h=host.clientHeight;if(!w||!h||(w===lastWidth&&h===lastHeight))return;lastWidth=w;lastHeight=h;renderer.setSize(w,h,false);camera.aspect=w/h;camera.updateProjectionMatrix()};
 new ResizeObserver(resize).observe(host);resize();
 renderer.setAnimationLoop(()=>{if(!host.hidden){resize();controls.update();renderer.render(scene,camera)}});
 window.gridfleet3d={sync,resize};window.dispatchEvent(new Event("gridfleet3d-ready"));
}catch(error){window.gridfleet3dError=error.message;window.dispatchEvent(new Event("gridfleet3d-error"))}
