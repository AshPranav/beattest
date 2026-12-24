import * as T from 'three'
import {OrbitControls} from './OrbitControls.js'
const $=id=>document.getElementById(id), V=(...a)=>new T.Vector3(...a)
const data=await fetch('/data').then(r=>r.json())
const {frames,mesh,serial}=data,N=frames.length
const stage=$('stage'), scene=new T.Scene(), camera=new T.OrthographicCamera(-1,1,1,-1,.01,20)
const renderer=new T.WebGLRenderer({antialias:true,alpha:true})
renderer.setPixelRatio(Math.min(devicePixelRatio,2))
stage.append(renderer.domElement)
const orbit=new OrbitControls(camera,renderer.domElement)
orbit.enablePan=false
orbit.minZoom=.45;orbit.maxZoom=5
const views=[[1,.65,1.25],[0,0,1],[1,0,0],[0,1,.0001]]
const tabs=[...document.querySelectorAll('nav button')]
function select(i){tabs.forEach((b,j)=>b.classList.toggle('on',i===j))}
function view(i){
  select(i)
  camera.position.copy(orbit.target).add(V(...views[i]).normalize().multiplyScalar(3))
  camera.zoom=1;camera.updateProjectionMatrix();orbit.update()
}
tabs.forEach((b,i)=>b.onclick=()=>view(i))
orbit.addEventListener('start',()=>select(0))
renderer.domElement.ondblclick=()=>view(0)
function resize(){
 const w=stage.clientWidth,h=stage.clientHeight
 const half=($('blade').checked?.92:.49)*Math.max(1,h/w)
 Object.assign(camera,{top:half,bottom:-half,right:half*w/h,left:-half*w/h})
 camera.updateProjectionMatrix(); renderer.setSize(w,h)
}
new ResizeObserver(resize).observe(stage)
scene.add(new T.HemisphereLight(0xffffff,0xadbdd7,1.65))
function light(x,y,z,color,power){
 const l=new T.DirectionalLight(color,power);l.position.set(x,y,z);scene.add(l)
}
light(2,4,2,0xfff6ec,2.1);light(-2,2,-3,0xb1dcff,2.4)
const grid=new T.GridHelper(4,40,0x9aaec4,0xb0c0d3)
grid.position.y=.59;grid.material.transparent=true;grid.material.opacity=.38;scene.add(grid)
const geometry=new T.BufferGeometry()
const pos=new T.BufferAttribute(new Float32Array(mesh.weights.length),3)
geometry.setIndex(mesh.index);geometry.setAttribute('position',pos)
const surface=new T.Mesh(geometry,new T.MeshStandardMaterial({color:0xce8966,roughness:.72,side:T.DoubleSide}))
surface.frustumCulled=false;scene.add(surface)
function skin(points,q){
 pos.array.fill(0)
 const v=V()
 for(let k=0;k<3;k++){
  const a=mesh.local[k]
  for(let i=0;i<a.length;i+=3){
   const w=mesh.weights[i+k]
   if(!w)continue
   v.fromArray(a,i).applyQuaternion(q[k]).add(points[k])
   pos.array[i]+=w*v.x;pos.array[i+1]+=w*v.y;pos.array[i+2]+=w*v.z
  }
 }
 pos.needsUpdate=true;geometry.computeVertexNormals()
}
const skeleton=new T.Group(), saber=new T.Group()
scene.add(skeleton,saber)
const joints=Array.from({length:4},(_,i)=>{
 const m=new T.Mesh(new T.SphereGeometry(.011),new T.MeshBasicMaterial({color:i===2?0x0aa598:0x245ce6,depthTest:false}))
 m.renderOrder=4;skeleton.add(m);return m
})
const link=new T.Line(new T.BufferGeometry(),new T.LineBasicMaterial({color:0xffffff,depthTest:false}))
link.renderOrder=3;skeleton.add(link)
function cylinder(r,h,y,color,glow=false,opacity=1){
 const mat=glow?new T.MeshBasicMaterial({color,transparent:true,opacity,depthWrite:false}):new T.MeshStandardMaterial({color,metalness:.4})
 const part=new T.Mesh(new T.CylinderGeometry(r,r,h,32),mat)
 part.position.y=y;saber.add(part)
}
cylinder(.017,.2,0,0x213044)
for(const y of [-.096,-.06,.056,.076,.1])cylinder(.021,.012,y,0x98a6bc)
cylinder(.012,.69,.45,0x1265ff,true);cylinder(.008,.69,.45,0xc5faff,true)
cylinder(.021,.69,.45,0x278eff,true,.17)
const ribbon=new T.Line(new T.BufferGeometry(),new T.LineBasicMaterial({color:0x2868eb,transparent:true,opacity:.52}))
scene.add(ribbon)
const grip=V(...mesh.grip),axis=V(...mesh.axis)
function tip(f){
 const q=new T.Quaternion(...f[1][2])
 return axis.clone().multiplyScalar(.795).add(grip).applyQuaternion(q).add(V(...f[0][2]))
}
function angles(f){
 const p=f[0].map(a=>V(...a)), d=p.slice(1).map((v,i)=>v.clone().sub(p[i]))
 return [d[0].angleTo(d[1]),d[1].angleTo(d[2])].map(T.MathUtils.radToDeg)
}
const values=frames.map(f=>f?angles(f)[0]:0)
const peak=values.indexOf(Math.max(...values))
let index=peak,playing=false,position=index,last=performance.now(),liveFrames=[],current
function graph(){
 const c=$('graph'),ctx=c.getContext('2d')
 c.width=c.clientWidth*2;c.height=c.clientHeight*2
 ctx.beginPath()
 values.forEach((v,i)=>ctx.lineTo(i*c.width/(N-1),c.height*(1-v/110)))
 ctx.lineWidth=3;ctx.strokeStyle='#497df4';ctx.stroke()
 ctx.lineTo(c.width,c.height);ctx.lineTo(0,c.height);ctx.fillStyle='#e9efff';ctx.fill()
}
if(!serial)new ResizeObserver(graph).observe($('plot'))
function warn(errors){
 const max=Math.max(...errors.flat())
 $('warning').innerHTML='<b>Calibration error · '+max.toFixed(1)+'° max</b><br>Forward errors by sensor<br>'+errors.map(e=>e[2]+'°').join(' / ')+(max>15?'<br>Use angles as estimates.':'')
}
warn(data.errors)
function draw(f){
 if(!f){$('status').textContent='Invalid frame • held';return}
 current=f
 const p=f[0].map(a=>V(...a)),q=f[1].map(a=>new T.Quaternion(...a))
 skin(p,q)
 skeleton.visible=$('bones').checked
 joints.forEach((j,i)=>j.position.copy(p[i]))
 link.geometry.setFromPoints(p);link.geometry.computeBoundingSphere()
 saber.visible=$('blade').checked
 saber.position.copy(grip).applyQuaternion(q[2]).add(p[2])
 saber.quaternion.setFromUnitVectors(V(0,1,0),axis).premultiply(q[2])
 ribbon.visible=saber.visible&&$('trail').checked
 if(ribbon.visible){
  const history=serial?liveFrames:frames.slice(Math.max(0,index-20),index+1)
  ribbon.geometry.dispose();ribbon.geometry=new T.BufferGeometry().setFromPoints(history.filter(Boolean).map(tip))
 }
 const center=new T.Box3().setFromPoints(saber.visible?[...p,tip(f)]:p).getCenter(V())
 camera.position.add(center.clone().sub(orbit.target));orbit.target.copy(center);orbit.update()
 const [a,b]=angles(f)
 $('elbow').value=a.toFixed(1)+'°';$('wrist').value=b.toFixed(1)+'°'
 $('em').value=a;$('wm').value=b
 $('status').textContent=serial?'Live • '+f[2]:'50 Hz assumed'
}
function show(n){
 index=n;$('seek').value=n;$('marker').style.left=n*100/(N-1)+'%'
 $('count').textContent='Frame '+(n+1)+' / '+N
 $('clock').textContent=(n/50).toFixed(2)+' / '+(N/50).toFixed(2)+' s'
 draw(frames[n])
}
function play(on){
 if(on && camera.zoom===1.45){camera.zoom=1;camera.updateProjectionMatrix()}
 playing=on;last=performance.now();$('play').textContent=on?'Ⅱ':'▶'
}
function jump(n){play(false);if(camera.zoom===1.45){camera.zoom=1;camera.updateProjectionMatrix()};position=Math.max(0,Math.min(N-1,n));show(position)}
$('seek').max=N-1;$('seek').oninput=e=>jump(+e.target.value)
$('play').onclick=()=>{if(index===N-1)jump(0);play(!playing)}
$('prev').onclick=()=>jump(index-1);$('next').onclick=()=>jump(index+1)
$('peak').onclick=()=>jump(peak)
$('loop').onclick=()=>$('loop').classList.toggle('on')
for(const id of ['bones','blade','trail'])$(id).onchange=()=>{
 if(id==='trail'&&$('trail').checked)$('blade').checked=true
 if(id==='blade'&&!$('blade').checked)$('trail').checked=false
 if(id!=='bones' && camera.zoom===1.45){camera.zoom=1;camera.updateProjectionMatrix()}
 resize();if(current)draw(current)
}
document.onkeydown=e=>{
 if(serial||e.target.matches('select,input'))return
 const action={Space:'play',ArrowLeft:'prev',ArrowRight:'next'}[e.code]
 if(action){e.preventDefault();$(action).click()}
}
async function poll(){
 try{
  const s=await fetch('/live').then(r=>r.json())
  if(s.frame){
   warn(s.errors)
   if(s.frame[2]!==current?.[2]){
    liveFrames.push(s.frame);if(liveFrames.length>21)liveFrames.shift()
    draw(s.frame)
   }
   if(s.stale)$('status').textContent='Signal lost'
  }else{
   $('caption').textContent=s.status
   $('warning').textContent='Waiting for calibration'
   surface.visible=skeleton.visible=saber.visible=ribbon.visible=false
   current=null;liveFrames=[]
  }
  if(s.frame){surface.visible=true;$('caption').textContent='Press to recalibrate'}
 }catch{$('status').textContent='Disconnected'}
 setTimeout(poll,20)
}
resize();view(0)
if(serial){
 $('mode').textContent='Receiver • '+serial
 $('controls').hidden=$('plot').hidden=true;poll()
}else {show(index);camera.zoom=1.45;camera.updateProjectionMatrix()}
$('error').hidden=true
renderer.setAnimationLoop(now=>{
 if(playing){
  position+=Math.max(0,now-last)*.05*+$('speed').value
  if(position>=N){
   if($('loop').classList.contains('on'))position%=N
   else{position=N-1;play(false)}
  }
  if(Math.floor(position)!==index)show(Math.floor(position))
 }
 last=now;renderer.render(scene,camera)
})
