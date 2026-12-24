// Shared renderer variables and draw() come from app.js.
const guide=document.createElement('div')
guide.id='guide'
guide.innerHTML='<b></b><span></span>'
stage.append(guide)
const titles=['Ready to calibrate','1 of 3 · Arm straight down','2 of 3 · Arm out to the right','3 of 3 · Arm straight forward']
let lastState={},busy=false,previousKey='',failure=''
async function refresh(){
 const old=$('port').value
 const devices=await fetch('/ports').then(r=>r.json())
 $('port').replaceChildren()
 for(const [port,name] of Object.entries(devices))$('port').add(new Option(name.includes(port)?name:port+' · '+name,port))
 if(!Object.keys(devices).length)$('port').add(new Option('No receiver detected',''))
 if(old in devices)$('port').value=old
 render(lastState)
}
function render(s){
 lastState=s
 const connected=!!s.port, ready=s.ready, live=!!s.frame
 const key=JSON.stringify([s.port,s.step,ready,s.errors,s.note,s.relay,failure,$('port').value,busy])
 if(previousKey!==key){
  previousKey=key
  $('mode').textContent=connected?s.port+(ready?' · 3 IMUs':' · Waiting'):'Device setup'
  $('status').textContent=''
  $('connect').textContent=connected?'Disconnect':'Connect'
  $('connect').disabled=busy||(!connected&&!$('port').value)
  $('port').hidden=$('refresh').hidden=connected
  $('capture').hidden=!connected||s.step===4
  $('capture').disabled=$('restart').disabled=busy||!ready
  $('capture').textContent=s.step?'Capture pose':'Start calibration'
  $('restart').hidden=!connected||!s.step
  $('restart').textContent=s.step===4?'Recalibrate':'Restart'
  $('driver').hidden=!live&&!s.relay
  $('driver').textContent=s.relay?'Stop sending':'Send to SteamVR'
  $('driver').classList.toggle('active',!!s.relay)
  $('driver').disabled=busy
  const step=s.step||0
  Array.from($('steps').children).forEach((el,i)=>el.className=i<step?'done':i===step?'now':'')
  guide.hidden=live
  guide.firstChild.textContent=!connected?'Connect your USB receiver':!ready?'Waiting for right-arm data':titles[step]
  guide.lastChild.textContent=!connected?($('port').value?'Select the receiver port below and click Connect.':'Plug it in, then click Refresh below.'):
   !ready?'Check tracker power and the receiver port. Reconnect if unplugged.':
   step?'Keep the wrist straight. Hold still and click Capture pose or press the tracker button.':
   'Click Start calibration or double-press the tracker button.'
  $('message').textContent=failure||s.note||(s.relay?(ready?'Sending right-hand poses to the local driver.':'Signal lost. Sending resumes when data returns.'):
   live?'Straighten your arm, then bend the elbow to 90°. Check both readings.':
   connected?'Release the button between poses. Wait at least half a second between presses.':'Close tk.py and any serial monitor before connecting.')
  const warning=$('warning')
  warning.className='neutral'
  warning.textContent=connected?'Waiting for calibration.':'Connect the right-arm tracker to measure angles.'
  if(live){
   const max=Math.max(...s.errors.flat())
   warning.className=max>15?'':'good'
   warning.textContent='Largest direction miss · '+max.toFixed(1)+'°\n'+
    ['Down','Right','Forward'].map((name,i)=>name+'   '+Math.max(...s.errors.map(a=>a[i])).toFixed(1)+'°').join('\n')+
    (max>15?'\nCheck the poses and try again.':'\nCheck a straight arm and a 90° bend.')
  }
  $('hint').hidden=!live
  if(!live){
   surface.visible=skeleton.visible=saber.visible=ribbon.visible=grid.visible=false
   current=null;liveFrames=[]
   $('elbow').value=$('wrist').value='—'
   $('em').value=$('wm').value=0
  }
 }
 if(live){
  surface.visible=grid.visible=true
  if(s.frame[2]!==current?.[2]){
   liveFrames.push(s.frame)
   if(liveFrames.length>21)liveFrames.shift()
   draw(s.frame)
  }
 }
 $('status').textContent=s.age==null?'':'Last packet · '+s.age.toFixed(2)+' s ago'
}
async function action(name){
 if(busy)return
 busy=true;failure='';render(lastState)
 try{
  const r=await fetch('/'+name,{method:'POST',headers:{'X-Studio':'1','X-Port':$('port').value}})
  const s=await r.json()
  if(s.error)failure=s.error
  else lastState=s
 }catch{failure='Cannot reach Arm Studio. Restart the launcher.'}
 finally{busy=false;render(lastState)}
}
$('refresh').onclick=()=>{failure='';refresh()}
$('connect').onclick=()=>action(lastState.port?'disconnect':'connect')
$('driver').onclick=()=>action(lastState.relay?'stop':'send')
for(const id of ['capture','restart'])$(id).onclick=()=>action(id)
async function poll(){
 if(!busy){
  const previous=lastState
  try{
   const s=await fetch('/live').then(r=>r.json())
   if(!busy&&lastState===previous)render(s)
  }catch{
   failure='Studio server unavailable. Restart the launcher.'
   render({})
  }
 }
 setTimeout(poll,lastState.port?30:600)
}
resize();view(0);$('error').hidden=true
render({});await refresh();poll()
renderer.setAnimationLoop(()=>renderer.render(scene,camera))
