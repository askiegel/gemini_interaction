"use strict";
const {test}=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs'),vm=require('node:vm');
const source=fs.readFileSync(__dirname+'/voice_relay/marvin_tracking.js','utf8');
function detection() {
 return {source:'runtime_apriltag_marvin',diagnostic_only:true,robot_id:'jackie',domain_id:43,
  camera_session:'jackie-session',publisher_gid:'jackie-publisher',quality_kind:'dictionary_decode_acceptance_not_probability',
  age_ms:20,receivedAt:100,source_frame_stamp_ns:'1793660805925622395',image_width:640,image_height:480,
  quality:1,family:'36h11',marker_id:0,center_x:305,center_y:230,
  corners:[[270,195],[340,195],[340,265],[270,265]],bbox:{x1:270,y1:195,x2:340,y2:265}};
}
function frame(){return {robot_id:'jackie',domain_id:43,camera_session:'jackie-session',publisher_gid:'jackie-publisher',
 stamp:'1793660805925622395',advancedAt:100,width:640,height:480};}
function environment(){
 const listeners={},timers=[],images={},canvases={},labels={},requests=[];let now=100;
 function canvas(){
  const calls=[];return {dataset:{},style:{},calls,setAttribute(){},getContext(){return new Proxy({},
   {get:(o,k)=>o[k]||((...a)=>calls.push([k,...a])),set:(o,k,v)=>(o[k]=v,true)});}};
 }
 for(const id of ['cameraImage','jackieCameraImage'])images[id]={complete:true,parentElement:{appendChild:c=>{canvases[c.id]=c;}},
  getBoundingClientRect:()=>({width:640,height:480}),addEventListener(){}};
 for(const id of ['apriltagStatus','jackieApriltagStatus'])labels[id]={textContent:''};
 const doc={hidden:false,addEventListener:(n,f)=>(listeners[n]??=[]).push(f),getElementById:id=>images[id]||labels[id]||null,createElement:canvas};
 const window={MaydayDualSensors:{},devicePixelRatio:1,setTimeout:()=>1,clearTimeout(){},setInterval:(f,ms)=>(timers.push({f,ms}),timers.length)};
 let reply={robot_id:'jackie',mission_id:'mission-jackie',tracker:detection()},maydayReply={tracker:null};
 const fetch=async url=>{requests.push(url);return {ok:true,json:async()=>url.includes('/jackie/')?reply:maydayReply};};
 const context=vm.createContext({window,document:doc,performance:{now:()=>now},fetch,AbortController,
  ResizeObserver:class{observe(){}}});vm.runInContext(source,context);
 return {window,doc,timers,listeners,labels,requests,canvases,
  ready(){for(const f of listeners.DOMContentLoaded)f();},clock:t=>{now=t;},reply:v=>{reply=v;},maydayReply:v=>{maydayReply=v;}};
}
async function settle(){for(let i=0;i<5;i++)await Promise.resolve();}
const pure=environment().window.MaydayMarvinOverlay;

test('Jackie reuses the renderer geometry with correct letterboxing',()=>{
 const t=detection(),f=frame();let b=pure.jackieGeometry(t,f,120,640,480);
 assert.equal(b.x,270);assert.equal(b.y,195);assert.equal(b.width,70);assert.equal(b.height,70);
 b=pure.jackieGeometry(t,f,120,320,240);assert.equal(b.x,135);assert.equal(b.y,97.5);assert.equal(b.width,35);
 b=pure.jackieGeometry(t,f,120,1000,480);assert.equal(b.x,450);assert.equal(b.y,195);
});
for(const [field,value]of [['robot_id','mayday'],['domain_id',42],['camera_session','foreign-session'],['publisher_gid','mayday-publisher'],
 ['stamp','1793660805925622396'],['stamp','1793660805925622394'],['width',1280],['advancedAt',-500]]) {
 test('Jackie hides mismatched/stale camera '+field+'='+value,()=>{
  assert.equal(pure.jackieGeometry(detection(),{...frame(),[field]:value},120,640,480),null);
 });
}
for(const [field,value]of [['robot_id','mayday'],['domain_id',42],['camera_session',null],['publisher_gid',null],
 ['marker_id',1],['family','other'],['quality',.79],['quality_kind','probability'],['age_ms',500]]) {
 test('Jackie rejects invalid detection '+field+'='+value,()=>{
  assert.equal(pure.jackieGeometry({...detection(),[field]:value},frame(),120,640,480),null);
 });
}
test('missing and expired detections never reuse a valid box',()=>{
 assert.equal(pure.jackieGeometry(null,frame(),120,640,480),null);
 assert.equal(pure.jackieGeometry(detection(),frame(),600,640,480),null);
});

test('actual Jackie panel draws ID0 and decode quality, then clears on frame change/loss',async()=>{
 const e=environment();e.ready();e.window.JackieMarvinCamera.receiveFrame(frame());await settle();
 const c=e.canvases.jackieMarvinTrackingOverlay;
 assert.equal(c.dataset.tracking,'current');
 assert.match(e.labels.jackieApriltagStatus.textContent,/36h11.*ID 0 DETECTED.*quality 1.00.*not probability\/confidence/);
 assert.ok(c.calls.some(x=>x[0]==='strokeRect'&&x[1]===270&&x[2]===195&&x[3]===70&&x[4]===70));
 assert.deepEqual(e.requests,['/dashboard/robots/jackie/marvin-tracking']);
 e.window.JackieMarvinCamera.receiveFrame({...frame(),stamp:'1793660805925622396'});
 assert.equal(c.dataset.tracking,'hidden');assert.equal(e.labels.jackieApriltagStatus.textContent,"No matching overlay evidence");
 e.window.JackieMarvinCamera.receiveFrame(null);assert.equal(c.dataset.tracking,'hidden');
});

test('actual tracking failure or Mayday payload clears Jackie; Mayday endpoint stays unchanged',async()=>{
 const e=environment();e.ready();e.reply({robot_id:'mayday',mission_id:'mission-mayday',tracker:{...detection(),robot_id:'mayday'}});
 e.window.JackieMarvinCamera.receiveFrame(frame());await settle();assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'hidden');
 e.window.MaydayMarvinCamera.receiveFrame(frame());await settle();assert.ok(e.requests.includes('/dashboard/marvin-tracking'));
 assert.equal(e.labels.apriltagStatus.textContent,'AprilTag not detected / searching');
});

test('actual periodic renderer clears expired Jackie observation',async()=>{
 const e=environment();e.ready();e.window.JackieMarvinCamera.receiveFrame(frame());await settle();
 assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'current');e.clock(600);
 for(const t of e.timers.filter(t=>t.ms===50))t.f();assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'hidden');
});

test('dual sensor stale camera notification clears only the selected robot overlay',()=>{
 const {Panel}=require('./voice_relay/dual_robot_sensors.js');const calls=[];
 for(const id of ['jackie','mayday']){
  const panel={id,node:{querySelector:()=>null},env:{JackieMarvinCamera:{receiveFrame:v=>calls.push(['jackie',v])},
   MaydayMarvinCamera:{receiveFrame:v=>calls.push(['mayday',v])}},field:()=>null,set(){},last:{}};
  Panel.prototype.state.call(panel,'camera','STALE');assert.deepEqual(calls.pop(),[id,null]);
 }
});


test('Mayday positive ID0 rendering and existing frame tolerance remain unchanged',async()=>{
 const e=environment();e.ready();e.maydayReply({tracker:{...detection(),robot_id:'mayday'}});
 const f={stamp:frame().stamp,advancedAt:100,width:640,height:480};
 e.window.MaydayMarvinCamera.receiveFrame(f);await settle();
 const c=e.canvases.marvinTrackingOverlay;
 assert.equal(c.dataset.tracking,'current');
 assert.match(e.labels.apriltagStatus.textContent,/^APRILTAG 0 DETECTED · center 305.0, 230.0 · distance unverified$/);
 assert.notEqual(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'current');
 e.window.MaydayMarvinCamera.receiveFrame({...f,stamp:String(BigInt(f.stamp)+100000000n)});
 assert.equal(c.dataset.tracking,'current');
 assert.deepEqual(e.requests,['/dashboard/marvin-tracking']);
});
