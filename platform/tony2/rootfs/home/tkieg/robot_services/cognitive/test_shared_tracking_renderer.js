"use strict";
const {test}=require('node:test'), assert=require('node:assert/strict');
const fs=require('node:fs'),vm=require('node:vm');
const records=JSON.parse(fs.readFileSync(process.env.JACKIE_RECORDED_OVERLAY_FIXTURE||__dirname+'/../cognitive_deployed/test_fixtures/jackie/06dfe0cf_overlay.json','utf8').replace(/("source_frame_stamp_ns":\s*)(\d+)/g,'$1"$2"'));
const source=fs.readFileSync(process.env.JACKIE_OVERLAY_SOURCE||__dirname+'/voice_relay/marvin_tracking.js','utf8');
function metadata(stamp){return {robot_id:'jackie',domain_id:43,camera_session:'session',publisher_gid:'publisher',
 stamp:String(stamp),advancedAt:100,width:640,height:480};}
function payload(index=0){
 const o=records[index],t=o.opencv_tracker,tag=t.apriltag;
 const common={robot_id:'jackie',domain_id:43,camera_session:'session',publisher_gid:'publisher',
  source_frame_stamp_ns:String(o.source_frame_stamp_ns),image_width:640,image_height:480,age_ms:20};
 const positive=tag.valid===true;
 const tracker=positive?{...common,source:'runtime_apriltag_marvin',diagnostic_only:true,family:'36h11',marker_id:0,
  bbox:t.bbox,corners:tag.corners,center_x:tag.center_x,center_y:tag.center_y,quality:t.quality,
  quality_kind:'dictionary_decode_acceptance_not_probability'}:null;
 return {robot_id:'jackie',mission_id:'mission-06dfe0cf',tracker,
  ...(positive?{}:{detection:{...common,status:'not_detected',family:'36h11',marker_id:0}}),
  frame:{...common,content_type:'image/jpeg',jpeg_base64:'aXNvbGF0ZWQtZnJhbWU='}};
}
function env(){
 const listeners={},timers=[],canvases={},labels={},revoked=[],requests=[];let now=100,reply=payload(),maydayReply={tracker:null},delayed=false;
 const decodes=[];
 const ctx=()=>new Proxy({},{get:(o,k)=>o[k]||((...a)=>draws.push([k,...a])),set:(o,k,v)=>(o[k]=v,true)}),draws=[];
 const images={};for(const id of ['cameraImage','jackieCameraImage'])images[id]={complete:true,naturalWidth:640,naturalHeight:480,
  style:{},dataset:{},src:'',parentElement:{appendChild:c=>{canvases[c.id]=c;}},
  getBoundingClientRect:()=>({width:640,height:480}),addEventListener(){},
  decode(){return delayed?new Promise(resolve=>decodes.push(resolve)):Promise.resolve();}};
 for(const id of ['apriltagStatus','jackieApriltagStatus'])labels[id]={textContent:''};
 const document={hidden:false,addEventListener:(name,f)=>(listeners[name]??=[]).push(f),getElementById:id=>images[id]||labels[id],
  createElement:()=>({dataset:{},style:{},getContext:ctx,setAttribute(){}})};
 const window={MaydayDualSensors:{},devicePixelRatio:1,setTimeout:()=>1,clearTimeout(){},addEventListener(){},
  setInterval:(f,ms)=>(timers.push({f,ms}),timers.length)};
 const fetch=async url=>{requests.push(url);return{ok:true,json:async()=>url.includes('/jackie/')?reply:maydayReply};};
 vm.runInContext(source,vm.createContext({window,document,performance:{now:()=>now},fetch,AbortController,
  URL:{revokeObjectURL:u=>revoked.push(u)},ResizeObserver:class{observe(){}}}));
 for(const f of listeners.DOMContentLoaded)f();
 return {window,images,labels,canvases,draws,requests,revoked,timers,document,
  reply:r=>{reply=r;},maydayReply:r=>{maydayReply=r;},clock:t=>{now=t;},delay:v=>{delayed=v;},resolve:()=>{for(const r of decodes.splice(0))r();},
  live(stamp=BigInt(records[0].source_frame_stamp_ns)+100000000n,id='latest'){
   const value={...metadata(stamp),url:'blob:'+id};
   if(window.JackieMarvinCamera.receiveLiveFrame)window.JackieMarvinCamera.receiveLiveFrame(value);
   else {images.jackieCameraImage.src=value.url;window.JackieMarvinCamera.receiveFrame(value);}
  },
  poll:()=>{for(const t of timers.filter(t=>t.ms===200))t.f();},render:()=>{for(const t of timers.filter(t=>t.ms===50))t.f();}};
}
async function flush(){for(let i=0;i<20;i++)await Promise.resolve();}


const contract=JSON.parse(fs.readFileSync(process.env.SHARED_TRACKING_CONTRACT_FIXTURE||__dirname+'/../cognitive_deployed/test_fixtures/marvin_tracking/shared_accessor_contract.json','utf8'));
const sharedJackie=contract.jackie_wire;
const maydayContract=contract.mayday_before_after;
function jackieCamera(e){const f=sharedJackie.frame;e.window.JackieMarvinCamera.receiveLiveFrame({robot_id:'jackie',domain_id:43,
 camera_session:f.camera_session,publisher_gid:f.publisher_gid,stamp:f.source_frame_stamp_ns,advancedAt:100,
 width:f.image_width,height:f.image_height,url:'blob:isolated-live'});}

test('Mayday shared-accessor response preserves rendered ID0 information and old endpoint',async()=>{
 const e=env();assert.deepEqual(maydayContract.before,maydayContract.after);e.maydayReply(maydayContract.after);
 const t=maydayContract.after.tracker;e.window.MaydayMarvinCamera.receiveFrame({stamp:t.source_frame_stamp_ns,advancedAt:100,width:t.image_width,height:t.image_height});await flush();
 assert.equal(e.canvases.marvinTrackingOverlay.dataset.tracking,'current');assert.match(e.labels.apriltagStatus.textContent,/APRILTAG 0 DETECTED/);
 assert.ok(e.requests.includes('/dashboard/marvin-tracking'));
});

test('Jackie shared-accessor payload renders its own matched JPEG, coordinates and ID0',async()=>{
 const e=env();e.reply(sharedJackie);jackieCamera(e);await flush();
 const t=sharedJackie.tracker,b=t.bbox;assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'current');
 assert.match(e.labels.jackieApriltagStatus.textContent,/36h11.*ID 0 DETECTED/);
 assert.equal(e.images.jackieCameraImage.dataset.sourceFrameStampNs,t.source_frame_stamp_ns);
 assert.ok(e.draws.some(x=>x[0]==='strokeRect'&&x[1]===b.x1&&x[2]===b.y1&&x[3]===b.x2-b.x1&&x[4]===b.y2-b.y1));
 assert.ok(e.requests.includes('/dashboard/robots/jackie/marvin-tracking'));
});

for(const fault of ['expired','publisher','frame_stamp']){
 test('shared Jackie output still clears '+fault+' evidence',async()=>{
  const e=env(),p=structuredClone(sharedJackie);
  if(fault==='expired')p.frame.age_ms=500;
  else if(fault==='publisher')p.frame.publisher_gid='mayday-source';
  else p.frame.source_frame_stamp_ns=String(BigInt(p.frame.source_frame_stamp_ns)+1n);
  e.reply(p);jackieCamera(e);await flush();assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'hidden');
 });
}

test('shared idle response cannot manufacture Jackie detection on a live camera',async()=>{
 const e=env();e.reply({robot_id:'jackie',tracker:null,overlay_diagnostics:{reason:'no_active_jackie_mission'}});jackieCamera(e);await flush();
 assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'hidden');
 assert.equal(e.window.JackieMarvinCamera.getOverlayDiagnostics().runtime_reason,'no_active_jackie_mission');
});
