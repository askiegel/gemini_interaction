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
 const listeners={},timers=[],canvases={},labels={},revoked=[],requests=[];let now=100,reply=payload(),delayed=false;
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
 const fetch=async url=>{requests.push(url);return{ok:true,json:async()=>url.includes('/jackie/')?reply:{tracker:null}};};
 vm.runInContext(source,vm.createContext({window,document,performance:{now:()=>now},fetch,AbortController,
  URL:{revokeObjectURL:u=>revoked.push(u)},ResizeObserver:class{observe(){}}}));
 for(const f of listeners.DOMContentLoaded)f();
 return {window,images,labels,canvases,draws,requests,revoked,timers,document,
  reply:r=>{reply=r;},clock:t=>{now=t;},delay:v=>{delayed=v;},resolve:()=>{for(const r of decodes.splice(0))r();},
  live(stamp=BigInt(records[0].source_frame_stamp_ns)+100000000n,id='latest'){
   const value={...metadata(stamp),url:'blob:'+id};
   if(window.JackieMarvinCamera.receiveLiveFrame)window.JackieMarvinCamera.receiveLiveFrame(value);
   else {images.jackieCameraImage.src=value.url;window.JackieMarvinCamera.receiveFrame(value);}
  },
  poll:()=>{for(const t of timers.filter(t=>t.ms===200))t.f();},render:()=>{for(const t of timers.filter(t=>t.ms===50))t.f();}};
}
async function flush(){for(let i=0;i<20;i++)await Promise.resolve();}

test('regression: asynchronous latest camera does not strand recorded ID0 on a different frame',async()=>{
 const e=env();e.live();await flush();
 assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'current');
 assert.match(e.labels.jackieApriltagStatus.textContent,/36h11.*ID 0 DETECTED/);
 assert.equal(e.images.jackieCameraImage.src,'data:image/jpeg;base64,'+payload().frame.jpeg_base64);
 assert.equal(e.images.jackieCameraImage.dataset.sourceFrameStampNs,String(records[0].source_frame_stamp_ns));
 const b=records[0].opencv_tracker.bbox;
 assert.ok(e.draws.some(x=>x[0]==='strokeRect'&&x[1]===b.x1&&x[2]===b.y1&&x[3]===b.x2-b.x1&&x[4]===b.y2-b.y1));
 e.live(BigInt(records[0].source_frame_stamp_ns)+300000000n,'next-live');await flush();
 assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'current');
 assert.equal(e.images.jackieCameraImage.src,'data:image/jpeg;base64,'+payload().frame.jpeg_base64);
 e.clock(600);e.render();await flush();
 assert.equal(e.images.jackieCameraImage.src,'blob:next-live');
 assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'hidden');
 assert.equal(e.labels.jackieApriltagStatus.textContent,'No matching overlay evidence');
});

test('an expired matched JPEG never appears as a fresh detection',async()=>{
 const e=env(),p=payload();p.tracker.age_ms=500;e.reply(p);e.live();await flush();
 assert.equal(e.images.jackieCameraImage.src,'blob:latest');
 assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'hidden');
});

for(const [field,bad]of [['robot_id','mayday'],['domain_id',42],['camera_session','other'],['publisher_gid','foreign'],
 ['source_frame_stamp_ns','1793663633780035303'],['image_width',1280],['content_type','image/png']]){
 test('mismatched paired JPEG is never shown: '+field,async()=>{
  const e=env(),p=payload();p.frame[field]=bad;e.reply(p);e.live();await flush();
  assert.equal(e.images.jackieCameraImage.src,'blob:latest');
  assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'hidden');
 });
}

test('negative decode status is displayed only with its genuine matching fresh frame',async()=>{
 const e=env();e.reply(payload(9));e.live();await flush();
 assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'hidden');
 assert.equal(e.labels.jackieApriltagStatus.textContent,'AprilTag 36h11 · ID 0 not detected (verified frame)');
 e.clock(600);e.render();await flush();assert.equal(e.labels.jackieApriltagStatus.textContent,'No matching overlay evidence');
});

test('missing telemetry is never mislabeled as a negative detector result',async()=>{
 const e=env();e.reply({robot_id:'jackie',tracker:null});e.live();await flush();
 assert.equal(e.labels.jackieApriltagStatus.textContent,'No matching overlay evidence');
 assert.equal(e.images.jackieCameraImage.src,'blob:latest');
});

test('a repeated observation never rejuvenates its source lifetime',async()=>{
 const e=env();e.live();await flush();e.clock(450);e.poll();await flush();e.clock(600);e.render();await flush();
 assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'hidden');
 assert.equal(e.images.jackieCameraImage.src,'blob:latest');
});

test('camera session change fences an in-flight matched image decode',async()=>{
 const e=env();e.live();await flush();e.delay(true);
 const p=payload(5);e.reply(p);e.poll();await flush();
 e.window.JackieMarvinCamera.receiveLiveFrame({...metadata('1793663633780035302'),camera_session:'new-session',url:'blob:new-session'});
 e.resolve();await flush();
 assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'hidden');
 assert.equal(e.images.jackieCameraImage.src,'blob:new-session');
});

test('stale camera clears a paired overlay without interrupting future live polling',async()=>{
 const e=env();e.live();await flush();e.window.JackieMarvinCamera.receiveFrame(null);
 assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'hidden');
 e.live(BigInt(records[0].source_frame_stamp_ns)+400000000n,'resumed');await flush();
 assert.ok(e.requests.filter(u=>u.includes('/jackie/')).length>=2);
 assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'current');
});

test('a new image never receives a box while its target element is still decoding',async()=>{
 const e=env();e.delay(true);e.live();await flush();
 assert.notEqual(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'current');
 e.resolve();await flush();e.resolve();await flush();
 assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'current');
});


test('actual dual camera path transfers verified JPEG ownership and keeps polling latest frames',async()=>{
 const {Panel}=require('./voice_relay/dual_robot_sensors.js');const e=env();let sequence=0;
 const panel={id:'jackie',image:e.images.jackieCameraImage,last:{},url:null,current:()=>true,state(){},set(){},env:{
  document:{hidden:false},performance:{now:()=>100},JackieMarvinCamera:e.window.JackieMarvinCamera,
  URL:{createObjectURL:()=>`blob:camera-${++sequence}`,revokeObjectURL:()=>{}},Image:class{
   constructor(){this.naturalWidth=640;this.naturalHeight=480;}decode(){return Promise.resolve();}}}};
 const headers={'x-robot-id':'jackie','x-camera-session':'session','x-ros-domain-id':'43','x-camera-publisher-gid':'publisher',
  'x-frame-age-seconds':'.01','x-frame-proxy-preselect-seconds':'0','x-mayday-source-stamp-sec':'1793663633','x-mayday-source-stamp-nanosec':'880035302'};
 const response={headers:{get:k=>headers[k]??null},blob:async()=>({})};
 await Panel.prototype.camera.call(panel,response,0,new AbortController(),90);await flush();
 assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'current');
 assert.equal(panel.last.camera.stamp,1793663633880035302n);
 headers['x-mayday-source-stamp-nanosec']='980035302';
 await Panel.prototype.camera.call(panel,response,0,new AbortController(),90);await flush();
 assert.equal(sequence,2);assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'current');
 e.clock(600);e.render();await flush();assert.equal(e.images.jackieCameraImage.src,'blob:camera-2');
});

test('geometry failure of actual JPEG leaves the live frame usable and overlay hidden',async()=>{
 const e=env();e.images.jackieCameraImage.naturalWidth=1280;e.live();await flush();
 assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'hidden');
 assert.equal(e.labels.jackieApriltagStatus.textContent,'No matching overlay evidence');
});


test('a pair that expires during target decode returns to the latest live image',async()=>{
 const e=env();e.live();await flush();e.delay(true);e.reply(payload(5));e.poll();await flush();
 e.clock(600);e.resolve();await flush();e.resolve();await flush();
 assert.equal(e.images.jackieCameraImage.src,'blob:latest');
 assert.equal(e.canvases.jackieMarvinTrackingOverlay.dataset.tracking,'hidden');
});


test('read-only browser diagnostics identify successful real caller rendering',async()=>{
 const e=env(),p=payload();p.overlay_request_id='correlation';p.overlay_diagnostics={reason:'positive_pair_ready',jpeg_saved:true,jpeg_bytes:100};
 e.reply(p);e.live();await flush();const d=e.window.JackieMarvinCamera.getOverlayDiagnostics();
 assert.equal(d.reason,'box_drawn');assert.equal(d.request_id,'correlation');assert.equal(d.runtime_reason,'positive_pair_ready');
 assert.equal(d.image_is_paired_jpeg,true);assert.equal(d.box_visible,true);
 assert.equal(d.displayed_source_stamp,d.tracker_source_stamp);
 assert.ok(!JSON.stringify(d).includes('jpeg_base64'));
 d.reason='mutated';assert.equal(e.window.JackieMarvinCamera.getOverlayDiagnostics().reason,'box_drawn');
});

test('read-only browser diagnostics preserve the failed association gate',async()=>{
 const e=env(),p=payload();p.frame.camera_session='wrong';e.reply(p);e.live();await flush();
 const d=e.window.JackieMarvinCamera.getOverlayDiagnostics();
 assert.equal(d.last_rejection,'pair_metadata_rejected');assert.equal(d.pair_evidence_same_source,false);
 assert.equal(d.pair_camera_same_source,false);assert.equal(d.box_visible,false);
});

test('read-only browser diagnostics distinguish expiry and genuine negative decoding',async()=>{
 const e=env(),p=payload();p.frame.age_ms=500;e.reply(p);e.live();await flush();
 assert.equal(e.window.JackieMarvinCamera.getOverlayDiagnostics().last_rejection,'evidence_expired');
 const n=env();n.reply(payload(9));n.live();await flush();
 assert.equal(n.window.JackieMarvinCamera.getOverlayDiagnostics().reason,'negative_detection_displayed');
});
