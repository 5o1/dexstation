import assert from 'node:assert/strict';
import test from 'node:test';
import {registerHooks} from 'node:module';
const routes=registerHooks({resolve(specifier,context,next){return next(specifier==='/web/video.mjs'?new URL('../src/dexstation/render/web/video.mjs',import.meta.url).href:specifier,context);}});
const {auxiliaryVideo,atlasDrawer}=await import('../src/dexstation/server/web/auxiliary-panel.mjs');
routes.deregister();

function canvas(){return {draws:[],getContext(){return {drawImage:(...args)=>this.draws.push(args)};}};}
function panes(){return ['a','b','c'].map(camera=>({definition:{camera},element:{hidden:false},canvas:canvas()}));}

test('separate streams use operatorVideo full-frame draw and one socket per stream',()=>{
 const targets=panes(),opened=[];
 const make=(canvas,options)=>{const v={canvas,options,stats:{received:0,presented:0,errors:[]},connect(id){this.session=id;},destroy(){this.closed=true;},send(){},stop(){}};opened.push(v);return v;};
 const video=auxiliaryVideo(()=>targets,()=>{},make,canvas);video.connect('session');
 opened[0].options.onControl({type:'allocation',streams:targets.map((p,i)=>({id:String(i),path:'/aux-video?stream='+i,atlas:false,views:[p.definition.camera]}))});
 assert.equal(opened.length,4);
 for(let i=0;i<3;i++){
  assert.equal(opened[i+1].canvas,targets[i].canvas);
  assert.equal(opened[i+1].options.drawFrame,undefined);
  assert.equal(opened[i+1].session,'session');
 }
 video.stop();assert.ok(opened.slice(1).every(v=>v.closed));
});

test('atlas converts each decoded frame exactly once regardless of pane count',()=>{
 const targets=panes(),rgb=canvas(),frame={};
 const draw=atlasDrawer(()=>targets,()=>rgb);
 const meta={width:48,height:9,tiles:Object.fromEntries(['a','b','c'].map((n,i)=>[n,{x:i*16,y:0,width:16,height:9}]))};
 draw(frame,meta);assert.equal(rgb.draws.length,1);assert.equal(rgb.draws[0][0],frame);
 for(const p of targets){assert.equal(p.canvas.draws.length,1);assert.equal(p.canvas.draws[0][0],rgb);}
 targets[1].element.hidden=true;draw(frame,meta);assert.equal(rgb.draws.length,2);
 assert.equal(targets[1].canvas.draws.length,1);
});

test('allocation switch retires obsolete decoders, keeps unchanged streams, and leaves pane pixels visible',()=>{
 const targets=panes(),opened=[];
 const make=(canvas,options)=>{const v={canvas,options,stats:{},connect(){},destroy(){this.closed=true;},send(){},stop(){}};opened.push(v);return v;};
 const video=auxiliaryVideo(()=>targets,()=>{},make,canvas);video.connect('session');
 const direct={id:'a',path:'/aux-video?stream=a',views:['a'],atlas:false};
 opened[0].options.onControl({type:'allocation',streams:[direct,{id:'overflow',path:'/aux-video?stream=overflow',views:['b','c'],atlas:true}]});
 const a=opened[1],atlas=opened[2];assert.equal(typeof atlas.options.drawFrame,'function');
 opened[0].options.onControl({type:'allocation',streams:[direct,{id:'b',path:'/aux-video?stream=b',views:['b'],atlas:false},{id:'c',path:'/aux-video?stream=c',views:['c'],atlas:false}]});
 assert.equal(a.closed,undefined);assert.equal(atlas.closed,true);assert.equal(opened.length,5);
 assert.ok(targets.every(p=>p.canvas.draws.length===0));video.stop();
});

test('real operatorVideo stream sockets present full frames, convert atlas once, and close VideoFrames across switches',()=>{
 const old=Object.fromEntries(['window','location','requestAnimationFrame','VideoDecoder','EncodedVideoChunk','WebSocket'].map(k=>[k,globalThis[k]]));
 const sockets=[],decoders=[],ticks=[];
 globalThis.location={protocol:'http:',host:'example.test'};
 globalThis.requestAnimationFrame=fn=>ticks.push(fn);
 globalThis.VideoDecoder=class {
  state='unconfigured';frames=[];
  constructor(callbacks){this.callbacks=callbacks;decoders.push(this);}
  configure(){this.state='configured';}
  decode(chunk){const frame={timestamp:chunk.timestamp,closed:false,close(){this.closed=true;}};this.frames.push(frame);this.callbacks.output(frame);}
  close(){this.state='closed';}
 };
 globalThis.window={VideoDecoder:globalThis.VideoDecoder};
 globalThis.EncodedVideoChunk=class{constructor(value){Object.assign(this,value);}};
 globalThis.WebSocket=class {
  static OPEN=1;readyState=1;
  constructor(url){this.url=url;sockets.push(this);}
  send(){}
  close(){this.closed=true;}
 };
 const targets=panes(),created=[];
 const create=()=>{const c=canvas();created.push(c);return c;};
 const video=auxiliaryVideo(()=>targets,()=>{},undefined,create);
 try{
  video.connect('session');
  sockets[0].onmessage({data:JSON.stringify({type:'allocation',streams:[
   {id:'single',path:'/aux-video?stream=single',views:['a'],atlas:false},
   {id:'atlas',path:'/aux-video?stream=atlas',views:['b','c'],atlas:true}
  ]})});
  assert.equal(sockets.length,3);assert.match(sockets[1].url,/\?stream=single&session=session$/);
  const packet=(ws,views,width)=>{
   const meta={frame_id:1,key:true,codec:'avc1.fake',width,height:9,views,
    tiles:Object.fromEntries(views.map((n,i)=>[n,{x:i*16,y:0,width:16,height:9}]))};
   const head=new TextEncoder().encode(JSON.stringify(meta)),bytes=new Uint8Array(4+head.length+1);
   new DataView(bytes.buffer).setUint32(0,head.length);bytes.set(head,4);ws.onmessage({data:bytes.buffer});
  };
  packet(sockets[1],['a'],16);packet(sockets[2],['b','c'],32);
  const scheduled=ticks.splice(0);scheduled.forEach(fn=>fn());
  assert.equal(targets[0].canvas.draws[0].length,5);
  assert.equal(targets[0].canvas.draws[0][0],decoders[1].frames[0]);
  const rgb=created.find(c=>c.draws.length);assert.equal(rgb.draws.length,1);
  assert.equal(rgb.draws[0][0],decoders[2].frames[0]);
  for(const pane of targets.slice(1)){assert.equal(pane.canvas.draws.length,1);assert.equal(pane.canvas.draws[0][0],rgb);}
  assert.ok(decoders.slice(1).every(d=>d.frames.every(f=>f.closed)));
  sockets[0].onmessage({data:JSON.stringify({type:'allocation',streams:[{id:'single',path:'/aux-video?stream=single',views:['a'],atlas:false}]})});
  assert.equal(sockets[2].closed,true);assert.equal(decoders[2].state,'closed');assert.equal(sockets[1].closed,undefined);
 }finally{video.stop();Object.assign(globalThis,old);}
});

test('a page opens and closes locally selected streams while another page keeps the shared allocation unchanged',()=>{
 const targets=panes(),opened=[];
 const make=(canvas,options)=>{const v={canvas,options,stats:{},connect(){},destroy(){this.closed=true;},send(){},stop(){}};opened.push(v);return v;};
 const video=auxiliaryVideo(()=>targets,()=>{},make,canvas);video.connect('session');
 const allocation={type:'allocation',streams:targets.map((p,i)=>({id:String(i),path:'/aux-video?stream='+i,views:[p.definition.camera],atlas:false}))};
 targets[1].element.hidden=true;opened[0].options.onControl(allocation);assert.equal(opened.length,3);
 targets[1].element.hidden=false;opened[0].options.onControl(allocation);assert.equal(opened.length,4);
 const b=opened.at(-1);assert.equal(b.canvas,targets[1].canvas);
 targets[1].element.hidden=true;opened[0].options.onControl(allocation);assert.equal(b.closed,true);video.stop();
});
