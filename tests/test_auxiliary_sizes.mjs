import assert from 'node:assert/strict';
import test from 'node:test';
import {registerHooks} from 'node:module';
const routes=registerHooks({resolve(specifier,context,next){return next(specifier==='/web/video.mjs'?new URL('../src/dexstation/render/web/video.mjs',import.meta.url).href:specifier,context);}});
const module=await import('../src/dexstation/server/web/auxiliary-panel.mjs');
routes.deregister();

function setup(){
 const messages=[],timers=new Map();let clock=0,id=0;
 const old={setTimeout,clearTimeout,devicePixelRatio:globalThis.devicePixelRatio};
 globalThis.devicePixelRatio=1.5;
 globalThis.setTimeout=(fn,delay)=>{timers.set(++id,{fn,at:clock+delay});return id;};
 globalThis.clearTimeout=id=>timers.delete(id);
 const subscription=module.auxiliarySubscription(value=>messages.push(value));
 const pane=(name,w,h)=>({definition:{camera:name},element:{hidden:false},canvas:{clientWidth:w,clientHeight:h}});
 const tick=ms=>{clock+=ms;for(const [id,t] of timers)if(t.at<=clock){timers.delete(id);t.fn();}};
 return {subscription,messages,pane,tick,restore(){Object.assign(globalThis,old);}};
}

test('auxiliary subscriptions report even device pixels and only visible camera panes',()=>{
 const h=setup();try{
  const table=h.pane('table',361,203),hidden=h.pane('face',320,180);hidden.element.hidden=true;
  h.subscription.update([table,hidden,{element:{hidden:false}}]);
  assert.deepEqual(h.messages,[{views:['table'],sizes:{table:[542,304]}}]);
  hidden.element.hidden=false;h.subscription.update([table,hidden]);
  assert.deepEqual(h.messages.at(-1),{views:['table','face'],sizes:{table:[542,304],face:[480,270]}});
 }finally{h.restore();}
});

test('auxiliary resizing debounces changes over ten percent without repeated status updates starving the timer',()=>{
 const h=setup();try{
  const p=h.pane('table',320,180);h.subscription.update([p]);
  p.canvas.clientWidth=340;p.canvas.clientHeight=192;h.subscription.update([p]);h.tick(200);
  assert.equal(h.messages.length,1);
  p.canvas.clientWidth=400;p.canvas.clientHeight=225;h.subscription.update([p]);h.tick(100);
  h.subscription.update([p]);h.tick(49);assert.equal(h.messages.length,1);
  h.tick(1);assert.equal(h.messages.length,2);assert.deepEqual(h.messages.at(-1).sizes.table,[600,338]);
  p.canvas.clientWidth=500;h.subscription.update([p]);h.tick(100);
  p.canvas.clientWidth=520;h.subscription.update([p]);h.tick(149);assert.equal(h.messages.length,2);
  h.tick(1);assert.equal(h.messages.length,3);assert.deepEqual(h.messages.at(-1).sizes.table,[780,338]);
 }finally{h.restore();}
});

test('zoom, restore, DPR changes and hiding update demand while a return inside tolerance cancels pending resize',()=>{
 const h=setup();try{
  const p=h.pane('table',320,180);h.subscription.update([p]);
  p.canvas.clientWidth=1440;p.canvas.clientHeight=810;h.subscription.update([p]);h.tick(150);
  assert.deepEqual(h.messages.at(-1).sizes.table,[2160,1216]);
  p.canvas.clientWidth=320;p.canvas.clientHeight=180;h.subscription.update([p]);h.tick(150);
  assert.deepEqual(h.messages.at(-1).sizes.table,[480,270]);
  globalThis.devicePixelRatio=2;h.subscription.update([p]);h.tick(150);
  assert.deepEqual(h.messages.at(-1).sizes.table,[640,360]);
  p.canvas.clientWidth=640;h.subscription.update([p]);p.canvas.clientWidth=320;h.subscription.update([p]);h.tick(200);
  assert.equal(h.messages.length,4);
  p.element.hidden=true;h.subscription.update([p]);assert.deepEqual(h.messages.at(-1),{views:[],sizes:{}});
 }finally{h.restore();}
});
