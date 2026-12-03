import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {registerHooks} from 'node:module';
import test from 'node:test';
import {taskCells} from '../src/dexstation/server/web/task-cells.mjs';
import * as realCameraModule from '../src/dexstation/server/web/real-camera.mjs';

// Resolve the browser route to its real module without rewriting either source.
const routes=registerHooks({resolve(specifier,context,nextResolve){
 return nextResolve(specifier==='/web/video.mjs'?new URL('../src/dexstation/render/web/video.mjs',import.meta.url).href:specifier,context);
}});
const {auxiliaryPanel,cameraGrid}=await import('../src/dexstation/server/web/auxiliary-panel.mjs');
const {twinPanel}=await import('../src/dexstation/server/web/twin-panel.mjs');
routes.deregister();
const css=readFileSync(new URL('../src/dexstation/server/web/overlay/collection.css',import.meta.url),'utf8');

class Element {
 constructor(tag,doc){
  this.tagName=tag.toUpperCase();this.ownerDocument=doc;this.children=[];this.attrs={};this.dataset={};this.style={};this.listeners={};this.hidden=false;this.clientWidth=1440;this.clientHeight=900;this.text='';
  this.classList={contains:x=>this.className.split(/\s+/).includes(x),add:(...xs)=>{this.className=[...new Set([...this.className.split(/\s+/).filter(Boolean),...xs])].join(' ');},remove:x=>{this.className=this.className.split(/\s+/).filter(y=>y!==x).join(' ');},toggle:(x,on)=>on?this.classList.add(x):this.classList.remove(x)};
 }
 after(node){const parent=this.parentElement;node.remove();node.parentElement=parent;parent.children.splice(parent.children.indexOf(this)+1,0,node);}
 contains(node){return node===this||this.children.some(child=>child.contains(node));}
 get className(){return this.attrs.class||'';}set className(x){this.attrs.class=x;}
 append(...nodes){for(const node of nodes){node.remove();node.parentElement=this;this.children.push(node);}}
 prepend(node){node.remove();node.parentElement=this;this.children.unshift(node);}
 remove(){if(this.parentElement){this.parentElement.children=this.parentElement.children.filter(x=>x!==this);this.parentElement=null;}}
 replaceChildren(...nodes){for(const node of [...this.children])node.remove();this.text='';this.append(...nodes);}
 replaceWith(node){const parent=this.parentElement,index=parent.children.indexOf(this);this.remove();node.remove();node.parentElement=parent;parent.children.splice(index,0,node);}
 set textContent(x){this.replaceChildren();this.text=String(x);}get textContent(){return this.text+this.children.map(x=>x.textContent).join('');}
 removeAttribute(k){delete this.attrs[k];if(k==="src")delete this.src;}
 setAttribute(k,v){this.attrs[k]=String(v);}getAttribute(k){return this.attrs[k]??null;}hasAttribute(k){return k in this.attrs;}
 addEventListener(k,fn){(this.listeners[k]??=[]).push(fn);}removeEventListener(k,fn){this.listeners[k]=this.listeners[k]?.filter(x=>x!==fn);}
 getRootNode(){return this.parentElement?.getRootNode() ?? this;}
 attachShadow(){assert.ok(!this.shadowRoot,'shadow root cannot be attached twice');this.shadowRoot=new Element('shadow-root',this.ownerDocument);this.shadowRoot.host=this;return this.shadowRoot;}
 matches(selector){return selector.split(',').some(part=>{part=part.trim();return part.startsWith('.')?this.classList.contains(part.slice(1)):part.startsWith('[data-core-pane=')?this.dataset.corePane===part.match(/"(.*?)"/)[1]:part==='[title]'?this.hasAttribute('title'):this.tagName===part.toUpperCase();});}
 closest(selector){return this.matches(selector)?this:this.parentElement?.closest(selector);}
 querySelectorAll(selector){return this.children.flatMap(x=>[...(x.matches(selector)?[x]:[]),...x.querySelectorAll(selector)]);}querySelector(selector){return this.querySelectorAll(selector)[0]??null;}
 getBoundingClientRect(){return {height:0};}getContext(){return {drawImage(){},fillRect(){}};}
 dispatch(type,fields={}){
  const event={type,target:this,defaultPrevented:false,stopped:false,preventDefault(){this.defaultPrevented=true;},stopPropagation(){this.stopped=true;},...fields};
  for(let node=this;node&&!event.stopped;){
   for(const fn of node.listeners[type]||[])fn(event);
   node['on'+type]?.(event);
   if(node.host){event.target=node.host;node=node.host;}else node=node.parentElement;
  }
  return event;
 }
 click(){return this.dispatch('click');}
 focus(){this.ownerDocument.activeElement=this;}
}
function setup(storage=new Map()){
 const doc=new Element('document');doc.ownerDocument=doc;doc.createElement=tag=>new Element(tag,doc);doc.createElementNS=(_,tag)=>doc.createElement(tag);
 globalThis.document=doc;globalThis.localStorage={getItem:key=>storage.get(key)??null,setItem:(key,value)=>storage.set(key,value)};globalThis.ResizeObserver=class{observe(){}unobserve(){}};
 globalThis.requestAnimationFrame=()=>{};globalThis.WebSocket=class{static OPEN=1;};
 const make=(tag,cls)=>{const e=doc.createElement(tag);e.className=cls||'';return e;};
 const container=make('div'),workspace=make('div'),main=make('section','view video-pane'),host=make('div'),toolbar=make('div'),paneBar=make('footer');
 doc.append(container);container.append(workspace,paneBar);workspace.append(main,host);paneBar.append(make('div'));
 const label=make('span','pane-label');label.textContent='CAM 3';main.append(label,make('canvas'));
 const core=JSON.parse(readFileSync(new URL('./fixtures/core_panes.json',import.meta.url)));
 for(const definition of core.filter(p=>!p.module&&!p.camera)){
  const pane=make('section','info-pane'),label=make('span','pane-label');pane.dataset.corePane=definition.id;label.textContent=definition.title;pane.append(label);workspace.append(pane);
 }
 const task=JSON.parse(readFileSync(new URL('../src/dexstation/task_plugins/xbox_gamepad_v3_4/data/task.json',import.meta.url)));
 const definitions=[...core,...task.panes];
 const grid=auxiliaryPanel(host,make('div'),toolbar,undefined,paneBar);grid.setPanes(definitions);
 grid.update({mode:'real_robot',capabilities:{sim_twin:true},source:'ik_autopilot'});
 const all=[main,...definitions.map(p=>grid.host(p.id))],button=p=>p.querySelector('.pane-zoom');
 return {doc,make,workspace,main,host,toolbar,paneBar,grid,core,definitions,all,button};
}
async function mounted(){
 const env=setup(),modules=env.definitions.filter(p=>p.module),apis=new Map(),roots=new Map(),calls=[],changes=[];
 const cells=taskCells(env.make('div'),{grid:env.grid,request:async()=>({cells:[],panes:env.definitions}),importModule:async url=>({
  mount(root,api){const id=modules.find(p=>p.module===url).id;apis.set(id,api);roots.set(id,root);calls.push(['mount',id]);root.dataset.value='kept';
   const control=env.make('button'),svg=env.make('svg'),group=env.make('g');root.append(control,svg);svg.append(group);
   control.onclick=()=>calls.push(['action',id]);group.onclick=()=>calls.push(['part',id]);
   api.layout.subscribe(value=>changes.push([id,value]));
  },unmount(){calls.push(['unmount',url]);}
 })});
 await cells.update({mode:'real_robot',capabilities:{sim_twin:true},task:{id:'fixture'},source:'ik_autopilot'});
 return {...env,cells,modules,apis,roots,calls,changes};
}

test('controls: every core and task pane gets one bar with Pin before Enlarge',async()=>{
 const e=await mounted();
 assert.ok(e.modules.length>=2);
 for(const pane of [e.main,...e.definitions.map(p=>e.grid.host(p.id))]){
  assert.equal(pane.querySelectorAll('.pane-zoom').length,1);
  assert.equal(pane.querySelectorAll('.pane-label').length,1);
  assert.equal(pane.querySelectorAll('.pane-header').length,1);
  const [bar]=pane.querySelectorAll('.pane-button-bar');
  assert.equal(pane.querySelectorAll('.pane-button-bar').length,1);
  assert.deepEqual(bar.children.map(button=>button.getAttribute('aria-label')),['Pin pane','Enlarge']);
  if(pane.shadowRoot){assert.equal(pane.shadowRoot.querySelectorAll('slot').length,1);assert.equal(pane.shadowRoot.querySelectorAll('h3').length,0);}
 }
 e.cells.unmount();
});

test('camera mode shows declared cameras and pinned panes, then restores selection and zoom',()=>{
 const e=setup();
 const mode=e.paneBar.querySelector('.camera-only-toggle'),pin=pane=>pane.querySelector('.pane-pin');
 const overlay=e.grid.host(e.definitions.find(p=>p.module?.includes('gamepad-overlay')).id);
 const twin=e.grid.host(e.core.find(p=>p.module).id);
 e.grid.update({mode:'real_robot',capabilities:{sim_twin:true}});
 pin(twin).click();
 e.grid.update({mode:'simulation'});
 const cameras=[e.main,...e.definitions.filter(p=>p.camera).map(p=>e.grid.host(p.id))];
 const viewToggle=e.toolbar.children.find(x=>x.dataset.pane===cameras[1].dataset.paneId);
 viewToggle.click();
 assert.equal(cameras[1].hidden,true);
 pin(overlay).click();
 assert.equal(pin(overlay).getAttribute('aria-pressed'),'true');
 assert.equal(pin(overlay).dataset.tooltip,'Unpin pane');
 assert.equal(overlay.classList.contains('enlarged'),false);
 e.button(overlay).click();
 const snapshot=()=>e.all.map(p=>p.hidden?null:[p.classList.contains('enlarged'),{...p.style}]);
 const normal=snapshot(), layout=e.workspace.dataset.layout;
 assert.equal(e.paneBar.children[0],mode);
 assert.equal(mode.getAttribute('aria-label'),'Show cameras only');
 mode.click();
 assert.equal(mode.getAttribute('aria-pressed'),'true');
 assert.equal(mode.dataset.tooltip,'Show all panes');
 assert.equal(viewToggle.disabled,true);
 assert.deepEqual(e.all.filter(p=>!p.hidden),e.all.filter(p=>cameras.includes(p)||p===overlay));
 assert.equal(twin.hidden,true);
 const size=p=>[p.style.width,p.style.height];
 for(const pane of [...cameras,overlay]){
  assert.deepEqual(size(pane),size(e.main));
  assert.equal(parseFloat(pane.style.width)*9,parseFloat(pane.style.height)*16);
  assert.equal(pane.classList.contains('enlarged'),false);
 }
 e.main.querySelector('canvas').click();
 assert.equal(e.main.classList.contains('enlarged'),false);
 mode.click();
 assert.equal(e.workspace.dataset.layout,layout);
 assert.equal(viewToggle.disabled,false);
 assert.deepEqual(snapshot(),normal);
 mode.click();pin(overlay).click();
 assert.equal(overlay.hidden,true);
 assert.equal(e.doc.activeElement,mode);
 assert.equal(e.doc.querySelectorAll('[title]').length,0);
});

test('camera grid uses the largest uniform 16:9 cells and responds to available shape',()=>{
 for(const [width,height,count] of [[1720,890,3],[900,490,4],[360,780,3],[1720,890,7],[1720,890,1]]){
  const {columns,rows,rects}=cameraGrid(width,height,count);
  const candidates=Array.from({length:count},(_,i)=>{
   const columns=i+1,rows=Math.ceil(count/columns);
   return Math.floor(Math.min(width/(16*columns),height/(9*rows)));
  });
  const largest=Math.max(...candidates);
  assert.equal(rows,Math.ceil(count/columns));
  assert.equal(rects.length,count);
  for(const [x,y,w,h] of rects){
   assert.deepEqual([w,h],[16*largest,9*largest]);
   assert.ok(x>=0&&y>=0&&x+w<=width&&y+h<=height);
  }
 }
});

test('camera mode and pins persist across page initialization',()=>{
 const storage=new Map(),first=setup(storage);
 const pane=first.grid.host(first.core.find(p=>!p.module&&!p.camera).id);
 pane.querySelector('.pane-pin').click();
 first.paneBar.querySelector('.camera-only-toggle').click();
 const second=setup(storage),restored=second.grid.host(pane.dataset.paneId);
 assert.equal(second.workspace.classList.contains('camera-only'),true);
 assert.equal(restored.hidden,false);
 assert.equal(restored.querySelector('.pane-pin').getAttribute('aria-pressed'),'true');
 assert.equal(second.paneBar.querySelector('.camera-only-toggle').dataset.tooltip,'Show all panes');
});

test('behavior: toggle, one at a time, Escape, keyboard, camera area and hide',()=>{
 const e=setup(),a=e.grid.host(e.definitions.find(p=>p.module).id),b=e.main;
 e.button(a).click();assert.equal(a.classList.contains('enlarged'),true);
 e.button(b).querySelector('path').click();assert.equal(a.classList.contains('enlarged'),false);assert.equal(b.classList.contains('enlarged'),true);
 e.button(b).click();assert.equal(b.classList.contains('enlarged'),false);
 for(const key of ['Enter',' ']){
  const event=e.button(a).dispatch('keydown',{key});assert.equal(event.defaultPrevented,true);assert.equal(a.classList.contains('enlarged'),true);
  e.button(a).dispatch('keydown',{key,repeat:true});assert.equal(a.classList.contains('enlarged'),true);
  e.doc.dispatch('keydown',{key:'Escape'});assert.equal(a.classList.contains('enlarged'),false);
 }
 b.querySelector('canvas').click();assert.equal(b.classList.contains('enlarged'),true);
 b.querySelector('canvas').click();assert.equal(b.classList.contains('enlarged'),false);
 b.dispatch('keydown',{key:'Enter'});assert.equal(b.classList.contains('enlarged'),true);
 e.doc.dispatch('keydown',{key:'Escape'});
 const camera=e.definitions.find(p=>p.camera),pane=e.grid.host(camera.id);pane.querySelector('canvas').click();assert.equal(pane.classList.contains('enlarged'),true);
 pane.querySelector('canvas').click();assert.equal(pane.classList.contains('enlarged'),false);
 e.button(a).click();e.toolbar.children.find(x=>x.dataset.pane===a.dataset.paneId).onclick();assert.equal(a.hidden,true);assert.equal(a.classList.contains('enlarged'),false);assert.equal(e.button(a).getAttribute('aria-pressed'),'false');
 assert.match(css,/\.video-pane,\.info-pane,\.web-pane\{[^}]*isolation:isolate/);
 assert.match(css,/#videoWorkspace :is\(\.video-pane,\.info-pane,\.web-pane\)\.enlarged\{[^}]*inset:0!important[^}]*width:100%!important;height:100%!important/);
});

test('content: module buttons, shadow SVG parts and core concept parts keep their own clicks',async()=>{
 const e=await mounted(),id=e.modules[0].id,pane=e.grid.host(id),root=e.roots.get(id);let contentClicks=0;root.addEventListener('click',()=>contentClicks++);
 root.querySelector('button').click();root.querySelector('g').click();root.click();
 assert.deepEqual(e.calls.filter(c=>['action','part'].includes(c[0])),[['action',id],['part',id]]);
 assert.equal(pane.classList.contains('enlarged'),false);
 const concept=e.grid.host('arm_takeover'),svg=e.make('svg'),group=e.make('g');concept.append(svg);svg.append(group);let actions=0;group.onclick=()=>actions++;
 group.click();assert.equal(actions,1);assert.equal(concept.classList.contains('enlarged'),false);
 assert.equal(contentClicks,3);e.button(pane).click();assert.equal(contentClicks,3);root.querySelector('g').click();assert.equal(pane.classList.contains('enlarged'),true);
 e.cells.unmount();
});

test('lifecycle: enlarging and restoring preserve module root, children, state and mount count',async()=>{
 const e=await mounted(),id=e.modules[0].id,pane=e.grid.host(id),root=e.roots.get(id),children=[...root.children],shadow=pane.shadowRoot;
 for(let i=0;i<4;i++)e.button(pane).click();
 assert.equal(pane.shadowRoot,shadow);assert.ok(shadow.querySelector('.content')===root);assert.deepEqual(root.children,children);assert.equal(root.dataset.value,'kept');
 assert.equal(e.calls.filter(c=>c[0]==='mount').length,e.modules.length);assert.equal(e.calls.filter(c=>c[0]==='unmount').length,0);
 e.cells.unmount();
});

test('api: enlarged snapshot, immediate subscription, changes, unsubscribe and teardown',async()=>{
 const e=await mounted(),[a,b]=e.modules,pa=e.grid.host(a.id),pb=e.grid.host(b.id),api=e.apis.get(a.id),seen=[];
 assert.equal(api.layout.enlarged,false);const stop=api.layout.subscribe(value=>seen.push(value));assert.deepEqual(seen,[false]);
 e.button(pa).click();assert.equal(api.layout.enlarged,true);assert.deepEqual(seen,[false,true]);
 e.button(pb).click();assert.equal(api.layout.enlarged,false);assert.equal(e.apis.get(b.id).layout.enlarged,true);assert.deepEqual(seen,[false,true,false]);
 e.doc.dispatch('keydown',{key:'Escape'});assert.equal(e.apis.get(b.id).layout.enlarged,false);
 stop();e.button(pa).click();assert.deepEqual(seen,[false,true,false]);
 const count=e.changes.length;e.cells.unmount();assert.equal(e.changes.length,count);
 // Detached hosts still have their button, but disposed modules receive no callbacks.
 e.button(pa).click();assert.equal(e.changes.length,count);
 let disposedCalls=0;api.layout.subscribe(()=>disposedCalls++);assert.equal(disposedCalls,0);
});

test('accessibility: names, pressed state, decorative icons and no title attributes',()=>{
 const e=setup();
 for(const pane of e.all){
  const button=e.button(pane);assert.equal(button.type,'button');assert.equal(button.getAttribute('aria-label'),'Enlarge');assert.equal(button.dataset.tooltip,'Enlarge');assert.equal(button.getAttribute('aria-pressed'),'false');
  const icon=button.querySelector('svg');assert.equal(icon.getAttribute('aria-hidden'),'true');assert.equal(icon.getAttribute('focusable'),'false');const original=icon.querySelector('path').getAttribute('d');
  button.click();assert.equal(button.getAttribute('aria-label'),'Restore');assert.equal(button.dataset.tooltip,'Restore');assert.equal(button.getAttribute('aria-pressed'),'true');assert.equal(pane.getAttribute('aria-expanded'),'true');assert.notEqual(icon.querySelector('path').getAttribute('d'),original);
  e.doc.dispatch('keydown',{key:'Escape'});assert.equal(button.getAttribute('aria-label'),'Enlarge');assert.equal(button.getAttribute('aria-pressed'),'false');assert.equal(pane.getAttribute('aria-expanded'),'false');
 }
 assert.equal(e.doc.querySelectorAll('[title]').length,0);
});

function livePanel(t){
 t.mock.timers.enable({apis:['setTimeout']});
 const e=setup(),sockets=[];
 globalThis.window={VideoDecoder:class{}};
 globalThis.VideoDecoder=class{state='unconfigured';close(){this.state='closed';}};
 globalThis.location={protocol:'http:',host:'example.test'};
 globalThis.WebSocket=class{
  static OPEN=1;readyState=1;
  constructor(url){this.url=url;this.closed=false;sockets.push(this);}
  send(){}
  close(){this.closed=true;}
 };
 e.grid.update({mode:'simulation'});
 e.grid.setSession('linger-session');
 const control=sockets[0];
 control.onmessage({data:JSON.stringify({type:'allocation',streams:e.definitions.filter(p=>p.camera).map((p,i)=>({
  id:String(i),path:'/aux-video?stream='+i,views:[p.camera],atlas:false
 }))})});
 assert.ok(sockets.length>1);
 const visibility=hidden=>{e.doc.hidden=hidden;e.doc.dispatch('visibilitychange');};
 t.after(()=>e.grid.stop());
 return {...e,sockets,visibility};
}

test('linger: hidden less than ten minutes then visible keeps all sockets',t=>{
 const e=livePanel(t),count=e.sockets.length;
 e.visibility(true);t.mock.timers.tick(599999);
 assert.ok(e.sockets.every(s=>!s.closed));
 e.visibility(false);e.visibility(true);t.mock.timers.tick(1);
 assert.ok(e.sockets.every(s=>!s.closed));
 e.visibility(false);t.mock.timers.tick(600000);
 assert.equal(e.sockets.length,count);
 assert.ok(e.sockets.every(s=>!s.closed));
 // A second hide gets its own complete grace period.
 e.visibility(true);t.mock.timers.tick(599999);
 assert.ok(e.sockets.every(s=>!s.closed));
});

test('linger: hidden ten minutes stops once and status cannot reopen until visible',t=>{
 const e=livePanel(t),count=e.sockets.length;
 e.visibility(true);t.mock.timers.tick(599999);
 assert.ok(e.sockets.every(s=>!s.closed));
 t.mock.timers.tick(1);
 assert.ok(e.sockets.every(s=>s.closed));
 for(let i=0;i<20;i++)e.grid.update({mode:'simulation'});
 assert.equal(e.sockets.length,count);
 e.visibility(false);assert.equal(e.sockets.length,count+1);
});

test('linger: repeated hidden status and visibility events neither stop nor extend grace',t=>{
 const e=livePanel(t),count=e.sockets.length;
 e.visibility(true);
 for(let i=0;i<600;i++){
  e.grid.update({mode:'simulation'});
  e.visibility(true);t.mock.timers.tick(999);
 }
 assert.equal(e.sockets.length,count);
 assert.ok(e.sockets.every(s=>!s.closed));
 t.mock.timers.tick(600);
 assert.ok(e.sockets.every(s=>s.closed));
});

async function mountedTwin(twin, action = async () => ({accepted:true})) {
 const env=setup(), calls=[], streams=[], observers=new Map();
 env.doc.defaultView={MutationObserver:class {
  constructor(fn){this.fn=fn;}
  observe(pane){this.pane=pane;observers.set(pane,this.fn);}
  disconnect(){observers.delete(this.pane);}
 }};
 const definition=env.core.find(p=>p.id==='sim_twin');
 const cells=taskCells(env.make('div'),{grid:env.grid,
  request:async(path,values)=>{
   if(path==='/api/v1/action'){calls.push(values);return action(values);}
   return {cells:[],panes:[definition]};
  },
  importModule:async()=>({mount(root,api){
   const panel=twinPanel(root,api,{videoFactory:()=>({
    stop(){streams.push('stop');},connect(id){streams.push(id);}
   })});
   root.unmountTwin=panel.unmount;
  },unmount(){env.grid.host(definition.id).shadowRoot.querySelector('.content').unmountTwin();}})
 });
 const update=next=>cells.update({mode:'real_robot',capabilities:{sim_twin:true},
  session_id:'session-1',task:{id:'fixture'},mode_status:{twin:next}});
 await update(twin);
 const pane=env.grid.host('sim_twin'), content=pane.shadowRoot.querySelector('.content');
 return {...env,cells,calls,streams,observers,update,pane,start:content.querySelector('button')};
}
const settleTwin=()=>new Promise(resolve=>setImmediate(resolve));

test('camera mode pauses the undeclared twin stream and resumes it when revealed',async()=>{
 const e=await mountedTwin({on:true,session_state:'running'});
 const mode=e.paneBar.querySelector('.camera-only-toggle'),visibility=e.observers.get(e.pane);
 assert.equal(e.streams.at(-1),'session-1');
 mode.click();visibility();
 assert.equal(e.pane.hidden,true);
 assert.equal(e.streams.at(-1),'stop');
 mode.click();visibility();
 assert.equal(e.pane.hidden,false);
 assert.equal(e.streams.at(-1),'session-1');
 e.cells.unmount();
 assert.equal(e.observers.has(e.pane),false);
});

test('twin off: whole-area click starts once without enlarging',async()=>{
 const e=await mountedTwin({on:false});
 e.start.click();await settleTwin();
 assert.deepEqual(e.calls,[{action:'twin.set',params:{on:true}}]);
 assert.equal(e.pane.classList.contains('enlarged'),false);
 e.cells.unmount();
});

for(const session_state of ['starting','running']){
 test(`twin ${session_state}: four area clicks use shared zoom, button, Escape and one-at-a-time`,async()=>{
  const e=await mountedTwin({on:true,session_state});
  for(const enlarged of [true,false,true,false]){
   e.start.click();await settleTwin();
   assert.equal(e.grid.layout('sim_twin').enlarged,enlarged);
   assert.equal(e.button(e.pane).getAttribute('aria-pressed'),String(enlarged));
  }
  e.start.click();assert.equal(e.pane.classList.contains('enlarged'),true);
  e.doc.dispatch('keydown',{key:'Escape'});assert.equal(e.pane.classList.contains('enlarged'),false);
  e.button(e.pane).click();assert.equal(e.pane.classList.contains('enlarged'),true);
  e.main.querySelector('canvas').click();
  assert.equal(e.pane.classList.contains('enlarged'),false);assert.equal(e.main.classList.contains('enlarged'),true);
  e.start.click();assert.equal(e.pane.classList.contains('enlarged'),true);assert.equal(e.main.classList.contains('enlarged'),false);
  assert.equal(e.pane.querySelectorAll('.pane-zoom').length,1);
  assert.deepEqual(e.calls,[]);
  e.cells.unmount();
 });
}

test('twin pending: first click starts and subsequent clicks use shared zoom without another start',async()=>{
 let finish;
 const e=await mountedTwin({on:false},()=>new Promise(resolve=>{finish=resolve;}));
 e.start.click();
 assert.equal(e.pane.classList.contains('enlarged'),false);
 assert.equal(e.start.disabled,false);
 for(const enlarged of [true,false,true,false]){
  e.start.click();assert.equal(e.grid.layout('sim_twin').enlarged,enlarged);
 }
 assert.deepEqual(e.calls,[{action:'twin.set',params:{on:true}}]);
 await e.update({on:true,session_state:'starting'});
 finish({accepted:true});await settleTwin();
 e.start.click();assert.equal(e.grid.layout('sim_twin').enlarged,true);
 assert.equal(e.calls.length,1);
 await e.update({on:false});
 assert.equal(e.pane.classList.contains('video-pane'),false);
 e.cells.unmount();
});

const realState = {mode:'real_robot', capabilities:{'camera.simulation':false, 'camera.bindings':true}};
const view = (usb_port, name, flags={}) => ({
 usb_port, name, main:false, aux:false, model:'D435', state:'live', on:true,
 preview_url:'/api/v1/camera/preview.jpg?camera_name='+name, ...flags
});

test('real views follow binding order, share zoom with the twin and release removed cells', () => {
 const e = setup(), canvas = e.main.querySelector('canvas'), timers = new Map();
 let time = 0, sequence = 0;
 const camera = realCameraModule.realCamera(canvas, {grid:e.grid, now:()=>++time,
  schedule:(fn, ms)=>{assert.equal(ms,100);timers.set(++sequence,fn);return sequence;},
  cancel:id=>timers.delete(id)});
 const primary = view('2-6','camera_3',{main:true}), extra = view('2-1','cam_2_1',{aux:true});
 const missing = view('2-2','cam_2_2',{aux:true,state:'error',on:false,error:'Disconnected'});
 camera.update({...realState, camera_preview_url:primary.preview_url, real_cameras:[primary, extra, missing]});
 assert.equal(e.main.querySelector('.pane-label').textContent,'camera_3');
 assert.match(e.main.querySelector('img').src,/camera_name=camera_3&t=/);
 const [pane, disconnected] = e.host.children.filter(el=>el.querySelector('img'));
 assert.equal(pane.querySelector('.pane-label').textContent,'cam_2_1');
 assert.equal(disconnected.querySelector('.camera-state').textContent,'Disconnected');
 assert.equal(disconnected.querySelector('img').hidden,true);
 const image = pane.querySelector('img');
 image.onload();
 assert.equal(timers.size,1);
 const refresh = timers.values().next().value;
 timers.clear(); refresh();
 assert.match(image.src,/camera_name=cam_2_1&t=3$/);
 image.onload();
 pane.click(); assert.equal(pane.classList.contains('enlarged'),true);
 const twin = e.grid.host('sim_twin');
 e.button(twin).click();
 assert.equal(pane.classList.contains('enlarged'),false);
 assert.equal(twin.classList.contains('enlarged'),true);
 e.grid.setPanes(e.definitions);
 assert.equal(pane.parentElement,e.host);
 camera.update({...realState, camera_preview_url:missing.preview_url,
  real_cameras:[{...missing,main:true,aux:false,error:'Unavailable'}]});
 assert.equal(e.host.children.filter(el=>el.querySelector('img')).length,0);
 assert.equal(timers.size,0);
 assert.equal(e.main.querySelector('.camera-state').textContent,'Unavailable');
 camera.update({...realState, real_cameras:[], camera_preview_url:null});
 assert.equal(e.main.querySelector('.camera-state').textContent,'Off');
 camera.update({mode:'simulation'});
 assert.equal(e.main.querySelector('.pane-label').textContent,'CAM 3');
 assert.equal(canvas.hidden,false);
});

test('real pane clicks start just their camera, then only aux clicks zoom', async () => {
 const e = setup(), calls = [];
 let finish;
 const camera = realCameraModule.realCamera(e.main.querySelector('canvas'), {grid:e.grid, action:(name, params)=>{
  calls.push([name, params]);
  return new Promise(resolve=>{finish=resolve;});
 }});
 const main = view('2-6','camera_3',{main:true, state:'off', on:false});
 const extra = view('2-1','cam_2_1',{aux:true, state:'off', on:false, still_url:'/still.jpg'});
 const update = (primary, aux) => camera.update({...realState, session_state:'stopped', real_cameras:[primary, aux]});
 update(main, extra);
 const pane = e.host.children.find(el=>el.querySelector('img'));
 assert.equal(pane.dataset.state,'off');
 assert.equal(pane.querySelector('img').src,'/still.jpg');
 assert.equal(e.main.querySelector('.camera-state').textContent,'Off');
 assert.equal(e.button(pane).hidden,true);
 e.button(pane).click();
 assert.equal(pane.classList.contains('enlarged'),false);
 pane.click();
 assert.equal(pane.dataset.state,'starting');
 assert.equal(pane.classList.contains('enlarged'),false);
 assert.deepEqual(calls,[['camera.set',{usb_port:'2-1',on:true}]]);
 pane.click();
 assert.equal(pane.classList.contains('enlarged'),true);
 update(main,{...extra,state:'starting',on:true});
 finish({accepted:true});await Promise.resolve();
 pane.click();
 assert.equal(pane.classList.contains('enlarged'),false);
 update(main,{...extra,state:'live',on:true});
 pane.click();
 assert.equal(pane.classList.contains('enlarged'),true);
 assert.equal(pane.querySelector('.camera-state').textContent,'Live');
 assert.equal(calls.length,1);
 assert.equal(e.button(e.main).hidden,true);
 e.main.click();
 assert.deepEqual(calls[1],['camera.set',{usb_port:'2-6',on:true}]);
 update({...main,state:'live',on:true},{...extra,state:'live',on:true});
 finish({accepted:true});await Promise.resolve();
 e.main.click();
 assert.equal(e.main.classList.contains('enlarged'),false);
 assert.equal(calls.length,2);
 assert.match(e.main.querySelector('img').src,/camera_name=camera_3/);
 assert.equal(e.doc.querySelectorAll('[title]').length,0);
 camera.stop();
});

test('camera picker mirrors server radio and aux state through pending, errors and hotplug', async () => {
 const e = setup(), drawer = e.make('details'), icon = e.make('summary'), body = e.make('div');
 const list = e.make('tbody'), alert = e.make('div'), legacy = e.make('div'), outside = e.make('div');
 e.doc.append(drawer,outside);drawer.append(icon,body,legacy);body.append(list,alert);
 icon.onclick = () => {drawer.open = !drawer.open;drawer.dispatch('toggle');};
 let data = {cameras:[view('2-6','camera_3',{main:true}),view('2-1','cam_2_1',{aux:true})],
  disconnected:[view('2-2','cam_2_2',{aux:true,state:'disconnected'})]};
 const requests = [];
 let write, refresh;
 const manager = realCameraModule.cameraBindings(drawer,body,list,alert,legacy,async (path, values) => {
  if (!values) return data;
  requests.push([path,values]);
  return new Promise((resolve,reject)=>{write={resolve,reject};});
 },{schedule:fn=>{refresh=fn;return 2;},cancel:()=>{refresh=null;}});
 const controls = row => list.children[row].children.at(-1).children;
 manager.update(realState);
 assert.equal(legacy.hidden,true);
 icon.click();await settleTwin();
 assert.equal(drawer.open,true);
 assert.equal(controls(0)[0].checked,true);
 assert.equal(controls(0)[1].disabled,true);
 assert.equal(controls(1)[0].name,controls(0)[0].name);
 assert.equal(controls(1)[1].textContent,'−');
 assert.ok(list.children[2].classList.contains('camera-disconnected'));
 assert.match(list.children[2].textContent,/disconnected/);
 assert.equal(controls(2)[0].disabled,true);
 assert.equal(controls(2)[1].disabled,false);

 const select = controls(1)[0].onchange();
 assert.equal(controls(1)[0].disabled,true);
 assert.equal(controls(1)[1].disabled,true);
 assert.equal(controls(0)[0].checked,true);
 data = {...data,cameras:[view('2-6','camera_3'),view('2-1','cam_2_1',{main:true})]};
 write.resolve(data);await select;await settleTwin();
 assert.deepEqual(requests[0],['/api/v1/cameras/main',{usb_port:'2-1'}]);
 assert.equal(controls(0)[0].checked,false);
 assert.equal(controls(0)[1].disabled,false);
 assert.equal(controls(1)[0].checked,true);
 assert.equal(controls(1)[1].textContent,'+');
 assert.equal(controls(1)[1].disabled,true);
 const remove = controls(2)[1].onclick();
 data = {...data,disconnected:[]};
 write.resolve(data);await remove;await settleTwin();
 assert.deepEqual(requests[1],['/api/v1/cameras/aux',{usb_port:'2-2',add:false}]);
 assert.equal(list.children.length,2);

 manager.update({...realState,recording_status:{state:'recording'}});
 assert.ok(list.children.every((_,i)=>controls(i).every(el=>el.disabled)));
 manager.update(realState);
 const add = controls(0)[1].onclick();
 write.reject(Error('Stop recording before changing camera bindings.'));
 await add;await settleTwin();
 assert.deepEqual(requests[2],['/api/v1/cameras/aux',{usb_port:'2-6',add:true}]);
 assert.match(list.children[0].textContent,/Stop recording/);
 assert.equal(controls(0)[1].textContent,'+');
 const addAgain = controls(0)[1].onclick();
 data = {...data,cameras:[view('2-6','camera_3',{aux:true}),data.cameras[1]]};
 write.resolve(data);await addAgain;await settleTwin();
 assert.equal(controls(0)[1].textContent,'−');
 data = {...data,cameras:[...data.cameras,view('2-3','cam_2_3')]};
 await refresh();
 assert.equal(list.children.length,3);
 data = {...data,cameras:data.cameras.slice(0,2)};
 await refresh();
 assert.equal(list.children.length,2);
 assert.equal(drawer.querySelectorAll('[title]').length,0);
 outside.click();assert.equal(drawer.open,false);
 icon.click();await settleTwin();assert.equal(drawer.open,true);
 icon.click();assert.equal(drawer.open,false);
 manager.update({mode:'simulation'});
 assert.equal(legacy.hidden,false);
});
