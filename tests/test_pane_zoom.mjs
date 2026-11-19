import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import test from 'node:test';

// Mutations run only against imported source strings, never working-tree files.
const mutation=process.env.PANE_ZOOM_MUTATION;
function mutate(source,name,before,after){
 if(mutation!==name)return source;
 assert.ok(source.includes(before),`missing mutation anchor: ${name}`);
 return source.replace(before,after);
}
let zoomSource=readFileSync(new URL('../src/dexstation/server/web/auxiliary-panel.mjs',import.meta.url),'utf8')
 .replace("import {operatorVideo} from '/web/video.mjs';",'const operatorVideo=()=>({send(){},connect(){},stop(){},stats:{}});');
zoomSource=mutate(zoomSource,'controls','if(records.has(pane))return;','if(false)return;');
zoomSource=mutate(zoomSource,'behavior',"if(event.key==='Escape')restore();","if(event.key==='NeverEscape')restore();");
zoomSource=mutate(zoomSource,'content',"event.target.closest('.video-pane');if(pane&&records.has(pane))", "event.target.closest('.video-pane, .info-pane, .web-pane');if(pane&&records.has(pane))");
zoomSource=mutate(zoomSource,'lifecycle',"pane.classList.toggle('enlarged',value);", "const content=pane.shadowRoot?.querySelector('.content');if(content)content.replaceWith(doc.createElement('div'));pane.classList.toggle('enlarged',value);");
zoomSource=mutate(zoomSource,'accessibility',"record.button.setAttribute('aria-label',name);", "record.button.setAttribute('title',name);record.button.setAttribute('aria-label',name);");
const {auxiliaryPanel}=await import('data:text/javascript;base64,'+Buffer.from(zoomSource).toString('base64'));
let cellsSource=readFileSync(new URL('../src/dexstation/server/web/task-cells.mjs',import.meta.url),'utf8')
 .replaceAll("'./session-controls.mjs'",JSON.stringify(new URL('../src/dexstation/server/web/session-controls.mjs',import.meta.url).href))
 .replaceAll("'./overlay/header-presentation.mjs'",JSON.stringify(new URL('../src/dexstation/server/web/overlay/header-presentation.mjs',import.meta.url).href));
cellsSource=mutate(cellsSource,'api','return paneLayout?.enlarged ?? false;','return false;');
const {taskCells}=await import('data:text/javascript;base64,'+Buffer.from(cellsSource).toString('base64'));
const css=readFileSync(new URL('../src/dexstation/server/web/overlay/collection.css',import.meta.url),'utf8');

class Element {
 constructor(tag,doc){
  this.tagName=tag.toUpperCase();this.ownerDocument=doc;this.children=[];this.attrs={};this.dataset={};this.style={};this.listeners={};this.hidden=false;this.clientWidth=1440;this.clientHeight=900;this.text='';
  this.classList={contains:x=>this.className.split(/\s+/).includes(x),add:(...xs)=>{this.className=[...new Set([...this.className.split(/\s+/).filter(Boolean),...xs])].join(' ');},remove:x=>{this.className=this.className.split(/\s+/).filter(y=>y!==x).join(' ');},toggle:(x,on)=>on?this.classList.add(x):this.classList.remove(x)};
 }
 get className(){return this.attrs.class||'';}set className(x){this.attrs.class=x;}
 append(...nodes){for(const node of nodes){node.remove();node.parentElement=this;this.children.push(node);}}
 prepend(node){node.remove();node.parentElement=this;this.children.unshift(node);}
 remove(){if(this.parentElement){this.parentElement.children=this.parentElement.children.filter(x=>x!==this);this.parentElement=null;}}
 replaceChildren(...nodes){for(const node of [...this.children])node.remove();this.text='';this.append(...nodes);}
 replaceWith(node){const parent=this.parentElement,index=parent.children.indexOf(this);this.remove();node.remove();node.parentElement=parent;parent.children.splice(index,0,node);}
 set textContent(x){this.replaceChildren();this.text=String(x);}get textContent(){return this.text+this.children.map(x=>x.textContent).join('');}
 setAttribute(k,v){this.attrs[k]=String(v);}getAttribute(k){return this.attrs[k]??null;}hasAttribute(k){return k in this.attrs;}
 addEventListener(k,fn){(this.listeners[k]??=[]).push(fn);}removeEventListener(k,fn){this.listeners[k]=this.listeners[k]?.filter(x=>x!==fn);}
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
}
function setup(){
 const doc=new Element('document');doc.ownerDocument=doc;doc.createElement=tag=>new Element(tag,doc);doc.createElementNS=(_,tag)=>doc.createElement(tag);
 globalThis.document=doc;globalThis.localStorage={getItem:()=>null};globalThis.ResizeObserver=class{observe(){}};
 const make=(tag,cls)=>{const e=doc.createElement(tag);e.className=cls||'';return e;};
 const container=make('div'),workspace=make('div'),main=make('section','view video-pane'),host=make('div'),toolbar=make('div');
 doc.append(container);container.append(workspace);workspace.append(main,host);
 const label=make('span','pane-label');label.textContent='CAM 3';main.append(label,make('canvas'));
 const core=JSON.parse(readFileSync(new URL('./fixtures/core_panes.json',import.meta.url)));
 for(const definition of core.filter(p=>!p.module&&!p.camera)){
  const pane=make('section','info-pane'),label=make('span','pane-label');pane.dataset.corePane=definition.id;label.textContent=definition.title;pane.append(label);workspace.append(pane);
 }
 const task=JSON.parse(readFileSync(new URL('../src/dexstation/task_plugins/xbox_gamepad_v3_4/data/task.json',import.meta.url)));
 const definitions=[...core,...task.panes];
 const grid=auxiliaryPanel(host,make('div'),toolbar);grid.setPanes(definitions);
 grid.update({mode:'real_robot',capabilities:{sim_twin:true},source:'ik_autopilot'});
 const all=[main,...definitions.map(p=>grid.host(p.id))],button=p=>p.querySelector('.pane-zoom');
 return {doc,make,workspace,main,host,toolbar,grid,core,definitions,all,button};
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

test('controls: every core and task pane gets exactly one shell button',async()=>{
 const e=await mounted();
 assert.ok(e.modules.length>=2);
 for(const pane of [e.main,...e.definitions.map(p=>e.grid.host(p.id))]){
  assert.equal(pane.querySelectorAll('.pane-zoom').length,1);
  assert.equal(pane.querySelectorAll('.pane-label').length,1);
  assert.equal(pane.querySelectorAll('.pane-header').length,1);
  if(pane.shadowRoot){assert.equal(pane.shadowRoot.querySelectorAll('slot').length,1);assert.equal(pane.shadowRoot.querySelectorAll('h3').length,0);}
 }
 e.cells.unmount();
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
