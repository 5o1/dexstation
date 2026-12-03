import assert from 'node:assert/strict';
import test from 'node:test';
import {readFileSync,readdirSync} from 'node:fs';
import {modeTabs} from '../src/dexstation/server/web/console-modes.mjs';
import {conceptPanel} from '../src/dexstation/server/web/concept/panel.mjs';
import {PARTS,inputLight} from '../src/dexstation/server/web/concept/input-states.mjs';
import {taskCells,cellVisible} from '../src/dexstation/server/web/task-cells.mjs';
import {teleopTable} from '../src/dexstation/server/web/teleop-table.mjs';

class Element {
 constructor(tag, doc) {
  this.tagName=tag.toUpperCase();this.ownerDocument=doc;this.children=[];this.dataset={};this.style={setProperty(name,value){this[name]=value;}};this.attrs={};this.listeners={};this.hidden=false;this.width=960;this.height=540;this.clientWidth=1280;this.clientHeight=720;this.text='';
  const classes=new Set();this.classList={add:(...xs)=>xs.forEach(x=>classes.add(x)),remove:x=>classes.delete(x),contains:x=>classes.has(x),toggle:(x,on)=>on?classes.add(x):classes.delete(x)};
 }
 set textContent(value){this.text=String(value);this.children=[];}get textContent(){return this.text+this.children.map(x=>x.textContent).join('');}
 append(...nodes){for(const n of nodes){n.parentElement=this;this.children.push(n);}}prepend(...nodes){this.append(...nodes);}
 replaceChildren(...nodes){this.children=[];this.text='';this.append(...nodes);}
 remove(){if(this.parentElement)this.parentElement.children=this.parentElement.children.filter(x=>x!==this);}
 setAttribute(k,v){this.attrs[k]=String(v);}getAttribute(k){return this.attrs[k];}hasAttribute(k){return k in this.attrs;}removeAttribute(k){delete this.attrs[k];}
 addEventListener(k,fn){this.listeners[k]=fn;}attachShadow(){return this.shadowRoot=new Element('shadow',this.ownerDocument);}
 getBoundingClientRect(){return {height:0};}getContext(){return {fillRect(){},drawImage(){}};}
 querySelector(selector){return this.querySelectorAll(selector)[0];}
 querySelectorAll(selector){const match=e=>selector==='.view'?e.className==='view':selector.startsWith('[data-core-pane=')?e.dataset.corePane===selector.match(/"(.*?)"/)[1]:selector.startsWith('#')?e.id===selector.slice(1):false;return this.children.flatMap(x=>[...(match(x)?[x]:[]),...x.querySelectorAll(selector)]);}
 createTHead(){const x=new Element('thead',this.ownerDocument);this.append(x);return x;}createTBody(){return this.createTHead();}
 insertRow(){const x=new Element('tr',this.ownerDocument);this.append(x);return x;}insertCell(){const x=new Element('td',this.ownerDocument);this.append(x);return x;}
}
const doc={createElement:tag=>new Element(tag,doc),createElementNS:(_,tag)=>new Element(tag,doc),createTextNode:textContent=>({textContent}),addEventListener(){},removeEventListener(){}};
const root=()=>new Element('div',doc);
const moduleWithVideo=async path=>import('data:text/javascript;base64,'+Buffer.from(readFileSync(new URL(path,import.meta.url),'utf8').replace("import {operatorVideo} from '/web/video.mjs';","const operatorVideo=globalThis.rwmVideo;")).toString('base64'));
globalThis.rwmVideo=()=>({send(){},connect(){},stop(){},stats:{}});
const {auxiliaryPanel,paneVisible}=await moduleWithVideo('../src/dexstation/server/web/auxiliary-panel.mjs');
const {twinPanel}=await moduleWithVideo('../src/dexstation/server/web/twin-panel.mjs');

test('mode tabs render registry labels, order, selection, availability and failed switches',async()=>{
 const host=root(),calls=[],errors=[];
 const tabs=modeTabs(host,{action:async id=>{calls.push(id);throw Error('stop failed');},onError:e=>errors.push(e.message)});
 const state={mode:'simulation',modes:[{id:'simulation',label:'Simulation',enabled:true},{id:'real_robot',label:'Real robot',enabled:true},{id:'offline',label:'Offline',enabled:false}]};
 tabs.update(state);assert.deepEqual(host.children.map(x=>x.textContent),['Simulation','Real robot','Offline']);
 assert.equal(host.children[0].attrs['aria-checked'],'true');assert.equal(host.children[2].disabled,true);
 await host.children[0].onclick();await host.children[2].onclick();assert.equal(calls.length,0);
 await host.children[1].onclick();assert.deepEqual(calls,['real_robot']);assert.deepEqual(errors,['stop failed']);
 assert.equal(host.children[0].attrs['aria-checked'],'true');assert.equal(host.children[1].disabled,false);
 tabs.update({...state,mode:'real_robot'});assert.equal(host.children[1].attrs['aria-checked'],'true');
});

test('parts clicks use only parts.sync and acknowledged part state',()=>{
 const host=root(),svg=root(),groups=Object.fromEntries(PARTS.map(id=>{const g=root();g.id=id;svg.append(g);return [id,g];})),calls=[];
 const panel=conceptPanel(host,{action:(...args)=>calls.push(args)});panel.mount(svg);
 for(const mode of ['simulation','real_robot']){panel.update({mode});groups.left_arm.listeners.click();assert.equal(calls.length,0);}
 panel.update({mode:'arbitrary',capabilities:{'parts.sync':true},parts:{left_arm:{state:'off'}}});groups.left_arm.listeners.click();
 assert.deepEqual(calls,[['part.set',{part:'left_arm',on:true}]]);
 panel.update({capabilities:{'parts.sync':true},parts:{left_arm:{state:'matching'}}});groups.left_arm.listeners.keydown({key:'Enter',preventDefault(){}});
 assert.deepEqual(calls.at(-1),['part.set',{part:'left_arm',on:false}]);
 assert.equal(groups.left_arm.attrs['aria-pressed'],'true');
 assert.equal(inputLight({capabilities:{'parts.sync':true},parts:{left_arm:{state:'matching'}}},'left_arm'),'matching');
});

test('twin cell shows no still, file still, starting, live, off and action errors',async()=>{
 const host=root(),calls=[],streams=[];let state={capabilities:{sim_twin:true},mode_status:{twin:{on:false}}},notify;
 const panel=twinPanel(host,{status:()=>state,subscribe(fn){notify=fn;fn();},action:async(...args)=>{calls.push(args);return {accepted:true};}},
  {videoFactory:()=>({connect:id=>streams.push(['connect',id]),stop:()=>streams.push(['stop'])})});
 const [image,canvas,label,button,close]=host.children;
 assert.equal(host.dataset.state,'no-still');assert.equal(label.textContent,'No still');assert.equal(image.src,undefined);assert(canvas.hidden);
 state.mode_status.twin.still='/test.png';state.mode_status.twin.still_available=false;notify();
 assert.equal(host.dataset.state,'no-still');assert.equal(image.src,undefined);
 state.mode_status.twin.still_available=true;notify();assert(image.hidden);image.onload();assert.equal(host.dataset.state,'still');assert.equal(image.src,'/test.png');assert.equal(image.hidden,false);
 image.onerror();assert.equal(host.dataset.state,'no-still');
 const pending=button.onclick();assert.equal(host.dataset.state,'waiting');await pending;assert.deepEqual(calls,[['twin.set',{on:true}]]);
 state.mode_status.twin={on:true,session_state:'starting'};notify();assert.equal(host.dataset.state,'starting');assert(image.hidden&&canvas.hidden);
 state.session_id='session-1';state.mode_status.twin.session_state='running';notify();assert.equal(host.dataset.state,'live');assert.equal(canvas.hidden,false);assert.deepEqual(streams.at(-1),['connect','session-1']);
 await button.onclick();assert.deepEqual(calls,[['twin.set',{on:true}]]);
 await close.onclick();assert.deepEqual(calls.at(-1),['twin.set',{on:false}]);
 state.mode_status.twin={on:false,still:'/new.png'};notify();assert(image.hidden);image.onload();assert.equal(host.dataset.state,'still');assert(canvas.hidden);assert.deepEqual(streams.at(-1),['stop']);
 state.mode_status.twin.error='sim failed';notify();assert.equal(host.dataset.state,'error');assert.equal(label.textContent,'sim failed');
 state.capabilities={};notify();assert.equal(button.disabled,true);const count=calls.length;await button.onclick();assert.equal(calls.length,count);
 panel.unmount();
 const failureHost=root();twinPanel(failureHost,{status:()=>({capabilities:{sim_twin:true}}),subscribe:fn=>fn(),action:async()=>({accepted:false,error:'start rejected'})});
 await failureHost.children[3].onclick();assert.equal(failureHost.dataset.state,'error');assert.equal(failureHost.children[2].textContent,'start rejected');
});

test('page and served modules ban titles and allow only control-name tooltips',()=>{
 function files(url){return readdirSync(url,{withFileTypes:true}).flatMap(entry=>entry.isDirectory()?files(new URL(entry.name+'/',url)):[new URL(entry.name,url)]);}
 const targets=['../src/dexstation/server/web/','../src/dexstation/render/web/','../src/dexstation/task_plugins/'].flatMap(path=>files(new URL(path,import.meta.url)));
 for(const file of targets.filter(x=>/\.(?:html|mjs|js|css)$/.test(x.pathname))){
  const source=readFileSync(file,'utf8');
  const markup=source.replace(/<(script|style)\b[^>]*>[\s\S]*?<\/\1>/g,'');
  assert.doesNotMatch(markup,/<[A-Za-z][^<>]*\stitle\s*=/,file.pathname);
  assert.doesNotMatch(source,/\.title\s*=|setAttribute\(\s*['"]title['"]/,file.pathname);
  const tooltipSource=file.pathname.endsWith('/server/web/concept/panel.mjs') ?
   source.replace("initButton.dataset.tooltip = 'Raise arms forward';",'') : source;
  if (!/server\/web\/(index\.html|auxiliary-panel\.mjs|overlay\/collection\.css)$/.test(file.pathname)) assert.doesNotMatch(tooltipSource,/data-tooltip|\.dataset\.tooltip/,file.pathname);
 }
});

test('every core pane renders under fake status in both modes and respects mode/capability visibility',async()=>{
 const panes=JSON.parse(readFileSync(new URL('./fixtures/core_panes.json',import.meta.url)));
 const twin=panes.find(p=>p.id==='sim_twin');assert.equal(twin.weight,80);assert.deepEqual(twin.modes,['real_robot']);assert.deepEqual(twin.visible_when,{sim_twin:true});
 globalThis.document=doc;globalThis.localStorage={getItem(){return null;}};globalThis.ResizeObserver=class{observe(){}unobserve(){}};
 for(const mode of ['simulation','real_robot']){
  const container=root(),workspace=root(),main=root(),host=root(),toolbar=root();main.className='view';container.append(workspace);workspace.append(main,host);
  for(const id of ['arm_takeover','status']){const core=root();core.dataset.corePane=id;workspace.append(core);}
  const grid=auxiliaryPanel(host,root(),toolbar);grid.setPanes(panes);
  const state={mode,capabilities:{'parts.sync':mode==='real_robot',sim_twin:mode==='real_robot'},parts:Object.fromEntries(PARTS.map(part=>[part,{state:'off'}])),task:{id:'empty'},session_state:'idle'};
  grid.update(state);
  const panel=conceptPanel(root());const svg=root();for(const id of PARTS){const group=root();group.id=id;svg.append(group);}panel.mount(svg);panel.update(state);
  teleopTable(root(),root())(state);
  const cells=taskCells(root(),{grid,config:{panes},request:async()=>({cells:[],panes}),importModule:async name=>{
   assert.equal(name,'/twin-panel.mjs');return {mount:(root,api)=>twinPanel(root,api)};
  }});await cells.update(state);
  for(const pane of panes){const element=grid.host(pane.id);assert(element);assert.equal(element.hidden,!paneVisible(pane,state));if(pane.module){assert(element.shadowRoot);assert.doesNotMatch(element.shadowRoot.textContent,/Cell error/);}
   if(pane.id==='sim_twin'){assert.equal(element.hidden,mode!=='real_robot');assert.match(element.shadowRoot.textContent,/No still/);}}
  assert.equal(paneVisible(twin,{...state,capabilities:{}}),false);
  assert.equal(paneVisible({visible_when:{'parts.sync':true}},state),mode==='real_robot');
  assert.equal(paneVisible({visible_when:{'capabilities.parts.sync':true}},state),mode==='real_robot');
  assert.equal(paneVisible({modes:['simulation']},state),mode==='simulation');
  assert.equal(cellVisible({modes:['simulation'],visible_when:{mode:'simulation'}},state),mode==='simulation');
  assert.equal(cellVisible({visible_when:{'capabilities.parts.sync':true}},state),mode==='real_robot');
  cells.unmount();grid.stop();
 }
});
