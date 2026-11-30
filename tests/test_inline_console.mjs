// Execute the complete inline script as native ESM. Only imported UI/service
// boundaries are injected; the page's api(), functions, blocks and handlers stay intact.
import assert from 'node:assert/strict';
import test from 'node:test';
import {readFileSync} from 'node:fs';
import * as presentation from '../src/dexstation/server/web/overlay/header-presentation.mjs';
import {createAnnouncer} from '../src/dexstation/server/web/announcer.mjs';
import {gloveRecordingCues} from '../src/dexstation/server/web/glove-recording.mjs';
import {armInputAnnouncements,sessionControlState,sessionStopControls} from '../src/dexstation/server/web/session-controls.mjs';
import {modeTabs} from '../src/dexstation/server/web/console-modes.mjs';
import {configureTaskSelection,CLIENT_HEADER} from '../src/dexstation/server/web/task-cells.mjs';
import {conceptPanel} from '../src/dexstation/server/web/concept/panel.mjs';
import {PARTS,inputLight,PART_COLORS} from '../src/dexstation/server/web/concept/input-states.mjs';

const html=readFileSync(new URL('../src/dexstation/server/web/index.html',import.meta.url),'utf8');
const inline=html.match(/<script type="module">([\s\S]*?)<\/script>/)[1];
const catalog=['ros2','replay','udp','ik_autopilot'];
const idle=()=>({mode:'real_robot',session_state:'idle',session_options:null,recording_status:{state:'idle'},
 capabilities:{'parts.sync':true,'camera.simulation':false,recording:false},parts:Object.fromEntries(PARTS.map(p=>[p,{state:'off'}])),
 task:{id:'empty'},safety:{safe:true,matches:[],errors:[]},scene_snapshot:{state:'idle'},revision:0});

class Element {
 constructor(tag,doc){this.tagName=tag.toUpperCase();this.ownerDocument=doc;this.children=[];this.style={};this.dataset={};this.attributes={};this.listeners={};this._value=null;this._text='';this.disabled=false;this.hidden=false;
  const classes=new Set();this.classList={add:x=>classes.add(x),remove:x=>classes.delete(x),contains:x=>classes.has(x),toggle:(x,on)=>on?classes.add(x):classes.delete(x)};}
 get options(){return this.children;}get selectedOptions(){return this.options.filter(o=>o.value===this.value);}
 get value(){if(this.tagName!=='SELECT')return this._value??'';if(this._value===null)return this.options[0]?.value??'';return this.options.some(o=>o.value===this._value)?this._value:'';}
 set value(value){this._value=String(value);}
 set textContent(value){this._text=String(value);this.children=[];}get textContent(){return this._text+this.children.map(c=>c.textContent).join('');}
 append(...nodes){for(const node of nodes){node.parentElement=this;this.children.push(node);}}prepend(...nodes){this.append(...nodes);}
 replaceChildren(...nodes){this.children=[];this._text='';this.append(...nodes);}remove(){if(this.parentElement)this.parentElement.children=this.parentElement.children.filter(c=>c!==this);}
 setAttribute(name,value){this.attributes[name]=String(value);}getAttribute(name){return this.attributes[name];}
 addEventListener(name,fn){(this.listeners[name]??=[]).push(fn);}click(){for(const fn of this.listeners.click||[])fn({target:this});return this.onclick?.({target:this});}
 querySelectorAll(selector){return this.ownerDocument.querySelectorAll(selector);}querySelector(selector){return this.ownerDocument.querySelector(selector);}
 getBoundingClientRect(){return {x:0,y:0,width:100,height:100};}getContext(){return {clearRect(){}};}animate(){return {cancel(){}};}
}

let serial=0;
async function openConsole({saved={},state=idle(),sourcesByMode,sourceRequirements,stopReply,workbenches,tasks,physicalWorkbench}={}){
 const elements=new Map(),requests=[],tones=[];let optionsRead=0;
 const doc={createElement:tag=>new Element(tag,doc),createTextNode:textContent=>({textContent}),addEventListener(){},
  getElementById:id=>elements.get(id)??null,
  querySelector:selector=>selector==='.session-row'?row:selector.startsWith('[data-layer=')?layers[selector.match(/"(.*?)"/)[1]]:null,
  querySelectorAll:selector=>selector==='select'?[...elements.values()].filter(e=>e.tagName==='SELECT'):selector==='[data-action]'?['startRecord','stopRecord','addNote'].map(id=>elements.get(id)):[]};
 const markup=html.replace(/<(script|style)\b[^>]*>[\s\S]*?<\/\1>/g,'');
 for(const match of markup.matchAll(/<([\w-]+)\b[^>]*\bid="([^"]+)"[^>]*>/g)){const element=new Element(match[1],doc);element.id=match[2];elements.set(element.id,element);}
 const stopButton=elements.get('endSession');
 stopButton.querySelector=tag=>stopButton.children.find(el=>el.tagName===tag.toUpperCase());
 stopButton.append(doc.createElement('span'),doc.createElement('svg'));
 const row=new Element('div',doc),layers=Object.fromEntries(['enabled','A','C'].map(key=>[key,new Element('button',doc)]));
 elements.get('gloveHand').append(...['right','left'].map(value=>{const option=doc.createElement('option');option.value=value;return option;}));
 for(const [id,action] of [['startRecord','start'],['stopRecord','stop'],['addNote','note']])elements.get(id).dataset.action=action;
 const groups=Object.fromEntries(PARTS.map(id=>{const group=new Element('g',doc);group.id=id;return [id,group];}));
 const svg={querySelector:selector=>groups[selector.slice(1)]};
 const storage=new Map([['dexstation.session.options',JSON.stringify(saved)]]);
 const localStorage={getItem:key=>storage.get(key)??null,setItem:(key,value)=>storage.set(key,String(value))};
 const config={managed:true,defaults:{task:'empty',workbench:'bench',backend:'sapien',source:'ros2',motion_profile:'auto',retarget:'manus_anatomical',replay:null},
  tasks:tasks??[{id:'empty',title:'Empty table'}],physical_workbench:physicalWorkbench,workbenches:workbenches??[{id:'bench',title:'Workbench A',modes:['simulation','real_robot']}],backends:[
   {name:'sapien',available:true,modes:['simulation']},{name:'real',available:true,modes:['real_robot']}],sources:catalog,replay_files:['/saved/replay.json'],motion_profiles:['auto','station'],
  retarget_methods:['manus_anatomical'],signal_sources:[{value:'teleop',label:'Teleop'}],modes:[{id:'real_robot',label:'Real robot',enabled:true}],mode:'real_robot',sources_by_mode:sourcesByMode,source_requirements:sourceRequirements};
 const browser={elements,requests,groups,storage,tones,row,optionsRead:()=>optionsRead};
 const dependencies={...presentation,createAnnouncer,gloveRecordingCues,armInputAnnouncements,sessionControlState,sessionStopControls,modeTabs,inputLight,PART_COLORS,conceptPanel,configureTaskSelection,CLIENT_HEADER,
  operatorVideo:()=>({stats:{},connect(){},stop(){}}),cameraBindings:()=>({update(){}}),realCamera:()=>({update(){}}),auxiliaryPanel:()=>({stats:{},setSession(){},stop(){}}),
  teleopTable:()=>()=>{},taskCells:()=>({update:async()=>{},sessionOptions:async()=>{optionsRead++;return {autopilot_tasks:'/browser/tasks.json'};}}),
  loadConcept:async panel=>panel.mount(svg)};
 class AudioContext {
  destination={};currentTime=0;
  resume(){return Promise.resolve();}
  createOscillator(){return {frequency:{},connect(){},start(){tones.push(true);},stop(){}};}
  createGain(){return {gain:{},connect(){}};}
 }
 const globals={document:doc,window:{localStorage,AudioContext},localStorage,location:new URL('http://console.test/'),history:{replaceState(){}},
  ResizeObserver:class{observe(){}},MutationObserver:class{observe(){}},EventSource:class{constructor(){browser.events=this;}},
  fetch:async(path,options)=>{
   const body=options?.body?JSON.parse(options.body):undefined;requests.push({path,body});
   let value;
   if(path==='/api/v1/config')value=config;
   else if(['/api/v1/snapshots','/api/v1/episodes'].includes(path))value=[];
   else if(path==='/api/v1/status')value=state;
   else if(path==='/api/v1/session/start'){state={...state,session_state:'running',source:body.source,session_options:body};value={state};}
   else if(path==='/api/v1/action')value={accepted:true};
   else if(path==='/api/v1/session/stop')value=await stopReply;
   else if(path==='/api/v1/real/halt')value={writer:'signal_sent',hands:'halted'};
   else if(path==='/api/v1/real/estop')value={writer:'signal_sent',hands:'halted',arms:{left:{power_state:'off',error_code:0}}};
   else throw Error(`Unexpected page request: ${path}`);
   return {ok:true,json:async()=>value};
  }};
 const originals=new Map(Object.keys(globals).map(key=>[key,Object.getOwnPropertyDescriptor(globalThis,key)]));
 Object.assign(globalThis,globals);
 const id=++serial;globalThis.inlineConsoleRuns??=new Map();globalThis.inlineConsoleRuns.set(id,dependencies);
 const source=inline.replace(/^import\s*\{([^}]+)\}\s*from\s*'[^']+';/gm,(_,names)=>{
  const exports=names.split(',').map(name=>name.trim());for(const name of exports)assert(name in dependencies,`Missing test import: ${name}`);
  const stub=exports.map(name=>`export const ${name}=globalThis.inlineConsoleRuns.get(${id}).${name};`).join('\n');
  return `import {${names}} from 'data:text/javascript;base64,${Buffer.from(stub).toString('base64')}';`;
 });
 browser.close=()=>{globalThis.inlineConsoleRuns.delete(id);for(const [key,descriptor] of originals){if(descriptor)Object.defineProperty(globalThis,key,descriptor);else delete globalThis[key];}};
 try{await import('data:text/javascript;base64,'+Buffer.from(source+`\n//# sourceURL=inline-console-${id}.mjs`).toString('base64'));return browser;}catch(error){browser.close();throw error;}
}
const settle=()=>new Promise(resolve=>setImmediate(resolve));
const values=browser=>browser.elements.get('source').options.map(option=>option.value);

// The original undeclared/block-scoped helper must fail through the real click,
// not an extracted api() function with a fake selectedSessionOptions injected.
test('complete inline module: an idle part click reads selected options and starts before part.set',async()=>{
 const browser=await openConsole();try{
  await browser.events.onopen();browser.groups.left_arm.click();await settle();
  assert.equal(browser.elements.get('message').textContent,'','page reported an exception during the part click');
  assert.equal(browser.optionsRead(),1);
  const writes=browser.requests.filter(request=>request.body!==undefined);
  assert.deepEqual(writes.map(request=>request.path),['/api/v1/session/start','/api/v1/action']);
  assert.equal(writes[0].body.source,'ros2');assert.equal(writes[0].body.autopilot_tasks,'/browser/tasks.json');
  assert.deepEqual(writes[1].body,{action:'part.set',params:{part:'left_arm',on:true}});
 }finally{browser.close();}
});

test('Input has no blank or stale saved option, including missing session metadata',async()=>{
 for(const source of [null,'','retired_source']){
  const browser=await openConsole({saved:{source}});try{
   assert.deepEqual(values(browser),catalog);assert.equal(browser.elements.get('source').value,'ros2');
   await browser.events.onopen();
   browser.events.onmessage({data:JSON.stringify({...idle(),session_state:'running',source:'ik_autopilot'})});await settle();
   assert.deepEqual(values(browser),catalog);assert.equal(browser.elements.get('source').value,'ik_autopilot');
   assert.equal(browser.elements.get('message').textContent,'');
  }finally{browser.close();}
 }
});

test('Input uses the reported running source when accepted options have not arrived',async()=>{
 const browser=await openConsole();try{
  await browser.events.onopen();
  browser.events.onmessage({data:JSON.stringify({...idle(),session_state:'running',source:'ik_autopilot'})});await settle();
  assert.equal(browser.elements.get('source').value,'ik_autopilot');assert.deepEqual(values(browser),catalog);
  assert.equal(browser.elements.get('source').disabled,true);
 }finally{browser.close();}
});

test('running Input outside the catalog shows its exact identifier only during that session',async()=>{
 const state={...idle(),mode:'simulation',session_state:'running',source:'custom_live',session_options:{source:'custom_live',task:'empty',backend:'sapien',retarget:'manus_anatomical',motion_profile:'auto'}};
 const browser=await openConsole({saved:{source:'udp'},state});try{
  await browser.events.onopen();const select=browser.elements.get('source');
  assert.equal(select.value,'custom_live');assert.equal(select.disabled,true);assert(!values(browser).includes(''));
  assert.equal(select.options.find(option=>option.value==='custom_live').textContent,'custom_live');
  browser.events.onmessage({data:JSON.stringify({...idle(),session_state:'stopped',source:'custom_live'})});await settle();
  assert.equal(select.value,'udp');assert.equal(select.disabled,false);assert.deepEqual(values(browser),catalog);
 }finally{browser.close();}
});

test('real Input filters saved autopilot and mode switches rebuild the actual select',async()=>{
 const allowed=['ros2','replay','udp'];
 const browser=await openConsole({saved:{source:'ik_autopilot'},sourcesByMode:{simulation:catalog,real_robot:allowed}});
 try{
  await browser.events.onopen();const select=browser.elements.get('source');
  assert.deepEqual(values(browser),allowed);assert.equal(select.value,'ros2');
  browser.events.onmessage({data:JSON.stringify({...idle(),mode:'simulation'})});await settle();
  assert.deepEqual(values(browser),catalog);
  select.value='ik_autopilot';
  browser.events.onmessage({data:JSON.stringify(idle())});await settle();
  assert.deepEqual(values(browser),allowed);assert.equal(select.value,'ros2');
  await select.onchange();assert.deepEqual(values(browser),allowed);
  await browser.elements.get('sessionForm').onsubmit({preventDefault(){}});await settle();
  assert.equal(browser.requests.find(row=>row.path==='/api/v1/session/start').body.source,'ros2');
 }finally{browser.close();}
});

test('real Stop dispatches halt first and keeps the stop button enabled for e-stop while session stop waits',async()=>{
 let finishStop;
 const stopReply=new Promise(resolve=>{finishStop=resolve;});
 const state={...idle(),session_state:'running',session_id:'real-one'};
 const browser=await openConsole({state,stopReply});
 try {
  await browser.events.onopen();
  const stop=browser.elements.get('endSession');
  const stopping=stop.click();
  browser.events.onmessage({data:JSON.stringify({...state,session_state:'stopping'})});
  assert.equal(stop.disabled,false);
  assert.notEqual(stop.getAttribute('aria-label'),'急停');
  assert.equal(stop.classList.contains('estop'),true);
  await stop.click();
  assert.equal(browser.elements.get('realStopBanner'),undefined);
  assert.equal(browser.tones.length,0);
  const cues=browser.tones.length;
  await stop.click();
  assert.equal(browser.tones.length,cues);
  const writes=browser.requests.filter(request=>request.body!==undefined);
  assert.deepEqual(writes.map(request=>request.path),
    ['/api/v1/real/halt','/api/v1/session/stop','/api/v1/real/estop','/api/v1/real/estop']);
  assert.ok(writes[0].body.clicked_wall_ms>0);
  assert.ok(writes[2].body.clicked_wall_ms>=writes[0].body.clicked_wall_ms);
  finishStop({});await stopping;
  browser.events.onmessage({data:JSON.stringify({...state,session_state:'stopped'})});
  assert.equal(stop.disabled,true);
 } finally {finishStop({});browser.close();}
});

test('simulation Stop only sends the normal session stop',async()=>{
 const browser=await openConsole({state:{...idle(),mode:'simulation',session_state:'running'},stopReply:{}});
 try {
  await browser.events.onopen();
  await browser.elements.get('endSession').click();
  assert.deepEqual(browser.requests.filter(request=>request.body!==undefined).map(row=>row.path),
    ['/api/v1/session/stop']);
  assert.equal(browser.tones.length,0);
 } finally {browser.close();}
});

test('Workbench and backend options follow the mode and the selected workbench is sent',async()=>{
 const browser=await openConsole({saved:{workbench:'real_bench'},workbenches:[
  {id:'bench',title:'Workbench A',modes:['simulation','real_robot']},
  {id:'real_bench',title:'Workbench B',modes:['real_robot']}
 ]});
 try{
  const workbench=browser.elements.get('workbench'),backend=browser.elements.get('backend');
  assert.match(html,/<label>Workbench<select id="workbench"><\/select><\/label>\s*<label>Task<select/);
  assert.deepEqual(workbench.options.map(o=>o.value),['bench','real_bench']);
  assert.equal(workbench.value,'real_bench');
  assert.deepEqual(backend.options.map(o=>o.value),['real']);
  browser.elements.get('sessionForm').onsubmit({preventDefault(){}});
  await settle();
  const start=browser.requests.find(({path})=>path==='/api/v1/session/start');
  assert.equal(start.body.workbench,'real_bench');
  assert.equal(start.body.backend,'real');
  browser.events.onmessage({data:JSON.stringify({...idle(),mode:'simulation'})});await settle();
  assert.deepEqual(workbench.options.map(o=>o.value),['bench']);
  assert.equal(workbench.value,'bench');
  assert.deepEqual(backend.options.map(o=>o.value),['sapien']);
 }finally{browser.close();}
});


test('Real mode lists station presets and tasks that support their ancestors',async()=>{
 const browser=await openConsole({saved:{workbench:'preset',task:'vendor_task'},physicalWorkbench:'station',workbenches:[
  {id:'vendor',title:'Vendor',modes:['simulation','real_robot'],ancestors:[]},
  {id:'station',title:'Station',modes:['simulation','real_robot'],ancestors:['vendor']},
  {id:'preset',title:'Station preset',modes:['real_robot'],ancestors:['station','vendor']},
  {id:'unrelated',title:'Unrelated',modes:['simulation','real_robot'],ancestors:[]}
 ],tasks:[
  {id:'empty',title:'Empty',workbenches:[]},
  {id:'vendor_task',title:'Vendor task',workbenches:['vendor']},
  {id:'other_task',title:'Other task',workbenches:['unrelated']}
 ]});
 try{
  assert.deepEqual(browser.elements.get('workbench').options.map(o=>o.value),['station','preset']);
  assert.equal(browser.elements.get('workbench').value,'preset');
  assert.deepEqual(browser.elements.get('task').options.map(o=>o.value),['empty','vendor_task']);
  assert.equal(browser.elements.get('task').value,'vendor_task');
 }finally{browser.close();}
});


test('Sound lives in the session header and persists after the legacy migration', async()=>{
 const browser=await openConsole();
 try {
  assert.match(html,/<div class="session-actions">[\s\S]*?id="sound"[^>]*data-tooltip="Sound"[^>]*aria-pressed="true"/);
  assert.doesNotMatch(html, /id="gloveSound"|id="sound"[^>]*\btitle=/);
  const toggle=browser.elements.get('sound');
  assert.equal(toggle.getAttribute('aria-pressed'),'true');
  toggle.click();assert.equal(toggle.getAttribute('aria-pressed'),'false');
  assert.equal(browser.storage.get('collection.sound'),'off');
 } finally {browser.close();}
});


test('Input requirements follow the selected bench and preserve the saved source',async()=>{
 const browser=await openConsole({state:{...idle(),mode:'simulation'},saved:{source:'ik_autopilot',workbench:'vendor'},
  workbenches:[
   {id:'vendor',title:'Vendor',modes:['simulation'],ancestors:[]},
   {id:'station',title:'Station',modes:['simulation'],ancestors:['vendor']},
   {id:'preset',title:'Preset',modes:['simulation'],ancestors:['station','vendor']}
  ],
  sourcesByMode:{simulation:catalog,real_robot:['ros2','replay','udp']},
  sourceRequirements:{ik_autopilot:{workbench:['station']}}
 });
 try{
  await browser.events.onopen();
  const bench=browser.elements.get('workbench'),input=browser.elements.get('source');
  function select(workbench){
   bench.value=workbench;
   for(const listener of browser.row.listeners.change)listener({target:bench});
  }
  assert.deepEqual(input.options.map(option=>option.value),['ros2','replay','udp']);
  assert.equal(input.value,'ros2');
  select('preset');
  assert.deepEqual(input.options.map(option=>option.value),catalog);
  assert.equal(input.value,'ik_autopilot');
  select('station');
  assert.equal(input.value,'ik_autopilot');
  select('vendor');
  assert.deepEqual(input.options.map(option=>option.value),['ros2','replay','udp']);
  browser.elements.get('sessionForm').onsubmit({preventDefault(){}});
  await settle();
  const start=browser.requests.find(({path})=>path==='/api/v1/session/start');
  assert.equal(start.body.workbench,'vendor');
  assert.equal(start.body.source,'ros2');
 }finally{browser.close();}
});
