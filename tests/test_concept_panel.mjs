import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';
import {PARTS,channelFresh,partStates,inputLight} from '../src/dexstation/server/web/concept/input-states.mjs';
import {conceptPanel,loadConcept} from '../src/dexstation/server/web/concept/panel.mjs';

const ready={age_s:.01,warning:false};
const status=()=>({session_state:'running',source:'ros2',input_health:Object.fromEntries(PARTS.map(p=>[p,{...ready}])),takeover:{left:{state:'following'},right:{state:'hold'}}});
const state=status();
assert.deepEqual(partStates(state),{left_arm:'following',right_arm:'matching',left_hand:'following',right_hand:'following'});
for(const source of ['replay','ik_autopilot',undefined])assert(Object.values(partStates({...state,source})).every(v=>v==='off'));
for(const session_state of ['idle','stopping','stopped','failed'])assert(Object.values(partStates({...state,session_state})).every(v=>v==='off'));
assert.equal(partStates({...state,source:'udp'}).left_hand,'following');
assert.equal(channelFresh({age_s:.25}),true);assert.equal(channelFresh({age_s:.25001}),false);
for(const health of [undefined,{age_s:null},{age_s:NaN},{age_s:Infinity},{age_s:-1},{age_s:0,warning:true}])assert.equal(channelFresh(health),false);
assert.deepEqual(partStates({session_state:'starting',source:'udp'}),Object.fromEntries(PARTS.map(p=>[p,'waiting'])));
state.takeover.left={state:'waiting',master_input:{available:false,reason:'no_valid_master_input'}};
assert.equal(partStates(state).left_arm,'waiting');
state.takeover.left.master_input.available=true;assert.equal(partStates(state).left_arm,'off');
state.input_health.left_arm={age_s:.3};assert.equal(partStates(state).left_arm,'waiting');
state.input_health.right_hand={age_s:.3};assert.equal(partStates(state).right_hand,'waiting');
assert.equal(partStates(state).left_hand,'following');
state.takeover.left.hand_release=false;assert.equal(partStates(state).left_hand,'matching');
state.input_health.left_hand={age_s:null};assert.equal(partStates(state).left_hand,'waiting');
// A failed retarget process affects only the two hand command lights.
const failed=status();failed.input_chain={state:'degraded',components:{retarget:{state:'failed',error:'exited 2'},linkerta:{state:'ready'}}};
assert.deepEqual(PARTS.map(p=>inputLight(failed,p)),['following','following','error','error']);
failed.input_chain.components.retarget.state='ready';failed.input_health.right_hand={age_s:.5};
assert.deepEqual(PARTS.map(p=>inputLight(failed,p)),['following','following','following','matching']);
failed.input_chain.components.linkerta.state='exited';assert.equal(inputLight(failed,'left_arm'),'error');

function group(id){return {id,dataset:{},style:{},attrs:{},listeners:{},setAttribute(k,v){this.attrs[k]=v;},addEventListener(k,v){this.listeners[k]=v;}};}
const document={createElement:tag=>({...group(),tag,style:{setProperty(){}},replaceChildren(...nodes){this.children=nodes;}})};
const groups=Object.fromEntries(PARTS.map(p=>[p,group(p)])),root={ownerDocument:document,replaceChildren(svg){this.svg=svg;}},svg={querySelector:id=>groups[id.slice(1)]};
const calls=[],panel=conceptPanel(root,{action:(name,value)=>calls.push([name,value])});
panel.update(status());
await loadConcept(panel,{fetchFile:async url=>{assert.equal(url,'/concept/bench.svg');return {ok:true,text:async()=>'<svg/>'};},parse:()=>svg});
assert.equal(root.svg,svg);
for(const part of PARTS){
 const g=groups[part];assert.equal(g.attrs.role,'button');assert.equal(g.attrs['aria-label'],part.replace('_',' '));
 assert.equal(g.style.cursor,'default');assert.equal(g.attrs['aria-pressed'],'false');
 const before=JSON.stringify([g.attrs,g.style,g.dataset]);
 g.listeners.click();g.listeners.keydown({key:'Enter',preventDefault(){}});
 assert.equal(JSON.stringify([g.attrs,g.style,g.dataset]),before);assert.equal(calls.length,0);
 assert.equal(g.attrs.title,undefined);
}
// A future real-robot host must explicitly enable the dispatch hook; feedback
// signal_source=real_robot alone cannot enable it in simulation.
panel.update({...status(),signal_source:'real_robot'});groups.left_arm.listeners.click();assert.equal(calls.length,0);
const future=conceptPanel(root,{action:(name,value)=>calls.push([name,value])});
future.mount(svg);future.update({...status(),mode:'real_robot',capabilities:{'parts.sync':true}});groups.right_hand.listeners.click();
assert.deepEqual(calls,[['part.set',{part:'right_hand',on:true}]]);
future.update({...status(),capabilities:{'parts.sync':true},parts:{right_hand:{state:'matching'}}});assert.equal(groups.right_hand.attrs['aria-pressed'],'true');
future.update(status());groups.right_hand.listeners.click();assert.equal(calls.length,1);
for(const state of ['error','disconnected','off']){calls.length=0;future.update({...status(),mode:'real_robot',capabilities:{'parts.sync':true},parts:{left_arm:{state}}});groups.left_arm.listeners.click();assert.deepEqual(calls,[['part.set',{part:'left_arm',on:true}]]);}
for(const state of ['matching','following']){calls.length=0;future.update({...status(),mode:'real_robot',capabilities:{'parts.sync':true},parts:{left_arm:{state}}});groups.left_arm.listeners.click();assert.deepEqual(calls,[['part.set',{part:'left_arm',on:false}]]);}
const html=readFileSync(new URL('../src/dexstation/server/web/index.html',import.meta.url),'utf8');
assert.doesNotMatch(html,/takeoverBanner|armInputBanner|showArmInput|showTakeover|takeoverView/);
assert.match(html,/id="signalTile" data-core-pane="arm_takeover"/);
assert.match(html,/id="takeoverLabels"/);assert.doesNotMatch(html,/taskBanner|mainPrompts/);
const initSource=html.slice(html.indexOf('const concept=conceptPanel'),html.indexOf('loadConcept(concept)'));
const initCalls=[];
const lastState={session_state:'running'};
const initRoot={ownerDocument:document,replaceChildren(...nodes){this.children=nodes;}};
const initialized=vm.runInNewContext(initSource+'concept',{
 conceptPanel,$:()=>initRoot,lastState,selectedSessionOptions:async()=>({task:'selected',workbench:'bench',source:'udp'}),action:fn=>fn(),announcer:{unlock(){},speak:text=>initCalls.push(text)},
 api:async (path,body)=>{
  initCalls.push([path,JSON.parse(JSON.stringify(body))]);
  assert.equal(initRoot.children[2].disabled,true);
  assert.equal(initRoot.children[3].disabled,false);
  return {state:'reply'};
 },
 show:state=>initCalls.push(state)
});
initialized.mount(svg);
const [art,...controls]=initRoot.children;
assert.equal(art,svg);
const key=controls.pop();
assert.equal(controls.length,6);
const expected=[
 ['arms','both','Raise both arms forward'],['arms','left','Raise left arm forward'],['arms','right','Raise right arm forward'],
 ['hands','both','Open both hands'],['hands','left','Open left hand'],['hands','right','Open right hand']
];
for(const [i,button] of controls.entries()){
 const [kind,side,name]=expected[i];
 assert.equal(button.tag,'button');
 assert.equal(button.className,'icon-button');
 assert.equal(button.textContent??'','');
 assert.match(button.innerHTML,/^<svg[^>]*aria-hidden="true".*<path /);
 assert.doesNotMatch(button.innerHTML,/>[^<]+</);
 assert.match(button.innerHTML,/m7 11 5-4 5 4/);
 assert.equal(button.innerHTML.includes('M6 5'),side!=='right');
 assert.equal(button.innerHTML.includes('M18 5'),side!=='left');
 assert.equal(button.dataset.tooltip,name);
 assert.equal(button.attrs['aria-label'],name);
 assert.equal(button.dataset.initKind,kind);
 assert.equal(button.dataset.initSide,side);
 assert.equal(button.hidden,true);
}
for(let i=0;i<3;i++)assert.equal(controls[i].innerHTML,controls[i+3].innerHTML);
const caps={'arms.init':true,'hands.init':true};
initialized.update({capabilities:caps});
assert(controls.every(button=>!button.hidden && !button.disabled));
await controls[1].onclick();
assert.deepEqual(initCalls,['Initializing left arm',['/api/v1/arms/init',{side:'left'}],'reply']);
lastState.session_state='stopped';
await controls[1].onclick();
assert.deepEqual(initCalls.at(-2),['/api/v1/arms/init',{side:'left',session:{task:'selected',workbench:'bench',source:'udp'}}]);
initialized.update({capabilities:caps,parts:{left_hand:{state:'initializing'}},session_state:'running'});
assert.deepEqual(controls.map(button=>button.disabled),[false,false,false,false,true,false]);
assert.equal(groups.left_hand.attrs['aria-busy'],'true');
assert.equal(groups.left_hand.attrs['aria-label'],'left hand, initializing');
initialized.update({capabilities:caps,session_state:'stopped'});
assert(controls.every(button=>!button.disabled));
const shown=()=>key.children.filter(item=>!item.hidden).map(item=>item.textContent);
assert.deepEqual(shown(),['Off']);
initialized.update({parts:Object.fromEntries(PARTS.map(p=>[p,{state:'waiting'}]))});
assert.deepEqual(shown(),['Waiting']);
assert(PARTS.every(p=>groups[p].style.fill==='var(--wait)'));
initialized.update({mode:'real_robot',parts:{left_arm:{state:'error'},right_arm:{state:'disconnected'},
 left_hand:{state:'waiting'},right_hand:{state:'following'}}});
assert.deepEqual(shown(),['Fault','Waiting','Following']);
assert.equal(groups.left_arm.style.fill,'var(--err)');
assert.equal(groups.right_arm.style.fill,'var(--err)');
initialized.update({parts:Object.fromEntries(PARTS.map(p=>[p,{state:'following'}]))});
assert.deepEqual(shown(),['Following']);
const style=readFileSync(new URL('../src/dexstation/server/web/overlay/collection.css',import.meta.url),'utf8');
assert.match(style,/\[data-init-kind\]\{position:absolute;left:50%;top:50%/);
assert.match(style,/\[data-init-kind\][^}]*border-radius:50%/);
assert.match(style,/\[data-init-kind=hands\]\{top:17%/);
assert.match(style,/\[data-init-side=left\]\{left:max\(16px,calc\(50% - 41cqh\)\)/);
assert.match(style,/\[data-init-side=right\]\{left:min\(calc\(100% - 16px\),calc\(50% \+ 41cqh\)\)/);
assert.match(style,/\.part-legend\{position:absolute;bottom:6px;left:6px/);
const cam=html.slice(html.indexOf('<section class="view video-pane"'),html.indexOf('<div id="auxiliaryViews"'));
assert.match(cam,/<span class="pane-label">CAM 3<\/span>/);
assert.doesNotMatch(cam,/armInput|takeover|concept/);
assert.match(readFileSync(new URL('../src/dexstation/server/web/overlay/collection.css',import.meta.url),'utf8'),/#videoWorkspace\.recording>\.view:after\{content:'';position:absolute;inset:0;border:2px solid var\(--err\);pointer-events:none\}/);
assert.match(html,/<footer><div id="health"><\/div><div id="clamps"><\/div>/);
assert.match(html,/el\.textContent=`\$\{channel\}: \$\{c\.hz\.toFixed\(1\)\} Hz`/);
assert.match(html,/Age \$\{c\.age_s===null\?'Never received'/);
console.log('Concept panel: states, independent lights, file loading, inert simulation buttons and explicit future dispatch passed');

// Exercise the actual popover rule for each selected side, including the
// initially disabled button before any status has arrived.
assert.match(html,/id="gloveStart"[^>]*disabled/);
const elements={};
const el=id=>elements[id]??={value:'right',dataset:{},classList:{toggle(){}}};
const recording=vm.runInNewContext(html.slice(html.indexOf('function showGloveRecording('),html.indexOf("let snapshotSignature="))+';showGloveRecording',{$:el,announceGlove(){},placeGloveGuide(){}});
const gloveState={session_state:'running',source:'ros2',glove_health:{left:{state:'starting'},right:{state:'ready'}}};
recording(gloveState);assert.equal(el('gloveStart').disabled,false);
el('gloveHand').value='left';recording(gloveState);assert.equal(el('gloveStart').disabled,true);
gloveState.glove_health.left.state='ready';recording(gloveState);assert.equal(el('gloveStart').disabled,false);
recording({...gloveState,session_state:'stopped'});assert.equal(el('gloveStart').disabled,true);
recording({...gloveState,source:'udp'});assert.equal(el('gloveStart').disabled,true);
recording({...gloveState,glove_recording:{phase:'countdown'}});assert.equal(el('gloveStart').disabled,true);
{
 const {estopFailures}=await import('../src/dexstation/server/web/session-controls.mjs');
 assert.deepEqual(estopFailures({arms:{left:{power_state:'off'},right:{state:'no_sdk_object'}}}),[]);
 assert.deepEqual(estopFailures({arms:{left:{power_state:'on'},right:{power_state:null}}}),
   ['Left arm power-off failed','Right arm power-off failed']);
 assert.deepEqual(estopFailures({error_code:'request_failed'}),['E-stop request failed']);
}
