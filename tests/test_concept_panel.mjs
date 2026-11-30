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
state.takeover.left={state:'waiting',master_input:{available:false,reason:'CAN unavailable'}};
assert.equal(partStates(state).left_arm,'disconnected');
state.takeover.left.master_input.available=true;assert.equal(partStates(state).left_arm,'off');
state.input_health.left_arm={age_s:.3};assert.equal(partStates(state).left_arm,'disconnected');
state.input_health.right_hand={age_s:.3};assert.equal(partStates(state).right_hand,'disconnected');
assert.equal(partStates(state).left_hand,'following');
state.takeover.left.hand_release=false;assert.equal(partStates(state).left_hand,'matching');
state.input_health.left_hand={age_s:null};assert.equal(partStates(state).left_hand,'disconnected');
// A failed retarget process affects only the two hand command lights.
const failed=status();failed.input_chain={state:'degraded',components:{retarget:{state:'failed',error:'exited 2'},linkerta:{state:'ready'}}};
assert.deepEqual(PARTS.map(p=>inputLight(failed,p)),['following','following','error','error']);
failed.input_chain.components.retarget.state='ready';failed.input_health.right_hand={age_s:.5};
assert.deepEqual(PARTS.map(p=>inputLight(failed,p)),['following','following','following','matching']);
failed.input_chain.components.linkerta.state='exited';assert.equal(inputLight(failed,'left_arm'),'error');

function group(id){return {id,dataset:{},style:{},attrs:{},listeners:{},setAttribute(k,v){this.attrs[k]=v;},addEventListener(k,v){this.listeners[k]=v;}};}
const groups=Object.fromEntries(PARTS.map(p=>[p,group(p)])),root={replaceChildren(svg){this.svg=svg;}},svg={querySelector:id=>groups[id.slice(1)]};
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
assert.match(html,/id="takeoverLabels"/);assert.match(html,/id="taskBanner"/);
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
const recording=vm.runInNewContext(html.slice(html.indexOf('function showGloveRecording('),html.indexOf("let snapshotSignature="))+';showGloveRecording',{$:el,gloveAudio:{update(){}},placeGloveGuide(){}});
const gloveState={session_state:'running',source:'ros2',glove_health:{left:{state:'starting'},right:{state:'ready'}}};
recording(gloveState);assert.equal(el('gloveStart').disabled,false);
el('gloveHand').value='left';recording(gloveState);assert.equal(el('gloveStart').disabled,true);
gloveState.glove_health.left.state='ready';recording(gloveState);assert.equal(el('gloveStart').disabled,false);
recording({...gloveState,session_state:'stopped'});assert.equal(el('gloveStart').disabled,true);
recording({...gloveState,source:'udp'});assert.equal(el('gloveStart').disabled,true);
recording({...gloveState,glove_recording:{phase:'countdown'}});assert.equal(el('gloveStart').disabled,true);
{
 const {realStopText}=await import('../src/dexstation/server/web/session-controls.mjs');
 assert.equal(realStopText('halt',{writer:'signal_sent',hands:'halted'}),'停住');
 assert.equal(realStopText('estop',{writer:'signal_sent',hands:'halted',arms:{left:{power_state:'off',error_code:0},right:{state:'no_sdk_object'}}}),'急停 · 左臂已断电');
 assert.equal(realStopText('estop',{arms:{left:{power_state:'on',error_code:-19}}}),'急停 · 左臂未断电');
 assert.equal(realStopText('estop',{error_code:'request_failed'}),'急停未送达');
 assert.equal(realStopText('estop',{arms:{left:{state:'halted'}}}),'急停');
}
