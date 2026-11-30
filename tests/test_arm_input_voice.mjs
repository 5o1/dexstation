import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import test from 'node:test';
import {armInputAnnouncements, sessionStopControls} from '../src/dexstation/server/web/session-controls.mjs';

const html = readFileSync(new URL('../src/dexstation/server/web/index.html', import.meta.url), 'utf8');

test('arm speech follows independent availability transitions and carries no reason', () => {
 assert.doesNotMatch(html, /armInputBanner/);
 const heard = [];
 const update = armInputAnnouncements((...cue) => heard.push(cue));
 const state = {session_id:'run',source:'ros2',session_state:'starting',
  arm_input:{left:{available:false},right:{available:true}}};
 update(state);assert.deepEqual(heard,[]);
 state.arm_input.left.available=true;update(state);
 state.arm_input.left.available=false;update(state);
 for(const reason of ['no CAN data','no fresh arm message','LinkerTA status stale']){
  state.arm_input.left.reason=reason;update(state);
 }
 state.arm_input.right.available=false;update(state);
 state.arm_input.left.available=true;update(state);
 state.arm_input.left.available=false;update(state);
 update({...state,source:'replay'});
 assert.deepEqual(heard,[['Left arm input lost','warning'],['Right arm input lost','warning'],
  ['Left arm input lost','warning']]);
});

test('stop speech is limited to final L2 failures and deduplicates HTTP and status', async()=>{
 const heard=[], responses=[
  {writer:'signal_sent'}, {writer:'signal_sent',arms:{left:{power_state:'off'},right:{state:'no_sdk_object'}}}
 ];
 const controls=sessionStopControls({request:async()=>responses.shift(),stop(){},button(){},now:()=>0,
  unlock(){},speak:(...cue)=>heard.push(cue)});
 const state={mode:'real_robot',session_id:'run',session_state:'running'};
 await controls.click(state,true);await controls.click(state,true);
 controls.update({...state,real_stop:{estop:{writer:'signal_sent'}}},true);
 assert.deepEqual(heard,[]);
 const failed={...state,real_stop:{estop:{arms:{left:{power_state:null},right:{power_state:'on'}}}}};
 controls.update(failed,true);controls.update(failed,true);
 controls.update({...state,session_id:'another',real_stop:{estop:{error_code:'request_failed'}}},true);
 assert.deepEqual(heard,[['Left arm power-off failed','error'],['Right arm power-off failed','error'],
  ['E-stop request failed','error']]);
});
