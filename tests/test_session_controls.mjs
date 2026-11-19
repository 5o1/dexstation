import assert from 'node:assert/strict';
import test from 'node:test';
import {sessionControlState} from '../src/dexstation/server/web/session-controls.mjs';

test('external starts and already-running pages display accepted settings without changing choices',()=>{
 const choices={source:'ros2',task:'empty',backend:'sapien',retarget:'browser-choice',autopilot_tasks:'/operator/set.json'};
 const before=structuredClone(choices);
 const options={source:'ik_autopilot',task:'xbox_gamepad_v3_4',backend:'sapien',retarget:'accepted',autopilot_tasks:'/remote/set.json',duration:125};
 for(const session_state of ['starting','running','stopping']){
  const bound=sessionControlState({session_state,session_options:options},choices);
  assert.deepEqual(bound.values,options);assert.equal(bound.disabled,true);
  assert.equal(bound.values.source,'ik_autopilot');assert.equal(bound.values.autopilot_tasks,'/remote/set.json');
  assert.deepEqual(choices,before);assert.deepEqual(options,bound.values);
 }
 // The same projection is used on the first status after opening a running page.
 assert.deepEqual(sessionControlState({session_state:'running',session_options:options},before).values,options);
 for(const session_state of ['idle','stopped','failed']){
  const restored=sessionControlState({session_state,session_options:null},choices);
  assert.deepEqual(restored.values,before);assert.equal(restored.disabled,false);
 }
 assert.notEqual(sessionControlState({session_state:'idle'},choices).values,choices);
});
