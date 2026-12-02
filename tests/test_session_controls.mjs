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

test('clock choices follow the declarations and allow overrides per source',()=>{
 const catalog={
  mode:'simulation',
  sources:['pilot','remote'],
  sources_by_mode:{simulation:['pilot','remote'],real_robot:['remote']},
  session_option_declarations:{clock:{modes:['simulation'],values:['lockstep','realtime']}},
  source_defaults:{pilot:{clock:'lockstep'},remote:{clock:'realtime'}},
 };
 const choices={source:'remote',clockBySource:{pilot:'realtime'}};
 const stopped=sessionControlState({session_state:'stopped'},choices,catalog);
 assert.deepEqual(stopped.clockChoices,['lockstep','realtime']);
 assert.equal(stopped.values.clock,'realtime');
 assert.equal(sessionControlState({}, {source:'pilot'},catalog).values.clock,'lockstep');
 assert.equal(sessionControlState({}, {...choices,source:'pilot'},catalog).values.clock,'realtime');
 assert.equal(sessionControlState({session_state:'running',session_options:{source:'pilot',clock:'lockstep'}},choices,catalog).values.clock,'lockstep');
 assert.equal(sessionControlState({mode:'real_robot'},choices,catalog).clockChoices,undefined);
});
