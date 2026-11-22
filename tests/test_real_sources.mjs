import assert from 'node:assert/strict';
import test from 'node:test';
import {sessionControlState} from '../src/dexstation/server/web/session-controls.mjs';

const catalog={sources:['ros2','replay','udp','ik_autopilot'],defaults:{source:'ik_autopilot'},
 sources_by_mode:{simulation:['ros2','replay','udp','ik_autopilot'],real_robot:['ros2','replay','udp']}};

test('real Input options exclude autopilot and saved disallowed choices fall back',()=>{
 const choices={source:'ik_autopilot',task:'empty'};
 const state=sessionControlState({mode:'real_robot',session_state:'stopped'},choices,catalog);
 assert.deepEqual(state.sources,['ros2','replay','udp']);
 assert.equal(state.values.source,'ros2');
 assert.equal(choices.source,'ik_autopilot');
 assert.equal(sessionControlState({mode:'real_robot'},choices,{...catalog,defaults:{source:'replay'}}).values.source,'ros2');
 assert.equal(sessionControlState({mode:'real_robot'}, {source:'replay'},catalog).values.source,'replay');
});

test('simulation Input options retain autopilot and restore the operator choice',()=>{
 const state=sessionControlState({mode:'simulation'}, {source:'ik_autopilot'},catalog);
 assert.deepEqual(state.sources,catalog.sources);
 assert.equal(state.values.source,'ik_autopilot');
 const reloaded={...catalog,mode:'real_robot',sources:catalog.sources_by_mode.real_robot};
 assert.equal(sessionControlState({}, {source:'ik_autopilot'},reloaded).values.source,'ros2');
 assert.deepEqual(sessionControlState({mode:'simulation'}, {},reloaded).sources,catalog.sources);
});
