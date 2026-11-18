import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';
import test from 'node:test';

const html = readFileSync(new URL('../src/dexstation/server/web/index.html', import.meta.url), 'utf8');

test('missing arm input is spoken on change only and never drawn over CAM 3', () => {
 assert.doesNotMatch(html, /armInputBanner/);
 const source = html.slice(html.indexOf('function armInputCue('), html.indexOf('function show(state)'));
 const heard = [];
 const ctx = {gloveAudio: {speak: text => heard.push(text)}};
 vm.createContext(ctx); vm.runInContext(source, ctx);
 const state = {source: 'ros2', session_state: 'running', arm_input: {left: {available: false, reason: 'can9 down'}, right: {available: true}}};
 const speak = s => vm.runInContext('speakArmInput', ctx)(s);
 speak(state); speak(state);
 assert.deepEqual(heard, ['LEFT ARM INPUT: no CAN data (can9 down)']);
 state.arm_input.left.reason = 'no reply from left J4 for 0.30 s'; speak(state);
 state.arm_input.left.reason = 'no reply from left J4 for 0.80 s'; speak(state);  // only the seconds changed
 assert.equal(heard.length, 2);
 state.arm_input.left.available = true; speak(state);
 state.arm_input.left.available = false; speak(state);  // a new disconnection is spoken again
 assert.equal(heard.length, 3);
 speak({...state, source: 'replay'});
 assert.equal(heard.length, 3);
});
