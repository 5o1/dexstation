// The Gamepad signals cell must forward the task's named gamepad channel to its renderer frame.
import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {mount, GAMEPAD_CHANNEL} from '../src/dexstation/task_plugins/xbox_gamepad_v3_4/web/gamepad-overlay.mjs';

const task = JSON.parse(readFileSync(new URL('../src/dexstation/task_plugins/xbox_gamepad_v3_4/data/task.json', import.meta.url)));

test('cell reads the observation the task declares as its gamepad channel', () => {
  const declared = task.observations.filter(o => o.kind === 'gamepad_sdl3_core_v1').map(o => o.name);
  assert.deepEqual(declared, [GAMEPAD_CHANNEL]);
});

test('runtime-scene status lights the overlay', () => {
  const posted = [];
  const frame = {style:{}, attributes:{}, setAttribute(name, value){this.attributes[name] = String(value);}, contentWindow:{postMessage:(data, origin) => posted.push({data, origin})}};
  const root = {style:{}, append(){}, ownerDocument:{createElement:() => frame}};
  let listener;
  const values = Array.from({length:32}, (_, i) => i === 0 ? 1 : 0), mask = Array(32).fill(true);
  const status = {task:{channels:{[GAMEPAD_CHANNEL]:{values, available_mask:mask, control_joint_positions:{}}}}};
  mount(root, {status:() => status, subscribe:fn => {listener = fn;}});
  assert.equal(frame.attributes['aria-label'], 'Gamepad signals');
  assert.equal(Object.hasOwn(frame, 'title'), false);
  listener(status.task);
  assert.equal(posted.length, 1);
  assert.equal(posted[0].data.type, 'task-signals');
  assert.deepEqual(posted[0].data.values, values);
  assert.deepEqual(posted[0].data.mask, mask);
});

test('no channel, no message', () => {
  const posted = [];
  const frame = {style:{}, attributes:{}, setAttribute(name, value){this.attributes[name] = String(value);}, contentWindow:{postMessage:data => posted.push(data)}};
  const root = {style:{}, append(){}, ownerDocument:{createElement:() => frame}};
  let listener;
  mount(root, {status:() => ({}), subscribe:fn => {listener = fn;}});
  assert.equal(frame.attributes['aria-label'], 'Gamepad signals');
  assert.equal(Object.hasOwn(frame, 'title'), false);
  listener({channels:{}});
  assert.equal(posted.length, 0);
});
