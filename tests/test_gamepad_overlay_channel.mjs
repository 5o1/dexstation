// The Gamepad signals cell must forward the task's named gamepad channel to its renderer frame.
import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {mount, GAMEPAD_CHANNEL} from '../src/dexstation/task_plugins/xbox_gamepad_v3_4/web/gamepad-overlay.mjs';
import {LAYOUT_ID, LAYOUT_V2_ID, validateCanonicalFrame} from '../src/dexstation/task_plugins/xbox_gamepad_v3_4/web/canonical_adapter.mjs';

const task = JSON.parse(readFileSync(new URL('../src/dexstation/task_plugins/xbox_gamepad_v3_4/data/task.json', import.meta.url)));

test('cell reads the observation the task declares as its gamepad channel', () => {
  const declared = task.observations.filter(o => o.kind === 'gamepad_sdl3_core_v1').map(o => o.name);
  assert.deepEqual(declared, [GAMEPAD_CHANNEL]);
});

test('runtime-scene v2 status reaches the iframe renderer with its declaration', async t => {
  const posted = [];
  const frame = {style:{}, attributes:{}, setAttribute(name, value){this.attributes[name] = String(value);}, contentWindow:{postMessage:(data, origin) => posted.push({data, origin})}};
  const pane = {hidden:true};
  const root = {style:{}, append(){}, ownerDocument:{createElement:() => frame}, getRootNode:() => ({host:pane})};
  let listener;
  const values = Array.from({length:32}, (_, i) => i === 0 ? 0.25 : Number(i === 6));
  const available_mask = Array.from({length:32}, (_, i) => i < 21);
  const channel = {layout_id:LAYOUT_V2_ID, device_id:7, values, available_mask};
  const status = {task:{channels:{[GAMEPAD_CHANNEL]:channel}}};
  mount(root, {status:() => status, subscribe:fn => {listener = fn;}});
  assert.equal(frame.attributes['aria-label'], 'Gamepad signals');
  assert.equal(Object.hasOwn(frame, 'title'), false);
  listener(status.task);
  assert.equal(posted.length, 0);
  pane.hidden = false;
  listener(status.task);
  assert.equal(posted.length, 1);
  assert.deepEqual(posted[0].data, {type:'task-signals', ...channel, task_mask:Array(32).fill(false)});

  let onMessage, rendered;
  const adapterUrl = new URL('../src/dexstation/task_plugins/xbox_gamepad_v3_4/web/canonical_adapter.mjs', import.meta.url);
  const html = readFileSync(new URL('gamepad-overlay.html', adapterUrl), 'utf8');
  const script = html.match(/<script type="module">([\s\S]*?)<\/script>/)[1]
    .replace('./canonical_adapter.mjs', adapterUrl.href);
  globalThis.parent = frame.contentWindow;
  globalThis.location = {origin:posted[0].origin, search:'?source=canonical'};
  globalThis.document = {documentElement:{dataset:{}}, getElementById:() => null, querySelectorAll:() => []};
  globalThis.requestAnimationFrame = fn => fn();
  globalThis.window = {
    addEventListener: (_, listener) => {onMessage = listener;},
    OverlayInput: {createGamepadSource() {}},
    OverlayApp: {init() {window.OverlayInput.createGamepadSource({onState:state => {rendered = state;}}).start();}},
  };
  t.after(() => {
    for (const key of ['parent', 'location', 'document', 'requestAnimationFrame', 'window']) delete globalThis[key];
  });
  await import('data:text/javascript,' + encodeURIComponent(script));
  onMessage({origin:location.origin, source:parent, data:posted[0].data});
  assert.equal(document.documentElement.dataset.layoutId, LAYOUT_V2_ID);
  assert.equal(rendered.A, 1);
  assert.equal(rendered.LX, 0.25);

  const fractional = {...posted[0].data, values:values.map((value, i) => i === 6 ? 0.6 : value)};
  assert.throws(() => validateCanonicalFrame(fractional), /Digital channel south must be 0 or 1/);
  assert.equal(validateCanonicalFrame({...fractional, layout_id:LAYOUT_ID}).values[6], 0.6);
  assert.throws(() => validateCanonicalFrame({...fractional, layout_id:'unknown'}), /Unsupported gamepad layout_id/);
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
