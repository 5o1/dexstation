import assert from 'node:assert/strict';
import test from 'node:test';
import {readFileSync} from 'node:fs';

const source = readFileSync(new URL('../src/dexstation/server/web/twin-panel.mjs', import.meta.url), 'utf8');
const {twinPanel} = await import('data:text/javascript;base64,' + Buffer.from(source.replace(
 "import {operatorVideo} from '/web/video.mjs';", 'const operatorVideo = () => ({stop(){},connect(){}});'
)).toString('base64'));

function panel(twin, action = async () => ({accepted:true})) {
 const calls = [], doc = {createElement: () => ({style:{},setAttribute(){},removeAttribute(){}})};
 const root = {ownerDocument:doc,style:{},dataset:{},append(...children){this.children=children;}};
 const state = {capabilities:{sim_twin:true},mode_status:{twin}};
 twinPanel(root, {status:()=>state,subscribe:fn=>fn(),action(...args){calls.push(args);return action(...args);}});
 return {button:root.children[3],calls};
}

for (const session_state of ['running','starting']) {
 test(`clicking a ${session_state} twin sends no action`, async () => {
  const {button,calls} = panel({on:true,session_state});
  for (let i=0;i<5;i++) await button.onclick();
  assert.deepEqual(calls, []);
 });
}

test('clicking while the start request is pending sends only one start', async () => {
 let finish;
 const {button,calls} = panel({on:false}, () => new Promise(resolve => {finish=resolve;}));
 const first = button.onclick();
 for (let i=0;i<5;i++) await button.onclick();
 assert.deepEqual(calls, [['twin.set',{on:true}]]);
 finish({accepted:true});await first;
});
