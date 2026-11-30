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
 let notify;
 twinPanel(root, {status:()=>state,subscribe(fn){notify=fn;fn();},action(...args){calls.push(args);return action(...args);}});
 const [image,canvas,label,button]=root.children;
 return {root,image,canvas,label,button,calls,update(twin){state.mode_status.twin=twin;notify();}};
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

test('measurement waiting and errors keep the still, and moving can be retried', async () => {
 const still='/still.png';
 const {root,image,canvas,label,button,calls,update}=panel({on:true,still,session_state:'waiting',reason:'Acquiring'});
 image.onload();
 assert.equal(root.dataset.state,'waiting');
 assert.equal(label.textContent,'Acquiring');
 assert.equal(image.hidden,false);
 assert.equal(canvas.hidden,true);
 await button.onclick();
 assert.deepEqual(calls,[]);
 update({on:false,still,session_state:'waiting',reason:'left_hand: hand moving'});
 assert.equal(label.textContent,'left_hand: hand moving');
 await button.onclick();
 assert.deepEqual(calls,[['twin.set',{on:true}]]);
 const reason='right_arm: q.joint: missing value';
 update({on:false,still,session_state:'error',reason,error:reason});
 assert.equal(root.dataset.state,'error');
 assert.equal(label.textContent,reason);
 assert.equal(image.hidden,false);
 assert.equal(canvas.hidden,true);
 update({on:true,still,session_state:'live'});
 assert.equal(root.dataset.state,'live');
 assert.equal(image.hidden,true);
 assert.equal(canvas.hidden,false);
});
