import assert from 'node:assert/strict';
import test from 'node:test';
import {readFileSync} from 'node:fs';
import {mount} from '../src/dexstation/task_plugins/xbox_gamepad_v3_4/web/autopilot-status.mjs';

// A DOM double, with SVG namespaces, that forbids HTML rebuilds and layout reads.
class Element {
 constructor(tag, document, namespace = null) {
  this.tagName = tag;this.ownerDocument = document;this.namespaceURI = namespace;
  this.children = [];this.attributes = {};this.style = {};this._text = '';this.hidden = false;
 }
 append(...children) {this.children.push(...children);}
 setAttribute(key, value) {this.attributes[key] = String(value);}
 set textContent(value) {this._text = String(value);this.children = [];}
 get textContent() {return this._text + this.children.map(c=>c.textContent).join('');}
 set innerHTML(_) {throw Error('HTML rebuild');}
 get offsetWidth() {throw Error('layout read');}
 getBoundingClientRect() {throw Error('layout read');}
 attachShadow() {return this.shadowRoot = new Element('shadow-root', this.ownerDocument);}
}
const walk = root => [root, ...root.children.flatMap(walk)];
const hasClass = (node, name) => (node.className || node.attributes.class || '').split(' ').includes(name);
const byClass = (root, name) => walk(root).filter(n=>hasClass(n, name));
const visibleText = root => root.hidden || root.style.display === 'none' ? '' : root._text + root.children.map(visibleText).join(' ');
const bars = view => byClass(view, 'step-bar').filter(n=>walk(view).find(p=>p.children.includes(n))?.style.display !== 'none');
function fixture() {
 return {now:12, set:'Combo set', success:3, steps:5, false_triggers:2, false_by_control:{rt:2},
  arms_detail:{
   left:{pose:'stick play',state:'moving',progress:.4,remaining_s:1.2,next_step_in_s:-1,late_s:2.2},
   right:{pose:'face play',state:'ready',progress:1,remaining_s:0,next_step_in_s:null,late_s:null},
  },
  timeline:{task:{index:1,id:'combo',title:'Jump and aim',cycle:2,start:10,end:14},gap_s:1,
   next_task:{id:'reload',title:'Reload',start:15},steps:[
    {key:'1.0',hand:'left',finger:'thumb',control:'ls',action:'tilt',start:10,end:11,direction:'up_right',amount:.8,state:'done'},
    {key:'1.1',hand:'left',finger:'index',control:'lt',action:'hold',start:11,end:13,direction:null,amount:.5,state:'active'},
    {key:'1.2',hand:'right',finger:'thumb',control:'a',action:'press',start:12.5,end:12.51,direction:null,amount:1,state:'upcoming'},
    {key:'1.3',hand:'right',finger:'index',control:'rt',action:'hold',start:12,end:13,direction:null,amount:1,state:'active'},
    {key:'1.4',hand:'left',finger:'thumb',control:'dpad_down',action:'press',start:13,end:13.2,direction:null,amount:1,state:'upcoming'},
   ]},
  last_task:{id:'menu',title:'Menu',cycle:2,start:6,end:9,steps:[
   {key:'0.0',hand:'right',finger:'thumb',control:'a',action:'press',start:6.5,end:6.6,success:true,reason:null,latency_s:.02},
   {key:'0.1',hand:'right',finger:'index',control:'rt',action:'hold',start:7,end:8,success:false,reason:'requested pull not reached',latency_s:.03},
  ],false_triggers:[{control:'rb',time:7.5}]},
  categories:{all:{success:3,steps:5,latency_s:{median:.025}},trigger:{success:1,steps:2},tap:{success:2,steps:3}},
 };
}
function mounted(status = {autopilot:fixture()}) {
 let current = status, update, creates = 0;
 const document = {
  createElement(tag) {creates++;return new Element(tag, document);},
  createElementNS(ns, tag) {creates++;return new Element(tag, document, ns);},
 };
 const root = document.createElement('div'), controls = [];
 mount(root, {config:{autopilot_tasks:['combo.json']},addSessionControl:node=>controls.push(node),sessionOptions(){},
  status:()=>current,subscribe:fn=>{update = fn;fn();}});
 return {root, controls, creations:()=>creates, update:status=>{current = status;update();}};
}

test('renders lanes, control bars, states, exact clock geometry, errors, arms and totals', () => {
 const {root, controls} = mounted();
 assert.doesNotMatch(root.textContent, /\{"/);
 assert(walk(root).every(n=>!('title' in n.attributes)));
 assert(controls.flatMap(c=>walk(c.shadowRoot)).every(n=>!('title' in n.attributes)));
 const views = byClass(root, 'timeline'), current = views[0];
 assert.deepEqual(byClass(current, 'chart-label').map(n=>n.textContent), ['L thumb','L index','R thumb','R index']);
 assert.equal(current.namespaceURI, 'http://www.w3.org/2000/svg');
 assert.equal(current.attributes.preserveAspectRatio, undefined, 'default uniform SVG scaling preserves text shapes');
 assert.equal(bars(current).length, 5);
 assert.deepEqual(byClass(current, 'step-label').map(n=>n.textContent), ['LS ↗ .8','LT .5','A','RT','↓']);
 assert.deepEqual(bars(current).map(n=>n.attributes['data-state']), ['done','active','upcoming','active','upcoming']);
 assert.equal(Number(bars(current)[2].attributes.width), 5, 'very short steps have a visible minimum width');
 const now = byClass(root, 'now-line')[0];
 assert.equal(Number(now.attributes.x1), 74 + (12-9.5)/5*560);
 assert.equal(now.attributes.x1, now.attributes.x2);
 assert.deepEqual(bars(views[1]).map(n=>n.attributes['data-state']), ['success','failed']);
 const text = visibleText(root);
 for (const expected of ['Jump and aim','cycle 2','late +2.2s','1.2s','RT @ 7.0s: pull not reached','RB @ 7.5s','3/5 (60%)','false 2','RT 2','median 25 ms']) assert(text.includes(expected), expected);
 assert.equal(byClass(root, 'category').length, 2, 'all category is not duplicated');
});

test('status ticks update existing DOM nodes without recreating roots, bars, or categories', () => {
 const pane = mounted(), before = walk(pane.root), creates = pane.creations();
 const next = fixture();next.now = 12.6;next.timeline.steps[2].state = 'done';next.arms_detail.left.late_s = 0;
 pane.update({autopilot:next});
 assert.deepEqual(walk(pane.root), before);
 assert.equal(pane.creations(), creates);
 assert.equal(byClass(pane.root, 'now-line')[0].attributes.x1, String(74+(12.6-9.5)/5*560));
 assert(!visibleText(pane.root).includes('late +'));
 assert.equal(bars(byClass(pane.root, 'timeline')[0])[2].attributes['data-state'], 'done');
 // Shrinking data hides pooled SVG nodes, not just an unsupported SVG hidden property.
 next.timeline.steps = next.timeline.steps.slice(0,1);next.false_by_control = {};next.categories = {};
 pane.update({autopilot:next});
 assert.equal(bars(byClass(pane.root, 'timeline')[0]).length, 1);
 assert.equal(pane.creations(), creates);
});

test('waiting, before start, gap and completed run are distinct states', () => {
 const pane = mounted({});
 assert.equal(visibleText(byClass(pane.root, 'autopilot-pane')[0]).trim(), 'Waiting for autopilot');
 const preparing = fixture();preparing.timeline = null;
 pane.update({autopilot:preparing});
 assert.equal(byClass(pane.root, 'task-line')[0].children.at(-1).textContent, 'moving');
 const next = fixture();next.now = 9;
 pane.update({autopilot:next});
 assert(visibleText(pane.root).includes('Jump and aim'));
 assert(visibleText(pane.root).includes('1.0s'));
 next.now = 14.5;pane.update({autopilot:next});
 assert.equal(byClass(pane.root, 'task-name')[0].textContent, 'Reload');
 assert(visibleText(pane.root).includes('0.5s'));
 next.timeline.next_task = null;next.now = 16;pane.update({autopilot:next});
 assert(visibleText(pane.root).includes('done'));
 pane.update({});
 assert.equal(visibleText(byClass(pane.root, 'autopilot-pane')[0]).trim(), 'Waiting for autopilot');
});

test('pane body uses theme tokens and never asks the browser for layout', () => {
 const source = readFileSync(new URL('../src/dexstation/task_plugins/xbox_gamepad_v3_4/web/autopilot-status.mjs', import.meta.url), 'utf8');
 const body = source.slice(source.indexOf('// Pane body.'));
 const variables = [...body.matchAll(/var\(--([\w-]+)\)/g)].map(m=>m[1]);
 assert(variables.every(v=>['text','muted','line','bg','ok','wait','err','font-ui','font-number'].includes(v)));
 assert.doesNotMatch(body, /#[\da-f]{3,8}\b|rgba?\(|hsla?\(|innerHTML|offsetWidth|getBoundingClientRect|\btitle\s*=/i);
 assert.doesNotMatch(body, /(?:^|[;{])\s*height:\s*\d+px/m);
 mounted();
});
