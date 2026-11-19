import assert from 'node:assert/strict';
import test from 'node:test';
import {readFileSync} from 'node:fs';
import {mount, unmount} from '../src/dexstation/task_plugins/xbox_gamepad_v3_4/web/autopilot-status.mjs';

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
function step(key,hand,finger,control,start,end,action='press',extra={}) {
 return {key,hand,finger,control,start,end,action,direction:null,amount:1,state:12<start ? 'upcoming' : 12<=end ? 'active' : 'done',...extra};
}
function fixture() {
 return {now:12,set:'Hidden task set',success:3,steps:5,false_triggers:53,false_by_control:{a:1,lb:7,rt:32,rb:13},
  arms_detail:{left:{state:'moving',progress:60/123,remaining_s:2.1,next_step_in_s:-.2,late_s:2.3,switch_started:10},right:{state:'ready',remaining_s:0,late_s:0,switch_started:null}},
  timeline:{task:{index:1,id:'hidden-id',title:'Hidden game title',cycle:2,start:11,end:15},gap_s:1,
   next_task:{id:'next',title:'Hidden next title',start:16,end:18},
   steps:[step('1.0','left','thumb','dpad_up',11.8,12.2),step('1.1','right','thumb','a',11.8,12.2),
    step('1.2','right','thumb','x',13,14,'hold'),step('1.3','left','thumb','ls',14,15,'tilt',{direction:'up',amount:.9})],
   next_steps:[step('2.0','left','index','lt',16,17,'hold')]},
  last_task:{id:'previous',title:'Hidden previous title',cycle:2,start:7,end:10,
   steps:[step('0.0','right','thumb','b',9,9.4,'press',{success:true}),step('0.1','right','index','rt',9.5,10,'hold',{success:false,reason:'requested pull not reached'})],
   false_triggers:[{control:'rt',time:9.8},{control:'b',time:9.9}]},
  categories:{all:{latency_s:{median:.025}},tap:{steps:5,success:3}},
 };
}
function mounted(status={autopilot:fixture()}, {width=360,height=180,observer=true}={}) {
 let current=status, update, creates=0, observed, reads=0, size={width,height};
 const listeners=new Map();
 const document={
  createElement(tag) {creates++;const node=new Element(tag,document);Object.defineProperties(node,{
   clientWidth:{get(){reads++;return size.width;}},clientHeight:{get(){reads++;return size.height;}},
  });return node;},
  createElementNS(ns,tag) {creates++;return new Element(tag,document,ns);},
  defaultView:{addEventListener:(name,fn)=>listeners.set(name,fn),removeEventListener:name=>listeners.delete(name)},
 };
 if(observer) document.defaultView.ResizeObserver=class {
  constructor(callback){this.callback=callback;observed=this;this.disconnected=false;}
  observe(target){this.target=target;}
  disconnect(){this.disconnected=true;}
 };
 const root=document.createElement('div'), controls=[];
 mount(root,{config:{autopilot_tasks:['combo.json']},addSessionControl:node=>controls.push(node),sessionOptions(){},
  status:()=>current,subscribe:fn=>{update=fn;fn();}});
 return {root,controls,creations:()=>creates,reads:()=>reads,observer:observed,
  update:status=>{current=status;update();},setSize:(width,height)=>{size={width,height};},
  resize:(width,height)=>{size={width,height};if(observed)observed.callback([{target:observed.target,contentRect:size}]);else listeners.get('resize')?.();},
 };
}
const visible = nodes => nodes.filter(n=>!n.hidden && n.style.display !== 'none');
const barFor = (root,key) => walk(root).find(n=>n.attributes['data-step']===key).children[0];

test('three parts show target keys, active steps, full hand words, late notice, results and compact score', () => {
 const {root,controls}=mounted(), pane=byClass(root,'autopilot-pane')[0];
 assert.deepEqual(byClass(root,'pane-body')[0].children.map(n=>n.className),['key-line','timeline-box','score-line']);
 assert.equal(byClass(root,'key-sequence')[0].textContent,'↑+A X⋯ LS↑.9');
 assert.deepEqual(byClass(root,'key-step').slice(0,2).map(n=>n.attributes['data-state']),['active','active']);
 assert.deepEqual(visible(byClass(root,'lane-label')).map(n=>n.textContent),['Left thumb','Left index','Right thumb','Right index']);
 const text=visibleText(pane);
 assert.doesNotMatch(text,/\b[LR] |Hidden|pull not reached|\{"/);
 assert(walk(root).every(n=>!('title' in n.attributes)));
 assert(controls.flatMap(c=>walk(c.shadowRoot)).every(n=>!('title' in n.attributes)));
 assert.match(text,/Left arm moving 2.1s/);assert.match(text,/late \+2.3s/);
 assert.equal(byClass(root,'timeline').length,1);
 assert.equal(barFor(root,'0.0').attributes['data-state'],'success');
 assert.equal(barFor(root,'0.1').attributes['data-state'],'failed');
 assert.equal(barFor(root,'1.0').attributes['data-state'],'active');
 assert.equal(barFor(root,'2.0').attributes['data-state'],'upcoming');
 const band=visible(byClass(root,'switch-band'))[0];
 assert.equal(band.attributes['data-hand'],'left');
 assert.equal(Number(band.attributes.x), (10-8.4)*40);
 assert(Math.abs(Number(band.attributes.width)-(14.1-10)*40)<1e-9);
 assert.deepEqual(visible(byClass(root,'false-tick')).map(n=>[n.attributes['data-control'],n.attributes['data-lane']]),[['rt','3'],['b','2']]);
 assert.equal(byClass(root,'score-line')[0].textContent,'3/5 (60%) · false 53 RT 32 RB 13 LB 7 · median latency 25 ms');
 for(const removed of ['arms','last-strip','failures','categories'])assert.equal(byClass(root,removed).length,0);
});

test('sliding window keeps now fixed, moves bars left and reuses nodes without tick layout reads', () => {
 const pane=mounted(), before=walk(pane.root), count=pane.creations(), reads=pane.reads();
 const now=byClass(pane.root,'now-line')[0], bar=barFor(pane.root,'1.0'), oldX=Number(bar.attributes.x);
 assert.equal(Number(now.attributes.x1),360*.4);
 const next=fixture();next.now=13;pane.update({autopilot:next});
 assert.equal(Number(now.attributes.x1),360*.4);
 assert(Math.abs(Number(bar.attributes.x)-(oldX-40))<1e-9);
 assert.equal(pane.reads(),reads);assert.equal(pane.creations(),count);assert.deepEqual(walk(pane.root),before);
 assert.equal(bar.attributes['data-state'],'done');
});

test('resize changes visible duration and density while preserving every DOM node', () => {
 const pane=mounted(), nodes=walk(pane.root), count=pane.creations();
 const svg=byClass(pane.root,'timeline')[0];
 assert.equal(Number(svg.attributes['data-duration']),9);
 pane.resize(520,220);
 assert.equal(Number(svg.attributes['data-duration']),13);
 assert.equal(svg.attributes.viewBox,'0 0 520 220');
 assert.equal(Number(byClass(pane.root,'now-line')[0].attributes.x1),208);
 assert(visible(byClass(pane.root,'step-label')).length>0);
 pane.resize(280,180);
 assert.equal(visible(byClass(pane.root,'step-label')).length,0);
 assert.equal(visible(byClass(pane.root,'lane-label')).length,4);
 pane.resize(220,180);
 assert.equal(visible(byClass(pane.root,'lane-label')).length,0);
 assert.equal(visible(byClass(pane.root,'lane-marker')).length,4);
 assert.equal(visible(byClass(pane.root,'score-extras')).length,1);
 pane.resize(180,40);
 assert.equal(visible(byClass(pane.root,'score-extras')).length,0);
 assert.equal(visible(byClass(pane.root,'score-rate')).length,0);
 assert.match(visibleText(byClass(pane.root,'score-line')[0]),/3\/5.*false 53/);
 assert.equal(visible(byClass(pane.root,'step-label')).length,0);
 assert(Number(barFor(pane.root,'1.0').attributes.height)>=3);
 assert.equal(bars(svg).length,4,'off-window scored and next-task steps are hidden');
 assert.equal(visible(byClass(pane.root,'now-line')).length,1);
 assert(visibleText(byClass(pane.root,'arm-notices')[0]).includes('late +2.3s'));
 assert.deepEqual(walk(pane.root),nodes);assert.equal(pane.creations(),count);
});

test('gap keys come from next steps; ready arms disappear; settling and waiting remain concise', () => {
 const pane=mounted({});
 assert.equal(visibleText(byClass(pane.root,'autopilot-pane')[0]).trim(),'Waiting for autopilot');
 const next=fixture();next.now=10.5;next.arms_detail.left.state='ready';pane.update({autopilot:next});
 assert.equal(byClass(pane.root,'key-sequence')[0].attributes['data-gap'],'true');
 assert.equal(byClass(pane.root,'countdown')[0].textContent,'in 0.5s');
 next.now=15.5;pane.update({autopilot:next});
 assert.equal(visibleText(byClass(pane.root,'key-sequence')[0]).replace(/\s/g,''),'LT⋯');
 assert.equal(byClass(pane.root,'key-sequence')[0].attributes['data-gap'],'true');
 assert.equal(byClass(pane.root,'countdown')[0].textContent,'in 0.5s');
 assert.equal(visible(byClass(pane.root,'arm-notice')).length,0);
 next.arms_detail.right={state:'settle',remaining_s:0,late_s:0,switch_started:14.5};pane.update({autopilot:next});
 assert(visibleText(byClass(pane.root,'arm-notices')[0]).includes('Right arm settling'));
 const band=visible(byClass(pane.root,'switch-band'))[0];
 assert(Math.abs(Number(band.attributes.width)-40)<1e-9,'settle band ends at now without an added settle allowance');
 pane.update({});assert.equal(visibleText(byClass(pane.root,'autopilot-pane')[0]).trim(),'Waiting for autopilot');
});

test('client width fallback tracks container changes and observer is disconnected on unmount', () => {
 const pane=mounted(undefined,{observer:false,width:400,height:180});
 assert.equal(Number(byClass(pane.root,'timeline')[0].attributes['data-duration']),10);
 const reads=pane.reads();pane.setSize(500,180);pane.update({autopilot:fixture()});
 assert.equal(pane.reads(),reads+2,'fallback batches width and height reads before writes');
 assert.equal(Number(byClass(pane.root,'timeline')[0].attributes['data-duration']),12.5);
 pane.resize(200,100);assert.equal(Number(byClass(pane.root,'timeline')[0].attributes['data-duration']),5);
 const observed=mounted();unmount();assert(observed.observer.disconnected);
});

test('theme, truncation and readable emphasis use CSS; no HTML rebuild, title attributes or fixed cell size', () => {
 const source=readFileSync(new URL('../src/dexstation/task_plugins/xbox_gamepad_v3_4/web/autopilot-status.mjs',import.meta.url),'utf8');
 const body=source.slice(source.indexOf('// Pane body.'));
 const variables=[...body.matchAll(/var\(--([\w-]+)\)/g)].map(m=>m[1]);
 assert(variables.every(v=>['text','muted','line','bg','ok','wait','err','font-ui','font-number'].includes(v)));
 assert.doesNotMatch(body,/#[\da-f]{3,8}\b|rgba?\(|hsla?\(|innerHTML|offsetWidth|getBoundingClientRect|\btitle\s*=/i);
 assert.doesNotMatch(body,/(?:^|[;{])\s*(?:height|width):\s*\d+px/m);
 assert.match(body,/key-step\[data-state=active\]\{font-weight:700/);
 assert.match(body,/key-sequence\{[^}]*text-overflow:ellipsis/);
 assert.match(body,/late\{flex:none;color:var\(--err\)/);
});
