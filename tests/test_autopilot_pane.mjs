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
function step(key,hand,finger,control,start,end,extra={}) {
 return {key,hand,finger,control,start,end,action:end-start>.3 ? control==='ls' || control==='rs' ? 'tilt' : 'hold' : 'press',direction:null,amount:1,judgment:'pending',latency_s:null,...extra};
}
function fixture() {
 return {now:46.3,set:'Hidden task set',success:67,steps:80,false_triggers:43,false_by_control:{rt:32,rb:13,lb:7},
  arms_detail:{left:{state:'moving',remaining_s:.15,switch_started:37.8,late_s:1.2},right:{state:'ready',remaining_s:0,switch_started:null,late_s:0}},
  timeline:{task:{index:1,id:'current',title:'Hidden game title',cycle:2,start:44.7,end:52.7},next_task:null,next_steps:[],steps:[
   step('1.0','left','thumb','ls',45.2,48.2,{direction:'up',amount:.9}),
   step('1.1','right','thumb','a',45.8,45.92,{judgment:'hit',latency_s:.066}),
   step('1.2','right','thumb','a',46.7,46.82),
   step('1.3','left','thumb','ls',48.5,50.7,{direction:'right',amount:.9}),
   step('1.4','right','thumb','x',49.1,49.22),step('1.5','right','thumb','b',49.9,50.02),
   step('1.6','left','thumb','ls',51,52.6,{direction:'up_left',amount:.8}),step('1.7','right','thumb','y',51.6,51.72),
  ]},
  last_task:{id:'previous',title:'Hidden previous title',cycle:2,start:38,end:41.2,steps:[
   step('0.0','right','index','rb',42.2,42.32,{judgment:'ok',success:true,latency_s:.033}),
   step('0.1','right','index','rt',43.3,44.1,{judgment:'ok',success:true,latency_s:.050}),
  ],false_triggers:[{control:'rb',time:43.05}]},categories:{all:{latency_s:{median:.066}}}};
}
function mounted(status={autopilot:fixture()}, {width=560,height=210,observer=true,config={}}={}) {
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
 mount(root,{config,addSessionControl:node=>controls.push(node),sessionOptions(){},
  status:()=>current,subscribe:fn=>{update=fn;fn();}});
 return {root,controls,creations:()=>creates,reads:()=>reads,observer:observed,
  update:status=>{current=status;update();},setSize:(width,height)=>{size={width,height};},
  resize:(width,height)=>{size={width,height};if(observed)observed.callback([{target:observed.target,contentRect:size}]);else listeners.get('resize')?.();},
 };
}
const isShown=node=>!node.hidden && node.style.display!=='none';
const noteFor=(root,key)=>walk(root).find(n=>n.attributes['data-step']===key);
const glyphFor=(root,key)=>byClass(noteFor(root,key),'glyph')[0];
const approx=(actual,expected)=>assert(Math.abs(Number(actual)-expected)<1e-8,`${actual} ~= ${expected}`);
const noteCircle=(root,key)=>byClass(noteFor(root,key),'glyph-body').find(n=>n.tagName==='circle');

test('the autopilot picker uses the selected task\'s declaration or its first file',()=>{
 const v1='/gamepad/game_combos_v1.json', v2='/gamepad/game_combos_v2.json';
 const status={task:{id:'xbox_gamepad_v3_4'}};
 for (const [globalDefault, declaredDefault, expected] of [[null,v2,v2],[v1,v2,v2],[null,null,v1]]) {
  const config={defaults:{task:'empty',autopilot_tasks:globalDefault},autopilot_tasks:['/other/first.json',v1,v2],tasks:[
   {id:'empty',task_sets:{}},
   {id:'xbox_gamepad_v3_4',task_sets:{ik_autopilot:{files:[v1,v2],default:declaredDefault}}},
  ]};
  const {root,controls}=mounted(status,{config});
  const select=walk(controls[0].shadowRoot).find(node=>node.tagName==='select');
  assert.deepEqual(select.children.map(option=>option.value),[v1,v2]);
  assert.equal(select.value,expected);
  unmount(root);
 }
});

test('approved v5 geometry, neutral glyphs, strip, false notch and score replace the key line',()=>{
 const {root,controls}=mounted();
 assert.equal(byClass(root,'key-line').length,0);
 assert.equal(byClass(root,'autopilot-art').length,1);
 assert.equal(byClass(root,'annotation-strip').length,1);
 assert.equal(byClass(root,'score-line')[0].textContent,'67/80 84%   false 43  RT 32  RB 13  LB 7   median 66 ms');
 assert.deepEqual(byClass(root,'hand-label').map(n=>n.textContent),['LEFT','RIGHT']);
 assert.deepEqual(byClass(root,'finger-label').map(n=>n.attributes['aria-label']),['Left thumb','Left index','Right thumb','Right index']);
 assert(byClass(root,'finger-label').every(isShown));
 const plate=byClass(root,'hand-plate')[0];
 assert.deepEqual([plate.attributes.x,plate.attributes.y,plate.attributes.width,plate.attributes.height,plate.attributes.rx],['22','23','532','79','3']);
 approx(glyphFor(root,'1.0').attributes['data-radius'],12);
 assert.equal(noteFor(root,'1.0').attributes['data-state'],'active');
 assert.equal(noteFor(root,'1.1').attributes['data-state'],'ok','live hit appears before task scoring');
 assert.equal(noteFor(root,'0.1').attributes['data-state'],'ok');
 assert.equal(noteFor(root,'1.2').attributes['data-state'],'upcoming');
 assert.equal(glyphFor(root,'1.0').attributes['data-kind'],'stick');
 assert.equal(glyphFor(root,'1.1').attributes['data-kind'],'button');
 assert.equal(glyphFor(root,'0.1').attributes['data-kind'],'trigger');
 assert.equal(byClass(root,'false-notch').length,1);
 const notch=byClass(root,'false-notch')[0];assert.match(notch.attributes.d,/h8l-4,6z$/);
 const falseHost=walk(root).find(n=>n.attributes['data-control']==='rb' && n.attributes['data-lane']==='3');assert(falseHost);
 assert(isShown(byClass(root,'switch-band')[0]));
 assert.equal(byClass(root,'arm-moving')[0].textContent,'arm moving');assert(isShown(byClass(root,'arm-moving')[0]));
 assert.equal(byClass(root,'late')[0].textContent,'late +1.2s');assert(isShown(byClass(root,'late')[0]));
 assert.doesNotMatch(visibleText(byClass(root,'autopilot-pane')[0]),/Hidden|\b[LR] |\{"/);
 assert(walk(root).every(n=>!('title' in n.attributes)));
 assert(controls.flatMap(n=>walk(n.shadowRoot)).every(n=>!('title' in n.attributes)));
});

test('all glyph kinds port the reference shapes and D-pad arms remain consistent when filled',()=>{
 const status=fixture(), controls=['a','b','x','y','dpad_up','dpad_down','dpad_left','dpad_right','lb','rb','lt','rt','ls','rs','l3','r3'];
 status.last_task=null;
 status.timeline.steps=controls.map((control,i)=>step(`g.${i}`,control.startsWith('dpad') || ['lb','lt','ls','l3'].includes(control) ? 'left' : 'right',['lb','rb','lt','rt'].includes(control) ? 'index' : 'thumb',control,45+i*.05,45.01+i*.05,{judgment:'hit',direction:'up_right',amount:.6}));
 const {root}=mounted({autopilot:status});
 assert.deepEqual(controls.map((_,i)=>glyphFor(root,`g.${i}`).attributes['data-kind']),['button','button','button','button','dpad','dpad','dpad','dpad','bumper','bumper','trigger','trigger','stick','stick','click','click']);
 for(let i=4;i<=7;i++){
  const arm=byClass(noteFor(root,`g.${i}`),'glyph-marker').find(n=>n.tagName==='rect');
  const vertical=i<=5;approx(arm.attributes.width,vertical ? 8.64 : 7.68);approx(arm.attributes.height,vertical ? 7.68 : 8.64);
  const body=byClass(noteFor(root,`g.${i}`),'glyph-body').find(n=>n.tagName==='path');
  const [,firstX,firstY]=body.attributes.d.match(/^M([^,]+),([^ ]+)/),cx=Number(firstX)+4.32,cy=Number(firstY)+12;
  approx(arm.attributes.x,vertical ? cx-4.32 : i===6 ? cx-12 : cx+4.32);
  approx(arm.attributes.y,vertical ? i===4 ? cy-12 : cy+4.32 : cy-4.32);
  assert.equal(noteFor(root,`g.${i}`).attributes['data-state'],'ok');
  assert.equal(body.attributes.fill,'var(--panel)','a scored D-pad cross stays neutral; only the requested arm carries the state color');
 }
 const css=walk(root).filter(n=>n.tagName==='style').map(n=>n.textContent).join('');
 assert.match(css,/\.glyph\[data-kind=dpad\] \.glyph-marker\{fill:var\(--note\)\}/);
 const level=byClass(noteFor(root,'g.11'),'trigger-level')[0];approx(level.attributes.height,12*2.1*.6);
 assert.match(level.attributes['clip-path'],/^url\(#autopilot-\d+-trigger-\d+\)$/);
 const ring=glyphFor(root,'g.15');assert.equal(walk(ring).filter(n=>n.tagName==='circle').length,4);
 assert.equal(byClass(noteFor(root,'g.12'),'glyph-letter')[0].hidden,true,'sticks use position markers instead of letters');
});

test('judgment colors, tail opacity, latency spacing and radius rules are independent of final task scoring',()=>{
 const progress=fixture(), pane=mounted({autopilot:progress});
 const a=noteFor(pane.root,'1.1'),rt=noteFor(pane.root,'0.1');
 assert.equal(byClass(a,'latency')[0].hidden,true,'next note is only 36px away');
 assert.equal(byClass(rt,'latency')[0].textContent,'+50');assert(isShown(byClass(rt,'latency')[0]));
 progress.timeline.steps[2].start=48;progress.timeline.steps[2].end=48.12;
 progress.timeline.steps[0].judgment='miss';progress.now=48.5;
 pane.update({autopilot:progress});
 assert.equal(noteFor(pane.root,'1.0').attributes['data-state'],'err');
 assert.equal(byClass(a,'latency')[0].hidden,false);assert.equal(byClass(a,'latency')[0].textContent,'+66');
 progress.timeline.steps[0].judgment='pending';pane.update({autopilot:progress});
 assert.equal(noteFor(pane.root,'1.0').attributes['data-state'],'done');
 assert.equal(glyphFor(pane.root,'1.0').attributes.opacity,'0.45');
 assert.equal(byClass(noteFor(pane.root,'1.0'),'hold-tail')[0].attributes.opacity,'0.35');
 pane.resize(240,130);
 assert(byClass(pane.root,'latency').every(n=>n.hidden));
 assert(byClass(pane.root,'finger-label').every(n=>n.hidden));
 pane.resize(240,100);approx(glyphFor(pane.root,'1.0').attributes['data-radius'],5);
 assert(byClass(pane.root,'glyph-letter').every(n=>n.hidden));
});

test('fixed 40px/s scale slides notes, uses measured pixel geometry and reuses DOM through resize',()=>{
 const pane=mounted(),nodes=walk(pane.root),count=pane.creations(),reads=pane.reads();
 const svg=byClass(pane.root,'autopilot-art')[0],now=byClass(pane.root,'now-line')[0],circle=noteCircle(pane.root,'1.0'),x=Number(circle.attributes.cx);
 approx(now.attributes.x1,22+(560-28)*.4);approx(svg.attributes['data-duration'],(560-28)/40);
 const progress=fixture();progress.now+=.5;pane.update({autopilot:progress});
 approx(now.attributes.x1,22+(560-28)*.4);approx(circle.attributes.cx,x-20);
 assert.equal(pane.reads(),reads);assert.equal(pane.creations(),count);assert.deepEqual(walk(pane.root),nodes);
 for(const [width,height,radius] of [[400,250,12],[300,170,9.76],[240,130,6.56]]){
  pane.resize(width,height);assert.equal(svg.attributes.viewBox,`0 0 ${width} ${height}`);
  approx(svg.attributes['data-duration'],(width-28)/40);approx(glyphFor(pane.root,'1.0').attributes['data-radius'],radius);
  approx(now.attributes.x1,22+(width-28)*.4);
 }
 assert.deepEqual(walk(pane.root),nodes);assert.equal(pane.creations(),count);
});

test('two simultaneous panes have unique clips and hatches and remain independently active',()=>{
 const first=mounted(),second=mounted(undefined,{width:400,height:250});
 const ids=root=>walk(root).map(n=>n.attributes.id).filter(Boolean);
 const firstIds=ids(first.root),secondIds=ids(second.root);
 assert.equal(new Set([...firstIds,...secondIds]).size,firstIds.length+secondIds.length);
 for(const root of [first.root,second.root]){
  const local=new Set(ids(root));
  for(const node of walk(root))for(const value of Object.values(node.attributes)){
   const match=String(value).match(/^url\(#([^)]*)\)$/);if(match)assert(local.has(match[1]));
  }
  const clip=walk(root).find(n=>n.tagName==='clipPath' && n.attributes.id.endsWith('-timeline'));
  assert(clip);assert.equal(clip.children[0].attributes.x,'22');assert.equal(clip.children[0].attributes.y,'22');
  assert(walk(root).some(n=>n.attributes['clip-path']===`url(#${clip.attributes.id})`));
 }
 const x=Number(noteCircle(first.root,'1.0').attributes.cx),progress=fixture();progress.now+=.1;first.update({autopilot:progress});
 approx(noteCircle(first.root,'1.0').attributes.cx,x-4);
 unmount(first.root);assert(first.observer.disconnected);assert.equal(second.observer.disconnected,false);unmount(second.root);
});

test('score thresholds, no-late case, waiting and fallback sizing preserve the reduced layout',()=>{
 const pane=mounted({});assert.equal(visibleText(byClass(pane.root,'autopilot-pane')[0]).trim(),'Waiting for autopilot');
 const progress=fixture();progress.arms_detail.left.late_s=0;pane.update({autopilot:progress});
 assert.equal(byClass(pane.root,'late')[0].textContent,'');assert(byClass(pane.root,'late')[0].hidden);
 progress.arms_detail.left.state='settle';pane.update({autopilot:progress});
 assert.equal(byClass(pane.root,'arm-moving')[0].textContent,'arm settling');
 pane.resize(400,250);assert.equal(byClass(pane.root,'score-extras')[0].textContent,'  median 66 ms');
 pane.resize(300,170);assert.equal(byClass(pane.root,'score-extras')[0].textContent,'');
 assert.match(byClass(pane.root,'score-line')[0].textContent,/67\/80 84%.*false 43/);
 progress.arms_detail.left.state='ready';pane.update({autopilot:progress});assert(byClass(pane.root,'arm-moving').every(n=>n.hidden || !isShown(walk(pane.root).find(p=>p.children.includes(n)))));
 pane.update({});assert.equal(visibleText(byClass(pane.root,'autopilot-pane')[0]).trim(),'Waiting for autopilot');
 const fallback=mounted(undefined,{observer:false,width:400,height:250});fallback.setSize(500,180);fallback.update({autopilot:fixture()});
 approx(byClass(fallback.root,'autopilot-art')[0].attributes['data-duration'],(500-28)/40);
});

test('state-only theme aliases, clipping and immutable DOM updates use no JSON, title or HTML rebuild',()=>{
 const source=readFileSync(new URL('../src/dexstation/task_plugins/xbox_gamepad_v3_4/web/autopilot-status.mjs',import.meta.url),'utf8');
 const body=source.slice(source.indexOf('// Pane body.'));
 const allowed=['text','muted','line','bg','panel','ok','wait','err','font-ui','font-number','note','body','ink'];
 assert([...body.matchAll(/var\(--([\w-]+)\)/g)].every(m=>allowed.includes(m[1])));
 assert.doesNotMatch(body,/#[\da-f]{3,8}\b|rgba?\(|hsla?\(|innerHTML|offsetWidth|getBoundingClientRect|JSON\.stringify|\btitle\s*=/i);
 assert.match(body,/data-state=ok\]\{--note:var\(--ok\);--body:var\(--ok\);--ink:var\(--bg\)/);
 assert.match(body,/patternTransform:'rotate\(45\)'/);
 unmount();
});


function denseFixture({count=6,spacing=.18,nextGap=null}={}) {
 const progress=fixture();progress.now=12;progress.last_task=null;
 progress.arms_detail.left.state='ready';progress.success=count-1;progress.steps=count;progress.false_triggers=0;progress.false_by_control={};
 progress.timeline.task={index:1,id:'dense',title:'Hidden dense title',start:10,end:17};
 progress.timeline.steps=Array.from({length:count},(_,i)=>step(`d.${i}`,'right','thumb','a',11+i*spacing,11+i*spacing+.08,{judgment:i===2 ? 'miss' : 'hit',latency_s:i===2 ? null : .03}));
 if(nextGap!=null){const start=11+(count-1)*spacing+nextGap;progress.timeline.steps.push(step('after','right','thumb','y',start,start+.08));}
 return progress;
}
const shown=nodes=>nodes.filter(isShown);

test('A mash uses one glyph, five independently colored pips and a count; pips keep tails and dimming',()=>{
 const progress=denseFixture(),pane=mounted({autopilot:progress});
 assert.deepEqual(progress.timeline.steps.map(s=>noteFor(pane.root,s.key).attributes['data-form']),['glyph','pip','pip','pip','pip','pip']);
 assert.equal(shown(byClass(pane.root,'glyph')).length,1);
 assert.equal(shown(byClass(pane.root,'note-pip')).length,5);
 const badge=shown(byClass(pane.root,'run-count'))[0];assert.equal(badge.textContent,'×6');assert.equal(badge.attributes['data-active'],'false');
 const miss=noteFor(pane.root,'d.2');assert.equal(miss.attributes['data-state'],'err');assert(isShown(byClass(miss,'note-pip')[0]));
 approx(byClass(miss,'note-pip')[0].attributes.r,3.84);
 const firstPip=byClass(noteFor(pane.root,'d.1'),'note-pip')[0],head=noteCircle(pane.root,'d.0');
 approx(Number(firstPip.attributes.cx)-Number(head.attributes.cx),7.2);
 progress.timeline.steps[5].end=12.4;progress.timeline.steps[5].action='hold';
 progress.timeline.steps[4].judgment='pending';pane.update({autopilot:progress});
 assert(isShown(byClass(noteFor(pane.root,'d.5'),'hold-tail')[0]));
 approx(byClass(noteFor(pane.root,'d.5'),'hold-tail')[0].attributes.width,.5*40);
 assert.equal(byClass(noteFor(pane.root,'d.4'),'note-pip')[0].attributes.opacity,'0.45');
 assert.equal(badge.attributes['data-active'],'true','a currently held hit still activates its run badge');
 assert(byClass(noteFor(pane.root,'d.0'),'latency')[0].hidden,'a following pip suppresses latency just like a glyph');
 pane.resize(240,100);approx(byClass(noteFor(pane.root,'d.1'),'note-pip')[0].attributes.r,2);
});

test('threshold-separated notes remain full glyphs and a crowded-run badge cannot collide with the next glyph',()=>{
 const spaced=denseFixture({spacing:.65}),pane=mounted({autopilot:spaced});
 assert(spaced.timeline.steps.every(s=>noteFor(pane.root,s.key).attributes['data-form']==='glyph'),'26px at r=12 is not crowded');
 assert.equal(shown(byClass(pane.root,'note-pip')).length,0);assert.equal(shown(byClass(pane.root,'run-count')).length,0);
 const crowded=denseFixture({count:3,nextGap:.65});pane.update({autopilot:crowded});
 assert.equal(noteFor(pane.root,'after').attributes['data-form'],'glyph');
 assert(byClass(noteFor(pane.root,'d.0'),'run-count')[0].hidden,'the badge would cross into the next glyph');
 crowded.timeline.steps.at(-1).start+=.01;crowded.timeline.steps.at(-1).end+=.01;pane.update({autopilot:crowded});
 assert.equal(shown(byClass(pane.root,'run-count'))[0].textContent,'×3');
 const pair=denseFixture({count:2});pane.update({autopilot:pair});assert.equal(shown(byClass(pane.root,'run-count')).length,0);
});

test('menu repeats regroup after resize and scrolling promotes the first visible note without rebuilding nodes',()=>{
 const progress=denseFixture({count:3,spacing:.45});
 for(const step of progress.timeline.steps){step.control='dpad_down';step.hand='left';}
 const pane=mounted({autopilot:progress}),nodes=walk(pane.root),creates=pane.creations();
 assert.deepEqual(progress.timeline.steps.map(s=>noteFor(pane.root,s.key).attributes['data-form']),['glyph','pip','pip']);
 assert.equal(shown(byClass(pane.root,'run-count'))[0].textContent,'×3');
 pane.resize(240,130);
 assert(progress.timeline.steps.every(s=>noteFor(pane.root,s.key).attributes['data-form']==='glyph'),'18px gaps fit 13.12px glyphs at this lane height');
 assert.equal(shown(byClass(pane.root,'run-count')).length,0);
 assert.deepEqual(walk(pane.root),nodes);assert.equal(pane.creations(),creates);
 pane.resize(560,210);assert.equal(shown(byClass(pane.root,'run-count'))[0].textContent,'×3');
 const mash=denseFixture();pane.update({autopilot:mash});const mashNodes=walk(pane.root),mashCreates=pane.creations();
 mash.now=16.82;pane.update({autopilot:mash});
 assert(noteFor(pane.root,'d.0').hidden);
 assert.equal(noteFor(pane.root,'d.2').attributes['data-form'],'glyph');
 assert.equal(shown(byClass(pane.root,'run-count'))[0].textContent,'×4');
 assert.deepEqual(walk(pane.root),mashNodes);assert.equal(pane.creations(),mashCreates);
});

function failureFixture() {
 const progress=fixture();progress.now=46.3;progress.last_task=null;
 progress.arms_detail.left.state='ready';
 progress.timeline.steps=[
  step('fail.miss','right','thumb','a',44,44.12,{failure:'miss'}),
  step('fail.under','left','index','lt',44.5,45,{failure:'under_actuated'}),
  step('fail.hold','right','thumb','x',45,46,{failure:'not_held',held_until_s:45.4}),
  step('fail.release','right','index','rt',45,45.5,{failure:'not_released',release_s:.6}),
  step('fail.false','left','thumb','dpad_down',46,46.12,{failure:'same_group_false',false_controls:['dpad_right','dpad_up'],false_times:[46.4,46.7]}),
  step('fail.direction','left','thumb','ls',48,49,{failure:'wrong_direction',direction:'up',measured_direction:[1,0]}),
  step('fail.arm','right','thumb','b',49,49.12,{failure:'miss',arm_not_ready:true}),
 ].map(s=>({...s,judgment:'err',success:false}));
 return progress;
}

test('six failure codes have distinct pooled marks and the arm annotation shares the switch hatch',()=>{
 const progress=failureFixture(),pane=mounted({autopilot:progress});
 for(const s of progress.timeline.steps){
  const note=noteFor(pane.root,s.key);assert.equal(note.attributes['data-failure'],s.failure);
  assert.equal(note.attributes['data-state'],'err');assert.equal(note.attributes['data-form'],'glyph');
 }
 assert.equal(noteCircle(pane.root,'fail.miss').attributes.fill,'var(--body)');
 const under=noteFor(pane.root,'fail.under'),half=byClass(under,'half-fill')[0];
 assert(isShown(half));assert.equal(half.attributes.fill,'var(--err)');assert.match(half.attributes['clip-path'],/^url\(#autopilot-\d+-half-\d+\)$/);
 const clipId=half.attributes['clip-path'].slice(5,-1),halfClip=walk(pane.root).find(n=>n.attributes.id===clipId);
 approx(halfClip.children[0].attributes.y,82.75);
 assert(byClass(under,'trigger-level')[0].hidden);
 const hold=noteFor(pane.root,'fail.hold'),tail=byClass(hold,'hold-tail')[0],lost=byClass(hold,'lost-hold')[0];
 assert(isShown(lost));approx(tail.attributes.width,.4*40);
 approx(lost.attributes.x1,Number(tail.attributes.x)+16);
 approx(Number(lost.attributes.x2)-Number(lost.attributes.x1),.6*40);
 assert.equal(lost.attributes['stroke-dasharray'],'3 2');assert.equal(lost.attributes.stroke,'var(--err)');
 assert.equal(lost.attributes.opacity,tail.attributes.opacity);
 const overrun=byClass(noteFor(pane.root,'fail.release'),'failure-overrun')[0];assert(isShown(overrun));
 approx(Number(overrun.attributes.x2)-Number(overrun.attributes.x1),.6*40);
 const wrong=noteFor(pane.root,'fail.false');assert.equal(byClass(wrong,'false-glyph').length,0);assert.equal(byClass(wrong,'false-arm').length,2);
 for(const arm of byClass(wrong,'false-arm')){
  assert.equal(arm.attributes.fill,'var(--bg)');assert.equal(arm.attributes.stroke,'var(--err)');
  assert.equal(arm.attributes['stroke-width'],'1.5');
 }
 const direction=noteFor(pane.root,'fail.direction'),dot=byClass(direction,'glyph-marker').find(n=>n.tagName==='circle');
 approx(dot.attributes.cy,42.25);assert(Number(dot.attributes.cx)>Number(noteCircle(pane.root,'fail.direction').attributes.cx));
 const strip=byClass(noteFor(pane.root,'fail.arm'),'arm-not-ready')[0];assert(isShown(strip));
 assert.equal(strip.attributes.fill,byClass(pane.root,'switch-band')[0].attributes.fill);
 assert(walk(pane.root).every(n=>!('title' in n.attributes)));
 const nodes=walk(pane.root),count=pane.creations();progress.now+=.1;pane.update({autopilot:progress});pane.resize(400,250);
 assert.equal(pane.creations(),count);assert.deepEqual(walk(pane.root),nodes);
 // Reusing the same notes clears all stale marks and half clipping.
 for(const s of progress.timeline.steps){s.judgment='ok';s.success=true;s.failure=null;}
 pane.update({autopilot:progress});
 assert(byClass(pane.root,'half-fill').every(n=>n.hidden));
 assert(byClass(pane.root,'failure-overrun').every(n=>n.hidden));
 assert(byClass(pane.root,'lost-hold').every(n=>n.hidden));
 assert(byClass(pane.root,'false-arm').every(n=>n.hidden));
 assert(byClass(pane.root,'false-glyph').every(n=>n.hidden));
 assert(byClass(pane.root,'arm-not-ready').every(n=>n.hidden));
 assert.equal(pane.creations(),count);
});

test('dashed lost holds fall back to midpoint and missing release uses the bounded release window',()=>{
 const progress=failureFixture();delete progress.timeline.steps[2].held_until_s;delete progress.timeline.steps[3].release_s;
 const pane=mounted({autopilot:progress}),tails=byClass(noteFor(pane.root,'fail.hold'),'hold-tail');
 approx(tails[0].attributes.width,20);
 const lost=byClass(noteFor(pane.root,'fail.hold'),'lost-hold')[0];assert(isShown(lost));
 approx(lost.attributes.x1,Number(tails[0].attributes.x)+20);
 approx(Number(lost.attributes.x2)-Number(lost.attributes.x1),20);assert.equal(lost.attributes['stroke-dasharray'],'3 2');
 const overrun=byClass(noteFor(pane.root,'fail.release'),'failure-overrun')[0];
 approx(Number(overrun.attributes.x2)-Number(overrun.attributes.x1),.35*40);
});


test('non-D-pad false controls are raised, connected, shifted clear of the main glyph, and pooled',()=>{
 for(const [control,falseControl] of [['a','b'],['lb','lt'],['lt','lb'],['ls','l3']]){
  const progress=failureFixture(),target=progress.timeline.steps[4];
  Object.assign(target,{control,false_controls:[falseControl,falseControl],false_times:[target.start,target.start+2]});
  progress.timeline.steps=[target];
  const pane=mounted({autopilot:progress}),note=noteFor(pane.root,target.key);
  const check=()=>{
   const r=Number(glyphFor(pane.root,target.key).attributes['data-radius']);
   const body=byClass(note,'glyph-body').find(n=>!n.hidden),kind=glyphFor(pane.root,target.key).attributes['data-kind'];
   const cx=kind==='bumper' ? Number(body.attributes.x)+Number(body.attributes.width)/2 : kind==='trigger' ? Number(byClass(note,'glyph-letter')[0].attributes.x) : Number(body.attributes.cx);
   const cy=kind==='bumper' ? Number(body.attributes.y)+Number(body.attributes.height)/2 : kind==='trigger' ? Number(byClass(note,'glyph-letter')[0].attributes.y)-r*2.1*.28 : Number(body.attributes.cy);
   const mainHalf=r*(control==='lb' ? 1.15 : control==='lt' ? .85 : 1);
   const smalls=byClass(note,'false-glyph');assert.equal(smalls.length,2);assert.equal(byClass(note,'false-arm').length,0);
   smalls.forEach((small,i)=>{
    const connector=byClass(small,'false-connector')[0],glyph=byClass(small,'glyph')[0];
    approx(glyph.attributes['data-radius'],r*.55);
    assert.equal(small.attributes['data-false-time'],String(target.false_times[i]));
    approx(connector.attributes.x1,cx+mainHalf);approx(connector.attributes.y1,cy);
    approx(connector.attributes.y2,cy-1.1*r);assert(Number(connector.attributes.x2)>=cx+mainHalf+2-1e-8);
    assert.equal(connector.attributes.stroke,'var(--err)');assert.equal(connector.attributes['stroke-width'],'1');
    const smallHalf=r*.55*(falseControl==='lb' ? 1.15 : falseControl==='lt' ? .85 : 1);
    if(i===1)approx(Number(connector.attributes.x2)+smallHalf,cx+80,'unshifted false-time position');
    assert(byClass(small,'trigger-level')[0].hidden);
   });
  };
  check();const nodes=walk(pane.root),count=pane.creations();
  progress.now+=.1;pane.update({autopilot:progress});pane.resize(300,170);check();
  assert.deepEqual(walk(pane.root),nodes);assert.equal(pane.creations(),count);
  target.failure=null;target.judgment='ok';pane.update({autopilot:progress});
  assert(byClass(note,'false-glyph').every(n=>n.hidden));assert.equal(pane.creations(),count);
 }
});

test('false-trigger score chips use the short glyph labels for every control',()=>{
 const progress=fixture(),pane=mounted({autopilot:progress});
 const labels={dpad_up:'↑',dpad_down:'↓',dpad_left:'←',dpad_right:'→',a:'A',b:'B',x:'X',y:'Y',lb:'LB',rb:'RB',lt:'LT',rt:'RT',l3:'L3',r3:'R3',ls:'LS',rs:'RS'};
 for(const [control,label] of Object.entries(labels)){
  progress.false_by_control={[control]:2};pane.update({autopilot:progress});
  assert.equal(byClass(pane.root,'score-extras')[0].textContent,`  ${label} 2   median 66 ms`);
  assert.doesNotMatch(byClass(pane.root,'score-line')[0].textContent,/DPAD_/);
 }
});
