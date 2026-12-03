import assert from 'node:assert/strict';
import test from 'node:test';
import {readFileSync} from 'node:fs';
import {numericText,showRecording,showSessionChip,selectTitles,streamStatus,writeSessionControl} from '../src/dexstation/server/web/overlay/header-presentation.mjs';

function element(){
 const classes=new Set(),attrs={};let content='';
 return {dataset:{},children:[],classList:{toggle(name,on){if(on)classes.add(name);else classes.delete(name);},contains:name=>classes.has(name)},
  setAttribute(name,value){attrs[name]=String(value);},getAttribute:name=>attrs[name],
  ownerDocument:doc,append(...nodes){this.children.push(...nodes);},replaceChildren(...nodes){this.children=nodes;content='';},
  set textContent(value){content=value;this.children=[];},get textContent(){return content||this.children.map(c=>c.textContent).join('');}};
}
const doc={createElement:element,createElementNS:element,createTextNode:textContent=>({textContent})};

test('recording group becomes active with elapsed time and returns to neutral after save',()=>{
 const group=element(),status=element(),details=element(),labels={idle:'Idle',recording:'Recording',saved:'Saved'};
 showRecording(group,status,details,{state:'idle'},labels);
 assert.equal(status.textContent,'Idle');assert(!group.classList.contains('recording'));assert.equal(details.textContent,'No episode yet · 0.00 s · 0 rows');
 showRecording(group,status,details,{state:'recording',duration_s:71.29,rows:4277,episode:'episode-000001'},labels);
 assert.equal(status.textContent,'REC 01:11.2');assert(group.classList.contains('recording'));assert(status.classList.contains('active'));
 assert.equal(details.textContent,'episode-000001 · 71.29 s · 4277 rows');assert.equal(details.title,undefined);
 assert.deepEqual(status.children.filter(c=>c.className==='number').map(c=>c.textContent),['01:11.2']);
 showRecording(group,status,details,{state:'saved',duration_s:71.29,rows:4277,episode:'episode-000001'},labels);
 assert.equal(status.textContent,'Saved');assert(!group.classList.contains('recording'));assert(!status.classList.contains('active'));
});

test('session chip reflects each existing state and marks errors red without changing its text',()=>{
 const chip=element();
 for(const session_state of ['idle','stopped','running','starting','stopping','failed']){
  showSessionChip(chip,{session_state});assert.equal(chip.textContent,`Session: ${session_state}`);assert.equal(chip.dataset.state,session_state);
 }
 showSessionChip(chip,{session_state:'failed',error:'Fake failure'});assert.equal(chip.dataset.state,'error');assert.equal(chip.textContent,'Session: failed');
 showSessionChip(chip,{});assert.equal(chip.textContent,'Session: CLI');assert.equal(chip.dataset.state,'idle');
});

test('selected-value accessible names preserve complete labels and replay paths after changes',()=>{
 const selected={value:'long-id',selectedOptions:[{textContent:'A long complete display value'}]};
 const replay={value:'examples/a-long-replay-name.jsonl',selectedOptions:[{textContent:'a-long-replay-name.jsonl'}]};
 for(const el of [selected,replay])el.setAttribute=(key,value)=>el[key]=value;
 const root={querySelectorAll:()=>[selected,replay]};selectTitles(root);
 assert.equal(selected['aria-label'],'A long complete display value (long-id)');assert.equal(replay['aria-label'],'a-long-replay-name.jsonl (examples/a-long-replay-name.jsonl)');
 selected.value='udp';selected.selectedOptions=[{textContent:'udp'}];selectTitles(root);assert.equal(selected['aria-label'],'udp');
});

test('select accessible names keep the field label ahead of the selected value',()=>{
 const attrs={},label={childNodes:[{nodeType:3,textContent:'Controller'}]};
 const select={value:'0',selectedOptions:[{textContent:'legacy'}],closest:()=>label,
  setAttribute:(key,value)=>attrs[key]=value,getAttribute:key=>attrs[key]};
 label.childNodes.push(select);
 const root={querySelectorAll:()=>[select]};
 selectTitles(root);selectTitles(root);
 assert.equal(attrs['aria-label'],'Controller: legacy (0)');assert.equal(select.title,undefined);
 const attrs2={'aria-label':'Retarget'};
 const bare={value:'vector',selectedOptions:[{textContent:'vector · anatomical'}],
  setAttribute:(key,value)=>attrs2[key]=value,getAttribute:key=>attrs2[key]};
 selectTitles({querySelectorAll:()=>[bare]});selectTitles({querySelectorAll:()=>[bare]});
 assert.equal(attrs2['aria-label'],'Retarget: vector · anatomical (vector)');
});

test('select accessible names are written only when they change',()=>{
 const attrs={},writes=[];
 const select={value:'a',selectedOptions:[{textContent:'Alpha'}],
  setAttribute:(key,value)=>{writes.push(value);attrs[key]=value;},getAttribute:key=>attrs[key]};
 const root={querySelectorAll:()=>[select]};
 for(let tick=0;tick<20;tick++)selectTitles(root);
 assert.deepEqual(writes,['Alpha (a)']);
 select.value='b';select.selectedOptions=[{textContent:'Beta'}];selectTitles(root);selectTitles(root);
 assert.deepEqual(writes,['Alpha (a)','Beta (b)']);
});

test('stream strip shows duplicated video status once and retains distinct auxiliary errors',()=>{
 const main=element(),auxiliary=element(),show=streamStatus(main,auxiliary);
 show('auxiliary','Video stopped');assert.equal(auxiliary.hidden,false);
 show('main','Video stopped');assert.equal(main.textContent,'Video stopped');assert.equal(auxiliary.hidden,true);
 show('auxiliary','Video disconnected');assert.equal(auxiliary.hidden,false);assert.equal(auxiliary.textContent,'Views: Video disconnected');
 show('main','Video disconnected');assert.equal(auxiliary.hidden,true);
 show('main','Connected');assert.equal(auxiliary.hidden,false);
});

test('only numeric parts receive monospace spans and unchanged text keeps its nodes',()=>{
 const target=element();numericText(target,'Disk free: 12.5 GiB · 60 fps');
 assert.equal(target.textContent,'Disk free: 12.5 GiB · 60 fps');assert.deepEqual(target.children.filter(c=>c.className==='number').map(c=>c.textContent),['12.5','60']);
 const before=target.children;numericText(target,target.textContent);assert.equal(target.children,before);
});

test('auxiliary icon toggle has a name and pressed state, and reports every change',async()=>{
 const source=readFileSync(new URL('../src/dexstation/server/web/auxiliary-panel.mjs',import.meta.url),'utf8').replace(/^import .*;\n/,'');
 const {paneToggle}=await import('data:text/javascript;base64,'+Buffer.from(source).toString('base64'));
 const changes=[],table=paneToggle({id:'table',title:'Table top'},true,value=>changes.push(value),doc);
 assert.equal(table.type,'button');assert.equal(table.className,'icon-button');assert.equal(table.getAttribute('aria-label'),'Table top view');
 assert.equal(table.dataset.tooltip,'Table top view');assert.equal(table.getAttribute('aria-label'),'Table top view');assert.ok(!table.title);assert.equal(table.dataset.pane,'table');assert.equal(table.getAttribute('aria-pressed'),'true');
 assert.equal(table.children[0].getAttribute('aria-hidden'),'true');
 table.onclick();assert.equal(table.getAttribute('aria-pressed'),'false');table.onclick();assert.equal(table.getAttribute('aria-pressed'),'true');assert.deepEqual(changes,[false,true]);
 const face=paneToggle({id:'face',title:'Face'},false,()=>{},doc);assert.notEqual(table.children[0].innerHTML,face.children[0].innerHTML);
});

test('session controls are written only when the value changes so an open dropdown keeps its hover highlight',()=>{
 let value='a',writes=0;
 const select={tagName:'SELECT',ownerDocument:doc,options:[{value:'a'},{value:'b'}],append(option){this.options.push(option);},
  get value(){return value;},set value(next){writes++;value=next;}};
 for(let i=0;i<5;i++)writeSessionControl(select,'a');
 assert.equal(writes,0);
 writeSessionControl(select,'b');assert.equal(writes,1);assert.equal(select.value,'b');
 writeSessionControl(select,'b');assert.equal(writes,1);
});
