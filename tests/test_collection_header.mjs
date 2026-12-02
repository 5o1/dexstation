import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import test from 'node:test';
import vm from 'node:vm';
import {sessionControlState} from '../src/dexstation/server/web/session-controls.mjs';
import {writeSessionControl} from '../src/dexstation/server/web/overlay/header-presentation.mjs';

const html=readFileSync(new URL('../src/dexstation/server/web/index.html',import.meta.url),'utf8');
// Track static element ancestry, ignoring executable text and SVG self-closing tags.
const markup=html.replace(/<(script|style)\b[^>]*>[\s\S]*?<\/\1>/g,'');
const nodes=[],stack=[];
for(const match of markup.matchAll(/<!--[^]*?-->|<\/?([\w-]+)\b([^>]*?)>/g)){
 if(!match[1])continue;
 const [tag,name,attrs]=match;
 if(tag.startsWith('</')){assert.equal(stack.pop()?.tag,name,`Unbalanced ${tag}`);continue;}
 const node={tag:name,attrs:Object.fromEntries([...attrs.matchAll(/([\w-]+)(?:="([^"]*)")?/g)].map(m=>[m[1],m[2]??''])),parent:stack.at(-1)};
 nodes.push(node);
 if(!tag.endsWith('/>')&&!['meta','link','input','img','br','hr'].includes(name))stack.push(node);
}
assert.equal(stack.length,0);
const byId=id=>{const matches=nodes.filter(n=>n.attrs.id===id);assert.equal(matches.length,1,`Unique #${id}`);return matches[0];};
const ancestors=node=>{const result=[];for(let p=node.parent;p;p=p.parent)result.push(p);return result;};
const inRow=(node,row)=>ancestors(node).some(p=>p.attrs.class?.split(' ').includes(row));

test('session settings stay inline and all action IDs and service hooks remain',()=>{
 for(const id of ['task','source','replay','retarget','motionProfile','backend','taskSessionControls','launch','endSession','sound','signalSource']){
  const node=byId(id);assert(inRow(node,'session-row'),id);
  assert(!ancestors(node).some(p=>p.tag==='details'&&!('open' in p.attrs)),`${id} must not be collapsed`);
 }
 assert.equal(byId('launch').attrs.form,'sessionForm');
 assert(!ancestors(byId('sessionStatus')).includes(byId('sessionForm')));
 assert(html.includes("$('launch').hidden=$('sessionForm').hidden=$('library').hidden=!managed"));
 for(const id of ['startRecord','stopRecord','addNote','recording','inputChain','gloveControls','snapshotPanel','snapshotList','gloveRecordingControls','cameraPanel','recentEvents','episodes','videoStatus','metrics','disk','integrity','recordDetails','viewToolbar','auxiliaryStatus'])assert(inRow(byId(id),'tools-row'),id);
 for(const marker of ['<!-- service-presentation -->','<!-- service-dialogs -->','function offerCan(error){throw error;}'])assert(html.includes(marker),marker);
 assert.equal(byId('signalSource').attrs['aria-label'],'Signal');
 assert.equal(byId('recording').parent,byId('recordingGroup'));
 assert.equal(byId('recordDetails').parent,byId('recordingGroup'));
 assert.equal(byId('sessionStatus').attrs.role,'status');
 assert.equal(byId('launch').parent,byId('endSession').parent);
 assert.equal(byId('launch').parent,byId('sessionStatus').parent);
 assert.equal(byId('videoStatus').parent,byId('auxiliaryStatus').parent);
 assert(!ancestors(byId('auxiliaryStatus')).includes(byId('viewToolbar')));
});

test('every icon action has a name tooltip, SVG and keyboard semantics',()=>{
 const icons=nodes.filter(n=>n.attrs.class?.split(' ').includes('icon-button'));
 assert.equal(icons.length,14);
 for(const icon of icons){
  const name=icon.attrs['aria-label'];assert(name?.trim());
  assert.equal(icon.attrs.title,undefined,'no native title: it would show a second, delayed tooltip');assert.equal(icon.attrs['data-tooltip'],name);
  assert(['button','summary'].includes(icon.tag));assert.notEqual(icon.attrs.tabindex,'-1');
  assert(nodes.some(n=>n.tag==='svg'&&n.parent===icon&&n.attrs['aria-hidden']==='true'));
 }
 const css=readFileSync(new URL('../src/dexstation/server/web/overlay/collection.css',import.meta.url),'utf8');
 assert(css.includes('.icon-button:hover::after,.icon-button:focus-visible::after{visibility:visible}'));
 assert.match(css,/#controls\{[^}]*z-index:30/);
 assert.match(css,/\.icon-button::after\{[^}]*z-index:40/);
 assert(css.includes('.icon-button[aria-pressed=true]'));
});

test('session settings bind accepted options and restore the operator draft',()=>{
 const ids=['task','source','replay','motionProfile','backend','taskStartSettings','replayLabel','retarget','clock','clockLabel'];
 const elements=Object.fromEntries(ids.map(id=>[id,{value:id==='source'?'udp':`chosen-${id}`,disabled:false}]));
 const fields={task:elements.task,source:elements.source,replay:elements.replay,motion_profile:elements.motionProfile,backend:elements.backend,retarget:elements.retarget};
 const source=html.slice(html.indexOf('function showSessionSettings('),html.indexOf('function show(state)'));
 elements.source.options=['udp','replay','ros2'].map(value=>({value}));
 elements.clock.options=[];
 const context={$:id=>elements[id],sessionControlState,writeSessionControl,sessionFields:fields,operatorChoices:{},settingsBound:false,config:{sources:['udp','replay','ros2']},d:{source:'udp'}};
 const show=vm.runInNewContext(source+';showSessionSettings',context);
 const choices=Object.fromEntries(Object.entries(fields).map(([key,control])=>[key,control.value]));
 for(const session_state of ['starting','running','stopping']){
  show({session_state,session_options:{task:'remote-task',source:'replay',replay:'/other/session',motion_profile:'station',backend:'sapien',retarget:'remote-retarget'}});
  for(const control of Object.values(fields))assert.equal(control.disabled,true);
  assert.equal(elements.task.value,'remote-task');assert.equal(elements.source.value,'replay');assert.equal(elements.replayLabel.hidden,false);
 }
 show({session_state:'stopped',session_options:null});
 for(const [key,control] of Object.entries(fields)){assert.equal(control.disabled,false);assert.equal(control.value,choices[key]);}
 assert.equal(elements.replayLabel.hidden,true);
 assert(html.includes('const settings=showSessionSettings(state)'));
});

test('glove icon toggles preserve saved layers and send the existing API payload',()=>{
 const buttons=Object.fromEntries(['enabled','A','C'].map(key=>[key,{setAttribute(name,value){this[name]=value;}}]));
 const stored=[],sent=[],layers={enabled:false,A:true,C:false};
 const source=html.slice(html.indexOf("for(const key of ['enabled','A','C'])"),html.indexOf('const d=config.defaults'));
 vm.runInNewContext(source,{gloveLayers:layers,$:()=>({querySelector:selector=>buttons[selector.match(/"(.*?)"/)[1]]}),localStorage:{setItem:(...v)=>stored.push(v)},videoSession:'fake',action:fn=>fn(),sendGloveLayers:()=>sent.push({...layers})});
 for(const key of ['enabled','A','C']){
  assert.equal(buttons[key]['aria-pressed'],String(layers[key]));const before=layers[key];buttons[key].onclick();
  assert.equal(layers[key],!before);assert.equal(buttons[key]['aria-pressed'],String(!before));
  assert.deepEqual(JSON.parse(stored.at(-1)[1]),layers);assert.deepEqual(sent.at(-1),layers);
 }
});
