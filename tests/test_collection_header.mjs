import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import test from 'node:test';
import vm from 'node:vm';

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
 for(const id of ['task','source','replay','retarget','motionProfile','backend','duration','taskSessionControls','launch','endSession','signalSource']){
  const node=byId(id);assert(inRow(node,'session-row'),id);
  assert(!ancestors(node).some(p=>p.tag==='details'&&!('open' in p.attrs)),`${id} must not be collapsed`);
 }
 assert.equal(byId('launch').attrs.form,'sessionForm');
 assert(!ancestors(byId('sessionStatus')).includes(byId('sessionForm')));
 assert(html.includes("$('launch').hidden=$('sessionForm').hidden=$('library').hidden=!managed"));
 for(const id of ['startRecord','stopRecord','addNote','remoteToggle','recording','inputChain','gloveControls','snapshotPanel','snapshotList','gloveRecordingControls','cameraPanel','recentEvents','episodes','videoStatus','metrics','disk','integrity','recordDetails','viewToolbar','auxiliaryStatus'])assert(inRow(byId(id),'tools-row'),id);
 for(const marker of ['<!-- service-presentation -->','<!-- service-modes -->','<!-- service-dialogs -->','function offerCan(error){throw error;}'])assert(html.includes(marker),marker);
 assert(html.indexOf('<!-- service-modes -->')>html.indexOf('id="modeSwitch"'));
 assert(html.indexOf('<!-- service-modes -->')<html.indexOf('</div>',html.indexOf('id="modeSwitch"')));
 assert.equal(byId('signalSource').attrs['aria-label'],'Signal');
 assert.equal(byId('remoteToggle').attrs.role,'switch');
 assert.equal(byId('recording').parent,byId('recordingGroup'));
 assert.equal(byId('recordDetails').parent,byId('recordingGroup'));
 assert.equal(byId('sessionStatus').attrs.role,'status');
 assert.equal(byId('launch').parent,byId('endSession').parent);
 assert.equal(byId('launch').parent,byId('sessionStatus').parent);
 assert.equal(byId('videoStatus').parent,byId('auxiliaryStatus').parent);
 assert(!ancestors(byId('auxiliaryStatus')).includes(byId('viewToolbar')));
});

test('every icon action has a name, immediate tooltip, SVG and keyboard semantics',()=>{
 const icons=nodes.filter(n=>n.attrs.class?.split(' ').includes('icon-button'));
 assert.equal(icons.length,13);
 for(const icon of icons){
  const name=icon.attrs['aria-label'];assert(name?.trim());
  assert.equal(icon.attrs.title,undefined,'no native title: it would show a second, delayed tooltip');assert.equal(icon.attrs['data-tooltip'],name);
  assert(['button','summary'].includes(icon.tag));assert.notEqual(icon.attrs.tabindex,'-1');
  assert(nodes.some(n=>n.tag==='svg'&&n.parent===icon&&n.attrs['aria-hidden']==='true'));
 }
 const css=readFileSync(new URL('../src/dexstation/server/web/overlay/collection.css',import.meta.url),'utf8');
 assert(css.includes('.icon-button:hover::after,.icon-button:focus-visible::after{visibility:visible}'));
 assert(css.includes('.icon-button[aria-pressed=true]'));
});

test('replay visibility follows Input and start-only controls lock without losing values',()=>{
 const ids=['task','source','replay','motionProfile','backend','duration','taskStartSettings','replayLabel','retarget','signalSource'];
 const elements=Object.fromEntries(ids.map(id=>[id,{value:id==='source'?'udp':`chosen-${id}`,disabled:false}]));
 const source=html.slice(html.indexOf('function showSessionSettings('),html.indexOf('function show(state)'));
 const show=vm.runInNewContext(source+';showSessionSettings',{$:id=>elements[id]});
 for(const session_state of ['idle','starting','running','stopping','stopped','failed']){
  for(const input of ['udp','replay','ros2']){
   elements.source.value=input;const before=ids.map(id=>elements[id].value);show({session_state});
   assert.equal(elements.replayLabel.hidden,input!=='replay');
   for(const id of ids.slice(0,7))assert.equal(elements[id].disabled,['starting','running','stopping'].includes(session_state),id);
   assert.equal(elements.retarget.disabled,false);assert.equal(elements.signalSource.disabled,false);
   assert.deepEqual(ids.map(id=>elements[id].value),before);
  }
 }
 assert(html.includes("$('source').onchange=()=>{$('replayLabel').hidden=$('source').value!=='replay';show(lastState)}"));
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
