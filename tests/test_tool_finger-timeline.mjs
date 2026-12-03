import assert from 'node:assert/strict';
import {execFileSync} from 'node:child_process';
import {readFileSync} from 'node:fs';
import test from 'node:test';
import {byClass, importPane, paneDom} from './fixtures/finger-timeline-dom.mjs';

const base='cacdf67e89f237d2c7dcf6abd1ca91472d8b35e3';
const modulePath='src/dexstation/task_plugins/xbox_gamepad_v3_4/web/autopilot-status.mjs';
const fixtures=JSON.parse(readFileSync(new URL('./fixtures/autopilot-timeline.json',import.meta.url)));
const escape=value=>value.replaceAll('&','&amp;').replaceAll('"','&quot;').replaceAll('<','&lt;');
function serialize(node, indent='') {
 const attributes=Object.entries(node.attributes).map(([key,value])=>` ${key}="${escape(value)}"`).join('');
 const style=node.style.display ? ' style="display: none;"' : '';
 const children=node.children.map(child=>serialize(child,indent+' '));
 const content=children.length ? `\n${children.join('\n')}\n${indent}` : escape(node.textContent);
 return `${indent}<${node.tagName}${attributes}${style}>${content}</${node.tagName}>`;
}
function renderFixture(module,{progress,width,height}) {
 const {root}=paneDom({width,height});
 module.mount(root,{config:{},addSessionControl(){},sessionOptions(){},
  status:()=>({autopilot:progress}),subscribe(fn){fn();}});
 const svg=byClass(root,'autopilot-art')[0];
 assert.equal(svg.namespaceURI,'http://www.w3.org/2000/svg');
 module.unmount(root);
 return serialize(svg)+'\n';
}
let oldSource;
try {
 oldSource=execFileSync('git',['show',`${base}:${modulePath}`],{cwd:new URL('../',import.meta.url),encoding:'utf8',stdio:['ignore','pipe','ignore']});
} catch {
 // The committed SVGs also work in source archives and shallow clones.
}
const before=oldSource && await import('data:text/javascript;base64,'+Buffer.from(oldSource).toString('base64'));
const after=await importPane('autopilot-status.mjs');

test('the shared renderer preserves the committed autopilot SVGs',()=>{
 for(const [name,fixture] of Object.entries(fixtures)){
  const expected=readFileSync(new URL(`./fixtures/autopilot-timeline-${name}.svg`,import.meta.url),'utf8');
  assert.equal(renderFixture(after,fixture),expected,name);
 }
});

test('autopilot SVGs match the renderer at the base commit',{skip:!before && 'base commit unavailable'},()=>{
 for(const [name,fixture] of Object.entries(fixtures)){
  const expected=readFileSync(new URL(`./fixtures/autopilot-timeline-${name}.svg`,import.meta.url),'utf8');
  assert.equal(renderFixture(before,fixture),expected,name);
 }
});
