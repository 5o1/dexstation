import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import test from 'node:test';
import {PARTS} from '../src/dexstation/server/web/concept/input-states.mjs';

const svg=readFileSync(new URL('../src/dexstation/server/web/concept/bench.svg',import.meta.url),'utf8');
const css=readFileSync(new URL('../src/dexstation/server/web/overlay/collection.css',import.meta.url),'utf8');
const attrs=tag=>Object.fromEntries([...tag.matchAll(/([\w-]+)="([^"]*)"/g)].map(([,key,value])=>[key,value]));
const rules=[...css.matchAll(/([^{}]+)\{([^{}]*)\}/g)].map(([,selectors,body])=>({selectors:selectors.trim().split(',').map(s=>s.trim()),body}));

test('only concept parts replace the rectangle with a visible focus envelope',()=>{
 const parts=[...svg.matchAll(/<g\b[^>]*>/g)].map(([tag])=>attrs(tag)).filter(g=>g.class==='concept-part');
 assert.deepEqual(parts.map(g=>g.id).sort(),[...PARTS].sort());
 const scope='#takeoverLabels .concept-part';
 assert(rules.some(r=>r.selectors.includes(scope)&&/\boutline\s*:\s*none\b/.test(r.body)),'part groups must suppress the default outline');
 for(const pseudo of [':focus',':focus-visible']){
  assert(rules.some(r=>r.selectors.includes(scope+pseudo)&&/\bfilter\s*:\s*url\(#concept-part-envelope\)/.test(r.body)),`${pseudo} must show the silhouette envelope`);
 }
 assert(!rules.some(r=>r.selectors.some(s=>s.startsWith('#takeoverLabels')&&s.includes(':focus'))&&/\boutline\s*:\s*(?!none\b|0\b)/.test(r.body)),'no concept focus rectangle may override the envelope');
});

test('the SVG forms a colored contour from part alpha and preserves the state fill',()=>{
 const filter=svg.match(/<filter\b[^>]*id="concept-part-envelope"[^>]*>([\s\S]*?)<\/filter>/);
 assert(filter,'focus filter must exist');
 const primitives=[...filter[1].matchAll(/<(fe\w+)\b[^>]*>/g)].map(([tag,name])=>({name,...attrs(tag)}));
 const outer=primitives.find(p=>p.result==='outer'),inner=primitives.find(p=>p.result==='inner');
 for(const dilation of [outer,inner]){
  assert.equal(dilation?.name,'feMorphology');assert.equal(dilation.in,'SourceAlpha');assert.equal(dilation.operator,'dilate');
 }
 assert(Number(inner.radius)>0&&Number(outer.radius)>Number(inner.radius),'the band must have a gap and positive width');
 assert.deepEqual(primitives.find(p=>p.result==='band'),{name:'feComposite',in:'outer',in2:'inner',operator:'out',result:'band'});
 assert.equal(primitives.find(p=>p.name==='feFlood')?.['flood-color'],'var(--focus)');
 assert.deepEqual(primitives.find(p=>p.result==='envelope'),{name:'feComposite',in:'focus-color',in2:'band',operator:'in',result:'envelope'});
 assert.deepEqual(primitives.filter(p=>p.name==='feMergeNode').map(p=>p.in),['envelope','SourceGraphic']);
});
