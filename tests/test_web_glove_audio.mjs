import assert from 'node:assert/strict';
import test from 'node:test';
import {createAnnouncer} from '../src/dexstation/server/web/announcer.mjs';
import {gloveRecordingCues} from '../src/dexstation/server/web/glove-recording.mjs';

function harness(initial = {}, voices = [{lang:'en-US'}]) {
 const store = new Map(Object.entries(initial)), spoken = [], tones = [], reads = [];
 let cancels = 0;
 class AudioContext {
  destination = {}; currentTime = 0;
  resume() {return Promise.resolve();}
  createGain() {return {gain:{},connect(){}};}
  createOscillator() {return {frequency:{},connect(){},start(){tones.push(this);},stop(at){this.stops=(this.stops||[]).concat(at);}};}
 }
 const host = {AudioContext, SpeechSynthesisUtterance:class {constructor(text){this.text=text;}},
  localStorage:{getItem:key=>{reads.push(key);return store.get(key)??null;},setItem:(key,value)=>store.set(key,value)},
  speechSynthesis:{getVoices:()=>voices,speak:cue=>spoken.push(cue),cancel:()=>{cancels++;spoken.at(-1)?.onerror();}}};
 const toggle = {setAttribute(key,value){this[key]=value;}};
 const audio = createAnnouncer(host,toggle);
 return {audio,host,toggle,store,spoken,tones,reads,cancels:()=>cancels};
}

test('speech selects only an American voice and falls back to a tone',()=>{
 const voices=[{lang:'zh-CN'},{lang:'en-GB'},{lang:'en-US'}];
 const {audio,spoken,tones}=harness({},voices);audio.unlock();
 audio.speak('Open');
 assert.equal(spoken[0].voice,voices[2]);assert.equal(spoken[0].lang,'en-US');
 spoken[0].onend();
 voices.pop();audio.speak('Close');
 assert.equal(spoken.length,1);assert.equal(tones.length,1);
});

test('higher speech interrupts, equal speech queues, and tones play independently',()=>{
 const {audio,spoken,tones,cancels}=harness();audio.unlock();
 audio.speak('info 1');
 audio.speak('info 2');
 audio.beep();
 audio.speak('warning 1','warning');
 audio.speak('warning 2','warning');
 audio.speak('info 3');
 audio.speak('error','error');
 audio.speak('warning 3','warning');
 assert.equal(cancels(),2);
 assert.deepEqual(spoken.map(cue=>cue.text),['info 1','warning 1','error']);
 assert.deepEqual(tones[0].stops,[.09]);
 spoken[0].onend(); // A late event from canceled speech must not advance the queue.
 assert.equal(spoken.at(-1).text,'error');
 for(const text of ['warning 2','warning 3','info 2','info 3']){
  spoken.at(-1).onend();assert.equal(spoken.at(-1).text,text);
 }
 assert.equal(cancels(),2);
 assert.equal(tones.length,1);
});

test('Sound off mutes all levels and tones, clears queues, and persists',()=>{
 const h=harness({'collection.gloveSound':'off'});
 assert.equal(h.toggle['aria-pressed'],'false');assert.equal(h.store.get('collection.sound'),'off');
 for(const level of ['error','warning','info']) h.audio.speak(level,level);
 h.audio.beep(true);assert.equal(h.spoken.length,0);assert.equal(h.tones.length,0);
 h.toggle.onclick();h.audio.speak('current');h.audio.speak('queued');h.audio.beep();
 h.toggle.onclick();assert.equal(h.tones[0].stops.at(-1),undefined);
 assert.equal(h.cancels(),1);
 h.spoken[0].onend();h.audio.speak('failure','error');h.audio.beep();
 assert.equal(h.spoken.length,1);assert.equal(h.tones.length,1);
 const reload={setAttribute(key,value){this[key]=value;}};
 createAnnouncer(h.host,reload);
 assert.equal(reload['aria-pressed'],'false');
 assert.equal(h.reads.filter(key=>key==='collection.gloveSound').length,1);
});

test('glove countdown, English step titles and completion retain protocol order',()=>{
 const {audio,spoken,tones}=harness();audio.unlock();
 const update=gloveRecordingCues(audio);
 for(const remaining_s of [5,5,4,4,3,2,1]) update({id:'a',phase:'countdown',remaining_s});
 const prompts=['Open','Fist','Thumb curl','Index curl','Middle curl','Ring curl','Pinky curl','Spread',
  'Pinch index','Pinch middle','Pinch ring','Pinch pinky','Free'];
 for(const [i,spoken_prompt] of prompts.entries()){
  const row={id:'a',phase:'recording',step:i+1,prompt:'显示提示',spoken_prompt,language:'zh'};
  update(row);update(row);
 }
 update({id:'a',phase:'completed',language:'zh'});update({id:'a',phase:'completed',language:'zh'});
 for(let i=0;i<prompts.length;i++)spoken[i].onend();
 assert.deepEqual(spoken.map(cue=>cue.text),[...prompts,'Done']);
 assert.equal(tones.length,6);assert.equal(tones.at(-1).frequency.value,1046);
});
