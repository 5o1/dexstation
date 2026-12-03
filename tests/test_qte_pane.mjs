import assert from 'node:assert/strict';
import test from 'node:test';
import {byClass, importPane, paneDom} from './fixtures/finger-timeline-dom.mjs';

const {mount, spokenCue, timelineData, unmount}=await importPane('qte.mjs');
const cue=(id,control,t_c,fields={})=>({trial_id:id,control,t_c,T_w:0.5,n:1,kind:'press_n',sim_time_s:t_c-.4,...fields});
const reveals=[
 cue('hit','a',7),
 cue('miss','lb',7.6),
 cue('wrong','x',8.2),
 cue('short','lt',8.8,{kind:'hold_t',T_w:.8,t:1.25,n:null}),
 cue('early','rb',9.4),
 cue('active','b',10,{n:6}),
 cue('next','ls',10.8,{kind:'hold_t',T_w:2,t:.25,n:null,target_theta_rad:Math.PI/2,target_r:.75}),
];
const verdict=(trial_id,reason='',diagnostics)=>({trial_id,status:reason?'failed':'satisfied',reason,diagnostics});
const fixture=()=>({
 run_id:'recording',audio:false,replay:false,now_s:10.2,duration_s:19.6,episode:1,episode_count:2,trial_count:13,
 reveals,current:reveals[5],window_open:true,upcoming:reveals.slice(6),
 verdicts:[verdict('hit','',{onset_latency_s:.063}),verdict('miss','Missed'),verdict('wrong','Wrong control'),
  verdict('short','Too short',{release_s:9.25}),verdict('early','Early')],
 levels:{easy:{passed:1,judged:2},intermediate:{passed:0,judged:3}},
 false_presses:[{control:'rt',time_s:8.4}],
});
function mounted(state,cellId='qte_replay') {
 let current, notify;
 const view=paneDom({cellId});
 const audio=[];
 const update=state=>{current=state ? {task:{cell_state:{qte:state}}} : {};notify?.();};
 update(state);
 mount(view.root,{config:{},status:()=>current,subscribe(fn){notify=fn;fn();},speak:text=>audio.push(text)});
 return {...view,update,audio};
}
const visible=node=>!node.hidden && node.style.display!=='none';
const note=(root,id)=>byClass(root,'note').find(node=>node.attributes['data-step']===id);

test('spoken cues keep the established control names and phrasing',()=>{
 assert.equal(spokenCue({control:'a',kind:'press_n',n:1}),'A');
 assert.equal(spokenCue({control:'b',kind:'press_n',n:10}),'10 presses, B');
 assert.equal(spokenCue({control:'lt',kind:'hold_t',t:1}),'Hold LT');
 assert.equal(spokenCue({control:'dpad_left',kind:'press_n',n:1}),'D-pad left');
});

test('QTE trials use the shared judgment, failure, tail, upcoming, and score marks',()=>{
 const state=fixture();
 const {root}=mounted(state,'qte');
 const data=timelineData(state);
 assert.equal(data.steps.length,reveals.length);
 assert.deepEqual(data.steps.map(({state,failure})=>[state,failure]),[
  ['ok',undefined],['err','miss'],['err','same_group_false'],['err','not_held'],
  ['err','early'],['active',undefined],['upcoming',undefined],
 ]);
 assert.equal(data.steps[3].end,reveals[3].t_c+reveals[3].T_w);
 assert.equal(data.steps[6].end,12.8);
 assert.equal(data.steps[6].direction,'up');
 assert.equal(data.steps[6].amount,.75);
 assert.equal(byClass(note(root,'hit'),'latency')[0].textContent,'+63');
 assert(visible(byClass(note(root,'short'),'lost-hold')[0]));
 assert.equal(byClass(note(root,'next'),'hold-tail')[0].attributes.width,'10');
 assert(visible(byClass(note(root,'next'),'hold-tail')[0]));
 assert(!visible(byClass(note(root,'active'),'hold-tail')[0]));
 assert.equal(byClass(note(root,'active'),'run-count')[0].textContent,'×6');
 assert.equal(byClass(note(root,'early'),'note')[0].attributes['data-failure'],'early');
 assert.equal(byClass(note(root,'next'),'note')[0].attributes['data-state'],'upcoming');
 const notch=byClass(root,'false-notch')[0];
 assert.match(notch.attributes.d,/h8l-4,6z$/);
 assert.equal(byClass(root,'score-line')[0].textContent,'Ep 1/2 · 5/13 · 10/20s  Easy 1/2  Int 0/3');
 unmount(root);
});

test('replay paints the same score and notes and clears them on reset and rewind',()=>{
 const state=fixture(), live=mounted(state,'qte'), replay=mounted({...state,replay:true});
 const score=view=>byClass(view.root,'score-line')[0].textContent;
 const notes=view=>byClass(view.root,'note').filter(visible).map(node=>node.attributes);
 assert.equal(score(live),score(replay));
 assert.deepEqual(notes(live),notes(replay));
 assert.deepEqual(replay.audio,[]);
 replay.update(null);
 assert(!visible(byClass(replay.root,'autopilot-art')[0]));
 replay.update({...state,replay:true,now_s:1,episode:0,reveals:[],upcoming:[],current:null,window_open:false,
  verdicts:[],levels:{},false_presses:[]});
 assert.equal(score(replay),'Positioning · 0/13 · 1/20s');
 assert.deepEqual(notes(replay),[]);
 assert.deepEqual(replay.audio,[]);
 unmount();
});

test('real QTE shows waiting reasons and announces the start move once per entry',()=>{
 const waiting={replay:false,real:{state:'waiting',reasons:[
  'hand_unmeasured:right','start_path_blocked:right:wrist:gamepad',
 ]}};
 const view=mounted(waiting,'qte');
 const label=byClass(view.root,'qte-real-status')[0];
 assert(visible(label));
 assert.match(label.textContent,/Hand position unavailable \(right\)/);
 assert.match(label.textContent,/Move the arm with a certified rollout\./);
 const announce={replay:false,real:{state:'announce',reasons:[]}};
 view.update(announce);
 view.update(announce);
 assert.deepEqual(view.audio,['Autopilot moving to start.']);
 view.update({...fixture(),real:{state:'running',reasons:[]}});
 assert.equal(label.textContent,'Running');
 view.update({...announce,real:{state:'to_start',reasons:[]}});
 assert.equal(label.textContent,'Moving to start');
 assert.deepEqual(view.audio,['Autopilot moving to start.']);
 view.update(null);
 assert(!visible(label));
 unmount(view.root);
});
