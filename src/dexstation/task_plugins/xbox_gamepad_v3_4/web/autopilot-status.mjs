// Task-owned session options and read-only progress.
import {mountTimeline} from '/tools/finger-timeline/index.mjs';

// Mirrors autopilot_plan.ASSIGNMENT / CONTROL_SIDE; tested against Python.
 export const controlLanes = {"dpad_up":0,"dpad_down":0,"dpad_left":0,"dpad_right":0,"ls":0,"l3":0,"lb":1,"lt":1,"a":2,"b":2,"x":2,"y":2,"rs":2,"r3":2,"rb":3,"rt":3};
export const hands=['left','right'].map(side=>({
 side,label:side.toUpperCase(),lanes:['thumb','index'].map(finger=>({
  label:`${side[0].toUpperCase()}${side.slice(1)} ${finger}`,shortLabel:finger
 }))
}));

function timelineData(progress) {
 if(!progress)return null;
 const {timeline,last_task:previous}=progress;
 const steps=[],seen=new Set();
 for(const [rows,scored] of [[previous?.steps || [],true],[timeline?.steps || [],false],[timeline?.next_steps || [],false]])for(const step of rows){
  const key=`${step.key}@${step.start}`;
  if(!seen.has(key)){seen.add(key);steps.push({...step,scored});}
 }
 const now=progress.now ?? 0;
 const switchSpans=hands.flatMap(({side})=>{
  const arm=progress.arms_detail?.[side];
  return !arm || arm.state==='ready' ? [] : [{
   side,state:arm.state,start:arm.switch_started ?? now,
   end:now+(arm.state==='moving' ? arm.remaining_s : 0),late_s:arm.late_s
  }];
 });
 return {now,steps,switchSpans,falsePresses:previous?.false_triggers,
  boundaries:[...new Set([previous,timeline?.task,timeline?.next_task].filter(Boolean).flatMap(task=>[task.start,task.end]).filter(Number.isFinite))],
  score:{total:progress.steps || 0,success:progress.success || 0,falseTotal:progress.false_triggers || 0,
   falseByControl:progress.false_by_control || {},medianLatency:progress.categories?.all?.latency_s?.median}};
}
export function mount(root, api) {
 const document = root.ownerDocument;
 const control = document.createElement('span'), shadow = control.attachShadow({mode:'open'});
 const style = document.createElement('style');
 style.textContent = ':host{font:inherit}label{display:inline-flex;align-items:center;gap:3px;white-space:nowrap;margin-right:8px}select{font:inherit;padding:3px 6px;margin:0;border:1px solid var(--line);border-radius:2px;min-width:0;background:var(--bg);color:var(--text)}select:focus-visible{outline:1px solid var(--focus);outline-offset:1px}';
 const label = document.createElement('label');label.textContent = 'Task set';
 const select = document.createElement('select');select.id = 'autopilotTasks';
 select.setAttribute('aria-label', 'Task set');
 const taskId = api.status().task?.id;
 const task = api.config.tasks?.find(row => row.id === taskId);
 const taskSets = task?.task_sets?.ik_autopilot;
 const files = taskSets?.files ?? [];
 for (const path of files) {
  const option = document.createElement('option');option.value = path;option.textContent = path.split('/').pop();select.append(option);
 }
 select.value = taskSets?.default ?? files[0] ?? '';
 label.append(select);shadow.append(style,label);api.addSessionControl(control, {autopilot_tasks:select});
 api.sessionOptions(() => ({autopilot_tasks:select.value || null}));
 // Pane body. Session controls above are owned by the shell contract.
 paneDisposers.get(root)?.();
 const timeline=mountTimeline(root,{hands,controlLanes,idPrefix:'autopilot',label:'Autopilot finger timeline',waitingText:'Waiting for autopilot'});
 const dispose=()=>{timeline.dispose();paneDisposers.delete(root);};
 paneDisposers.set(root,dispose);
 api.subscribe(()=>timeline.update(timelineData(api.status().autopilot)));
 return dispose;
}
const paneDisposers=new Map();
export function unmount(root) {if(root)paneDisposers.get(root)?.();else for(const dispose of [...paneDisposers.values()])dispose();}
