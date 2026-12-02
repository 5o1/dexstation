// Pure projection shared by the header and plugin-registered session controls.
export function sessionControlState(status, choices = {}, catalog) {
 const active = ['starting','running','stopping'].includes(status.session_state);
 const result = {active, disabled:active, values:active ? {...(status.session_options || {})} : {...choices}};
 if(catalog){
  result.sources=catalog.sources_by_mode?.[status.mode||catalog.mode]||catalog.sources;
  const source=active?(status.session_options?.source??status.source):result.values.source;
  const mode=status.mode||catalog.mode;
  for(const [key,entries,id,defaultValue] of [
   ['workbench',catalog.workbenches,'id',catalog.defaults?.workbench],
   ['backend',catalog.backends?.filter(entry=>entry.available),'name',catalog.defaults?.backend]
  ]){
   if(!entries)continue;
   const applicable=entries.filter(entry=>entry.modes.includes(mode)&&
    (key!=='workbench'||mode!=='real_robot'||!catalog.physical_workbench||
     [entry.id,...entry.ancestors||[]].includes(catalog.physical_workbench)));
   result[key+'Choices']=applicable;
   const selected=result.values[key];
   const current=key==='workbench'&&active ? status.workbench?.name : undefined;
   const physical=key==='workbench'&&mode==='real_robot'?catalog.physical_workbench:undefined;
   result.values[key]=[selected,current,defaultValue,physical].find(value=>applicable.some(entry=>entry[id]===value))??applicable[0]?.[id]??'';
  }
  const workbench=result.workbenchChoices?.find(entry=>entry.id===result.values.workbench);
  const lineage=[workbench?.id??catalog.workbench?.name,...(workbench?.ancestors??[])];
  const supportsWorkbench=name=>{
   const required=catalog.source_requirements?.[name]?.workbench;
   return !required?.length||required.some(id=>lineage.includes(id));
  };
  result.sources=result.sources.filter(supportsWorkbench);
  const external=active&&mode!=='real_robot'&&typeof source==='string'&&source.trim();
  if(external&&!result.sources.includes(source)&&supportsWorkbench(source))result.sources.push(source);
  if(catalog.tasks && result.workbenchChoices){
   const applicable=catalog.tasks.filter(task=>!task.workbenches?.length||
    task.workbenches.some(id=>id==='*'||lineage.includes(id)));
   result.taskChoices=applicable;
   result.values.task=[result.values.task,status.task?.id,catalog.defaults?.task]
    .find(id=>applicable.some(task=>task.id===id))??applicable[0]?.id??'';
  }
  result.values.source=result.sources.includes(source)?source:
   result.sources.includes(choices.source)?choices.source:
   mode==='real_robot'?result.sources[0]:
   result.sources.includes(catalog.defaults?.source)?catalog.defaults.source:result.sources[0];
  const clock = catalog.session_option_declarations?.clock;
  if(clock?.modes.includes(mode)){
   result.clockChoices=clock.values;
   const selected=active ? result.values.clock : choices.clockBySource?.[result.values.source];
   result.values.clock=clock.values.includes(selected) ? selected : catalog.source_defaults?.[result.values.source]?.clock;
  }
 }
 return result;
}

const STOP_STATES = ['starting', 'running', 'stopping'];

const ARMS = {left: 'Left', right: 'Right'};

export function armInputAnnouncements(speak) {
 let session, previous = {};
 return state => {
  const active = state.source === 'ros2' && state.capabilities?.arm_input_cue !== false &&
   ['starting', 'running'].includes(state.session_state);
  if (!active || session !== state.session_id) previous = {};
  session = state.session_id;
  if (!active) return;
  for (const [side, label] of Object.entries(ARMS)) {
   const available = state.arm_input?.[side]?.available;
   if (available === false && previous[side] === true) speak(`${label} arm input lost`, 'warning');
   if (typeof available === 'boolean') previous[side] = available;
  }
 };
}

export function estopFailures(result = {}) {
 const failures = [];
 if (result.error_code != null || ['signal_error', 'writer_exited', 'no_real_session'].includes(result.writer))
  failures.push('E-stop request failed');
 for (const [side, label] of Object.entries(ARMS)) {
  const arm = result.arms?.[side];
  if (!arm || arm.state === 'no_sdk_object') continue;
  const reading = arm.reasserted || arm;
  if (reading.power_state !== 'off') failures.push(`${label} arm power-off failed`);
 }
 return failures;
}

export function sessionStopControls({request, stop, button, speak, unlock, now}) {
 let sessionKey, started = false, results = {};
 const announced = new Set();

 function present() {
  for (const failure of estopFailures(results.estop)) {
   if (announced.has(failure)) continue;
   announced.add(failure);
   speak(failure, 'error');
  }
 }

 function update(state, managed) {
  const real = state.mode === 'real_robot';
  const key = real ? state.session_id ?? '' : null;
  if (key !== sessionKey) {
   sessionKey = key;
   started = false;
   results = {};
   announced.clear();
  }
  if (real) {
   for (const level of ['halt', 'estop']) {
    const result = state.real_stop?.[level];
    if (result) {
     results[level] = {...results[level], ...result};
     started = true;
    }
   }
  }
  const disabled = !managed || !STOP_STATES.includes(state.session_state);
  button({disabled, estop: !disabled && real && started});
  present();
 }

 function click(state, managed) {
  update(state, managed);
  if (!managed || !STOP_STATES.includes(state.session_state)) return;
  if (state.mode !== 'real_robot') return stop();
  unlock();
  const level = started ? 'estop' : 'halt';
  const key = sessionKey;
  const report = result => {
   if (key !== sessionKey) return;
   results[level] = {...results[level], ...result,
    arms: {...result.arms, ...results[level]?.arms}};
   present();
  };
  const response = request(`/api/v1/real/${level}`, {clicked_wall_ms: now()})
   .then(report, error => report({error_code: error.body?.error_code || 'request_failed'}));
  started = true;
  button({disabled: false, estop: true});
  return level === 'halt' ? stop() : response;
 }

 return {update, click};
}
