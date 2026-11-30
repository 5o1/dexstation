// Pure projection shared by the header and plugin-registered session controls.
export function sessionControlState(status, choices = {}, catalog) {
 const active = ['starting','running','stopping'].includes(status.session_state);
 const result = {active, disabled:active, values:active ? {...(status.session_options || {})} : {...choices}};
 if(catalog){
  result.sources=catalog.sources_by_mode?.[status.mode||catalog.mode]||catalog.sources;
  const source=active?(status.session_options?.source??status.source):result.values.source;
  const mode=status.mode||catalog.mode;
  const external=active&&mode!=='real_robot'&&typeof source==='string'&&source.trim();
  if(external&&!result.sources.includes(source))result.sources=[...result.sources,source];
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
  if(catalog.tasks && result.workbenchChoices){
   const workbench=result.workbenchChoices.find(entry=>entry.id===result.values.workbench);
   const lineage=[workbench?.id,...workbench?.ancestors||[]];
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
 }
 return result;
}

const STOP_STATES = ['starting', 'running', 'stopping'];

const ARMS = {left: '左臂', right: '右臂'};

// Operator-facing outcome only: level, then per-arm power readback for arms that were connected.
export function realStopText(level, result) {
 const name = level === 'estop' ? '急停' : '停住';
 if (result.error_code != null && !result.arms) return `${name}未送达`;
 const parts = [name];
 if (level === 'estop') {
  for (const side of ['left', 'right']) {
   const arm = result.arms?.[side];
   if (!arm || arm.state === 'no_sdk_object') continue;
   const reading = arm.reasserted || arm;
   if (reading.power_state === 'off') parts.push(`${ARMS[side]}已断电`);
   else if (reading.power_state || reading.error_code != null || reading.power_error || reading.readback_error)
    parts.push(`${ARMS[side]}未断电`);
  }
 }
 return parts.join(' · ');
}

export function sessionStopControls({request, stop, button, cue, unlock, now}) {
 let sessionKey, started = false, results = {}, lastText = '';

 function present() {
  const level = results.estop ? 'estop' : results.halt ? 'halt' : null;
  const text = level ? realStopText(level, results[level]) : '';
  if (text === lastText) return;
  lastText = text;
  if (text) cue(level);
 }

 function update(state, managed) {
  const real = state.mode === 'real_robot';
  const key = real ? state.session_id ?? '' : null;
  if (key !== sessionKey) {
   sessionKey = key;
   started = false;
   results = {};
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
