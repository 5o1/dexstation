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
  result.values.source=result.sources.includes(source)?source:
   result.sources.includes(choices.source)?choices.source:
   mode==='real_robot'?result.sources[0]:
   result.sources.includes(catalog.defaults?.source)?catalog.defaults.source:result.sources[0];
 }
 return result;
}

const STOP_STATES = ['starting', 'running', 'stopping'];

export function realStopText(level, result) {
 const parts = [level === 'estop' ? '急停' : 'HALT'];
 if (result.hands) parts.push(`hands: ${result.hands}`);
 if (result.writer) parts.push(`writer: ${result.writer}`);
 if (result.error_code != null) parts.push(`error: ${result.error_code}`);
 for (const side of ['left', 'right']) {
  const arm = result.arms?.[side];
  if (!arm) continue;
  const reading = arm.reasserted || arm;
  const values = [reading.state, reading.power_state && `power: ${reading.power_state}`];
  if (reading.error_code != null) values.push(`error: ${reading.error_code}`);
  if (reading.readback_error_code) values.push(`readback error: ${reading.readback_error_code}`);
  if (reading.power_error || reading.readback_error) values.push('error');
  if (values.some(Boolean)) parts.push(`${side}: ${values.filter(Boolean).join(' / ')}`);
 }
 return parts.join(' · ');
}

export function sessionStopControls({request, stop, button, banner, cue, unlock, now}) {
 let sessionKey, started = false, results = {}, lastText = '';

 function present() {
  const level = results.estop ? 'estop' : results.halt ? 'halt' : null;
  const text = level ? realStopText(level, results[level]) : '';
  if (text === lastText) return;
  lastText = text;
  banner(text, level);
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
