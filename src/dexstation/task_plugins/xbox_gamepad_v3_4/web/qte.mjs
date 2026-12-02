// Task pane for the live and recorded QTE event projection.
const controls = {
 a:'A', b:'B', x:'X', y:'Y', lb:'LB', rb:'RB', lt:'LT', rt:'RT',
 l3:'L3', r3:'R3', ls:'LS', rs:'RS', view:'View', menu:'Menu',
 guide:'Guide', share:'Share', dpad_up:'D-pad ↑', dpad_right:'D-pad →',
 dpad_down:'D-pad ↓', dpad_left:'D-pad ←',
};
const directions = ['→', '↗', '↑', '↖', '←', '↙', '↓', '↘'];
const seconds = value => `${value.toFixed(value < 1 ? 3 : 2)} s`;
const controlName = control => controls[control] ?? control.toUpperCase();

export function glyph(cue) {
 const name = controlName(cue.control);
 if (cue.target_theta_rad == null) return name;
 const direction = Math.round(cue.target_theta_rad / (Math.PI / 4));
 return `${name} ${directions[((direction % 8) + 8) % 8]}`;
}

export function spokenCue(cue) {
 const name = controlName(cue.control)
  .replace('↑', 'up').replace('→', 'right').replace('↓', 'down').replace('←', 'left');
 if (cue.kind === 'hold_t') return `Hold ${name}`;
 return cue.n === 1 ? name : `${cue.n} presses, ${name}`;
}

// Same-screen prompt for the operator: the shell shows task banners over the
// main simulation view. Empty when no unjudged cue is pending.
export function bannerText(state) {
 const cue = state?.current;
 if (!cue || state.complete) return null;
 if (state.verdicts?.some(item => item.trial_id === cue.trial_id)) return null;
 const action = cue.kind === 'press_n' ? `Press ×${cue.n}` : `Hold ${seconds(cue.t)}`;
 const timing = state.window_open ? `${seconds(Math.max(0, cue.t_c + cue.T_w - state.now_s))} left`
  : cue.t_c > state.now_s ? `in ${seconds(cue.t_c - state.now_s)}` : null;
 return [glyph(cue), action, timing].filter(Boolean).join(' · ');
}

function element(tag, text = '', className = '') {
 const node = document.createElement(tag);
 node.className = className;
 node.textContent = text;
 return node;
}

function meter(label) {
 const bar = element('progress');
 bar.max = 1;
 bar.value = 0;
 bar.setAttribute('aria-label', label);
 return bar;
}

function settings(api) {
 const task = api.config.tasks?.find(entry => entry.id === api.status().task?.id);
 const profiles = task?.task_sets?.qte;
 if (!profiles) return;
 const profile = element('select');
 for (const path of profiles.files) {
  const option = element('option', path.split('/').at(-1).replace(/\.json$/, ''));
  option.value = path;
  profile.append(option);
 }
 profile.value = profiles.default;
 const seed = element('input');
 seed.type = 'number';
 seed.min = '0';
 seed.max = String(Number.MAX_SAFE_INTEGER);
 seed.step = '1';
 seed.value = '1';
 const profileLabel = element('label', 'QTE profile ');
 profileLabel.append(profile);
 const seedLabel = element('label', 'Session seed ');
 seedLabel.append(seed);
 const row = element('span');
 row.append(profileLabel, seedLabel);
 api.addSessionControl(row, {autopilot_tasks:profile, seed});
 api.sessionOptions(() => {
  if (api.status().source !== 'qte') return {};
  if (!seed.validity.valid) throw new Error('Enter a nonnegative whole-number session seed.');
  return {autopilot_tasks:profile.value || null, seed:seed.value === '' ? null : seed.valueAsNumber};
 });
}

export function mount(root, api) {
 const livePane = root.getRootNode().host?.dataset.cellId === 'qte';
 if (livePane) settings(api);
 const style = element('style', `
 .qte{display:grid;gap:.45rem;color:inherit;font-variant-numeric:tabular-nums}
 .qte [hidden]{display:none}
 .qte-progress,.qte-chips,.qte-timeline{display:flex;align-items:center;gap:.36rem;flex-wrap:wrap}
 .qte-progress{justify-content:space-between;font-size:.82rem}
 .qte progress{display:block;width:100%;height:.55rem;accent-color:#67b8ff}
 .qte-prompt{display:grid;justify-items:center;gap:.1rem;padding:.45rem .3rem;border-radius:.45rem;
   background:color-mix(in srgb,#67b8ff 12%,transparent);text-align:center}
 .qte-prompt[data-open=true]{background:color-mix(in srgb,#4bd9a0 24%,transparent)}
 .qte-glyph{font-size:clamp(1.65rem,4.5vh,3.7rem);line-height:1;font-weight:800}
 .qte-detail{font-weight:650}
 .qte-phase{font-size:.82rem}
 .qte-timeline,.qte-chips{list-style:none;margin:0;padding:0}
 .qte-timeline li,.qte-chip{padding:.15rem .35rem;border-radius:.25rem;
   background:color-mix(in srgb,currentColor 9%,transparent);font-size:.78rem}
 .qte-timeline li{border-inline-start:2px solid #67b8ff}
 .qte-chip[data-status=satisfied]{border-inline-start:2px solid #4bd9a0}
 .qte-chip[data-status=failed],.qte-chip[data-status=void]{border-inline-start:2px solid #ff857c}
 .qte-levels{display:flex;gap:.2rem .65rem;flex-wrap:wrap;font-size:.78rem;text-transform:capitalize}
 .qte button{justify-self:start}
 `);
 const pane = element('div', '', 'qte');
 const header = element('div', '', 'qte-progress');
 const episode = element('span');
 const session = element('span');
 header.append(episode, session);
 const progress = meter('Session progress');
 const prompt = element('div', '', 'qte-prompt');
 const symbol = element('strong', '', 'qte-glyph');
 const detail = element('div', '', 'qte-detail');
 const phase = element('div', '', 'qte-phase');
 prompt.append(symbol, detail, phase);
 const windowBar = meter('Response window remaining');
 const timeline = element('ol', '', 'qte-timeline');
 timeline.setAttribute('aria-label', 'Upcoming cues');
 const levels = element('div', '', 'qte-levels');
 levels.setAttribute('aria-label', 'Score by level');
 const verdicts = element('ol', '', 'qte-chips');
 verdicts.setAttribute('aria-label', 'Trial verdicts');
 const replay = element('button', 'Replay at 1×');
 replay.type = 'button';
 replay.hidden = true;
 replay.onclick = async () => {
  replay.disabled = true;
  replayError = null;
  api.banner(null);
  try {
   const response = await fetch('/api/v1/session/start', {
    method:'POST', headers:{'Content-Type':'application/json', 'X-Gamepad-VLA-Client':'web'},
    body:JSON.stringify({episode:api.status().episode_id, clock:'realtime'}),
   });
   if (!response.ok) {
    const error = await response.json();
    throw new Error(error.message || error.error || 'Replay failed');
   }
  } catch (error) {
   replayError = error.message;
   api.banner(replayError);
  } finally {
   replay.disabled = false;
  }
 };
 pane.append(header, progress, prompt, windowBar, timeline, levels, verdicts, replay);
 root.append(style, pane);
 let run = null;
 let replayError = null;
 let seen = 0;
 let painted = 0;

 api.subscribe(() => {
  const status = api.status();
  const state = status.task?.cell_state?.qte;
  if (!state || state.replay === livePane) {
   if (!replayError) api.banner(null);
   symbol.textContent = status.error ?? 'QTE';
   header.hidden = progress.hidden = windowBar.hidden = true;
   detail.textContent = phase.textContent = '';
   timeline.replaceChildren();
   levels.replaceChildren();
   verdicts.replaceChildren();
   replay.hidden = true;
   run = null;
   return;
  }
  if (run !== state.run_id || seen > state.reveals.length || painted > state.verdicts.length) {
   run = state.run_id;
   seen = state.reveals.length;
   painted = 0;
   verdicts.replaceChildren();
  }
  if (!state.replay || state.audio) {
   for (const cue of state.reveals.slice(seen)) {
    if (state.now_s - cue.sim_time_s <= .25) api.speak(spokenCue(cue));
   }
  }
  seen = state.reveals.length;

  const cue = state.current;
  header.hidden = progress.hidden = false;
  episode.textContent = state.episode ? `Episode ${state.episode} / ${state.episode_count}` : 'Positioning';
  session.textContent = `${state.verdicts.length} / ${state.trial_count} trials · ${Math.floor(state.now_s)} / ${Math.ceil(state.duration_s)} s`;
  progress.value = Math.min(1, state.now_s / state.duration_s);
  prompt.dataset.open = String(state.window_open);
  symbol.textContent = state.complete ? 'Complete' : cue ? glyph(cue) : state.episode ? 'Ready' : 'Positioning';
  detail.textContent = cue && !state.complete
   ? cue.kind === 'press_n' ? `Press ×${cue.n}` : `Hold · ${seconds(cue.t)}${cue.target_r == null ? '' : ` · ${Math.round(100 * cue.target_r)}%`}`
   : '';
  const remaining = cue ? Math.max(0, cue.t_c + cue.T_w - state.now_s) : 0;
  const judged = cue && state.verdicts.some(item => item.trial_id === cue.trial_id);
  phase.textContent = state.complete ? '' : state.window_open ? `Window · ${seconds(remaining)}`
   : cue && cue.t_c > state.now_s ? `Opens in ${seconds(cue.t_c - state.now_s)}`
   : cue && !judged ? 'Judging' : state.now_s < state.positioning_s
    ? seconds(state.positioning_s - state.now_s) : '';
  windowBar.hidden = state.complete || !cue;
  windowBar.value = state.window_open ? remaining / cue.T_w : 0;
  timeline.replaceChildren(...state.upcoming.slice(0, 4).map(item =>
   element('li', `+${seconds(item.t_c - state.now_s)} · ${glyph(item)}`)));
  levels.replaceChildren(...Object.entries(state.levels).map(([level, score]) =>
   element('span', `${level} ${score.passed}/${score.judged}`)));
  for (const verdict of state.verdicts.slice(painted)) {
   const mark = verdict.status === 'satisfied' ? '✓' : '✗';
   const chip = element('li', `${mark} ${controlName(verdict.control)}${verdict.reason ? ` · ${verdict.reason}` : ''}`, 'qte-chip');
   chip.dataset.status = verdict.status;
   verdicts.append(chip);
  }
  painted = state.verdicts.length;
  api.banner(replayError ?? bannerText(state));
  replay.hidden = !livePane || !state.complete || status.session_state !== 'stopped' ||
   !status.episode_id;
 });
}
