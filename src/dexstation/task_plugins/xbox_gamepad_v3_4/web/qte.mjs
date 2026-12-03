// Adapt the live and recorded event projection to the shared finger timeline.
import {mountTimeline} from '/tools/finger-timeline/index.mjs';
import {controlLanes, hands} from './autopilot-status.mjs';

const controls = {
 a:'A', b:'B', x:'X', y:'Y', lb:'LB', rb:'RB', lt:'LT', rt:'RT',
 l3:'L3', r3:'R3', ls:'LS', rs:'RS', view:'View', menu:'Menu',
 guide:'Guide', share:'Share', dpad_up:'D-pad ↑', dpad_right:'D-pad →',
 dpad_down:'D-pad ↓', dpad_left:'D-pad ←',
};
const controlName = control => controls[control] ?? control.toUpperCase();
export function spokenCue(cue) {
 const name = controlName(cue.control)
  .replace('↑', 'up').replace('→', 'right').replace('↓', 'down').replace('←', 'left');
 if (cue.kind === 'hold_t') return `Hold ${name}`;
 return cue.n === 1 ? name : `${cue.n} presses, ${name}`;
}

const directions = ['right','up_right','up','up_left','left','down_left','down','down_right'];
const failureKinds = {
 Missed:'miss', 'Wrong control':'same_group_false', Early:'early',
 'Extra presses':'extra_edges', 'Evidence error':'void',
};
const levelNames = {easy:'Easy', intermediate:'Int', fast:'Fast', demo:'Demo',
 specialist:'Spec', endurance:'End'};

const realStates = {
 waiting:'Waiting for the robot', announce:'About to move to start',
 to_start:'Moving to start', running:'Running', aborted:'Aborted', complete:'Complete',
};
const realReasons = {
 arm_unmeasured:'Arm position unavailable',
 hand_unmeasured:side=>`Hand position unavailable (${side})`,
 part_not_enabled:part=>`Enable the ${part.replace('_', ' ')}`,
 gamepad_unbound:'No gamepad is bound',
 gamepad_not_synced:'Waiting for gamepad input to synchronize',
 gamepad_controls_missing:missing=>`Missing gamepad controls ${missing.slice(1, -1)}`,
 start_path_blocked:detail=>`Start path blocked (${detail.replaceAll(':', ' / ')}). Move the arm with a certified rollout.`,
 part_error:'A robot part reported an error',
 part_halted:'A robot part halted',
 measured_stale:'Measured arm position became stale',
 gamepad_lost:'The gamepad disconnected',
 session_failure:'The session ended early',
};

function realStatus({state, reasons}) {
 return [realStates[state] ?? state, ...reasons.map(reason => {
  const separator = reason.indexOf(':');
  const name = separator === -1 ? reason : reason.slice(0, separator);
  const label = realReasons[name];
  return typeof label === 'function' ? label(reason.slice(separator + 1)) : label ?? reason;
 })].join(' · ');
}

export function timelineData(state) {
 const verdicts = new Map(state.verdicts.map(verdict => [verdict.trial_id, verdict]));
 const upcoming = new Set(state.upcoming.map(cue => cue.trial_id));
 const active = state.window_open ? state.current?.trial_id : undefined;
 const steps = state.reveals.filter(cue => Object.hasOwn(controlLanes, cue.control)).map(cue => {
  const verdict = verdicts.get(cue.trial_id);
  const hold = cue.kind === 'hold_t';
  const direction = Math.round(cue.target_theta_rad / (Math.PI / 4));
  const diagnostics = verdict?.diagnostics;
  const judgment = verdict ? verdict.status === 'satisfied' ? 'ok' : 'err' : undefined;
  const failure = judgment !== 'err' ? undefined : verdict.reason === 'Too short'
   ? hold ? 'not_held' : 'under_actuated' : failureKinds[verdict.reason];
  return {
   key:cue.trial_id, control:cue.control, start:cue.t_c, end:cue.t_c + cue.T_w,
   kind:hold ? 'hold' : 'press', n:cue.n, t:cue.t, judgment, failure,
   state:judgment ?? (cue.trial_id === active ? 'active' : upcoming.has(cue.trial_id) ? 'upcoming' : 'done'),
   direction:cue.target_theta_rad == null ? undefined : directions[((direction % 8) + 8) % 8],
   amount:cue.target_r, latency_s:diagnostics?.onset_latency_s,
   held_until_s:diagnostics?.first_exit_s ?? diagnostics?.release_s,
  };
 });
 const falsePresses = (state.false_presses || []).filter(edge => Object.hasOwn(controlLanes, edge.control))
  .map(edge => ({control:edge.control, time:edge.time_s}));
 const episode = state.episode ? `Ep ${state.episode}/${state.episode_count}` : 'Positioning';
 const elapsed = state.complete ? Math.ceil(state.duration_s) : Math.floor(state.now_s);
 const summary = `${episode} · ${verdicts.size}/${state.trial_count} · ${elapsed}/${Math.ceil(state.duration_s)}s`;
 const detail = Object.entries(state.levels)
  .map(([level, score]) => `  ${levelNames[level] ?? level} ${score.passed}/${score.judged}`).join('');
 return {now:state.now_s, steps, falsePresses, score:{summary, detail}};
}

function settings(api, element) {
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

const disposers = new Map();

export function mount(root, api) {
 const livePane = root.getRootNode().host?.dataset.cellId === 'qte';
 const element = (tag, text = '') => {
  const node = root.ownerDocument.createElement(tag);
  node.textContent = text;
  return node;
 };
 if (livePane) settings(api, element);
 disposers.get(root)?.();
 const host = element('div');
 host.style.cssText = 'position:relative;height:100%';
 const real = element('div');
 real.className = 'qte-real-status';
 real.hidden = true;
 real.setAttribute('role', 'status');
 real.style.cssText = 'position:absolute;top:0;left:0;right:0;z-index:1;padding:0.25em 0.5em;pointer-events:none';
 host.append(real);
 root.append(host);
 const timeline = mountTimeline(host, {hands, controlLanes, label:'QTE finger timeline'});
 let replay;
 if (livePane) {
  replay = element('button', 'Replay at 1×');
  replay.type = 'button';
  replay.hidden = true;
  replay.onclick = async () => {
   replay.disabled = true;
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
    api.banner(error.message);
   } finally {
    replay.disabled = false;
   }
  };
  replay.style.cssText = 'position:absolute;right:0;top:0;margin:0';
  host.append(replay);
 }
 const dispose = () => {timeline.dispose();disposers.delete(root);};
 disposers.set(root, dispose);
 let run = null;
 let seen = 0;
 let realPhase;

 api.subscribe(() => {
  const status = api.status();
  const state = status.task?.cell_state?.qte;
  const realState = livePane ? state?.real ?? status.qte_real : null;
  real.hidden = !realState;
  if (realState) {
   const label = realStatus(realState);
   if (real.textContent !== label) real.textContent = label;
   if (realState.state === 'announce' && realPhase !== 'announce') api.speak('Autopilot moving to start.');
  }
  realPhase = realState?.state;
  if (!state?.reveals || state.replay === livePane) {
   timeline.update(null);
   if (replay) replay.hidden = true;
   run = null;
   seen = 0;
   return;
  }
  if (run !== state.run_id || seen > state.reveals.length) {
   run = state.run_id;
   seen = state.reveals.length;
  }
  if (!state.replay || state.audio) {
   for (const cue of state.reveals.slice(seen)) {
    if (state.now_s - cue.sim_time_s <= .25) api.speak(spokenCue(cue));
   }
  }
  seen = state.reveals.length;

  timeline.update(timelineData(state));
  if (replay) replay.hidden = !!realState || !state.complete || status.session_state !== 'stopped' || !status.episode_id;
 });
}

export function unmount(root) {
 if (root) disposers.get(root)?.();
 else for (const dispose of [...disposers.values()]) dispose();
}
