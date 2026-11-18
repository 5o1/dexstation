// Pure presentation rules. InputHealth's existing stale window is 250 ms.
export const PARTS = ['left_arm','right_arm','left_hand','right_hand'];
export const PART_COLORS = {off:'--muted',matching:'--wait',following:'--ok',disconnected:'--err'};
export const liveSession = state => ['starting','running'].includes(state.session_state) && ['ros2','udp'].includes(state.source);
export function channelFresh(health) {
 return Number.isFinite(health?.age_s) && health.age_s >= 0 && health.age_s <= .25 && health.warning !== true;
}
export function partStates(state = {}) {
 return Object.fromEntries(PARTS.map(part => {
  let value = 'off';
  if (liveSession(state)) {
   const [side,kind] = part.split('_'), decision = state.takeover?.[side];
   if (kind === 'hand') value = !channelFresh(state.input_health?.[part]) ? 'disconnected' : decision?.hand_release === false ? 'matching' : 'following';
   else if (decision?.state === 'following') value = 'following';
   else if (decision?.state === 'hold') value = 'matching';
   else if (decision?.state === 'waiting' && (decision.master_input?.available === false || state.arm_input?.[side]?.available === false || !channelFresh(state.input_health?.[part]))) value = 'disconnected';
  }
  return [part,value];
 }));
}
export function inputLight(state, part) {
 // Real robot is the existing feedback-source mirror, not an enabled sync mode.
 if (state.signal_source === 'real_robot') {
  const value = state.real_robot?.[part]?.state || 'starting';
  return value === 'ready' && !channelFresh(state.input_health?.[part]) ? 'starting' : value;
 }
 const producer = part.endsWith('_hand') ? 'retarget' : 'linkerta';
 const component = state.input_chain?.components?.[producer];
 if (['failed','exited'].includes(component?.state)) return 'failed';
 // A failed supervisor with no component attribution means the chain exited.
 if (state.input_chain?.state === 'failed' && !component) return 'failed';
 return channelFresh(state.input_health?.[part]) ? 'ready' : 'starting';
}
