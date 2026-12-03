// Pure presentation rules. InputHealth's existing stale window is 250 ms.
export const PARTS = ['left_arm','right_arm','left_hand','right_hand'];
export const PART_COLORS = {off:'--muted',matching:'--wait',initializing:'--wait',waiting:'--wait',recovering:'--wait',waiting_for_firmware:'--wait',following:'--ok',error:'--err',disconnected:'--err'};
export const liveSession = state => ['starting','running'].includes(state.session_state) && ['ros2','udp'].includes(state.source);
export function channelFresh(health) {
 return Number.isFinite(health?.age_s) && health.age_s >= 0 && health.age_s <= .25 && health.warning !== true;
}
export function partStates(state = {}) {
 if (state.parts) return Object.fromEntries(PARTS.map(part => [part,state.parts[part]?.state || 'off']));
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
 if (state.parts?.[part]?.state === 'initializing') return 'initializing';
 // Legacy feedback services are translated into the shared part vocabulary.
 if (state.capabilities?.['parts.sync']) return state.parts?.[part]?.state || 'off';
 if (state.capabilities?.['input.feedback']) {
  const value = state.real_robot?.[part]?.state || 'starting';
  return value === 'ready' && !channelFresh(state.input_health?.[part]) ? 'matching' :
   ({ready:'following',failed:'error',busy:'matching',starting:'matching',waiting:'matching'}[value] || 'off');
 }
 const producer = part.endsWith('_hand') ? 'retarget' : 'linkerta';
 const component = state.input_chain?.components?.[producer];
 if (['failed','exited'].includes(component?.state)) return 'error';
 // A failed supervisor with no component attribution means the chain exited.
 if (state.input_chain?.state === 'failed' && !component) return 'error';
 return channelFresh(state.input_health?.[part]) ? 'following' : 'matching';
}
