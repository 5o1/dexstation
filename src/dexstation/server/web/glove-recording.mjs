export function gloveRecordingCues(announcer) {
 let previous;
 return state => {
  const cue = state.phase === 'countdown' ? `countdown:${Math.ceil(state.remaining_s || 0)}` :
   state.phase === 'recording' ? `step:${state.step}` : state.phase === 'completed' ? 'completed' : null;
  if (!cue) return;
  const key = `${state.id}:${cue}`;
  if (key === previous) return;
  previous = key;
  if (state.phase === 'countdown') announcer.beep();
  else if (state.phase === 'recording') {
   const first = state.step === 1;
   if (first) announcer.beep(true);
   announcer.speak(state.spoken_prompt, 'info', {alreadyCued: first});
  } else announcer.speak('Done', 'info');
 };
}
