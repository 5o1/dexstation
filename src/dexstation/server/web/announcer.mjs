const levels = ['info', 'warning', 'error'];

export function createAnnouncer(host, toggle) {
 const key = 'collection.sound';
 let enabled = true, activated = false, context, current = null;
 const pending = [], tones = new Set();
 try {
  const saved = host.localStorage.getItem(key);
  enabled = (saved ?? host.localStorage.getItem('collection.gloveSound')) !== 'off';
  if (saved === null) host.localStorage.setItem(key, enabled ? 'on' : 'off');
 } catch {}

 function unlock() {
  if (!enabled) return;
  activated = true;
  try {
   const Audio = host.AudioContext || host.webkitAudioContext;
   if (Audio && !context) context = new Audio();
   context?.resume()?.catch(() => {});
  } catch {}
 }

 function beep(start = false) {
  if (!enabled || !context) return;
  try {
   const tone = context.createOscillator(), gain = context.createGain();
   tone.frequency.value = start ? 1046 : 660;
   gain.gain.value = .08;
   tone.connect(gain); gain.connect(context.destination);
   tones.add(tone);
   tone.onended = () => { tones.delete(tone); tone.disconnect?.(); gain.disconnect?.(); };
   tone.start();
   tone.stop(context.currentTime + .09);
  } catch {}
 }

 function play(cue) {
  if (!cue || !enabled) return;
  current = cue;
  const finish = failed => {
   if (current !== cue) return;
   current = null;
   if (failed && !cue.alreadyCued) beep();
   play(pending.shift());
  };
  cue.utterance.onend = () => finish(false);
  cue.utterance.onerror = () => finish(true);
  try { host.speechSynthesis.speak(cue.utterance); }
  catch { finish(true); }
 }

 function speak(text, level = 'info', {alreadyCued = false} = {}) {
  if (!enabled || !activated || !text) return;
  const priority = levels.indexOf(level);
  let utterance;
  try {
   const voice = host.speechSynthesis?.getVoices().find(voice => voice.lang.toLowerCase() === 'en-us');
   if (voice && host.SpeechSynthesisUtterance) {
    utterance = new host.SpeechSynthesisUtterance(text);
    utterance.voice = voice;
    utterance.lang = 'en-US';
   }
  } catch {}
  if (!utterance) {
   if (!alreadyCued) beep();
   return;
  }
  const cue = {utterance, priority, alreadyCued};
  if (!current) play(cue);
  else if (priority > current.priority) {
   current = null;
   host.speechSynthesis.cancel();
   play(cue);
  } else {
   const index = pending.findIndex(other => other.priority < priority);
   pending.splice(index < 0 ? pending.length : index, 0, cue);
  }
 }

 function setEnabled(value) {
  enabled = value;
  toggle?.setAttribute('aria-pressed', String(enabled));
  try { host.localStorage.setItem(key, enabled ? 'on' : 'off'); } catch {}
  if (enabled) unlock();
  else {
   pending.length = 0;
   if (current) {
    current = null;
    host.speechSynthesis.cancel();
   }
   for (const tone of tones) {
    try { tone.stop(); } catch {}
   }
   tones.clear();
  }
 }

 if (toggle) {
  toggle.setAttribute('aria-pressed', String(enabled));
  toggle.onclick = () => setEnabled(!enabled);
 }
 return {unlock, beep, speak};
}
