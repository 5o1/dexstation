import {operatorVideo} from '/web/video.mjs';

export function twinPanel(root, api, {videoFactory = operatorVideo} = {}) {
 // The shell mounts this module in a pane's shadow root and owns all zoom state.
 const pane = root.getRootNode?.().host;
 const doc = root.ownerDocument, image = doc.createElement('img'), canvas = doc.createElement('canvas'),
  label = doc.createElement('span'), button = doc.createElement('button');
 image.alt = 'Simulation twin';button.type = 'button';button.setAttribute('aria-label','Simulation twin');
 Object.assign(root.style,{height:'100%',position:'relative',padding:'0'});
 for (const element of [image,canvas]) Object.assign(element.style,{width:'100%',height:'100%',objectFit:'contain'});
 Object.assign(button.style,{position:'absolute',inset:'0',width:'100%',height:'100%',padding:'0',background:'transparent'});
 Object.assign(label.style,{position:'absolute',left:'8px',bottom:'8px',fontFamily:'var(--font-ui)'});
 root.append(image,canvas,label,button);
 let latest = {}, busy = false, connected = null, error = '', imageFailed = false, still = null;
 const video = videoFactory(canvas,{onStatus(value){if (value) {label.textContent=value;}}});
 function update() {
  const twin = latest.mode_status?.twin || {}, capable = latest.capabilities?.sim_twin === true;
  const availableStill = twin.still_available === false ? null : twin.still;
  if (still !== availableStill) {
   still = availableStill;imageFailed = false;
   if (still) image.src = still;else image.removeAttribute('src');
  }
  const live = capable && twin.on && ['live','running'].includes(twin.session_state);
  const waiting = busy || twin.session_state === 'waiting';
  const failure = error || (!busy && twin.error);
  image.hidden = !capable || live || !still || imageFailed;
  canvas.hidden = !live;button.disabled = !capable;
  pane?.classList.toggle('video-pane',capable && (busy || !!twin.on));
  button.setAttribute('aria-pressed',String(!!twin.on));
  label.textContent = failure || (live ? 'Live' : waiting ? twin.reason || 'Acquiring a stationary measured pose' :
   twin.on ? 'Starting' : !still || imageFailed ? 'No still' : '');
  root.dataset.state = failure ? 'error' : live ? 'live' : waiting ? 'waiting' : twin.on ? 'starting' : !still || imageFailed ? 'no-still' : 'still';
  const id = live ? latest.session_id : null;
  if (id !== connected) {video.stop();connected = id;if (id) video.connect(id);}
 }
 image.onerror = () => {imageFailed = true;update();};
 button.onclick = async event => {
  if (!latest.capabilities?.sim_twin) return;
  // Starting/live clicks bubble to installPaneZoom, exactly like camera clicks.
  if (busy || latest.mode_status?.twin?.on) return;
  event?.stopPropagation();
  busy = true;error = '';update();
  try {
   const reply = await api.action('twin.set',{on:true});
   if (reply?.accepted === false) error = reply.error || 'Twin failed';
  } catch (failure) {error = String(failure.message || failure);}
  finally {busy = false;update();}
 };
 api.subscribe(() => {latest = api.status();update();});
 return {unmount(){pane?.classList.remove('video-pane');video.stop();}};
}

let panel;
export function mount(root, api) {panel = twinPanel(root, api);}
export function unmount() {panel?.unmount();panel = null;}
