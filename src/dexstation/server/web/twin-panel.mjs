import {operatorVideo} from '/web/video.mjs';

export function twinPanel(root, api, {videoFactory = operatorVideo} = {}) {
 // The shell mounts this module in a pane's shadow root and owns all zoom state.
 const pane = root.getRootNode?.().host;
 const doc = root.ownerDocument, image = doc.createElement('img'), canvas = doc.createElement('canvas'),
  label = doc.createElement('span'), button = doc.createElement('button'), close = doc.createElement('button');
 image.alt = 'Simulation twin';button.type = 'button';button.setAttribute('aria-label','Simulation twin');
 Object.assign(root.style,{height:'100%',position:'relative',padding:'0'});
 for (const element of [image,canvas]) Object.assign(element.style,{width:'100%',height:'100%',objectFit:'contain'});
 Object.assign(button.style,{position:'absolute',inset:'0',width:'100%',height:'100%',padding:'0',background:'transparent'});
 Object.assign(label.style,{position:'absolute',left:'8px',bottom:'8px',fontFamily:'var(--font-ui)'});
 close.type = 'button';close.setAttribute('aria-label','Close simulation twin');close.textContent = '×';
 Object.assign(close.style,{position:'absolute',top:'6px',right:'6px'});
 root.append(image,canvas,label,button,close);
 let latest = {}, busy = false, connected = null, error = '', imageLoaded = false, still = null;
 const video = videoFactory(canvas,{onStatus(value){if (value) {label.textContent=value;}}});
 function update() {
  const twin = latest.mode_status?.twin || {}, capable = latest.capabilities?.sim_twin === true;
  const workbench = latest.selected_workbench, task = latest.task?.id;
  const anotherScope = workbench && task && twin.still_scope &&
   (workbench !== twin.still_scope.workbench || task !== twin.still_scope.task);
  const availableStill = anotherScope && !twin.on
   ? '/api/v1/twin/still.png?' + new URLSearchParams({workbench, task})
   : twin.still_available === false ? null : twin.still;
  if (still !== availableStill) {
   still = availableStill;imageLoaded = false;
   if (still) image.src = still;else image.removeAttribute('src');
  }
  const live = capable && twin.on && ['live','running'].includes(twin.session_state);
  const waiting = busy === 'start' || twin.session_state === 'waiting';
  const failure = error || (!busy && twin.error);
  image.hidden = !capable || live || !imageLoaded;
  close.hidden = !capable || !twin.on;close.disabled = Boolean(busy);
  canvas.hidden = !live;button.disabled = !capable;
  pane?.classList.toggle('video-pane',capable && (busy || !!twin.on));
  button.setAttribute('aria-pressed',String(!!twin.on));
  label.textContent = failure || (live ? 'Live' : waiting ? twin.reason || 'Acquiring the measured pose' :
   twin.on ? 'Starting' : !imageLoaded ? 'No still' : '');
  root.dataset.state = failure ? 'error' : live ? 'live' : waiting ? 'waiting' : twin.on ? 'starting' : !imageLoaded ? 'no-still' : 'still';
  const id = live && !pane?.hidden ? latest.session_id : null;
  if (id !== connected) {video.stop();connected = id;if (id) video.connect(id);}
 }
 image.onload = () => {imageLoaded = !image.currentSrc || image.currentSrc === image.src;update();};
 image.onerror = () => {imageLoaded = false;update();};
 button.onclick = async event => {
  if (!latest.capabilities?.sim_twin) return;
  // Starting/live clicks bubble to installPaneZoom, exactly like camera clicks.
  if (busy || latest.mode_status?.twin?.on) return;
  event?.stopPropagation();
  busy = 'start';error = '';update();
  try {
   const reply = await api.action('twin.set',{on:true});
   if (reply?.accepted === false) error = reply.error || 'Twin failed';
  } catch (failure) {error = String(failure.message || failure);}
  finally {busy = false;update();}
 };
 close.onclick = async event => {
  event?.stopPropagation();
  if (busy || !latest.mode_status?.twin?.on) return;
  busy = 'close';error = '';update();
  try {
   const reply = await api.action('twin.set',{on:false});
   if (reply?.accepted === false) error = reply.error || 'Twin close failed';
  } catch (failure) {error = String(failure.message || failure);}
  finally {busy = false;update();}
 };
 const Observer = doc.defaultView?.MutationObserver;
 const visibility = pane && Observer ? new Observer(update) : null;
 visibility?.observe(pane,{attributes:true,attributeFilter:['hidden']});
 api.subscribe(() => {latest = api.status();update();});
 return {unmount(){visibility?.disconnect();pane?.classList.remove('video-pane');video.stop();}};
}

let panel;
export function mount(root, api) {panel = twinPanel(root, api);}
export function unmount() {panel?.unmount();panel = null;}
