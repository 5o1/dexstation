function preview(image, {schedule, cancel, now}) {
 let url = null, timer = null;
 function load() {
  if (url) image.src = `${url}${url.includes('?') ? '&' : '?'}t=${now()}`;
 }
 image.onload = image.onerror = () => {
  if (url && timer === null) timer = schedule(() => {timer = null; load();}, 100);
 };
 return next => {
  image.hidden = !next;
  if (next === url) return;
  if (timer !== null) cancel(timer);
  timer = null;
  url = next;
  if (url) load(); else image.removeAttribute('src');
 };
}

export function realCamera(canvas, {
 grid, createImage = () => canvas.ownerDocument.createElement('img'),
 schedule = setTimeout, cancel = clearTimeout, now = Date.now
} = {}) {
 const doc = canvas.ownerDocument, mainPane = canvas.parentElement;
 const mainLabel = mainPane?.querySelector('.pane-label'), simLabel = mainLabel?.textContent;
 const simName = mainPane?.getAttribute('aria-label');
 function view(pane, attach) {
  const image = createImage();
  image.alt = '';
  Object.assign(image.style, {width:'100%', height:'100%', objectFit:'contain'});
  const show = preview(image, {schedule, cancel, now});
  attach(image);
  const status = doc?.createElement('div');
  if (status) {status.className = 'camera-state'; status.hidden = true; pane.append(status);}
  show(null);
  return {
   update(camera, url) {
    image.alt = camera?.name || 'Real camera';
    show(url);
    if (status) {
     const text = camera?.error || camera?.state || '';
     if (status.textContent !== text) status.textContent = text;
     status.hidden = !text;
    }
   },
   stop() {show(null); image.remove(); status?.remove();}
  };
 }
 const main = view(mainPane, image => canvas.after(image));
 const panes = new Map();
 let order = [];
 function update(state) {
  const real = state.capabilities?.['camera.simulation'] === false;
  const cameras = real ? state.real_cameras || [] : [];
  const primary = cameras.find(camera => camera.main);
  const url = primary ? (primary.state === 'preview' && !primary.error ? state.camera_preview_url : null)
    : real && !state.real_cameras && state.session_state === 'running' ? state.camera_preview_url : null;
  main.update(real ? primary || {state:'Empty'} : null, url || null);
  canvas.hidden = !!url || (real && Array.isArray(state.real_cameras));
  if (mainLabel) {
   const label = real ? primary?.name || 'Main view' : simLabel;
   if (mainLabel.textContent !== label) mainLabel.textContent = label;
   mainPane.setAttribute('aria-label', real ? label : simName);
  }
  if (!grid) return;
  const entries = cameras.filter(camera => camera.aux).map(camera => {
   const id = 'real-camera:' + camera.usb_port;
   let pane = panes.get(id);
   if (!pane) {
    const element = doc.createElement('section'), label = doc.createElement('span');
    element.className = 'aux-pane video-pane';
    label.className = 'pane-label';
    label.textContent = camera.name;
    element.append(label);
    pane = {id, element, ...view(element, image => element.append(image))};
    panes.set(id, pane);
   }
   pane.update(camera, camera.state === 'preview' && !camera.error ? camera.preview_url : null);
   return pane;
  });
  if (entries.length === order.length && entries.every((pane, i) => pane === order[i])) return;
  const selected = new Set(entries.map(pane => pane.id));
  for (const [id, pane] of panes) {
   if (!selected.has(id)) {pane.stop(); panes.delete(id);}
  }
  grid.setObservationPanes(entries);
  order = entries;
 }
 return {update, stop() {update({}); main.stop();}};
}

export function cameraBindings(drawer, body, list, alert, legacy, api, {
 schedule = setTimeout, cancel = clearTimeout
} = {}) {
 const doc = drawer.ownerDocument, pending = new Set(), errors = new Map();
 let enabled = false, recording = false, inventory = {}, timer = null, epoch = 0, signature;
 const open = () => enabled && drawer.open;
 function render() {
  const rows = [
   ...(inventory.cameras || []).map(camera => ({...camera, connected:true})),
   ...(inventory.disconnected || []).map(camera => ({...camera, connected:false}))
  ];
  const next = JSON.stringify([rows, recording, [...pending], [...errors]]);
  if (next === signature) return;
  signature = next;
  list.replaceChildren(...rows.map(camera => {
   const {usb_port: port, name, model, main, aux, connected, state, error} = camera;
   const row = doc.createElement('tr'), details = doc.createElement('td'), controls = doc.createElement('td');
   row.classList.toggle('camera-disconnected', !connected);
   details.textContent = [name, model, port, !connected && 'disconnected', errors.get(port) || error || (state === 'starting' && state)].filter(Boolean).join(' · ');
   const radio = doc.createElement('input'), toggle = doc.createElement('button');
   radio.type = 'radio';
   radio.name = 'main-camera';
   radio.checked = main;
   radio.setAttribute('aria-label', `Set ${name} as main view`);
   radio.disabled = !connected || recording || pending.has(port);
   radio.onchange = () => change('main', {usb_port:port});
   toggle.type = 'button';
   toggle.textContent = aux ? '−' : '+';
   toggle.setAttribute('aria-label', aux ? `Remove ${name} from auxiliary views` : `Add ${name} to auxiliary views`);
   toggle.disabled = main || (!connected && !aux) || recording || pending.has(port);
   toggle.onclick = () => change('aux', {usb_port:port, add:!aux});
   controls.append(radio);
   if (connected || aux) controls.append(toggle);
   row.append(details, controls);
   return row;
  }));
 }
 function stopPolling() {
  if (timer !== null) cancel(timer);
  timer = null;
  epoch++;
 }
 async function refresh() {
  const ticket = ++epoch;
  try {
   const next = await api('/api/v1/cameras');
   if (ticket === epoch && open()) {inventory = next; alert.textContent = ''; render();}
  } catch (error) {
   if (ticket === epoch && open()) alert.textContent = error.message;
  } finally {
   if (ticket === epoch && open() && !pending.size) timer = schedule(refresh, 1000);
  }
 }
 async function change(operation, values) {
  const port = values.usb_port;
  if (recording || pending.has(port)) return;
  stopPolling();
  pending.add(port); errors.delete(port); render();
  try {
   const result = await api('/api/v1/cameras/' + operation, values);
   if (pending.size === 1) inventory = result;
  } catch (error) {
   errors.set(port, error.message);
  } finally {
   pending.delete(port); render();
   if (open() && !pending.size) void refresh();
  }
 }
 drawer.addEventListener('toggle', () => {
  stopPolling();
  if (open() && !pending.size) void refresh();
 });
 doc.addEventListener('click', event => {
  if (open() && !drawer.contains(event.target)) drawer.open = false;
 });
 return {update(state) {
  const next = state.capabilities?.['camera.bindings'] === true;
  if (enabled !== next) {enabled = next; drawer.open = false; stopPolling();}
  legacy.hidden = enabled; body.hidden = !enabled;
  recording = ['recording', 'saving', 'checking'].includes(state.recording_status?.state);
  if (enabled) render();
 }};
}
