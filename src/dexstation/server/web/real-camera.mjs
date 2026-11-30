function preview(image, {schedule, cancel, now}) {
 let url = null, live = false, timer = null;
 function load() {
  if (live) image.src = `${url}${url.includes('?') ? '&' : '?'}t=${now()}`;
 }
 image.onload = image.onerror = () => {
  if (live && timer === null) timer = schedule(() => {timer = null; load();}, 100);
 };
 return (next, poll) => {
  image.hidden = !next;
  if (next === url && poll === live) return;
  if (timer !== null) cancel(timer);
  timer = null;
  url = next;
  live = !!next && poll;
  if (live) load();
  else if (url) image.src = url;
  else image.removeAttribute('src');
 };
}

export function realCamera(canvas, {
 grid, action, createImage = () => canvas.ownerDocument.createElement('img'),
 schedule = setTimeout, cancel = clearTimeout, now = Date.now
} = {}) {
 const doc = canvas.ownerDocument, mainPane = canvas.parentElement;
 const mainLabel = mainPane.querySelector('.pane-label'), simLabel = mainLabel?.textContent;
 const simName = mainPane.getAttribute('aria-label');
 function view(pane, attach, zoomable) {
  const image = createImage(), status = doc.createElement('div'), button = doc.createElement('button');
  image.alt = '';
  Object.assign(image.style, {width:'100%', height:'100%', objectFit:'contain'});
  status.className = 'camera-state';
  button.className = 'camera-start';
  button.type = 'button';
  attach(image);
  pane.append(status, button);

  const show = preview(image, {schedule, cancel, now});
  let current = null, active = false, pending = null, error = '';
  function render() {
   const state = pending ? 'starting' : error ? 'error' : current?.state || 'off';
   const on = state === 'starting' || state === 'live';
   const still = current?.still_url;
   show(active ? state === 'live' ? current.preview_url : still || null : null, state === 'live');
   if (active) pane.dataset.state = state;
   else delete pane.dataset.state;
   grid?.setZoomEnabled(pane, !active || (zoomable && on));
   button.hidden = !active || !current || on;
   button.setAttribute('aria-label', current ? `Start ${current.name}` : 'Start camera');
   const text = active ? error || (state === 'error' && current?.error) ||
    (state === 'starting' ? 'Starting' : state === 'live' ? 'Live' : still ? '' : 'Off') : '';
   if (status.textContent !== text) status.textContent = text;
   status.hidden = !text;
  }
  async function click(event) {
   if (!active || !current || pending || current.on || event.target.closest('.pane-zoom')) return;
   event.stopPropagation();
   const request = pending = {};
   const port = current.usb_port;
   error = '';
   render();
   try {
    const reply = await action('camera.set', {usb_port:port, on:true});
    if (pending === request && reply?.accepted === false) error = reply.error;
   } catch (failure) {
    if (pending === request) error = String(failure.message || failure);
   } finally {
    if (pending === request) {pending = null; render();}
   }
  }
  pane.addEventListener('click', click);
  return {
   update(camera, enabled = true) {
    if (camera?.usb_port !== current?.usb_port) {pending = null; error = '';}
    if (camera?.on) error = '';
    current = camera;
    active = enabled;
    render();
   },
   stop() {
    pending = null;
    pane.removeEventListener('click', click);
    show(null, false);
    image.remove(); status.remove(); button.remove();
   }
  };
 }
 const main = view(mainPane, image => canvas.after(image), false);
 const panes = new Map();
 let order = [];
 function update(state) {
  const real = state.capabilities?.['camera.simulation'] === false;
  const cameras = real ? state.real_cameras || [] : [];
  const primary = cameras.find(camera => camera.main);
  main.update(primary, real);
  canvas.hidden = real;
  if (mainLabel) {
   const simCamera = state.simulation_main_camera || simName;
   const owner = real ? primary?.owner : state.camera_declarations?.find(camera => camera.name === simCamera)?.owner;
   const simTitle = simCamera === simName ? simLabel : simCamera === 'table' ? 'Table top' : simCamera;
   const label = [real ? primary?.name || 'Main view' : simTitle, owner].filter(Boolean).join(' · ');
   if (mainLabel.textContent !== label) mainLabel.textContent = label;
   mainPane.setAttribute('aria-label', real ? label : simCamera);
  }
  if (!grid) return;
  const entries = cameras.filter(camera => camera.aux).map(camera => {
   const id = 'real-camera:' + camera.usb_port;
   let pane = panes.get(id);
   if (!pane) {
    const element = doc.createElement('section'), label = doc.createElement('span');
    element.className = 'aux-pane video-pane';
    label.className = 'pane-label';
    label.textContent = [camera.name, camera.owner].filter(Boolean).join(' · ');
    element.append(label);
    pane = {id, element, ...view(element, image => element.append(image), true)};
    panes.set(id, pane);
   }
   pane.update(camera);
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
  const declarations = inventory.declared || [];
  const declared = new Map(declarations.map(camera => [camera.name, camera]));
  const next = JSON.stringify([rows, declarations, recording, [...pending], [...errors]]);
  if (next === signature) return;
  signature = next;
  list.replaceChildren(...rows.map(camera => {
   const {usb_port: port, name, model, main, aux, connected, state, error} = camera;
   const row = doc.createElement('tr'), details = doc.createElement('td'), controls = doc.createElement('td');
   row.classList.toggle('camera-disconnected', !connected);
   details.textContent = [name, camera.owner || declared.get(name)?.owner, model, port, !connected && 'disconnected', errors.get(port) || error || (state === 'starting' && state)].filter(Boolean).join(' · ');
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
  }), ...declarations.filter(camera=>!rows.some(row=>row.name===camera.name)).map(camera=>{
   const row=doc.createElement('tr'), details=doc.createElement('td');
   details.textContent=[camera.name,camera.owner,camera.auxiliary?'Simulation view':'Unbound'].join(' · ');
   row.append(details);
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
