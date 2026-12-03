import {sessionControlState} from './session-controls.mjs';
import {writeSessionControl} from './overlay/header-presentation.mjs';
export const CLIENT_HEADER = 'X-Dexstation-Client';
// Task UI protocol: modules receive status.task; builtins receive cell_state[their own id].
const at = (value, path) => Object.hasOwn(value||{},path) ? value[path] : path ? String(path).replace(/\[(\d+)\]/g, '.$1').split('.').reduce((v, key) => v?.[key], value) : value;
export function cellVisible(cell, state) {
 return (!cell.modes || cell.modes.includes(state.mode)) && Object.entries(cell.visible_when || {}).every(([key,value]) =>
  (Object.hasOwn(state.capabilities||{},key) ? state.capabilities[key] : key.startsWith('capabilities.') ? at(state.capabilities,key.slice(13)) : at(state,key)) === value);
}
const display = value => value == null ? '—' : typeof value === 'object' ? JSON.stringify(value) : String(value);
const styles = `
:host{display:block;color:var(--text);font:14px var(--font-ui)}
*{box-sizing:border-box}h3{font-size:14px;margin:0 0 8px;color:var(--muted)}
.values{display:flex;flex-wrap:wrap;gap:8px 20px}.value{font-family:var(--font-number)}
button{font:inherit;background:var(--bg);color:var(--text);border:1px solid var(--line);padding:4px 8px;cursor:pointer;margin:0 6px 6px 0}
.banner{font-size:24px;overflow-wrap:anywhere}.info{color:var(--text)}.ok{color:var(--ok)}.warn{color:var(--wait)}.error{color:var(--err)}
.cell-error{color:var(--err);white-space:nowrap;overflow:hidden;text-overflow:ellipsis;margin:0}
.signal-lamp{display:inline-flex;align-items:center;gap:4px;font:12px var(--font-number);color:var(--muted);margin-right:12px}
.signal-dot{display:block;flex:none;width:6px;height:6px;border-radius:50%;background:var(--muted)}
.signal-lamp[data-state=ok] .signal-dot{background:var(--ok)}.signal-lamp[data-state=warn] .signal-dot{background:var(--wait)}.signal-lamp[data-state=error] .signal-dot{background:var(--err)}
`;

function builtin(cell, root, api, document) {
 const value = payload => at(payload, typeof cell.source === 'string' ? cell.source : '');
 if (cell.builtin === 'controls') {
  const listeners = [];
  for (const control of cell.controls || []) {
   const button = document.createElement('button');button.type = 'button';button.textContent = control.label;
   button.onclick = () => api.action(control.action, control.params || {});
   root.append(button);
   if (control.hotkey) {
    const keydown = event => {
     if (event.repeat || event.ctrlKey || event.metaKey || event.altKey || /INPUT|TEXTAREA|SELECT/.test(event.target.tagName)) return;
     if (event.key.toLowerCase() === control.hotkey.toLowerCase()) {event.preventDefault();button.click();}
    };
    document.addEventListener('keydown', keydown);listeners.push(keydown);
   }
  }
  return () => listeners.forEach(fn => document.removeEventListener('keydown', fn));
 }
 if (cell.builtin === 'values') {
  const values = document.createElement('div');values.className = 'values';root.append(values);
  api.subscribe(payload => {
   const data = value(payload);
   const fields = cell.fields || Object.keys(data || {}).map(key => ({key, label:key}));
   values.replaceChildren(...fields.map(field => {
    const node = document.createElement('span'), item = at(data, field.key);
    const text = typeof item === 'number' && field.digits != null ? item.toFixed(field.digits) : display(item);
    node.className = 'value';node.textContent = `${field.label}: ${text}${field.unit ? ' '+field.unit : ''}`;return node;
   }));
  });return;
 }
 if (cell.builtin === 'lamps') {
  const lamps = (cell.items || []).map(item => {
   const lamp = document.createElement('span'), dot = document.createElement('span');
   lamp.className = 'signal-lamp';dot.className = 'signal-dot';lamp.append(dot, document.createTextNode(item.label));root.append(lamp);return {item, lamp};
  });
  api.subscribe(payload => lamps.forEach(({item, lamp}) => {lamp.dataset.state = at(value(payload), item.key) ?? 'off';}));return;
 }
 if (cell.builtin === 'banner') {
  const banner = document.createElement('div');root.append(banner);
  let previous, episode, lastSuccess, successSpoken = false;
  api.subscribe(payload => {
   const data = value(payload) || {};
   const failed = data.accepted === false || data.success === false;
   const text = String((failed ? data.error ?? data.text : data.text) ?? ''), level = failed ? 'error' : data.level ?? 'info';
   const online = cell.source?.evaluation === 'online';
   banner.className = `banner ${cell.states?.[level] ?? level}`;
   banner.textContent = (online ? cell.states?.[data.success] : null) ?? text;
   if (cell.speak_on_change && online) {
    const state = api.status();
    const recording = state.recording_status;
    const current = recording?.state === 'recording'
     ? state.episode_id ?? (recording.episode ? `${state.session_id}:${recording.episode}` : null) : null;
    if (current !== episode) {episode = current; lastSuccess = undefined; successSpoken = false;}
    if (episode && lastSuccess === false && data.success === true && !successSpoken) {
     successSpoken = true;
     api.speak('Success');
    }
    if (typeof data.success === 'boolean') lastSuccess = data.success;
   } else if (cell.speak_on_change && text && text !== previous) api.speak(text);
   previous = text;
  });return;
 }
 throw Error(`Unknown builtin: ${cell.builtin}`);
}

function taskOptionControl(document, option) {
 const label = document.createElement('label');
 const input = document.createElement(option.type === 'enum' ? 'select' : 'input');
 const numeric = option.type === 'integer' || option.type === 'number';
 const boolean = option.type === 'boolean';
 const values = option.values;
 if (values) {
  values.forEach((value, index) => {
   const choice = document.createElement('option');
   choice.value = String(index);
   choice.textContent = typeof value === 'string' ? value : JSON.stringify(value);
   input.append(choice);
  });
 } else {
  input.type = boolean ? 'checkbox' : numeric ? 'number' : 'text';
  if (numeric) {
   const integer = option.type === 'integer';
   input.step = integer ? '1' : 'any';
   input.required = true;
   if (option.minimum !== undefined) input.min = String(integer ? Math.ceil(option.minimum) : option.minimum);
   if (option.maximum !== undefined) input.max = String(integer ? Math.floor(option.maximum) : option.maximum);
  }
 }
 const field = boolean ? 'checked' : 'value';
 const raw = value => boolean ? value : values
  ? String(values.findIndex(choice => JSON.stringify(choice) === JSON.stringify(value))) : String(value);
 let draft = raw(option.default);
 input[field] = draft;
 input.oninput = () => {draft = input[field];};
 label.append(document.createTextNode(option.label), input);
 return {
  label, option,
  read() {
   if (values) return values[Number(input.value)];
   if (numeric) return input.value === '' ? null : Number(input.value);
   return input[field];
  },
  update(active, accepted) {
   const next = active ? raw(accepted) : input.disabled ? draft : input[field];
   if (input[field] !== next) input[field] = next;
   if (input.disabled !== active) input.disabled = active;
  }
 };
}

function declaredTaskOptions(root, config) {
 const controls = new Map();
 let visible = [];
 return {
  update(task, source, mode, binding) {
   if (!controls.has(task)) {
    const declarations = config.tasks?.find(entry => entry.id === task)?.session_options || {};
    controls.set(task, Object.entries(declarations).map(([name, option]) =>
     [name, taskOptionControl(root.ownerDocument, option)]));
   }
   const matches = controls.get(task).filter(([, {option}]) => option.sources.includes(source) && option.modes.includes(mode));
   if (matches.length !== visible.length || matches.some((entry, index) => entry !== visible[index])) {
    root.replaceChildren(...matches.map(([, control]) => control.label));
    visible = matches;
   }
   const accepted = binding.values.task_options || {};
   for (const [name, control] of visible) {
    control.update(binding.active, Object.hasOwn(accepted, name) ? accepted[name] : control.option.default);
   }
  },
  read: () => Object.fromEntries(visible.map(([name, control]) => [name, control.read()])),
  clear() {visible = [];root.replaceChildren();controls.clear();}
 };
}

export function taskCells(root, {request, config = {}, sessionControls = null, taskOptionControls = null, grid = null, banner = () => {}, speak = () => {}, importModule = url => import(url), document = root.ownerDocument} = {}) {
 const choicesKey='dexstation.session.controls', choices=new Map();
 const declared = taskOptionControls && declaredTaskOptions(taskOptionControls, config);
 try{for(const [key,value] of Object.entries(JSON.parse(globalThis.localStorage?.getItem(choicesKey)) || {}))choices.set(key,value);}catch{}
 function saveChoice(binding){if(choices.get(binding.id)===binding.element.value)return;choices.set(binding.id,binding.element.value);try{globalThis.localStorage?.setItem(choicesKey,JSON.stringify(Object.fromEntries(choices)));}catch{}}
 let latest = {}, selectedWorkbench, taskId = null, generation = 0, records = [], pending = Promise.resolve();
 const current = record => !record.disposed && !record.failed;
 function fail(record, error) {
  if (!current(record)) return;
  record.failed = true;record.callbacks.clear();record.layoutStops.forEach(stop=>stop());record.layoutStops.clear();banner(null, record.cell.id);
  const line = document.createElement('p');line.className = 'cell-error';line.textContent = `Cell error: ${String(error?.message || error).replace(/\s+/g, ' ')}`;
  record.content.replaceChildren(line);
 }
 function call(record, fn, ...args) {
  if (!current(record)) return;
  try {const result = fn(...args);if (result?.then) result.catch(error => fail(record, error));} catch (error) {fail(record, error);}
 }
 function cleanup(record) {
  for(const binding of record.bindings){if(!binding.active)saveChoice(binding);binding.element.removeEventListener?.('change',binding.change);}
  record.disposed = true;record.callbacks.clear();record.layoutStops.forEach(stop=>stop());record.layoutStops.clear();banner(null, record.cell.id);
  record.controls.forEach(node => node.remove());
  try {const result = record.unmount?.();result?.catch?.(() => {});} catch {} // Detached cells cannot affect the active page.
 }
 function notify(record) {
  for(const binding of record.bindings){
   if(!binding.active)saveChoice(binding);
   const state=sessionControlState(latest,{[binding.key]:choices.get(binding.id)});
   writeSessionControl(binding.element,state.values[binding.key]);binding.element.disabled=state.disabled;binding.active=state.active;
  }
  const visible = cellVisible(record.cell, latest);
  if (!record.grid) record.host.hidden = !visible;
  record.controls.forEach(node => {node.hidden = !visible;});
  for (const fn of record.callbacks) call(record, fn, (record.cell.module ? latest.task : latest.task?.cell_state?.[record.cell.id]));
 }
 async function mount(cell, epoch, loadError, inGrid = false) {
  const host = inGrid ? grid.host(cell.id) : document.createElement('section');
  if (!inGrid) host.className = 'task-cell';host.dataset.cellId = cell.id;host.dataset.size = cell.size || '';
  const shadow = host.attachShadow({mode:'open'}), style = document.createElement('style'), title = document.createElement('h3'), content = document.createElement('div');
  style.textContent = styles;title.textContent = cell.title;shadow.append(style, ...(inGrid ? [] : [title]), content);if (!inGrid) root.append(host);
  // Project the shell-owned title and zoom button above the module's content.
  if (inGrid) shadow.append(document.createElement('slot'));
  if (inGrid) style.textContent += ':host{height:100%;overflow:hidden}.content{height:100%;min-height:0;overflow:auto;padding:26px 8px 6px}';
  content.className = 'content';
  const record = {grid:inGrid, cell, host, content, callbacks:new Set(), layoutStops:new Set(), controls:[], bindings:[], options:null, disposed:false, failed:false};records.push(record);
  if (loadError) {fail(record, loadError);return;}
  const paneLayout=inGrid ? grid.layout?.(cell.id) : null;
  const api = {
   config,
   ...(inGrid ? {layout:{
    get enlarged(){return paneLayout?.enlarged ?? false;},
    subscribe(fn){
     if(!current(record))return ()=>{};
     const stop=paneLayout?.subscribe(value=>call(record,fn,value)) || (()=>{});
     if(!current(record)){stop();return ()=>{};}
     record.layoutStops.add(stop);return ()=>{stop();record.layoutStops.delete(stop);};
    }
   }} : {}),
   addSessionControl(node, fields = {}) {
    if (sessionControls && current(record)) {
     sessionControls.append(node);record.controls.push(node);node.hidden=record.host.hidden;
     for(const [key,element] of Object.entries(fields)){
      const id=`${taskId}/${cell.id}/${key}`;
      if(!choices.has(id))choices.set(id,element.value);else writeSessionControl(element,choices.get(id));
      const binding={id,key,element,active:false};
      binding.change=()=>{if(!binding.active)saveChoice(binding);};element.addEventListener?.('change',binding.change);
      record.bindings.push(binding);
     }
     notify(record);
    }
   },
   sessionOptions(read) {record.options = read;},
   subscribe(fn) {if (current(record)) {record.callbacks.add(fn);call(record, fn, (cell.module ? latest.task : latest.task?.cell_state?.[cell.id]));}},
   async action(name, params = {}) {
    if (!cellVisible(cell, latest)) return {accepted:false, error:'Pane unavailable'};
    let reply;
    try {reply = await request('/api/v1/action', {action:name, params});}
    catch (error) {reply = {accepted:false, error:String(error.message || error)};}
    if (current(record) && (reply.accepted === false || reply.success === false)) {
     const text = String(reply.error ?? '');banner(text, cell.id);
     const line = document.createElement('div');line.className = 'banner error';line.textContent = text;content.append(line);
    }
    return reply;
   },
   banner(text) {if (current(record)) banner(text, cell.id);},
   speak(text) {if (current(record)) speak(text);},
   status() {return latest;}
  };
  notify(record);
  try {
   if (cell.css) {const link = document.createElement('link');link.rel = 'stylesheet';link.href = cell.css;link.onerror = () => fail(record, Error('Stylesheet failed'));shadow.prepend(link);}
   if (cell.module) {
    const module = await importModule(cell.module);
    if (epoch !== generation) return;
    await module.mount(content, api);record.unmount = module.unmount ? () => module.unmount() : undefined;
    if (record.disposed || record.failed) {try {await record.unmount?.();} catch {} record.unmount = undefined;}
   } else record.unmount = builtin(cell, content, api, document);
  } catch (error) {fail(record, error);}
 }
 async function select(id, workbench) {
  taskId = id;const epoch = ++generation;
  records.forEach(cleanup);records = [];root.replaceChildren();root.hidden = true;
  grid?.setPanes(config.panes || []);grid?.update(latest);
  if (!id) return;
  let definition;
  const query=workbench&&workbench!==config.workbench?.name?'?workbench='+encodeURIComponent(workbench):'';
  try {definition = await request(`/api/v1/tasks/${encodeURIComponent(id)}/cells${query}`);}
  catch (error) {
   if (epoch !== generation) return;
   await mount({id:'load', title:'Task'}, epoch, error);root.hidden = false;return;
  }
  if (epoch !== generation) return;
  root.hidden = !definition.cells.length;
  grid?.setPanes(definition.panes || []);grid?.update(latest);
  await Promise.all([...definition.cells.map(cell => mount(cell, epoch)),
   ...(grid ? (definition.panes || []).filter(p=>p.module).map(p=>mount(p,epoch,undefined,true)) : [])]);
 }
 return {
  async sessionOptions() {
   await pending;
   const options = Object.assign({}, ...records.filter(current).map(record => record.options?.() || {}));
   if (declared) options.task_options = declared.read();
   return options;
  },
  update(status) {
   const binding=sessionControlState(status,{source:status.source,task:status.task?.id});
   const source=binding.values.source??status.source, id=binding.values.task??status.task?.id??null;
   declared?.update(id, source, status.mode ?? config.mode, binding);
   latest = {...status,source,task:{...status.task,id},source_capabilities:config.pane_source_capabilities?.[source] || {}};grid?.update(latest);
   const workbench = status.selected_workbench;
   if (id !== taskId || workbench !== selectedWorkbench) {
    selectedWorkbench = workbench;
    pending = select(id, workbench);
   }
   else records.forEach(notify);
   return pending;
  },
  unmount() {generation++;records.forEach(cleanup);records = [];taskId = null;declared?.clear();root.replaceChildren();root.hidden = true;grid?.setPanes(config.panes || []);}
 };
}

export function configureTaskSelection(select, config) {
 select.replaceChildren();
 for (const task of config.tasks || [{id:'empty', title:'Empty table'}]) {
  const option = select.ownerDocument.createElement('option');option.value = task.id;option.textContent = task.title;select.append(option);
 }
 select.value = config.defaults?.task ?? 'empty';
}
