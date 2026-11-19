// Task-owned session options and read-only progress.
export function mount(root, api) {
 const document = root.ownerDocument;
 const control = document.createElement('span'), shadow = control.attachShadow({mode:'open'});
 const style = document.createElement('style');
 style.textContent = ':host{font:inherit}label{display:inline-flex;align-items:center;gap:3px;white-space:nowrap;margin-right:8px}select{font:inherit;padding:3px 6px;margin:0;border:1px solid var(--line);border-radius:2px;min-width:0;background:var(--bg);color:var(--text)}select:focus-visible{outline:1px solid var(--focus);outline-offset:1px}';
 const label = document.createElement('label');label.textContent = 'Task set';
 const select = document.createElement('select');select.id = 'autopilotTasks';
 select.setAttribute('aria-label', 'Task set');
 for (const path of api.config.autopilot_tasks || []) {
  const option = document.createElement('option');option.value = path;option.textContent = path.split('/').pop();select.append(option);
 }
 select.value = api.config.defaults?.autopilot_tasks || api.config.autopilot_tasks?.[0] || '';
 label.append(select);shadow.append(style,label);api.addSessionControl(control, {autopilot_tasks:select});
 api.sessionOptions(() => ({autopilot_tasks:select.value || null}));
 // Pane body. Session controls above are owned by the shell contract.
 unmount();
 const element = (tag, parent, className = '', value = '') => {
  const node = document.createElement(tag);node.className = className;node.textContent = value;parent.append(node);return node;
 };
 const attr = (node, key, value) => node.setAttribute(key, String(value));
 const svgElement = (tag, parent, attributes = {}) => {
  const node = document.createElementNS ? document.createElementNS('http://www.w3.org/2000/svg', tag) : document.createElement(tag);
  for (const [key, value] of Object.entries(attributes)) attr(node, key, value);
  parent.append(node);return node;
 };
 const hide = (node, hidden) => {node.hidden = hidden;node.style.display = hidden ? 'none' : '';};
 const sync = (pool, values, create, update) => {
  values.forEach((value, index) => {const node = pool[index] || (pool[index] = create());hide(node.host, false);update(node, value);});
  for (let i=values.length;i<pool.length;i++) hide(pool[i].host, true);
 };
 const css = element('style', root);
 css.textContent = `
 .autopilot-pane{box-sizing:border-box;width:100%;height:100%;min-width:0;min-height:0;overflow:auto;display:grid;grid-template-rows:auto minmax(0,1fr) auto;gap:.25em;padding:.35em;color:var(--text);background:var(--bg);font:.75rem var(--font-ui)}
 .autopilot-pane [hidden]{display:none!important}.pane-body{display:contents}
 .key-line{display:flex;align-items:center;gap:.4em;min-width:0;white-space:nowrap;overflow-x:auto}
 .key-sequence{flex:1 1 auto;min-width:0;overflow:hidden;text-overflow:ellipsis;white-space:nowrap;font-family:var(--font-number)}
 .key-sequence[data-gap=true],.key-step[data-state=done]{color:var(--muted)}
 .key-step[data-state=active]{font-weight:700;color:var(--text)}
 .countdown{flex:none;color:var(--muted);font-family:var(--font-number)}
 .arm-notices{display:flex;flex:0 0 auto;min-width:0;max-width:100%;gap:.5em;justify-content:flex-end;margin-left:auto}
 .arm-notice{display:flex;align-items:center;min-width:0;white-space:nowrap;font-size:.65rem;color:var(--wait)}
 .arm-text{min-width:0;overflow:hidden;text-overflow:ellipsis}.late{flex:none;color:var(--err);font-family:var(--font-number)}
 .timeline-box{min-width:0;min-height:0;overflow:hidden}.timeline{display:block;width:100%;height:100%;font-family:var(--font-number)}
 .lane-line,.task-boundary{stroke:var(--line);stroke-width:1}.task-boundary{stroke-dasharray:2 3}
 .lane-label{fill:var(--muted);font:.65rem var(--font-ui)}.lane-marker{fill:var(--muted)}
 .step-bar{fill:var(--line)}.step-bar[data-state=active]{fill:var(--wait)}.step-bar[data-state=done]{fill:var(--muted)}
 .step-bar[data-state=success]{fill:var(--ok)}.step-bar[data-state=failed]{fill:var(--err)}
 .step-label{fill:var(--text);font-size:.7rem}.switch-band{fill:var(--wait);fill-opacity:.2}
 .false-tick{stroke:var(--err);stroke-width:2}.now-line{stroke:var(--text);stroke-width:1}
 .axis-label{fill:var(--muted);font-size:.6rem}
 .score-line{display:flex;min-width:0;white-space:nowrap;overflow:hidden;font:.65rem var(--font-number)}
 .score-core,.false-core{flex:none}.score-rate{flex:none}.score-extras{min-width:0;overflow:hidden;text-overflow:ellipsis;color:var(--muted)}
 `;
 const pane = element('div', root, 'autopilot-pane');
 const waiting = element('div', pane, '', 'Waiting for autopilot');
 const body = element('div', pane, 'pane-body');hide(body, true);
 const keyLine = element('div', body, 'key-line');
 const sequence = element('span', keyLine, 'key-sequence');
 const countdown = element('span', keyLine, 'countdown');
 const notices = element('span', keyLine, 'arm-notices');
 const armNotices = Object.fromEntries(['left','right'].map(side => {
  const host = element('span', notices, 'arm-notice');
  return [side, {host, text:element('span', host, 'arm-text'), late:element('span', host, 'late')}];
 }));
 const viewport = element('div', body, 'timeline-box');
 const svg = svgElement('svg', viewport, {class:'timeline', role:'img', 'aria-label':'Autopilot timeline'});
 const lanes = ['Left thumb','Left index','Right thumb','Right index'];
 // Mirrors autopilot_plan.ASSIGNMENT / CONTROL_SIDE; tested against Python.
 const controlLanes = {"dpad_up":0,"dpad_down":0,"dpad_left":0,"dpad_right":0,"ls":0,"l3":0,"lb":1,"lt":1,"a":2,"b":2,"x":2,"y":2,"rs":2,"r3":2,"rb":3,"rt":3};
 const laneNodes = lanes.map(label => ({
  line:svgElement('line', svg, {class:'lane-line'}),
  text:svgElement('text', svg, {class:'lane-label'}),
  marker:svgElement('rect', svg, {class:'lane-marker',width:2}),label,
 }));
 const bands = Object.fromEntries(['left','right'].map(side=>[side, svgElement('rect', svg, {class:'switch-band','data-hand':side})]));
 const boundaryLayer = svgElement('g', svg), barLayer = svgElement('g', svg), tickLayer = svgElement('g', svg);
 const nowLine = svgElement('line', svg, {class:'now-line'});
 const axisStart = svgElement('text', svg, {class:'axis-label',x:2});
 const axisEnd = svgElement('text', svg, {class:'axis-label','text-anchor':'end'});
 const scoreLine = element('div', body, 'score-line');
 const scoreCore = element('span', scoreLine, 'score-core'), rate = element('span', scoreLine, 'score-rate');
 const falseCore = element('span', scoreLine, 'false-core'), extras = element('span', scoreLine, 'score-extras');
 const keyPool = [], barPool = [], boundaryPool = [], tickPool = [];
 const PX_PER_SECOND = 40, NOW_FRACTION = .4;
 const seconds = value => `${value.toFixed(1)}s`;
 const amount = value => String(Number(value.toFixed(2))).replace(/^0\./, '.');
 const arrows = {up:'↑',down:'↓',left:'←',right:'→',up_left:'↖',up_right:'↗',down_left:'↙',down_right:'↘'};
 const labelFor = step => {
  let label = step.control.startsWith('dpad_') ? arrows[step.control.slice(5)] : step.control.toUpperCase();
  if ((step.control === 'ls' || step.control === 'rs') && step.direction) label += `${arrows[step.direction] || ''}${amount(step.amount ?? 1)}`;
  if ((step.control === 'lt' || step.control === 'rt') && step.amount < 1) label += amount(step.amount);
  if (step.action === 'hold' || (step.action === 'press' && step.end-step.start >= .5)) label += '⋯';
  return label;
 };
 const stateAt = (step, now) => now < step.start ? 'upcoming' : now <= step.end ? 'active' : step.scored ? step.success ? 'success' : 'failed' : 'done';
 let progress = null, width = 0, height = 0, active = true;
 const render = () => {
  if (!active) return;
  hide(waiting, !!progress);hide(body, !progress);
  if (!progress) return;
  const now = progress.now ?? 0, timeline = progress.timeline, task = timeline?.task;
  const inGap = !!(task && now > task.end && timeline.next_task);
  const keySteps = [...(inGap ? timeline.next_steps || [] : timeline?.steps || [])].sort((a,b)=>a.start-b.start);
  attr(sequence, 'data-gap', inGap || !!(task && now < task.start));
  let groupEnd = -Infinity;
  sync(keyPool, keySteps, () => {
   const host = element('span', sequence), join = element('span', host), label = element('span', host, 'key-step');
   return {host,join,label};
  }, (node, step) => {
   node.join.textContent = groupEnd === -Infinity ? '' : step.start < groupEnd ? '+' : ' ';
   groupEnd = Math.max(groupEnd, step.end);
   node.label.textContent = labelFor(step);attr(node.label, 'data-state', inGap ? 'upcoming' : stateAt(step, now));
  });
  const nextStart = inGap ? timeline.next_task.start : task && now < task.start ? task.start : null;
  hide(countdown, nextStart == null);countdown.textContent = nextStart == null ? '' : `in ${seconds(Math.max(0,nextStart-now))}`;
  for (const side of ['left','right']) {
   const arm = progress.arms_detail?.[side], node = armNotices[side];
   hide(node.host, !arm || arm.state === 'ready');
   node.text.textContent = arm ? `${side === 'left' ? 'Left' : 'Right'} arm ${arm.state === 'settle' ? 'settling' : `moving ${seconds(arm.remaining_s)}`}` : '';
   hide(node.late, !(arm?.late_s > 0));node.late.textContent = arm?.late_s > 0 ? ` · late +${seconds(arm.late_s)}` : '';
  }
  const duration = width/PX_PER_SECOND, low = now-duration*NOW_FRACTION, high = low+duration;
  const x = time => (time-low)*PX_PER_SECOND;
  attr(svg, 'viewBox', `0 0 ${Math.max(1,width)} ${Math.max(1,height)}`);
  attr(svg, 'data-window-start', low);attr(svg, 'data-window-end', high);attr(svg, 'data-duration', duration);
  const axisHeight = height >= 64 ? 14 : 0, plotHeight = Math.max(0,height-axisHeight), laneHeight = plotHeight/4;
  const showWords = width >= 240 && laneHeight >= 24, showBarLabels = width >= 320 && laneHeight >= 24;
  laneNodes.forEach((node,i) => {
   const top = i*laneHeight;
   for (const [name,value] of Object.entries({x1:0,x2:width,y1:top+laneHeight,y2:top+laneHeight})) attr(node.line,name,value);
   attr(node.text,'x',4);attr(node.text,'y',top+11);node.text.textContent = node.label;hide(node.text,!showWords);
   attr(node.marker,'x',1);attr(node.marker,'y',top+2);attr(node.marker,'height',Math.max(1,laneHeight-4));hide(node.marker,showWords);
  });
  for (const [side, band] of Object.entries(bands)) {
   const arm = progress.arms_detail?.[side], start = arm?.switch_started ?? now;
   const end = now+(arm?.state === 'moving' ? arm.remaining_s : 0);
   const visible = arm && arm.state !== 'ready' && start <= high && end >= low;
   hide(band,!visible);attr(band,'x',Math.max(0,x(start)));attr(band,'width',Math.max(0,Math.min(width,x(end))-Math.max(0,x(start))));
   attr(band,'y',side === 'left' ? 0 : 2*laneHeight);attr(band,'height',2*laneHeight);
  }
  const scored = progress.last_task, allSteps = [], seen = new Set();
  for (const [steps, isScored] of [[scored?.steps || [],true],[timeline?.steps || [],false],[timeline?.next_steps || [],false]]) {
   for (const step of steps) {
    const key = `${step.key}@${step.start}`;
    if (!seen.has(key)) {seen.add(key);allSteps.push({...step,scored:isScored});}
   }
  }
  allSteps.sort((a,b)=>a.start-b.start);
  const occupied = [-Infinity,-Infinity,-Infinity,-Infinity];
  sync(barPool, allSteps, () => {
   const host = svgElement('g',barLayer);
   return {host,bar:svgElement('rect',host,{class:'step-bar',rx:1}),label:svgElement('text',host,{class:'step-label'})};
  }, (node, step) => {
   const lane = controlLanes[step.control], intersects = width > 0 && height > 0 && step.end >= low && step.start <= high;
   hide(node.host,!intersects);attr(node.host,'data-step',step.key);attr(node.host,'data-scored',step.scored);
   const left = Math.max(0,x(step.start)), right = Math.min(width,x(step.end));
   const barWidth = Math.min(Math.max(3,right-left),Math.max(0,width-left));
   const thickness = Math.max(3,Math.min(12,laneHeight*.35)), y = (lane+(showWords ? .7 : .5))*laneHeight-thickness/2;
   attr(node.bar,'x',left);attr(node.bar,'y',y);attr(node.bar,'width',barWidth);attr(node.bar,'height',thickness);
   attr(node.bar,'data-state',stateAt(step,now));
   const label = labelFor(step), labelWidth = [...label].length*12+4;
   const fits = intersects && showBarLabels && labelWidth <= barWidth && left >= occupied[lane];
   hide(node.label,!fits);node.label.textContent = label;attr(node.label,'x',left+2);attr(node.label,'y',y+thickness/2+4);
   if (fits) occupied[lane] = left+labelWidth;
  });
  const boundaries = [...new Set([scored,task,timeline?.next_task].filter(Boolean).flatMap(t=>[t.start,t.end]).filter(Number.isFinite))];
  sync(boundaryPool,boundaries,()=>({host:svgElement('line',boundaryLayer,{class:'task-boundary'})}), (node,time)=>{
   hide(node.host,time < low || time > high);attr(node.host,'x1',x(time));attr(node.host,'x2',x(time));attr(node.host,'y1',0);attr(node.host,'y2',plotHeight);
  });
  sync(tickPool,scored?.false_triggers || [],()=>({host:svgElement('line',tickLayer,{class:'false-tick'})}), (node,event)=>{
   const lane = controlLanes[event.control];hide(node.host,event.time < low || event.time > high);
   attr(node.host,'data-control',event.control);attr(node.host,'data-lane',lane);
   attr(node.host,'x1',x(event.time));attr(node.host,'x2',x(event.time));attr(node.host,'y1',(lane+(showWords ? .7 : .5))*laneHeight-5);attr(node.host,'y2',(lane+(showWords ? .7 : .5))*laneHeight+5);
  });
  attr(nowLine,'x1',width*NOW_FRACTION);attr(nowLine,'x2',width*NOW_FRACTION);attr(nowLine,'y1',0);attr(nowLine,'y2',plotHeight);
  hide(axisStart,!axisHeight);hide(axisEnd,!axisHeight);axisStart.textContent = seconds(low);axisEnd.textContent = seconds(high);
  attr(axisStart,'y',height-2);attr(axisEnd,'y',height-2);attr(axisEnd,'x',Math.max(0,width-2));
  const steps = progress.steps || 0, success = progress.success || 0;
  scoreCore.textContent = `${success}/${steps}`;rate.textContent = ` (${steps ? Math.round(success/steps*100)+'%' : '—'})`;
  falseCore.textContent = ` · false ${progress.false_triggers || 0}`;
  const top = Object.entries(progress.false_by_control || {}).sort((a,b)=>b[1]-a[1] || a[0].localeCompare(b[0])).slice(0,3).map(([control,count])=>`${control.toUpperCase()} ${count}`).join(' ');
  const median = progress.categories?.all?.latency_s?.median;
  extras.textContent = `${top ? ' '+top : ''} · median latency ${median == null ? '—' : Math.round(median*1000)} ms`;
  hide(rate,width < 200);hide(extras,width < 200);
 };
 const resize = (nextWidth,nextHeight) => {width=Math.max(0,nextWidth || 0);height=Math.max(0,nextHeight || 0);render();};
 const view = document.defaultView, Observer = view?.ResizeObserver || globalThis.ResizeObserver;
 const measure = () => resize(viewport.clientWidth,viewport.clientHeight);
 let observer;
 if (Observer) {
  observer = new Observer(entries=>{const entry=entries.find(e=>e.target === viewport);if(entry) resize(entry.contentRect.width,entry.contentRect.height);});
  observer.observe(viewport);
 } else view?.addEventListener?.('resize',measure);
 measure();
 disposePane = () => {active=false;observer?.disconnect();view?.removeEventListener?.('resize',measure);};
 api.subscribe(() => {
  const wasVisible=!!progress;progress=api.status().autopilot;
  if (!Observer && wasVisible) {width=viewport.clientWidth || 0;height=viewport.clientHeight || 0;}
  render();
  if (progress && !wasVisible) measure();
 });
}
let disposePane = () => {};
export function unmount() {disposePane();}
