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
 const element = (tag, parent, className = '', value = '') => {
  const node = document.createElement(tag);
  node.className = className;node.textContent = value;parent.append(node);return node;
 };
 const attr = (node, name, value) => node.setAttribute(name, String(value));
 const svgElement = (tag, parent, attributes = {}) => {
  const node = document.createElementNS ? document.createElementNS('http://www.w3.org/2000/svg', tag) : document.createElement(tag);
  for (const [name, value] of Object.entries(attributes)) attr(node, name, value);
  parent.append(node);return node;
 };
 const css = element('style', root);
 css.textContent = `
 .autopilot-pane{box-sizing:border-box;width:100%;height:100%;min-height:0;overflow:auto;display:flex;flex-direction:column;gap:.6em;padding:.7em;color:var(--text);background:var(--bg);font: .85rem var(--font-ui)}
 .autopilot-pane [hidden]{display:none!important}
 .task-line,.arm-head,.totals-line{display:flex;flex-wrap:wrap;align-items:center;gap:.4em .8em}
 .task-name{flex:1;min-width:0;overflow-wrap:anywhere;font-weight:600}
 .number,.autopilot-pane svg{font-family:var(--font-number);font-variant-numeric:tabular-nums}
 .muted{color:var(--muted)}.error{color:var(--err)}
 .track{height:.25em;overflow:hidden;background:var(--line);border-radius:.15em}
 .fill{height:100%;background:var(--wait);transform-origin:left;transform:scaleX(0)}
 .arms{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:.6em}
 .arm{min-width:0;border:1px solid var(--line);padding:.45em;display:flex;flex-direction:column;gap:.3em}
 .pose{overflow-wrap:anywhere;color:var(--muted)}.arm-head{justify-content:space-between}
 .arm-state{display:inline-flex;align-items:center;gap:.3em;color:var(--wait)}
 .arm-state[data-state=ready]{color:var(--ok)}.dot{width:.5em;height:.5em;border-radius:50%;background:currentColor}
 .timeline{width:100%;height:auto;display:block;overflow:visible}
 .current-chart{flex:1 0 auto;min-height:0}.last-strip{border-top:1px solid var(--line);padding-top:.45em}
 .chart-label{fill:var(--text);font-size:13px}.axis-label{fill:var(--muted);font-size:11px}
 .lane-line{stroke:var(--line);stroke-width:1}.step-bar{fill:var(--line)}
 .step-bar[data-state=active]{fill:var(--wait)}.step-bar[data-state=done]{fill:var(--muted)}
 .step-bar[data-state=success]{fill:var(--ok)}.step-bar[data-state=failed]{fill:var(--err)}
 .step-label{fill:var(--text);font-size:12px;paint-order:stroke;stroke:var(--bg);stroke-width:2px;stroke-linejoin:round}
 .now-line{stroke:var(--text);stroke-width:1.5}.failures{display:flex;flex-wrap:wrap;gap:.2em .8em;margin-top:.25em}
 .chip{border:1px solid var(--line);border-radius:.2em;padding:0 .3em}
 .categories{display:flex;flex-direction:column;gap:.35em}.category{display:grid;grid-template-columns:minmax(5em,1fr) 2fr auto;align-items:center;gap:.5em}
 .category .fill{background:var(--ok)}.category-name{overflow-wrap:anywhere}
 `;
 const pane = element('div', root, 'autopilot-pane');
 const waiting = element('div', pane, 'muted', 'Waiting for autopilot');
 const body = element('div', pane);body.style.display = 'contents';body.hidden = true;
 const taskBlock = element('div', body);
 const taskLine = element('div', taskBlock, 'task-line');
 const taskName = element('span', taskLine, 'task-name');
 const cycle = element('span', taskLine, 'number muted');
 const countdown = element('span', taskLine, 'number');
 const meter = parent => {
  const track = element('div', parent, 'track');
  return {track, fill:element('div', track, 'fill')};
 };
 const taskMeter = meter(taskBlock);
 const setMeter = (bar, fraction) => {bar.fill.style.transform = `scaleX(${Math.min(1, Math.max(0, fraction))})`;};
 const armsRow = element('div', body, 'arms');
 const arms = Object.fromEntries(['left', 'right'].map(side => {
  const card = element('div', armsRow, 'arm');
  const head = element('div', card, 'arm-head');
  element('span', head, '', side === 'left' ? 'Left' : 'Right');
  const state = element('span', head, 'arm-state');element('span', state, 'dot');
  const word = element('span', state);
  const pose = element('div', card, 'pose');
  return [side, {state, word, pose, meter:meter(card), remaining:element('span', card, 'number'), late:element('span', card, 'number error')}];
 }));
 const lanes = [['left','thumb','L thumb'],['left','index','L index'],['right','thumb','R thumb'],['right','index','R index']];
 const chart = (parent, compact) => {
  const svg = svgElement('svg', parent, {viewBox:`0 0 640 ${compact ? 130 : 190}`, class:'timeline', role:'img', 'aria-label':compact ? 'Last task results' : 'Current task steps'});
  const y = i => (compact ? 18 : 28) + i * (compact ? 26 : 38);
  lanes.forEach(([, , label], i) => {
   const text = svgElement('text', svg, {x:0, y:y(i)+12, class:'chart-label'});text.textContent = label;
   svgElement('line', svg, {x1:74,x2:634,y1:y(i)+18,y2:y(i)+18,class:'lane-line'});
  });
  const start = svgElement('text', svg, {x:74,y:compact ? 126 : 186,class:'axis-label'});
  const end = svgElement('text', svg, {x:634,y:compact ? 126 : 186,'text-anchor':'end',class:'axis-label'});
  const bars = svgElement('g', svg);
  const now = compact ? null : svgElement('line', svg, {y1:8,y2:166,class:'now-line'});
  return {svg, start, end, bars, now, pool:[], y};
 };
 const main = element('div', body, 'current-chart');
 const currentChart = chart(main, false);
 const last = element('div', body, 'last-strip');
 const lastName = element('div', last, 'muted');
 const lastChart = chart(last, true);
 const failures = element('div', last, 'failures error');
 const totals = element('div', body, 'totals-line number');
 const score = element('span', totals), falseCount = element('span', totals);
 const chips = element('span', totals), latency = element('span', totals);
 const categories = element('div', body, 'categories');
 const chipPool = [], categoryPool = [], failurePool = [];
 // Pools grow only when data gains entries. Status ticks reuse every existing node.
 const sync = (pool, values, create, update) => {
  values.forEach((value, i) => {const node = pool[i] || (pool[i] = create());node.host.hidden = false;node.host.style.display = '';update(node, value);});
  for (let i=values.length;i<pool.length;i++) {pool[i].host.hidden = true;pool[i].host.style.display = 'none';}
 };
 const seconds = value => `${value.toFixed(1)}s`;
 const amount = value => String(Number(value.toFixed(2))).replace(/^0\./, '.');
 const arrows = {up:'↑',down:'↓',left:'←',right:'→',up_left:'↖',up_right:'↗',down_left:'↙',down_right:'↘'};
 const labelFor = step => {
  if (step.control.startsWith('dpad_')) return arrows[step.control.slice(5)] || step.control;
  let label = step.control.toUpperCase();
  if ((step.control === 'ls' || step.control === 'rs') && step.direction) label += ` ${arrows[step.direction] || ''} ${amount(step.amount ?? 1)}`;
  if ((step.control === 'lt' || step.control === 'rt') && step.amount < 1) label += ` ${amount(step.amount)}`;
  return label;
 };
 const updateChart = (view, task, steps, now) => {
  const low = task.start - .5, span = task.end - task.start + 1;
  const x = time => 74 + (time - low) / span * 560;
  view.start.textContent = seconds(low);view.end.textContent = seconds(task.end + .5);
  sync(view.pool, steps, () => {
   const host = svgElement('g', view.bars);
   return {host, bar:svgElement('rect', host, {class:'step-bar',rx:2}), label:svgElement('text', host, {class:'step-label'})};
  }, (node, step) => {
   const lane = lanes.findIndex(([hand,finger]) => step.hand === hand && step.finger === finger);
   const y = view.y(lane);
   attr(node.host, 'data-step', step.key);
   attr(node.bar, 'x', x(step.start));attr(node.bar, 'y', y);
   attr(node.bar, 'width', Math.max(5, x(step.end)-x(step.start)));attr(node.bar, 'height', 18);
   attr(node.bar, 'data-state', view.now ? step.state : step.success ? 'success' : 'failed');
   attr(node.label, 'x', x(step.start)+2);attr(node.label, 'y', y+13);node.label.textContent = labelFor(step);
  });
  if (view.now) {attr(view.now, 'x1', x(now));attr(view.now, 'x2', x(now));view.now.style.display = now < low || now > low+span ? 'none' : '';}
 };
 const reasons = {
  'signal never crossed the threshold':'never pressed',
  'stick never reached half of the requested tilt in direction':'tilt not reached',
  'stick tilt not held':'tilt not held', 'not released in time':'not released',
  'requested pull not reached':'pull not reached', 'released before the end of the hold':'released early',
 };
 api.subscribe(() => {
  const progress = api.status().autopilot;
  waiting.hidden = !!progress;body.hidden = !progress;
  if (!progress) return;
  const timeline = progress.timeline, now = progress.now ?? 0, task = timeline?.task;
  const next = task && now < task.start ? task : task && now > task.end ? timeline.next_task : null;
  taskName.textContent = next?.title || task?.title || progress.set || '—';
  cycle.textContent = task ? `cycle ${task.cycle}` : '';
  const armStates = Object.values(progress.arms_detail || {}).map(arm=>arm.state);
  const preparation = armStates.includes('moving') ? 'moving' : armStates.includes('settle') ? 'settle' : armStates.length ? 'ready' : '—';
  countdown.textContent = next ? seconds(Math.max(0, next.start-now)) : task && now > task.end ? 'done' : task ? '' : preparation;
  taskMeter.track.hidden = !task || !!next;
  if (task) setMeter(taskMeter, (now-task.start)/(task.end-task.start));
  for (const side of ['left','right']) {
   const arm = arms[side], detail = progress.arms_detail?.[side];
   arm.pose.textContent = detail?.pose || progress.play_pose?.[side] || '—';
   const state = detail?.state || progress.arms?.[side] || '—';
   arm.word.textContent = state;attr(arm.state, 'data-state', state);
   arm.meter.track.hidden = arm.remaining.hidden = state !== 'moving' || !detail;
   if (detail) {setMeter(arm.meter, detail.progress);arm.remaining.textContent = seconds(detail.remaining_s);}
   arm.late.hidden = !(detail?.late_s > 0);arm.late.textContent = detail?.late_s > 0 ? `late +${seconds(detail.late_s)}` : '';
  }
  main.hidden = !task;
  if (task) updateChart(currentChart, task, timeline.steps, now);
  const previous = progress.last_task;
  last.hidden = !previous;
  if (previous) {
   lastName.textContent = `${previous.title} · cycle ${previous.cycle}`;
   updateChart(lastChart, previous, previous.steps, null);
   const errors = previous.steps.filter(s=>!s.success).map(s=>`${s.control.toUpperCase()} @ ${seconds(s.start)}: ${reasons[s.reason] || s.reason || 'failed'}`);
   errors.push(...previous.false_triggers.map(e=>`${e.control.toUpperCase()} @ ${seconds(e.time)}`));
   sync(failurePool, errors, () => ({host:element('span', failures, 'number')}), (node, text) => {node.host.textContent = text;});
  }
  const total = progress.steps || 0, success = progress.success || 0;
  score.textContent = `${success}/${total} (${total ? Math.round(success/total*100)+'%' : '—'})`;
  falseCount.textContent = `false ${progress.false_triggers || 0}`;
  sync(chipPool, Object.entries(progress.false_by_control || {}), () => ({host:element('span', chips, 'chip')}),
   (node, [control, count]) => {node.host.textContent = `${control.toUpperCase()} ${count}`;});
  const median = progress.categories?.all?.latency_s?.median;
  latency.textContent = `median ${median == null ? '—' : Math.round(median*1000)} ms`;
  sync(categoryPool, Object.entries(progress.categories || {}).filter(([name])=>name !== 'all'), () => {
   const host = element('div', categories, 'category');
   return {host, name:element('span', host, 'category-name'), meter:meter(host), value:element('span', host, 'number')};
  }, (node, [name, data]) => {
   node.name.textContent = name.replaceAll('_', ' ');node.value.textContent = `${data.success}/${data.steps}`;
   setMeter(node.meter, data.steps ? data.success/data.steps : 0);
  });
 });
}
