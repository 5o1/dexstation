// Task-owned session options and read-only progress.
export function mount(root, api) {
 const document = root.ownerDocument;
 const control = document.createElement('span'), shadow = control.attachShadow({mode:'open'});
 const style = document.createElement('style');
 style.textContent = ':host{font:inherit}label{display:inline-flex;align-items:center;gap:3px;white-space:nowrap;margin-right:8px}select{font:inherit;padding:3px 6px;margin:0;border:1px solid var(--line);border-radius:2px;min-width:0;background:var(--bg);color:var(--text)}select:focus-visible{outline:1px solid var(--focus);outline-offset:1px}';
 const label = document.createElement('label');label.textContent = 'Task set';
 const select = document.createElement('select');select.id = 'autopilotTasks';
 select.setAttribute('aria-label', 'Task set');
 const taskId = api.status().task?.id;
 const task = api.config.tasks?.find(row => row.id === taskId);
 const taskSets = task?.task_sets?.ik_autopilot;
 const files = taskSets?.files ?? [];
 for (const path of files) {
  const option = document.createElement('option');option.value = path;option.textContent = path.split('/').pop();select.append(option);
 }
 select.value = taskSets?.default ?? files[0] ?? '';
 label.append(select);shadow.append(style,label);api.addSessionControl(control, {autopilot_tasks:select});
 api.sessionOptions(() => ({autopilot_tasks:select.value || null}));
 // Pane body. Session controls above are owned by the shell contract.
 paneDisposers.get(root)?.();
 const uid = `autopilot-${++paneSerial}`;
 const attr = (node, key, value) => node.setAttribute(key, String(value));
 const element = (tag, parent, className = '', value = '') => {
  const node=document.createElement(tag);node.className=className;node.textContent=value;parent.append(node);return node;
 };
 const svgElement = (tag, parent, attributes = {}) => {
  const node=document.createElementNS ? document.createElementNS('http://www.w3.org/2000/svg',tag) : document.createElement(tag);
  for(const [key,value] of Object.entries(attributes))attr(node,key,value);
  parent.append(node);return node;
 };
 const set = (node, attributes) => {for(const [key,value] of Object.entries(attributes))attr(node,key,value);};
 const hide = (node, hidden) => {node.hidden=hidden;node.style.display=hidden ? 'none' : '';};
 const sync = (pool, values, create, update) => {
  values.forEach((value,i)=>{const node=pool[i] || (pool[i]=create(i));hide(node.host,false);update(node,value,i);});
  for(let i=values.length;i<pool.length;i++)hide(pool[i].host,true);
 };
 const css=element('style',root);
 css.textContent=`
 .autopilot-pane{position:relative;width:100%;height:100%;min-width:0;min-height:0;overflow:hidden;background:var(--bg);color:var(--text);font-family:var(--font-ui)}
 .autopilot-pane [hidden]{display:none!important}.waiting{position:absolute;left:6px;top:6px;font-size:.75rem}
 .autopilot-art{display:block;width:100%;height:100%;font-family:var(--font-ui)}
 .hand-plate{fill:var(--panel)}.hand-label,.finger-label{fill:var(--muted)}.hand-label{font-weight:700}.finger-label{opacity:.8}
 .lane-line,.time-ticks{stroke:var(--line);stroke-width:1;fill:none}.task-boundaries{stroke:var(--muted);stroke-width:1;stroke-dasharray:2 3;opacity:.6;fill:none}
 .arrival-line,.switch-span{stroke:var(--wait);fill:none}.arrival-line{stroke-width:1.5}.switch-span{stroke-width:1;opacity:.7}
 .arm-moving{fill:var(--wait)}.late{fill:var(--err);font-family:var(--font-number)}
 .note{--note:var(--muted);--body:var(--panel);--ink:var(--text)}
 .note[data-state=active]{--note:var(--wait);--body:var(--wait);--ink:var(--bg)}
 .note[data-state=ok]{--note:var(--ok);--body:var(--ok);--ink:var(--bg)}
 .note[data-state=err]{--note:var(--err);--body:var(--err);--ink:var(--bg)}
 .note[data-state=err][data-failure=miss],.note[data-state=err][data-failure=under_actuated]{--body:var(--panel);--ink:var(--err)}
 .failure-overrun{stroke:var(--err);stroke-width:3}
 .false-glyph{--note:var(--err);--body:var(--panel);--ink:var(--err)}
 .glyph-body{stroke:var(--note);stroke-linejoin:round}.glyph-marker,.glyph-letter{fill:var(--ink)}.glyph-letter{font-weight:700}
 .glyph[data-kind=dpad] .glyph-marker{fill:var(--note)}.note[data-state=upcoming] .glyph[data-kind=dpad] .glyph-marker,.note[data-state=done] .glyph[data-kind=dpad] .glyph-marker{fill:var(--ink)}
 .hold-tail,.note-pip{fill:var(--note)}.latency{fill:var(--ok);font-family:var(--font-number)}
 .run-count{fill:var(--muted);font-family:var(--font-number)}.run-count[data-active=true]{fill:var(--text)}
 .false-notch{fill:var(--err)}.false-line{stroke:var(--err);stroke-width:1;opacity:.5}
 .now-line{stroke:var(--text);stroke-width:1.5}.now-marker{fill:var(--text)}
 .score-line{fill:var(--text);font-family:var(--font-number)}.score-rate,.score-extras{fill:var(--muted)}.false-count{fill:var(--err)}
 `;
 const pane=element('div',root,'autopilot-pane');
 const waiting=element('div',pane,'waiting','Waiting for autopilot');
 const svg=svgElement('svg',pane,{class:'autopilot-art',role:'img','aria-label':'Autopilot finger timeline'});
 const defs=svgElement('defs',svg);
 const hatch=svgElement('pattern',defs,{id:`${uid}-hatch`,width:6,height:6,patternUnits:'userSpaceOnUse',patternTransform:'rotate(45)'});
 svgElement('rect',hatch,{width:6,height:6,fill:'var(--wait)',opacity:.08});
 svgElement('line',hatch,{x1:0,y1:0,x2:0,y2:6,stroke:'var(--wait)','stroke-width':1.5,opacity:.30});
 const clip=svgElement('clipPath',defs,{id:`${uid}-timeline`}), clipRect=svgElement('rect',clip);
 const groups=[0,1].map(i=>({plate:svgElement('rect',svg,{class:'hand-plate',rx:3}),label:svgElement('text',svg,{class:'hand-label','text-anchor':'middle'})}));
 const lanes=['Left thumb','Left index','Right thumb','Right index'];
 const laneNodes=lanes.map(label=>({line:svgElement('line',svg,{class:'lane-line'}),text:svgElement('text',svg,{class:'finger-label','aria-label':label})}));
 const timeTicks=svgElement('path',svg,{class:'time-ticks'});
 const clipped=svgElement('g',svg,{'clip-path':`url(#${uid}-timeline)`});
 const boundaries=svgElement('path',clipped,{class:'task-boundaries'});
 const switches=Object.fromEntries(['left','right'].map(side=>{
  const host=svgElement('g',clipped,{'data-hand':side});
  return [side,{host,band:svgElement('rect',host,{class:'switch-band',fill:`url(#${uid}-hatch)`}),arrival:svgElement('line',host,{class:'arrival-line'})}];
 }));
 const noteLayer=svgElement('g',clipped), falseLayer=svgElement('g',clipped);
 const strip=svgElement('g',svg,{class:'annotation-strip'});
 const notices=Object.fromEntries(['left','right'].map(side=>{
  const host=svgElement('g',strip,{'data-hand':side});
  return [side,{host,line:svgElement('line',host,{class:'switch-span'}),moving:svgElement('text',host,{class:'arm-moving','text-anchor':'end'}),late:svgElement('text',host,{class:'late'})}];
 }));
 const nowLine=svgElement('line',svg,{class:'now-line'}), nowMarker=svgElement('path',strip,{class:'now-marker'});
 const score=svgElement('text',svg,{class:'score-line','xml:space':'preserve'});
 const scoreCore=svgElement('tspan',score), rate=svgElement('tspan',score,{class:'score-rate'}), falseCount=svgElement('tspan',score,{class:'false-count'}), extras=svgElement('tspan',score,{class:'score-extras'});
 // Mirrors autopilot_plan.ASSIGNMENT / CONTROL_SIDE; tested against Python.
 const controlLanes = {"dpad_up":0,"dpad_down":0,"dpad_left":0,"dpad_right":0,"ls":0,"l3":0,"lb":1,"lt":1,"a":2,"b":2,"x":2,"y":2,"rs":2,"r3":2,"rb":3,"rt":3};
 const controlLabel=c=>({dpad_up:'↑',dpad_down:'↓',dpad_left:'←',dpad_right:'→'})[c] || c.toUpperCase();
 const directions={up:[0,-1],down:[0,1],left:[-1,0],right:[1,0],up_left:[-.707,-.707],up_right:[.707,-.707],down_left:[-.707,.707],down_right:[.707,.707]};
 const notePool=[], falsePool=[];
 let glyphSerial=0;
 const createGlyph=parent=>{
  const id=++glyphSerial,glyph=svgElement('g',parent,{class:'glyph'});
  const triggerClip=svgElement('clipPath',defs,{id:`${uid}-trigger-${id}`}), triggerPath=svgElement('path',triggerClip);
  const halfClip=svgElement('clipPath',defs,{id:`${uid}-half-${id}`}), halfRect=svgElement('rect',halfClip);
  const circle=svgElement('circle',glyph,{class:'glyph-body'}),body=svgElement('path',glyph,{class:'glyph-body'}),pill=svgElement('rect',glyph,{class:'glyph-body'});
  const half=svgElement('g',glyph,{class:'half-fill','clip-path':`url(#${uid}-half-${id})`,fill:'var(--err)'});
  return {glyph,triggerPath,half,halfRect,circle,body,pill,
   halfCircle:svgElement('circle',half),halfBody:svgElement('path',half),halfPill:svgElement('rect',half),
   level:svgElement('rect',glyph,{class:'trigger-level','clip-path':`url(#${uid}-trigger-${id})`}),
   outline:svgElement('path',glyph,{class:'glyph-body',fill:'none'}),arm:svgElement('rect',glyph,{class:'glyph-marker'}),
   stem:svgElement('line',glyph,{'stroke-linecap':'round',opacity:.6}),dot:svgElement('circle',glyph,{class:'glyph-marker'}),
   ring:svgElement('circle',glyph,{fill:'none'}),letter:svgElement('text',glyph,{class:'glyph-letter','text-anchor':'middle'})};
 };
 const createNote=()=>{
  const host=svgElement('g',noteLayer,{class:'note'}),tail=svgElement('rect',host,{class:'hold-tail'}),tailAfter=svgElement('line',host,{class:'lost-hold',stroke:'var(--err)','stroke-dasharray':'3 2','stroke-linecap':'butt'});
  return {host,tail,tailAfter,...createGlyph(host),falseGlyphs:[],falseArms:[],
   overrun:svgElement('line',host,{class:'failure-overrun'}),
   armStrip:svgElement('rect',host,{class:'arm-not-ready',fill:`url(#${uid}-hatch)`}),
   pip:svgElement('circle',host,{class:'note-pip'}),count:svgElement('text',host,{class:'run-count'}),
   latency:svgElement('text',host,{class:'latency'})};
 };
 const stateFor=(s,now)=>{
  if(s.judgment==='ok' || s.judgment==='hit')return 'ok';
  if(s.judgment==='err')return 'err';
  if(now>=s.start && now<=s.end)return 'active';
  if(now<s.start)return 'upcoming';
  if(s.judgment==='miss')return 'err';
  if(s.scored)return s.success ? 'ok' : 'err';
  return 'done';
 };
 const drawGlyph=(node,step,cx,cy,r,state)=>{
  const failure=state==='err' ? (step.failure || (step.judgment==='miss' ? 'miss' : null)) : null;
  const c=step.control, sw=Math.max(1.2,r*.15), filled=['active','ok','err'].includes(state);
  const kind=c.startsWith('dpad_') ? 'dpad' : ['lb','rb'].includes(c) ? 'bumper' : ['lt','rt'].includes(c) ? 'trigger' : ['ls','rs'].includes(c) ? 'stick' : ['l3','r3'].includes(c) ? 'click' : 'button';
  attr(node.glyph,'data-kind',kind);attr(node.glyph,'data-radius',r);attr(node.glyph,'opacity',state==='done' ? .45 : 1);
  for(const part of ['circle','body','pill','level','outline','arm','stem','dot','ring','letter'])hide(node[part],true);
  const body=kind==='button' || kind==='stick' || kind==='click' ? node.circle : kind==='bumper' ? node.pill : node.body;
  hide(body,false);set(body,{fill:kind==='dpad' || kind==='trigger' && !failure ? 'var(--panel)' : 'var(--body)','stroke-width':sw});
  const half=body===node.circle ? node.halfCircle : body===node.pill ? node.halfPill : node.halfBody;
  for(const part of [node.halfCircle,node.halfBody,node.halfPill])hide(part,part!==half);
  hide(node.half,failure!=='under_actuated');set(node.halfRect,{x:cx-r*1.2,y:cy,width:r*2.4,height:r*1.2});
  const geometry=attrs=>{set(body,attrs);set(half,attrs);};
  if(body===node.circle)geometry({cx,cy,r});
  let letterSize=r*1.08, letterY=cy+r*.37;
  if(kind==='dpad'){
   const a=r*.36, length=r-a, d=c.slice(5);
   geometry({d:`M${cx-a},${cy-r} h${2*a} v${length} h${length} v${2*a} h${-length} v${length} h${-2*a} v${-length} h${-length} v${-2*a} h${length} z`});
   // The cross stays neutral; only the requested arm carries the step state.
   const vertical=d==='up' || d==='down';
   set(node.arm,{x:vertical ? cx-a : d==='left' ? cx-r : cx+a,y:vertical ? d==='up' ? cy-r : cy+a : cy-a,width:vertical ? 2*a : length,height:vertical ? length : 2*a});hide(node.arm,false);
  } else if(kind==='bumper'){
   const w=r*2.3,h=r*1.2;geometry({x:cx-w/2,y:cy-h/2,width:w,height:h,rx:h*.45});letterSize=h*.74;letterY=cy+h*.28;
  } else if(kind==='trigger'){
   const w=r*1.7,h=r*2.1,amount=Math.max(0,Math.min(1,step.amount ?? 1));
   const path=`M${cx-w/2},${cy+h/2} V${cy-h/2+w*.45} Q${cx-w/2},${cy-h/2} ${cx},${cy-h/2} Q${cx+w/2},${cy-h/2} ${cx+w/2},${cy-h/2+w*.45} V${cy+h/2} Z`;
   geometry({d:path});attr(node.triggerPath,'d',path);
   set(node.level,{x:cx-w/2,y:cy+h/2-h*amount,width:w,height:h*amount,fill:filled ? 'var(--body)' : 'var(--line)'});hide(node.level,!!failure);
   set(node.outline,{d:path,'stroke-width':sw});hide(node.outline,false);letterSize=r*.78;letterY=cy+h*.28;
  } else if(kind==='stick'){
   const [dx,dy]=failure==='wrong_direction' && step.measured_direction ? [step.measured_direction[0],-step.measured_direction[1]] : directions[step.direction] || [0,0], length=(r-r*.36-sw)*(step.amount ?? 1),px=cx+dx*length,py=cy+dy*length;
   set(node.stem,{x1:cx,y1:cy,x2:px,y2:py,stroke:'var(--ink)','stroke-width':sw});hide(node.stem,false);
   set(node.dot,{cx:px,cy:py,r:r*.36});hide(node.dot,false);
  } else if(kind==='click'){
   set(node.ring,{cx,cy,r:r*.55,stroke:'var(--ink)','stroke-width':sw});hide(node.ring,false);
   set(node.dot,{cx,cy,r:r*.22});hide(node.dot,false);
  }
  const hasLetter=['button','bumper','trigger'].includes(kind) && r>=6;
  hide(node.letter,!hasLetter);set(node.letter,{x:cx,y:letterY,'font-size':letterSize});node.letter.textContent=controlLabel(c);
 };
 let progress=null,width=0,height=0,active=true;
 const render=()=>{
  if(!active)return;
  hide(waiting,!!progress);hide(svg,!progress);if(!progress)return;
  const W=width,H=height,tlX=22,tlY=22,tlW=Math.max(0,W-28),tlH=Math.max(0,H-48),laneH=tlH/4,r=Math.max(5,Math.min(laneH*.32,12));
  const now=progress.now ?? 0,duration=tlW/40,low=now-.4*duration,high=low+duration,X=t=>tlX+(t-low)*40;
  set(svg,{viewBox:`0 0 ${Math.max(1,W)} ${Math.max(1,H)}`,'data-duration':duration,'data-window-start':low,'data-window-end':high});
  set(clipRect,{x:tlX,y:tlY,width:tlW,height:tlH});
  groups.forEach((g,i)=>{
   const y=tlY+i*2*laneH;set(g.plate,{x:tlX,y:y+1,width:tlW,height:Math.max(0,2*laneH-2)});
   set(g.label,{transform:`translate(16,${y+laneH}) rotate(-90)`,'font-size':2*laneH>=44 ? 9.5 : 7.5,'letter-spacing':2*laneH>=44 ? 1.2 : .4});g.label.textContent=i===0 ? 'LEFT' : 'RIGHT';
  });
  laneNodes.forEach((lane,i)=>{
   const center=tlY+(i+.5)*laneH;set(lane.line,{x1:tlX+4,x2:tlX+tlW-4,y1:center,y2:center});
   set(lane.text,{x:tlX+5,y:tlY+i*laneH+10,'font-size':9});lane.text.textContent=i%2 ? 'index' : 'thumb';hide(lane.text,laneH<26 || W<380);
  });
  let tickPath='';for(let t=Math.ceil(low);t<=Math.floor(high);t++)tickPath+=`M${X(t)},${tlY-3}V${tlY}`;attr(timeTicks,'d',tickPath);
  const timeline=progress.timeline,previous=progress.last_task,all=[],seen=new Set();
  for(const [steps,scored] of [[previous?.steps || [],true],[timeline?.steps || [],false],[timeline?.next_steps || [],false]])for(const s of steps){
   const key=`${s.key}@${s.start}`;if(!seen.has(key)){seen.add(key);all.push({...s,scored});}
  }
  all.sort((a,b)=>a.start-b.start);
  // Cluster by consecutive note gaps, including pips, so a mash stays one run.
  // Only glyph envelopes intersecting the plot participate: scrolling promotes
  // the next visible note rather than leaving an offscreen glyph as the head.
  const layout=new Map(),byLane=Array.from({length:4},()=>[]);
  for(const step of all){
   const x=X(step.start);
   if(tlW && tlH && x+r>=tlX && x-r<=tlX+tlW)byLane[controlLanes[step.control]].push({step,x});
  }
  for(const entries of byLane){
   const runs=[];let run,previousX=-Infinity;
   for(const entry of entries){
    if(!run || entry.x-previousX+1e-9>=2*r+2){run={notes:[],active:false};runs.push(run);}
    run.notes.push(entry);run.active ||= now>=entry.step.start && now<=entry.step.end;previousX=entry.x;
   }
   runs.forEach((group,i)=>{
    const next=runs[i+1]?.notes[0],nextHalf=next && (['lb','rb'].includes(next.step.control) ? r*1.15 : ['lt','rt'].includes(next.step.control) ? r*.85 : r);
    group.limit=Math.min(tlX+tlW,next ? next.x-nextHalf : Infinity);
    group.notes.forEach((entry,j)=>layout.set(entry.step,{pip:j>0,run:group}));
   });
  }
  const times=[...new Set([previous,timeline?.task,timeline?.next_task].filter(Boolean).flatMap(t=>[t.start,t.end]).filter(Number.isFinite))];
  attr(boundaries,'d',times.filter(t=>t>low && t<high).map(t=>`M${X(t)},${tlY}V${tlY+tlH}`).join(''));
  const movingSides=['left','right'].filter(side=>progress.arms_detail?.[side] && progress.arms_detail[side].state!=='ready');
  const primary=[...movingSides].sort((a,b)=>(progress.arms_detail[b].late_s || 0)-(progress.arms_detail[a].late_s || 0))[0];
  for(const side of ['left','right']){
   const arm=progress.arms_detail?.[side],band=switches[side],notice=notices[side],start=arm?.switch_started ?? now,arrival=now+(arm?.state==='moving' ? arm.remaining_s : 0);
   const begin=Math.max(low,start),end=Math.min(high,arrival),visible=movingSides.includes(side) && end>begin && tlH>0;
   hide(band.host,!visible);hide(notice.host,!visible);if(!visible)continue;
   const y=tlY+(side==='left' ? 0 : 2*laneH)+1,xa=X(arrival),xn=X(now),ys=tlY-6;
   set(band.band,{x:X(begin),y,width:X(end)-X(begin),height:Math.max(0,2*laneH-2)});
   set(band.arrival,{x1:xa,x2:xa,y1:y,y2:y+2*laneH-2});
   set(notice.line,{x1:X(begin),x2:xa,y1:ys-3,y2:ys-3});
   const fs=W>=300 ? 10 : 8.5,labelEnd=xn<xa+2 ? Math.min(xa-3,xn-9) : xa-3;
   set(notice.moving,{x:labelEnd,y:ys,'font-size':fs});notice.moving.textContent=arm.state==='settle' ? 'arm settling' : 'arm moving';hide(notice.moving,side!==primary || X(begin)+50>=xa-60);
   set(notice.late,{x:xa+3,y:ys,'font-size':fs});notice.late.textContent=arm.late_s>0 ? `late +${arm.late_s.toFixed(1)}s` : '';hide(notice.late,side!==primary || !(arm.late_s>0));
  }
  sync(notePool,all,createNote,(node,step)=>{
   const lane=controlLanes[step.control],cx=X(step.start),cy=tlY+(lane+.5)*laneH,state=stateFor(step,now);
   hide(node.host,step.end<low-.3 || step.start>high+.3 || !tlW || !tlH);
   set(node.host,{'data-step':step.key,'data-control':step.control,'data-state':state,'data-failure':step.failure || (step.judgment==='miss' ? 'miss' : ''),class:`note state-${state}`});
   hide(node.tail,step.end-step.start<=.3);set(node.tail,{x:cx,y:cy-r*.30,width:Math.max(0,(step.end-step.start)*40),height:r*.6,rx:r*.3,opacity:['active','ok','err'].includes(state) ? .85 : .35});
   const failure=state==='err' ? (step.failure || (step.judgment==='miss' ? 'miss' : null)) : null;
   hide(node.tailAfter,true);
   if(failure==='not_held'){
    const end=X(step.end),lost=step.held_until_s==null ? (cx+end)/2 : X(step.held_until_s);
    const loss=Math.max(cx,Math.min(end,lost));
    set(node.tail,{width:Math.max(0,loss-cx),rx:0});
    set(node.tailAfter,{x1:loss,y1:cy,x2:end,y2:cy,'stroke-width':r*.6,opacity:.85});
    hide(node.tailAfter,loss>=end);
   }
   hide(node.overrun,failure!=='not_released');
   const windowEnd=Math.min(step.end+.35,...all.filter(s=>s.control===step.control && s.start>step.start).map(s=>s.start));
   set(node.overrun,{x1:X(step.end),x2:X(step.release_s==null ? windowEnd : step.end+step.release_s),y1:cy,y2:cy});
   hide(node.armStrip,!(state==='err' && step.arm_not_ready));
   set(node.armStrip,{x:cx-r,y:cy+r+2,width:r*2,height:4});
   drawGlyph(node,step,cx,cy,r,state);
   const falseControls=failure==='same_group_false' ? step.false_controls || [] : [];
   sync(node.falseGlyphs,step.control.startsWith('dpad_') ? [] : falseControls,()=>{
    const host=svgElement('g',node.host,{class:'false-glyph'});return {host,connector:svgElement('line',host,{class:'false-connector',stroke:'var(--err)','stroke-width':1}),...createGlyph(host)};
   },(small,control,i)=>{
    const time=step.false_times?.[i] ?? step.start;
    set(small.host,{'data-control':control,'data-false-time':time});
    const smallR=r*.55,half=c=>['lb','rb'].includes(c) ? 1.15 : ['lt','rt'].includes(c) ? .85 : 1;
    const mainHalf=r*half(step.control),smallHalf=smallR*half(control);
    const x=Math.max(X(time),cx+mainHalf+smallHalf+2),y=cy-1.1*r;
    set(small.connector,{x1:cx+mainHalf,y1:cy,x2:x-smallHalf,y2:y});
    drawGlyph(small,{control,amount:1},x,y,smallR,'upcoming');
    hide(small.level,true); // False-control markers use an outline, including triggers.
   });
   sync(node.falseArms,step.control.startsWith('dpad_') ? falseControls.filter(c=>c.startsWith('dpad_')) : [],()=>({host:svgElement('rect',node.glyph,{class:'false-arm',fill:'var(--bg)',stroke:'var(--err)','stroke-width':1.5})}),(mark,control)=>{
    const a=r*.36,length=r-a,d=control.slice(5),vertical=d==='up' || d==='down';
    set(mark.host,{x:vertical ? cx-a : d==='left' ? cx-r : cx+a,y:vertical ? d==='up' ? cy-r : cy+a : cy-a,width:vertical ? 2*a : length,height:vertical ? length : 2*a});
   });
   const clustered=layout.get(step),pip=!!clustered?.pip && !step.failure;
   hide(node.glyph,pip);hide(node.pip,!pip);attr(node.host,'data-form',pip ? 'pip' : 'glyph');
   set(node.pip,{cx,cy,r:Math.max(2,r*.32),opacity:state==='done' ? .45 : 1});
   const group=clustered?.run,label=group ? `×${group.notes.length}` : '',fontSize=Math.max(7,r*.75),badgeX=cx+r+2;
   const badgeFits=group && !pip && group.notes.length>=3 && badgeX>=tlX && badgeX+label.length*fontSize*.7+2<=group.limit;
   hide(node.count,!badgeFits);node.count.textContent=label;
   set(node.count,{x:badgeX,y:cy+r+2,'font-size':fontSize,'data-active':!!group?.active});
   const next=all.find(s=>controlLanes[s.control]===lane && s.start>step.start),spaced=!next || X(next.start)-cx>2*r+26;
   const latency=step.latency_s,show=state==='ok' && latency!=null && r>=7 && spaced;
   hide(node.latency,!show);set(node.latency,{x:cx+r+2,y:cy-r*.35,'font-size':Math.max(8,r*.75)});
   const ms=latency==null ? 0 : Math.round(latency*1000);node.latency.textContent=ms>=0 ? `+${ms}` : String(ms);
  });
  sync(falsePool,previous?.false_triggers || [],()=>{
   const host=svgElement('g',falseLayer);return {host,notch:svgElement('path',host,{class:'false-notch'}),line:svgElement('line',host,{class:'false-line'})};
  },(node,event)=>{
   const lane=controlLanes[event.control],x=X(event.time),top=tlY+lane*laneH+2;
   hide(node.host,event.time<=low || event.time>=high);set(node.host,{'data-control':event.control,'data-lane':lane});
   attr(node.notch,'d',`M${x-4},${top}h8l-4,6z`);set(node.line,{x1:x,x2:x,y1:top,y2:top+laneH-4});
  });
  const xn=X(now);set(nowLine,{x1:xn,x2:xn,y1:tlY-4,y2:tlY+tlH});attr(nowMarker,'d',`M${xn-4.5},${tlY-9}h9l-4.5,5.5z`);
  set(score,{x:6,y:H-9,'font-size':W>=380 ? 11 : 10});
  const steps=progress.steps || 0,success=progress.success || 0;scoreCore.textContent=`${success}/${steps} `;rate.textContent=steps ? `${Math.round(success/steps*100)}%` : '—';falseCount.textContent=`   false ${progress.false_triggers || 0}`;
  const top=Object.entries(progress.false_by_control || {}).sort((a,b)=>b[1]-a[1] || a[0].localeCompare(b[0])).slice(0,3).map(([c,n])=>`${controlLabel(c)} ${n}`).join('  ');
  const median=progress.categories?.all?.latency_s?.median,medianText=`median ${median==null ? '—' : Math.round(median*1000)} ms`;
  extras.textContent=W>=460 ? `  ${top}${top ? '   ' : ''}${medianText}` : W>=360 ? `  ${medianText}` : '';
 };
 const resize=(w,h)=>{width=Math.max(0,w || 0);height=Math.max(0,h || 0);render();};
 const view=document.defaultView,Observer=view?.ResizeObserver || globalThis.ResizeObserver,measure=()=>resize(pane.clientWidth,pane.clientHeight);
 let observer;
 if(Observer){observer=new Observer(entries=>{const entry=entries.find(e=>e.target===pane);if(entry)resize(entry.contentRect.width,entry.contentRect.height);});observer.observe(pane);}
 else view?.addEventListener?.('resize',measure);
 const dispose=()=>{active=false;observer?.disconnect();view?.removeEventListener?.('resize',measure);paneDisposers.delete(root);};
 paneDisposers.set(root,dispose);measure();
 api.subscribe(()=>{progress=api.status().autopilot;if(!Observer){width=pane.clientWidth || 0;height=pane.clientHeight || 0;}render();});
 return dispose;
}
let paneSerial=0;
const paneDisposers=new Map();
export function unmount(root) {if(root)paneDisposers.get(root)?.();else for(const dispose of [...paneDisposers.values()])dispose();}
