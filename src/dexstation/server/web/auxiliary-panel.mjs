import {operatorVideo} from '/web/video.mjs';

// Keep auxiliary sockets and decoders alive through brief tab switches or occlusion.
export const AUX_HIDDEN_GRACE_MS=600000;

const storageKey='collection.auxiliaryViews';
const versionKey='collection.paneSelectionVersion';
const cameraModeKey='collection.cameraOnly';
const pinsKey='collection.pinnedPanes';
const at=(value,path)=>Object.hasOwn(value||{},path)?value[path]:path.split('.').reduce((v,key)=>v?.[key],value);
export function orderedPanes(panes){
  return [...panes].sort((a,b)=>(Number.isInteger(a.weight)?0:1)-(Number.isInteger(b.weight)?0:1)||
    ((a.weight??0)-(b.weight??0))||(a.id<b.id?-1:a.id>b.id?1:0));
}
export function paneVisible(pane,state){
  return (!pane.modes || pane.modes.includes(state.mode)) && Object.entries(pane.visible_when||{}).every(([key,value])=>
    (Object.hasOwn(state.capabilities||{},key)?state.capabilities[key]:key.startsWith('capabilities.')?at(state.capabilities,key.slice(13)):at(state,key))===value);
}

// Main camera occupies a fixed 2x2 block. The final ordered pane absorbs the
// trailing row cells. Maximize occupied width, then common 16:9 cell size.
export function paneLayout(width,height,panes){
  const ordered=orderedPanes(panes),count=ordered.length;
  let best;
  for(let columns=2;columns<=6;columns++){
    const rows=Math.max(2,Math.ceil((4+count)/columns));
    const free=[];
    for(let y=0;y<rows;y++)for(let x=0;x<columns;x++)if(x>=2||y>=2)free.push([x,y]);
    const used=free.slice(0,count),last=used.at(-1),tail=free.slice(count);
    if(used.length!==count||(!last&&tail.length)||tail.some(([x,y])=>y!==last[1]||x<last[0]))continue;
    const w=Math.min(width/columns,height/rows*16/9),h=w*9/16;
    const extentWidth=columns*w;
    if(best){
      if(extentWidth<best.extent[0]-1e-6)continue;
      if(Math.abs(extentWidth-best.extent[0])<1e-6&&
         (w<best.cell[0]-1e-6||(Math.abs(w-best.cell[0])<1e-6&&columns*rows>=best.columns*best.rows)))continue;
    }
    const rects=used.map(([x,y],i)=>[x*w,y*h,(i===used.length-1?columns-x:1)*w,h]);
    best={columns,rows,cell:[w,h],extent:[columns*w,rows*h],main:[0,0,2*w,2*h],
      panes:ordered.map((p,i)=>({...p,rect:rects[i]}))};
  }
  return best;
}

export function cameraGrid(width,height,count){
  let best={columns:1,rows:count,scale:0};
  for(let columns=1;columns<=count;columns++){
    const rows=Math.ceil(count/columns);
    const scale=Math.min(width/(16*columns),height/(9*rows));
    if(scale>best.scale)best={columns,rows,scale};
  }
  const {columns,rows}=best;
  // Whole 16x9 units give every cell identical pixel dimensions and aspect.
  const scale=Math.floor(best.scale)||best.scale,w=16*scale,h=9*scale;
  const top=Math.floor((height-rows*h)/2);
  const rects=Array.from({length:count},(_,i)=>{
    const row=Math.floor(i/columns),cells=Math.min(columns,count-row*columns);
    const left=Math.floor((width-cells*w)/2);
    return [left+(i%columns)*w,top+row*h,w,h];
  });
  return {columns,rows,rects};
}

function iconControl(doc,className,glyph){
  const button=doc.createElement('button');
  button.type='button';button.className='icon-button '+className;
  const svg=doc.createElementNS('http://www.w3.org/2000/svg','svg');
  const path=doc.createElementNS('http://www.w3.org/2000/svg','path');
  svg.setAttribute('viewBox','0 0 24 24');svg.setAttribute('aria-hidden','true');svg.setAttribute('focusable','false');
  path.setAttribute('d',glyph);svg.append(path);button.append(svg);
  return {button,path};
}

function controlState(button,name,pressed){
  button.dataset.tooltip=name;button.setAttribute('aria-label',name);
  button.setAttribute('aria-pressed',String(pressed));
}

export function savedViews(value,panes,legacy=false){
  return panes.filter(p=>!Array.isArray(value)||value.includes(p.id)||(legacy&&p.module)).map(p=>p.id);
}

export function paneToggle(definition,selected,onChange,doc=document){
 const button=doc.createElement('button'),title=definition.title+' view';
 button.type='button';button.className='icon-button';button.dataset.pane=definition.id;
 button.setAttribute('aria-label',title);
 button.dataset.tooltip=[title,definition.owner,definition.fps&&`${definition.fps} fps`].filter(Boolean).join(' · ');
 button.setAttribute('aria-pressed',String(selected));
 const svg=doc.createElementNS('http://www.w3.org/2000/svg','svg');
 svg.setAttribute('viewBox','0 0 24 24');svg.setAttribute('aria-hidden','true');svg.setAttribute('focusable','false');
 if(definition.id==='table')svg.innerHTML='<path d="M3 6h18v12H3ZM8 6v12m8-12v12M3 12h18M6 18v3m12-3v3"/>';
 else{
  svg.innerHTML='<rect x="3" y="3" width="18" height="18" rx="2"/>';
  const mark=doc.createElementNS('http://www.w3.org/2000/svg','text');
  mark.setAttribute('x','12');mark.setAttribute('y','16');mark.setAttribute('text-anchor','middle');mark.setAttribute('fill','currentColor');mark.setAttribute('stroke','none');mark.setAttribute('font-size','11');
  mark.textContent=definition.title.slice(0,2).toUpperCase();svg.append(mark);
 }
 button.append(svg);
 button.onclick=()=>{const pressed=button.getAttribute('aria-pressed')!=='true';button.setAttribute('aria-pressed',String(pressed));onChange(pressed);};
 return button;
}

export function auxiliarySubscription(send){
  let sent=null,pending=null,timer=null;
  const cancel=()=>{if(timer!==null)clearTimeout(timer);timer=null;pending=null;};
  function publish(value){cancel();sent=value;send(value);}
  return {update(panes){
    const value={views:[],sizes:{}};
    for(const pane of panes){
      if(!pane.canvas||pane.element.hidden)continue;
      const name=pane.definition.camera,ratio=globalThis.devicePixelRatio||1;
      value.views.push(name);
      value.sizes[name]=[pane.canvas.clientWidth,pane.canvas.clientHeight].map(n=>Math.max(2,Math.round(n*ratio/2)*2));
    }
    if(!sent||JSON.stringify(value.views)!==JSON.stringify(sent.views)){publish(value);return;}
    if(!value.views.some(name=>value.sizes[name].some((n,i)=>Math.abs(n/sent.sizes[name][i]-1)>.1))){cancel();return;}
    if(JSON.stringify(value)===JSON.stringify(pending))return;
    cancel();pending=value;timer=setTimeout(()=>publish(value),150);
  }};
}

// Convert YUV to RGB once, then crop every overflow pane from that copy.
export function atlasDrawer(panes, createCanvas=()=>document.createElement('canvas')){
  const rgb=createCanvas(),ctx=rgb.getContext('2d',{alpha:false});
  const drawn=new WeakMap();
  return (frame,meta)=>{
    if(rgb.width!==meta.width)rgb.width=meta.width;
    if(rgb.height!==meta.height)rgb.height=meta.height;
    ctx.drawImage(frame,0,0,meta.width,meta.height);
    for(const pane of panes()){
      if(!pane.canvas||pane.element.hidden)continue;
      const name=pane.definition.camera,t=meta.tiles[name];if(!t)continue;
      if(meta.view_frames){
        const capture=meta.view_frames[name];
        if(capture==null||drawn.get(pane.canvas)===capture)continue;
        drawn.set(pane.canvas,capture);
      }
      if(pane.canvas.width!==t.width)pane.canvas.width=t.width;
      if(pane.canvas.height!==t.height)pane.canvas.height=t.height;
      pane.canvas.getContext('2d',{alpha:false}).drawImage(rgb,t.x,t.y,t.width,t.height,0,0,t.width,t.height);
    }
  };
}

export function auxiliaryVideo(panes,onStatus,makeVideo=operatorVideo,createCanvas=()=>document.createElement('canvas')){
  let session=null;const streams=new Map();
  const stats={streams:{},
    get received(){return Object.values(this.streams).reduce((n,s)=>n+s.received,0);},
    get presented(){return Object.values(this.streams).reduce((n,s)=>n+s.presented,0);},
    get errors(){return Object.values(this.streams).flatMap(s=>s.errors);},
    get last(){const frames=Object.values(this.streams).map(s=>s.last).filter(Boolean);return frames.length?{...frames.at(-1),tiles:Object.assign({},...frames.map(m=>m.tiles))}:null;}
  };
  function clear(){for(const video of streams.values())video.destroy();streams.clear();stats.streams={};}
  function allocation(value){
    if(value.type!=='allocation')return;
    const selected=value.streams.filter(s=>[...panes()].some(p=>p.canvas&&!p.element.hidden&&s.views.includes(p.definition.camera)));
    const ids=new Set(selected.map(s=>s.id));
    for(const [id,video] of streams)if(!ids.has(id)){video.destroy();streams.delete(id);delete stats.streams[id];}
    for(const stream of selected){
      if(streams.has(stream.id))continue;
      const targets=()=>[...panes()].filter(p=>stream.views.includes(p.definition.camera));
      const pane=targets().find(p=>p.canvas&&!p.element.hidden);
      if(!pane)continue;
      const video=makeVideo(stream.atlas?createCanvas():pane.canvas,{
        path:stream.path,onStatus,...(stream.atlas?{drawFrame:atlasDrawer(targets,createCanvas)}:{})
      });
      streams.set(stream.id,video);stats.streams[stream.id]=video.stats;video.connect(session);
    }
  }
  const control=makeVideo(createCanvas(),{path:'/aux-video',onStatus,onControl:allocation});
  return {stats,send(value){control.send(value);},connect(id){if(session!==id){clear();session=id;}control.connect(id);},
    stop(){session=null;clear();control.stop();}};
}

export function auxiliaryPanel(root,status,toolbar,onStatus=value=>status.textContent=value,paneBar) {
  const panes=new Map(), observations=new Map();let session=null,state={},saved=null,legacy=true;
  let hiddenTimer=null,hiddenExpired=false,camerasOnly=false;
  const pinned=new Set();
  try{saved=JSON.parse(localStorage.getItem(storageKey));legacy=localStorage.getItem(versionKey)!=='1';}catch{}
  try{
    camerasOnly=localStorage.getItem(cameraModeKey)==='true';
    const stored=JSON.parse(localStorage.getItem(pinsKey));
    if(Array.isArray(stored))for(const key of stored)if(typeof key==='string')pinned.add(key);
  }catch{}
  const choices=new Map();
  const workspace=root.parentElement,main=workspace.querySelector('.view'),doc=workspace.ownerDocument;
  const zoom=installPaneZoom(workspace);
  const cameraButton=paneBar&&iconControl(doc,'camera-only-toggle','M3 6h10v9H3zM13 9l5-3v9l-5-3M6 19h2m3 0h2m3 0h2').button;
  function showCameraMode(){
    workspace.classList.toggle('camera-only',camerasOnly);
    if(cameraButton)controlState(cameraButton,camerasOnly?'Show all panes':'Show cameras only',camerasOnly);
  }
  function preparePane(element,key){
    const {pin}=zoom.prepare(element);
    controlState(pin,pinned.has(key)?'Unpin pane':'Pin pane',pinned.has(key));
    pin.onclick=event=>{
      event.stopPropagation();
      if(pinned.has(key))pinned.delete(key);else pinned.add(key);
      controlState(pin,pinned.has(key)?'Unpin pane':'Pin pane',pinned.has(key));
      try{localStorage.setItem(pinsKey,JSON.stringify([...pinned]));}catch{}
      update();
      if(element.hidden)cameraButton?.focus();
    };
  }
  preparePane(main,'main');
  showCameraMode();
  if(camerasOnly)zoom.suspend();
  if(cameraButton){
    paneBar.prepend(cameraButton);
    cameraButton.onclick=()=>{
      camerasOnly=!camerasOnly;
      try{localStorage.setItem(cameraModeKey,String(camerasOnly));}catch{}
      if(camerasOnly)zoom.suspend();
      showCameraMode();
      update();
      if(!camerasOnly)zoom.resume();
    };
  }
  function place(element,[x,y,w,h]){Object.assign(element.style,{left:x+'px',top:y+'px',width:w+'px',height:h+'px'});}
  function layout(){
    const visible=[...panes.values(),...observations.values()].filter(p=>!p.element.hidden);
    const container=workspace.parentElement;
    const occupied=[...container.children].filter(e=>e!==workspace).reduce((sum,e)=>sum+e.getBoundingClientRect().height,0);
    const width=container.clientWidth,height=Math.max(1,container.clientHeight-occupied);
    if(camerasOnly){
      const elements=[main,...visible.map(p=>p.element)];
      const {columns,rows,rects}=cameraGrid(width,height,elements.length);
      Object.assign(workspace.style,{flex:'none',width:width+'px',height:height+'px'});
      elements.forEach((element,i)=>place(element,rects[i]));
      workspace.dataset.layout=`${columns}x${rows}`;
    }else{
      const plan=paneLayout(width,height,visible.map(p=>p.definition));
      Object.assign(workspace.style,{flex:'none',width:plan.extent[0]+'px',height:plan.extent[1]+'px'});
      place(main,plan.main);
      plan.panes.forEach(p=>place((panes.get(p.id)||observations.get(p.id)).element,p.rect));
      workspace.dataset.layout=`${plan.columns}x${plan.rows}`;
    }
    subscription.update(panes.values());
  }
  const video=auxiliaryVideo(()=>panes.values(),onStatus);
  const subscription=auxiliarySubscription(value=>video.send(value));
  function update(){
    const names=[];
    for(const pane of panes.values()){
      const available=paneVisible(pane.definition,state);
      const paneHidden=!available||(camerasOnly
        ? !pane.definition.camera&&!pinned.has(pane.pinKey)
        : pane.toggle?.getAttribute('aria-pressed')==='false');
      if(pane.element.hidden!==paneHidden)pane.element.hidden=paneHidden;
      if(pane.toggle){
        const toggleHidden=!available;
        if(pane.toggle.hidden!==toggleHidden)pane.toggle.hidden=toggleHidden;
        pane.toggle.disabled=camerasOnly;
        const {camera,title,owner,fps}=pane.definition,rate=state.auxiliary_stream?.views?.[camera];
        const rateLabel=rate?`${rate.fps.toFixed(1)} / ${fps} fps`:fps&&`${fps} fps`;
        const tooltip=[title+' view',owner,rateLabel].filter(Boolean).join(' · ');
        if(pane.toggle.dataset.tooltip!==tooltip)pane.toggle.dataset.tooltip=tooltip;
      }
      if(!pane.element.hidden&&pane.canvas)names.push(pane.definition.camera);
      if(pane.element.hidden){
        zoom.restore(pane.element);
        if(pane.canvas){const ctx=pane.canvas.getContext('2d',{alpha:false});ctx.fillStyle='#000';ctx.fillRect(0,0,pane.canvas.width,pane.canvas.height);}
      }
    }
    root.hidden=false;layout();
    if(session&&names.length){if(!hiddenExpired)video.connect(session);}else video.stop();
  }
  function setPanes(definitions){
    for(const pane of panes.values()){zoom.restore(pane.element);observer.unobserve(pane.element);pane.toggle?.remove();if(!pane.core)pane.element.remove();}
    panes.clear();
    const selected=savedViews(saved,definitions,legacy);
    for(const definition of orderedPanes(definitions)){
      const {id,title}=definition;
      let element=workspace.querySelector(`[data-core-pane="${id}"]`);
      const core=!!element;
      if(!element){element=document.createElement('section');element.className='aux-pane '+(definition.camera?'video-pane':'web-pane');root.append(element);}
      element.dataset.paneId=id;
      const pane={definition,element,core,pinKey:'pane:'+id};
      if(!core){
        const heading=document.createElement('span');heading.className='pane-label';heading.textContent=[title,definition.owner,definition.fps&&`${definition.fps} fps`].filter(Boolean).join(' · ');element.append(heading);
      }
      if(definition.camera&&!core){
        pane.canvas=document.createElement('canvas');pane.canvas.width=960;pane.canvas.height=540;pane.canvas.setAttribute('aria-label',title+' simulation view');element.append(pane.canvas);
      }
      if(definition.camera||definition.module){
        pane.toggle=paneToggle(definition,choices.has(id)?choices.get(id):selected.includes(id),()=>{
          for(const [name,p] of panes)if(p.toggle)choices.set(name,p.toggle.getAttribute('aria-pressed')==='true');
          const stored=new Set(Array.isArray(saved)?saved:[]);
          for(const [name,checked] of choices){if(checked)stored.add(name);else stored.delete(name);}
          saved=[...stored];legacy=false;
          try{localStorage.setItem(storageKey,JSON.stringify(saved));localStorage.setItem(versionKey,'1');}catch{}
          update();
        });
        toolbar.append(pane.toggle);
      }
      preparePane(element,pane.pinKey);
      panes.set(id,pane);
      observer.observe(element);
    }
    update();
  }
  function setObservationPanes(entries){
    // The real-camera bindings supply these camera panes independently of the task.
    const ids=new Set(entries.map(({id})=>id));
    for(const [id,{element}] of observations){
      if(ids.has(id))continue;
      zoom.restore(element);observer.unobserve(element);element.remove();observations.delete(id);
    }
    entries.forEach(({id,element},index)=>{
      if(!observations.has(id)){root.append(element);preparePane(element,'observation:'+id);observer.observe(element);}
      observations.set(id,{element,definition:{id,weight:101+index}});
    });
    layout();
  }
  const observer=new ResizeObserver(layout);observer.observe(workspace.parentElement);
  for(const sibling of workspace.parentElement.children)if(sibling!==workspace)observer.observe(sibling);
  document.defaultView?.addEventListener('resize',()=>subscription.update(panes.values()));
  function visibilityChanged(){
    if(document.hidden){
      if(hiddenTimer===null&&!hiddenExpired)hiddenTimer=setTimeout(()=>{
        hiddenTimer=null;
        if(document.hidden){hiddenExpired=true;video.stop();}
      },AUX_HIDDEN_GRACE_MS);
    }else{
      if(hiddenTimer!==null)clearTimeout(hiddenTimer);
      hiddenTimer=null;hiddenExpired=false;update();
    }
  }
  document.addEventListener('visibilitychange',visibilityChanged);
  if(document.hidden)visibilityChanged();
  return {stats:video.stats,setPanes,setObservationPanes,setZoomEnabled:zoom.setEnabled,host(id){return panes.get(id).element;},layout(id){return zoom.layout(panes.get(id).element);},
    update(value){state=value;update();},setSession(id){session=id;update();},stop(){session=null;video.stop();}};
}

export function installPaneZoom(root){
  const doc=root.ownerDocument,records=new WeakMap();
  let enlarged=null,suspended=null,locked=false;
  const icons={
    enlarge:'M8 3H3v5m0-5 6 6m7-6h5v5m0-5-6 6M3 16v5h5m-5 0 6-6m12 1v5h-5m5 0-6-6',
    restore:'M3 8h5V3m0 5L2 2m14 1v5h5m-5 0 6-6M8 21v-5H3m5 0-6 6m19-6h-5v5m0-5 6 6'
  };
  function set(pane,value){
    const record=records.get(pane);
    if(!record||record.layout.enlarged===value)return;
    pane.classList.toggle('enlarged',value);pane.setAttribute('aria-expanded',String(value));
    const name=value?'Restore':'Enlarge';
    controlState(record.button,name,value);record.path.setAttribute('d',value?icons.restore:icons.enlarge);
    for(const fn of record.listeners)fn(value);
  }
  function restore(pane=enlarged){if(pane){if(enlarged===pane)enlarged=null;set(pane,false);}}
  function toggle(pane){
    const record=records.get(pane);
    if(locked||!record?.enabled)return;
    const expand=!record.layout.enlarged;
    restore();if(expand){enlarged=pane;set(pane,true);}
  }
  function prepare(pane){
    if(records.has(pane))return records.get(pane);
    const header=doc.createElement('div');header.className='pane-header';
    const label=pane.querySelector('.pane-label');if(label)header.append(label);
    const bar=doc.createElement('div');bar.className='pane-button-bar';bar.setAttribute('role','group');
    bar.setAttribute('aria-label','Pane controls');
    const pin=iconControl(doc,'pane-pin','M9 3h6v2l-1 1v4l3 3v2H7v-2l3-3V6L9 5zM12 15v6').button;
    const {button,path}=iconControl(doc,'pane-zoom',icons.enlarge);
    controlState(button,'Enlarge',false);button.disabled=locked;
    bar.append(pin,button);header.append(bar);pane.append(header);
    const listeners=new Set(),layout={
      get enlarged(){return pane.classList.contains('enlarged');},
      subscribe(fn){listeners.add(fn);fn(layout.enlarged);return ()=>listeners.delete(fn);}
    };
    const record={pin,button,path,listeners,layout,enabled:true};
    records.set(pane,record);pane.setAttribute('aria-expanded','false');
    button.addEventListener('click',event=>{event.stopPropagation();toggle(pane);});
    button.addEventListener('keydown',event=>{
      if(event.key==='Enter'||event.key===' '){event.preventDefault();event.stopPropagation();if(!event.repeat)toggle(pane);}
    });
    if(pane.classList.contains('video-pane')){pane.tabIndex=0;pane.setAttribute('role','button');}
    return record;
  }
  function suspend(){
    locked=true;suspended=enlarged;restore();
    for(const button of root.querySelectorAll('.pane-zoom'))button.disabled=true;
  }
  function resume(){
    locked=false;
    for(const button of root.querySelectorAll('.pane-zoom'))button.disabled=false;
    const pane=suspended;suspended=null;
    if(pane&&root.contains(pane)&&!pane.hidden)toggle(pane);
  }
  function setEnabled(pane,enabled){
    prepare(pane);
    const record=records.get(pane);
    if(record.enabled===enabled)return;
    record.enabled=enabled;
    record.button.hidden=!enabled;
    pane.tabIndex=enabled?0:-1;
    if(enabled)pane.setAttribute('role','button');else pane.removeAttribute('role');
    if(!enabled)restore(pane);
  }
  for(const pane of root.querySelectorAll('.video-pane, .info-pane, .web-pane'))prepare(pane);
  root.addEventListener('click',event=>{const pane=event.target.closest('.video-pane');if(pane&&records.has(pane))toggle(pane);});
  root.addEventListener('keydown',event=>{
    if(!locked&&(event.key==='Enter'||event.key===' ')){const pane=event.target.closest('.video-pane');if(records.get(pane)?.enabled&&event.target===pane){event.preventDefault();if(!event.repeat)toggle(pane);}}
  });
  doc.addEventListener('keydown',event=>{if(event.key==='Escape')restore();});
  return {prepare,restore,suspend,resume,setEnabled,layout(pane){return prepare(pane).layout;}};
}
