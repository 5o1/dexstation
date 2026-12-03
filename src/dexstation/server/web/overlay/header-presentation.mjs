// Presentation only: the page retains ownership of session and recording actions.
export function writeSessionControl(control, value) {
 const text = value == null ? '' : typeof value === 'object' ? JSON.stringify(value) : String(value);
 if (control.tagName === 'SELECT' && text !== '' && ![...control.options || control.children].some(option => option.value === text)) {
  const option = control.ownerDocument.createElement('option');option.value = text;option.textContent = text;control.append(option);
 }
 // Chromium re-highlights the selected entry of an open dropdown on every value write.
 if (control.value !== text) control.value = text;
}

export function numericText(element,value){
 const text=String(value);
 if(element.textContent===text)return;
 element.replaceChildren(...text.split(/(\d+(?:[.:]\d+)*)/).filter(Boolean).map(part=>{
  if(!/^\d/.test(part))return element.ownerDocument.createTextNode(part);
  const span=element.ownerDocument.createElement('span');span.className='number';span.textContent=part;return span;
 }));
}

export function showRecording(group,status,details,recording,labels){
 const active=recording.state==='recording',duration=Number(recording.duration_s||0),tenths=Math.floor(duration*10);
 numericText(status,active?'REC '+String(Math.floor(tenths/600)).padStart(2,'0')+':'+((tenths%600)/10).toFixed(1).padStart(4,'0'):labels[recording.state]||'Unknown');
 status.classList.toggle('active',active);group.classList.toggle('recording',active);
 numericText(details,`${recording.episode||'No episode yet'} · ${duration.toFixed(2)} s · ${recording.rows??0} rows${recording.cameras?.length?' · '+recording.cameras.join(', '):''}`);
}

export function showSessionChip(element,state){
 element.textContent=`Session: ${state.session_state||'CLI'}`;
 element.dataset.state=state.error?'error':state.session_state||'idle';
}

// The field name comes from the enclosing <label> text, or the select's initial aria-label.
function fieldName(select){
 const data=select.dataset||(select.dataset={});
 if(data.field!==undefined)return data.field;
 const label=select.closest?.('label');
 const text=label?[...label.childNodes].filter(node=>node.nodeType===3).map(node=>node.textContent).join('').trim():'';
 return data.field=text||select.getAttribute?.('aria-label')||'';
}

// Accessible name = field name plus the complete selected value.
export function selectTitles(root){
 for(const select of root.querySelectorAll('select')){
  const option=select.selectedOptions[0],shown=option?.textContent||select.value;
  const value=shown===select.value?shown:`${shown} (${select.value})`,field=fieldName(select);
  const name=field?`${field}: ${value}`:value;
  // Status updates call this ~20 times a second; an unchanged write still redraws an open dropdown.
  if(select.getAttribute?.('aria-label')!==name)select.setAttribute('aria-label',name);
 }
}

export function streamStatus(main,auxiliary){
 const values={main:'',auxiliary:''};
 return (source,value)=>{
  values[source]=value;main.textContent=values.main;
  auxiliary.textContent=values.auxiliary?`Views: ${values.auxiliary}`:'';
  auxiliary.hidden=!values.auxiliary||values.auxiliary===values.main;
 };
}
