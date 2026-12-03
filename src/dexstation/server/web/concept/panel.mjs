import {PARTS,PART_COLORS,partStates} from './input-states.mjs';

export function conceptPanel(root, {action = () => {}, init} = {}) {
 const canSync = state => state.capabilities?.['parts.sync'] === true;
 let latest = {}, groups = [], initButton, pending = false;
 function update(state = latest) {
  latest = state;
  if (initButton) {
   initButton.hidden = !state.capabilities?.['arms.init'];
   initButton.disabled = pending || (state.arm_init && ['starting', 'running', 'stopping'].includes(state.session_state));
  }
  const values = partStates(state), enabled = canSync(state);
  for (const group of groups) {
   group.dataset.state = values[group.id];
   group.style.fill = `var(${PART_COLORS[values[group.id]]})`;
   group.style.cursor = enabled ? 'pointer' : 'default';
   group.setAttribute('aria-disabled',String(!enabled));
   group.setAttribute('aria-pressed',String(enabled && values[group.id] !== 'off'));
   group.setAttribute('tabindex',enabled ? '0' : '-1');
  }
 }
 return {
  update,
  mount(svg) {
   groups = PARTS.map(id => svg.querySelector(`#${id}`));
   if (groups.some(group => !group)) throw Error('Concept art is missing a part');
   for (const group of groups) {
    group.setAttribute('role','button');
    group.setAttribute('aria-label',group.id.replace('_',' '));
    const toggle = () => {
     if (!canSync(latest)) return;
     const state = latest.parts?.[group.id]?.state;
     const on = !state || ['off', 'error', 'disconnected'].includes(state);
     action('part.set', {part:group.id,on});
    };
    group.addEventListener('click',toggle);
    group.addEventListener('keydown',event => {if (event.key === 'Enter' || event.key === ' ') {event.preventDefault();toggle();}});
   }
   if (init) {
    initButton = root.ownerDocument.createElement('button');
    initButton.id = 'armInit';
    initButton.type = 'button';
    initButton.className = 'icon-button';
    initButton.textContent = 'Init';
    initButton.dataset.tooltip = 'Raise arms forward';
    initButton.onclick = async () => {
     pending = true;
     update();
     try { await init(); }
     finally { pending = false; update(); }
    };
   }
   root.replaceChildren(svg, ...(initButton ? [initButton] : []));
   update();
  }
 };
}

export async function loadConcept(panel, {fetchFile = fetch, parse = text => new DOMParser().parseFromString(text,'image/svg+xml').documentElement} = {}) {
 const response = await fetchFile('/concept/bench.svg');
 if (!response.ok) throw Error('Concept art could not be loaded');
 panel.mount(parse(await response.text()));
}
