import {PARTS,PART_COLORS,partStates} from './input-states.mjs';

// Sync is opt-in for a future real-robot host. The simulation caller supplies
// neither permission nor a dispatch handler. This module never calls an API.
export function conceptPanel(root, {canSync = () => false, dispatch = () => {}} = {}) {
 let latest = {}, groups = [], pressed = Object.fromEntries(PARTS.map(part => [part,false]));
 function update(state = latest) {
  latest = state;
  const values = partStates(state), enabled = canSync(state);
  for (const group of groups) {
   group.dataset.state = values[group.id];
   group.style.fill = `var(${PART_COLORS[values[group.id]]})`;
   group.style.cursor = enabled ? 'pointer' : 'default';
   group.setAttribute('aria-disabled',String(!enabled));
   group.setAttribute('aria-pressed',String(pressed[group.id]));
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
     pressed[group.id] = !pressed[group.id];
     dispatch({part:group.id,pressed:pressed[group.id]});
     update();
    };
    group.addEventListener('click',toggle);
    group.addEventListener('keydown',event => {if (event.key === 'Enter' || event.key === ' ') {event.preventDefault();toggle();}});
   }
   root.replaceChildren(svg);update();
  }
 };
}

export async function loadConcept(panel, {fetchFile = fetch, parse = text => new DOMParser().parseFromString(text,'image/svg+xml').documentElement} = {}) {
 const response = await fetchFile('/concept/bench.svg');
 if (!response.ok) throw Error('Concept art could not be loaded');
 panel.mount(parse(await response.text()));
}
