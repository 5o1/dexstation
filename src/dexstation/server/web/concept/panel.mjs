import {PARTS,PART_COLORS,partStates} from './input-states.mjs';

const HOME = '<path d="m7 11 5-4 5 4m-9-1v8h8v-8m-5 8v-4h2v4"/>';
const LEFT_PAREN = '<path d="M6 5a12 12 0 0 0 0 14"/>';
const RIGHT_PAREN = '<path d="M18 5a12 12 0 0 1 0 14"/>';
const INIT_ICONS = {
 both: LEFT_PAREN + HOME + RIGHT_PAREN,
 left: `<g transform="translate(2)">${LEFT_PAREN}${HOME}</g>`,
 right: `<g transform="translate(-2)">${HOME}${RIGHT_PAREN}</g>`,
};
const LEGEND = [['--err','Fault'], ['--wait','Waiting'], ['--wait','Initializing'],
 ['--muted','Off'], ['--ok','Following']];

export function conceptPanel(root, {action = () => {}, init} = {}) {
 const canSync = state => state.capabilities?.['parts.sync'] === true;
 let latest = {}, groups = [], buttons = [], legend = [];
 const pending = new Set();
 function update(state = latest) {
  latest = state;
  const values = partStates(state), enabled = canSync(state);
  const active = part => pending.has(part) || values[part] === 'initializing';
  for (const {button, kind, parts} of buttons) {
   button.hidden = !state.capabilities?.[kind + '.init'];
   button.disabled = parts.every(active);
  }
  const states = Object.values(values);
  for (const [color, entry] of legend) {
   entry.hidden = !states.some(value => PART_COLORS[value] === color &&
    (value === 'initializing') === (entry.textContent === 'Initializing'));
  }
  for (const group of groups) {
   group.dataset.state = values[group.id];
   group.style.fill = `var(${PART_COLORS[values[group.id]]})`;
   group.style.cursor = enabled ? 'pointer' : 'default';
   group.setAttribute('aria-disabled',String(!enabled));
   const initializing = values[group.id] === 'initializing';
   group.setAttribute('aria-busy',String(initializing));
   group.setAttribute('aria-label',group.id.replace('_',' ') + (initializing ? ', initializing' : ''));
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
   const document = root.ownerDocument;
   buttons = init ? ['arms', 'hands'].flatMap(kind => {
    const partKind = kind.slice(0, -1);
    return Object.keys(INIT_ICONS).map(side => {
     const parts = (side === 'both' ? ['left', 'right'] : [side]).map(s => s + '_' + partKind);
     const subject = side === 'both' ? 'both ' + kind : side + ' ' + partKind;
     const name = kind === 'arms' ? `Raise ${subject} forward` : `Open ${subject}`;
     const button = document.createElement('button');
     button.id = side === 'both' ? partKind + 'Init' : side + '-' + partKind + '-init';
     button.type = 'button';
     button.className = 'icon-button';
     Object.assign(button.dataset, {tooltip:name, initKind:kind, initSide:side});
     button.setAttribute('aria-label', name);
     button.innerHTML = `<svg viewBox="0 0 24 24" fill="none" aria-hidden="true">${INIT_ICONS[side]}</svg>`;
     button.onclick = async () => {
      const queued = parts.filter(part => !pending.has(part));
      for (const part of queued) pending.add(part);
      update();
      try { await init(kind, side); }
      finally {
       for (const part of queued) pending.delete(part);
       update();
      }
     };
     return {button, kind, parts};
    });
   }) : [];
   const key = document.createElement('div');
   key.className = 'part-legend';
   legend = LEGEND.map(([color, phrase]) => {
    const entry = document.createElement('span');
    entry.style.setProperty('--part-color', `var(${color})`);
    entry.textContent = phrase;
    return [color, entry];
   });
   key.replaceChildren(...legend.map(([, entry]) => entry));
   root.replaceChildren(svg, ...buttons.map(({button}) => button), key);
   update();
  }
 };
}

export async function loadConcept(panel, {fetchFile = fetch, parse = text => new DOMParser().parseFromString(text,'image/svg+xml').documentElement} = {}) {
 const response = await fetchFile('/concept/bench.svg');
 if (!response.ok) throw Error('Concept art could not be loaded');
 panel.mount(parse(await response.text()));
}
