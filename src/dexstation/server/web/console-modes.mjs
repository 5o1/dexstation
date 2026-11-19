// Registry order, labels and availability come from the service.
export function modeTabs(root, {action, onError = () => {}}) {
 let latest = {}, signature = '', busy = false;
 function update(state) {
  latest = state;
  const modes = state.modes || [], next = JSON.stringify(modes);
  if (next !== signature) {
   signature = next;root.replaceChildren();
   for (const mode of modes) {
    const button = root.ownerDocument.createElement('button');
    button.type = 'button';button.textContent = mode.label;button.dataset.mode = mode.id;
    button.setAttribute('role','radio');
    button.onclick = async () => {
     if (busy || !mode.enabled || mode.id === latest.mode) return;
     busy = true;update(latest);
     try {await action(mode.id);} catch (error) {onError(error);}
     finally {busy = false;update(latest);}
    };
    root.append(button);
   }
  }
  for (const button of root.children) {
   button.setAttribute('aria-checked',String(button.dataset.mode === state.mode));
   button.className = button.dataset.mode === state.mode ? 'mode-on' : '';
   button.disabled = busy || !modes.find(mode => mode.id === button.dataset.mode)?.enabled;
  }
 }
 return {update};
}
