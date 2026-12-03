// The vendored renderer has window globals; isolate it inside this cell's frame.
export const GAMEPAD_CHANNEL = 'gamepad';
export function mount(root, api) {
 root.style.cssText = 'height:100%;padding:0;display:flex;align-items:center;justify-content:center';
 const frame = root.ownerDocument.createElement('iframe');
 frame.setAttribute('aria-label','Gamepad signals');frame.src = new URL('gamepad-overlay.html?source=canonical&theme=research', import.meta.url).href;
 frame.style.cssText = 'display:block;border:0;width:100%;height:100%';root.append(frame);
 const pane = root.getRootNode?.().host;
 const update = task => {
  if (pane?.hidden) return;
  // Task status includes the loaded asset's declaration with the observations.
  const channel = task?.channels?.[GAMEPAD_CHANNEL];
  if (!channel?.layout_id || !Array.isArray(channel.values)) return;
  frame.contentWindow?.postMessage({
   type:'task-signals',layout_id:channel.layout_id,device_id:channel.device_id,
   values:channel.values,available_mask:channel.available_mask,
   task_mask:channel.task_mask ?? channel.values.map(() => false),
  },new URL(frame.src).origin);
 };
 frame.onload = () => update(api.status().task);
 api.subscribe(update);
}
