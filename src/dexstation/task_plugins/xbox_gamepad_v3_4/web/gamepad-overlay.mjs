// The vendored renderer has window globals; isolate it inside this cell's frame.
export const GAMEPAD_CHANNEL = 'gamepad';
export function mount(root, api) {
 root.style.cssText = 'height:100%;padding:0;display:flex;align-items:center;justify-content:center';
 const frame = root.ownerDocument.createElement('iframe');
 frame.setAttribute('aria-label','Gamepad signals');frame.src = new URL('gamepad-overlay.html?source=canonical&theme=research', import.meta.url).href;
 frame.style.cssText = 'display:block;border:0;width:100%;height:100%';root.append(frame);
 const update = task => {
  // The task declares one gamepad_sdl3_core_v1 observation named GAMEPAD_CHANNEL (data/task.json); the backend
  // publishes it as {values, available_mask, control_joint_positions}. Absent channel: nothing to show.
  const channel = task?.channels?.[GAMEPAD_CHANNEL];
  if (Array.isArray(channel?.values)) frame.contentWindow?.postMessage({type:'task-signals',values:Array.from(channel.values),mask:channel.available_mask},new URL(frame.src).origin);
 };
 frame.onload = () => update(api.status().task);
 api.subscribe(update);
}
