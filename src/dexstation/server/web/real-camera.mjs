// The shell uses the mode's declared camera endpoint for the main view.
export function realCamera(canvas, {createImage = () => canvas.ownerDocument.createElement('img'), schedule = setTimeout, cancel = clearTimeout, now = Date.now} = {}) {
 const image = createImage();image.alt = 'camera_3';image.hidden = true;
 Object.assign(image.style,{width:'100%',height:'100%',objectFit:'contain'});canvas.after(image);
 let url = null, timer = null;
 function load() {if (url) image.src = `${url}${url.includes('?')?'&':'?'}t=${now()}`;}
 function again() {if (url) timer = schedule(load,100);}
 image.onload = again;image.onerror = again;
 return {
  update(state) {
   const next = state.capabilities?.['camera.simulation'] === false && state.session_state === 'running' ? state.camera_preview_url || null : null;
   if (next === url) return;
   if (timer !== null) cancel(timer);timer = null;url = next;
   image.hidden = !url;canvas.hidden = !!url;
   if (url) load();else image.removeAttribute('src');
  },
  stop() {url = null;if (timer !== null) cancel(timer);image.removeAttribute('src');image.remove();canvas.hidden = false;}
 };
}
