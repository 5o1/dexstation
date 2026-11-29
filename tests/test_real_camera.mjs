import assert from 'node:assert/strict';
import {realCamera} from '../src/dexstation/server/web/real-camera.mjs';
const image={style:{},removeAttribute(k){delete this[k]},remove(){this.removed=true}};
const pane={dataset:{},querySelector:()=>null,getAttribute:()=>null,
 append(){},addEventListener(){},removeEventListener(){}};
const canvas={after(value){assert.equal(value,image)},hidden:false,parentElement:pane,
 ownerDocument:{createElement:()=>({setAttribute(){},remove(){}})}};
let callback, cancelled = false;
const camera=realCamera(canvas,{createImage:()=>image,schedule:fn=>{callback=fn;return 4},cancel:()=>{cancelled=true},now:()=>17});
camera.update({session_state:'stopped',capabilities:{'camera.simulation':false},
 real_cameras:[{usb_port:'2-6',main:true,state:'live',on:true,preview_url:'/preview?camera_name=camera_3'}]});
assert.equal(image.src,'/preview?camera_name=camera_3&t=17');assert.equal(canvas.hidden,true);assert.equal(image.hidden,false);
image.onload();callback();image.onload();
camera.update({session_state:'running',capabilities:{'camera.simulation':true}});
assert.equal(cancelled,true);assert.equal(image.src,undefined);assert.equal(canvas.hidden,false);assert.equal(image.hidden,true);
camera.stop();assert.equal(image.removed,true);
console.log('real camera routing passed');
