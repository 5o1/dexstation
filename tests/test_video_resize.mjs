import assert from 'node:assert/strict';
import test from 'node:test';
import {operatorVideo} from '../src/dexstation/render/web/video.mjs';

function harness(path='/aux-video') {
  const decoders=[],sockets=[],draws=[];
  let present;
  globalThis.window={VideoDecoder:true};
  globalThis.location={protocol:'http:',host:'example.test'};
  globalThis.requestAnimationFrame=fn=>{present=fn;};
  globalThis.VideoDecoder=class {
    state='unconfigured'; configurations=[]; chunks=[]; resets=0;
    constructor(callbacks){this.callbacks=callbacks;decoders.push(this);}
    configure(value){this.configurations.push(value);this.state='configured';}
    reset(){this.resets++;this.state='unconfigured';}
    decode(chunk){this.chunks.push(chunk);}
    close(){this.state='closed';}
  };
  globalThis.EncodedVideoChunk=class {constructor(value){Object.assign(this,value);}};
  globalThis.WebSocket=class {
    static OPEN=1;
    constructor(url){this.url=url;sockets.push(this);}
    close(){}
  };
  const canvas={getContext:()=>({drawImage:(...args)=>draws.push(args)})};
  const video=operatorVideo(canvas,{path});video.connect('session');
  const decoder=decoders[0],ws=sockets[0];
  let id=0;
  function packet({key=true,width=960,height=540,codec='avc1.4D402A'}={}) {
    const meta={key,width,height,codec,frame_id:id++};
    const header=new TextEncoder().encode(JSON.stringify(meta));
    const data=new Uint8Array(4+header.length+1);
    new DataView(data.buffer).setUint32(0,header.length);data.set(header,4);
    ws.onmessage({data:data.buffer});return meta;
  }
  return {video,decoder,canvas,draws,ws,packet,present:()=>present()};
}

test('reconfigures for changed key-frame dimensions and codec, clearing old output',()=>{
  checkMain();
  const h=harness();h.packet();
  const old={timestamp:0,closed:false,close(){this.closed=true;}};
  h.decoder.callbacks.output(old);
  h.packet({width:1920,height:1080});
  assert.equal(h.decoder.configurations.length,2);
  assert.equal(h.decoder.resets,1);assert.equal(old.closed,true);
  h.present();assert.equal(h.draws.length,0);
  h.packet({width:1920,height:1080,codec:'avc1.4D4033'});
  assert.equal(h.decoder.configurations.length,3);
  assert.equal(h.decoder.configurations[2].codec,'avc1.4D4033');
  h.video.stop();
});

test('drops deltas across a format change until a key frame, including a return to old size',()=>{
  const h=harness();h.packet({key:false});assert.equal(h.decoder.chunks.length,0);
  h.packet();h.packet({key:false,width:1920,height:1080});
  h.packet({key:false});
  assert.equal(h.decoder.chunks.length,1);
  h.packet({width:1920,height:1080});h.packet({key:false,width:1920,height:1080});
  assert.deepEqual(h.decoder.chunks.map(c=>c.type),['key','key','delta']);
  assert.equal(h.decoder.configurations.length,2);h.video.stop();
});

function checkMain(){
  const h=harness('/video');assert.match(h.ws.url,/\/video\?session=session$/);
  h.packet({key:false,width:1280,height:720});
  const meta=h.packet({width:1280,height:720});
  h.packet({key:false,width:1280,height:720});h.packet({width:1280,height:720});
  assert.equal(h.decoder.configurations.length,1);assert.equal(h.decoder.resets,0);
  assert.deepEqual(h.decoder.chunks.map(c=>c.type),['key','delta','key']);
  let closed=false;
  h.decoder.callbacks.output({timestamp:meta.frame_id*16667,close(){closed=true;}});
  h.present();assert.equal(closed,true);
  assert.equal(h.canvas.width,1280);assert.equal(h.canvas.height,720);
  assert.equal(h.video.stats.presented,1);assert.equal(h.draws.length,1);
  assert.deepEqual(h.video.stats.errors,[]);h.video.stop();
}
