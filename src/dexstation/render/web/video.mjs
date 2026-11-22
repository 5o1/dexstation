// Shared operator_view WebCodecs client (teleop packet layout). MIT, see THIRD_PARTY_NOTICES.md.
export function operatorVideo(canvas, {onFrame=()=>{},onStatus=()=>{},path='/video',drawFrame=null,onControl=()=>{}}={}) {
  const ctx=canvas.getContext('2d',{alpha:false});
  const stats={received:0,presented:0,errors:[],last:null};
  let ws=null,decoder=null,latest=null,metadata=new Map(),timer=null,wanted=null,configured=null,waitingForKey=true,subscription=null,destroyed=false;
  function dispose(){if(timer)clearTimeout(timer);timer=null;if(ws){ws.onclose=null;ws.close();ws=null;}if(latest){latest.close();latest=null;}if(decoder&&decoder.state!=='closed')decoder.close();decoder=null;metadata.clear();configured=null;waitingForKey=true;}
  function open(){
    dispose();if(!wanted)return;
    if(!window.VideoDecoder){onStatus('H.264 WebCodecs unavailable. Use Chrome or Edge.');return;}
    decoder=new VideoDecoder({output(frame){if(latest){metadata.delete(latest.timestamp);latest.close();}latest=frame;},error(e){stats.errors.push(String(e));onStatus(String(e));}});
    ws=new WebSocket(`${location.protocol==='https:'?'wss':'ws'}://${location.host}${path}${path.includes('?')?'&':'?'}session=${encodeURIComponent(wanted)}`);ws.binaryType='arraybuffer';
    ws.onopen=()=>{if(subscription!==null)ws.send(JSON.stringify(subscription));};
    ws.onmessage=e=>{try{if(typeof e.data==='string'){onControl(JSON.parse(e.data));return;}const bytes=new Uint8Array(e.data),length=new DataView(e.data).getUint32(0),m=JSON.parse(new TextDecoder().decode(bytes.subarray(4,4+length))),data=bytes.subarray(4+length);stats.received++;
      const format=JSON.stringify([m.codec,m.width,m.height]);
      if(format!==configured)waitingForKey=true;
      if(waitingForKey){
        if(!m.key||!m.codec)return;
        if(format!==configured){
          if(configured){decoder.reset();if(latest){latest.close();latest=null;}metadata.clear();}
          decoder.configure({codec:m.codec,optimizeForLatency:true});configured=format;onStatus('Live');
        }
        waitingForKey=false;
      }
      const timestamp=m.frame_id*16667;metadata.set(timestamp,m);decoder.decode(new EncodedVideoChunk({type:m.key?'key':'delta',timestamp,data}));
    }catch(e){stats.errors.push(String(e));onStatus(String(e));}};
    ws.onclose=()=>{onStatus('Video reconnecting');if(wanted)timer=setTimeout(open,500);};
  }
  function present(){if(destroyed)return;if(latest){const f=latest;latest=null;const m=metadata.get(f.timestamp);metadata.delete(f.timestamp);try{if(drawFrame){if(m)drawFrame(f,m);}else{if(m){canvas.width=m.width;canvas.height=m.height;}ctx.drawImage(f,0,0,canvas.width,canvas.height);}}finally{f.close();}if(m){stats.presented++;stats.last=m;onFrame(m);}}requestAnimationFrame(present);}
  requestAnimationFrame(present);
  return {stats,connect(id){if(id===wanted)return;wanted=id;open();},send(value){subscription=value;if(ws?.readyState===WebSocket.OPEN)ws.send(JSON.stringify(value));},destroy(){destroyed=true;wanted=null;dispose();},stop(){wanted=null;dispose();onStatus('Video stopped');}};
}
