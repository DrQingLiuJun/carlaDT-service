import {useEffect,useRef,useState} from 'react';
import {Video} from 'lucide-react';

/**
 * 车端摄像头画面。
 * MJPEG 先出图（保证一定有画面），同时在后台协商 WebRTC；
 * WebRTC 稳定出帧（≥5 fps）后自动切过去，掉帧再切回 MJPEG。
 */
export function CarCamera({car='Rcar1'}:{car?:string}){
 const video=useRef<HTMLVideoElement>(null);
 const [mode,setMode]=useState<'mjpeg'|'webrtc'>('mjpeg');
 const [fps,setFps]=useState(0);
 const [nonce,setNonce]=useState(0);
 const [full,setFull]=useState(false);
 const modeRef=useRef(mode);modeRef.current=mode;
 const goodRef=useRef(0);const badRef=useRef(0);

 useEffect(()=>{
  let closed=false;let retry:number|undefined;let statsTimer:number|undefined;
  const pc=new RTCPeerConnection({iceServers:[]});
  let lastFrames=0,lastAt=Date.now();

  pc.ontrack=(ev)=>{if(closed)return;
    if(video.current){video.current.srcObject=new MediaStream([ev.track]);video.current.play().catch(()=>{})}};
  pc.onconnectionstatechange=()=>{if(closed)return;
    if(pc.connectionState==='failed'||pc.connectionState==='disconnected'){
      retry=window.setTimeout(()=>setNonce(n=>n+1),2000)}};

  (async()=>{
   try{
    pc.addTransceiver('video',{direction:'recvonly'});
    const offer=await pc.createOffer();
    await pc.setLocalDescription(offer);
    const res=await fetch('/api/camera/offer',{method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({car,sdp:offer.sdp,type:offer.type})});
    if(!res.ok)throw new Error('offer failed');
    const answer=await res.json();
    if(closed)return;
    await pc.setRemoteDescription({type:answer.type,sdp:answer.sdp});
   }catch{ if(!closed)retry=window.setTimeout(()=>setNonce(n=>n+1),4000) }
  })();

  statsTimer=window.setInterval(async()=>{
    try{
      const stats=await pc.getStats();let n=0;
      stats.forEach((r:any)=>{if(r.type==='inbound-rtp'&&r.kind==='video')n=r.framesDecoded||r.framesReceived||0});
      const now=Date.now();const dt=(now-lastAt)/1000;
      if(dt<0.8)return;
      const cur=Math.max(0,Math.round((n-lastFrames)/dt));
      lastFrames=n;lastAt=now;setFps(cur);
      if(cur>=5){goodRef.current+=1;badRef.current=0}else{goodRef.current=0;badRef.current+=1}
      // WebRTC 稳定出帧就切过去
      if(goodRef.current>=2&&modeRef.current!=='webrtc')setMode('webrtc');
      // WebRTC 长时间没有画面就退回 MJPEG
      if(modeRef.current==='webrtc'&&badRef.current>=5)setMode('mjpeg');
    }catch{}
  },1000);

  return ()=>{closed=true;
   if(retry)window.clearTimeout(retry);if(statsTimer)window.clearInterval(statsTimer);
   try{pc.close()}catch{}
   if(video.current)video.current.srcObject=null};
 },[car,nonce]);

 return <div className={'camera-view car-camera'+(full?' large-camera':'')}>
  <img className="car-video" alt="车端摄像头" src={`/api/car-camera/${car}.mjpg`} style={{display:mode==='mjpeg'?'block':'none'}}/>
  <video ref={video} muted playsInline autoPlay className="car-video" style={{display:mode==='webrtc'?'block':'none'}}/>
  <div className="car-camera-bar">
    <button className="cam-chip" title="切换传输方式"
      onClick={()=>{setMode(m=>m==='webrtc'?'mjpeg':'webrtc');setNonce(n=>n+1);goodRef.current=0;badRef.current=0}}>
      {mode==='webrtc'?(fps?fps+' fps':'WebRTC'):'MJPEG'}
    </button>
    <button className="cam-chip" onClick={()=>setFull(f=>!f)}>{full?'还原':'放大'}</button>
  </div>
  <div className="camera-tag"><span className="live-dot"/>{mode==='webrtc'?'车端实时画面（WebRTC）':'车端实时画面（MJPEG）'}</div>
  <div className="camera-corner">{car}</div>
 </div>;
}
