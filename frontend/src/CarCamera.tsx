import {useEffect,useRef,useState} from 'react';
import {Video} from 'lucide-react';

export function CarCamera({car='Rcar1',large=false}:{car?:string;large?:boolean}){
 const container=useRef<HTMLDivElement>(null), video=useRef<HTMLVideoElement>(null);
 const [visible,setVisible]=useState(false), [fps,setFps]=useState(0), [nonce,setNonce]=useState(0), [full,setFull]=useState(false);
 const [message,setMessage]=useState('正在连接相机');
 useEffect(()=>{
  let intersecting=false;
  const update=()=>setVisible(intersecting&&!document.hidden);
  const observer=new IntersectionObserver(entries=>{intersecting=Boolean(entries[0]?.isIntersecting);update()});
  if(container.current)observer.observe(container.current);
  document.addEventListener('visibilitychange',update);
  return ()=>{observer.disconnect();document.removeEventListener('visibilitychange',update)};
 },[]);

 useEffect(()=>{
  if(!visible)return;
  const element=video.current;
  const pc=new RTCPeerConnection({iceServers:[]});
  const abort=new AbortController();
  let closed=false, session='', lastFrames=0, lastAt=performance.now(), lastVideoAt=performance.now();
  let leaseFailures=0, leasePending=false, checkingDevice=false;
  let retry:number|undefined, lease:number|undefined, stats:number|undefined;
  const leasePath=()=>`/api/camera/${car}/session/${session}`;
  const release=()=>{if(session){const url=leasePath();session='';void fetch(url,{method:'DELETE',keepalive:true}).catch(()=>{})}};
  const reconnect=(message='相机连接中断，正在重连',delay=2500)=>{
   if(closed||retry!==undefined)return;
   setFps(0);setMessage(message);
   retry=window.setTimeout(()=>setNonce(value=>value+1),delay);
  };
  setFps(0);setMessage('正在连接相机');
  pc.ontrack=event=>{
   if(!closed&&element){element.srcObject=new MediaStream([event.track]);void element.play().catch(()=>{})}
  };
  pc.onconnectionstatechange=()=>{if(pc.connectionState==='failed'||pc.connectionState==='closed')reconnect()};
  void (async()=>{
   try{
    pc.addTransceiver('video',{direction:'recvonly'});
    await pc.setLocalDescription(await pc.createOffer());
    if(pc.iceGatheringState!=='complete')await new Promise<void>(resolve=>{
     const done=()=>{if(pc.iceGatheringState==='complete'||closed){pc.removeEventListener('icegatheringstatechange',done);resolve()}};
     pc.addEventListener('icegatheringstatechange',done);window.setTimeout(()=>{pc.removeEventListener('icegatheringstatechange',done);resolve()},1800);
    });
    if(closed)return;
    const localSdp=pc.localDescription?.sdp??'';
    const lines=localSdp.split('\r\n');
    const isMdnsCandidate=(line:string)=>line.startsWith('a=candidate:')&&line.split(' ')[4]?.endsWith('.local');
    // Vehicle ICE agents can learn the browser address from incoming connectivity checks.
    const sdp=lines.some(isMdnsCandidate)?lines.filter(line=>!isMdnsCandidate(line)&&line!=='a=end-of-candidates').join('\r\n'):localSdp;
    // Read late answers after closing so their server sessions can be released.
    const res=await fetch('/api/camera/offer',{method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({car,sdp,type:'offer'})});
    if(!res.ok){
     if(closed)return;
     checkingDevice=true;
     try{
      const health=await fetch('/api/camera/status',{signal:abort.signal});
      if(health.ok){
       const data=await health.json() as {cars:{car:string;device:boolean;error?:string}[]};
       const camera=data.cars.find(item=>item.car===car);
       if(camera&&!camera.device&&!camera.error){
        reconnect('车端未检测到 USB 摄像头，接入后自动重试',5000);
        return;
       }
      }
     }finally{checkingDevice=false}
     throw new Error('camera offer failed');
    }
    const answer=await res.json();session=answer.session;
    if(closed){release();return}
    await pc.setRemoteDescription({type:answer.type,sdp:answer.sdp});
    if(closed)return;
    lease=window.setInterval(async()=>{
     if(leasePending)return;
     leasePending=true;
     try{
      const response=await fetch(leasePath(),{method:'POST',signal:abort.signal});
      if(!response.ok)throw new Error('camera lease failed');
      leaseFailures=0;
     }catch{
      if(++leaseFailures>=2)reconnect();
     }finally{leasePending=false}
    },4500);
   }catch{reconnect()}
  })();
  stats=window.setInterval(async()=>{
   try{
    const reports=await pc.getStats();let frames=0;
    reports.forEach(report=>{if(report.type==='inbound-rtp'&&report.kind==='video')frames=report.framesDecoded??0});
    if(closed)return;
    const now=performance.now();
    if(frames>lastFrames){lastVideoAt=now;setFps(Math.round((frames-lastFrames)*1000/(now-lastAt)));setMessage('')}
    else if(!checkingDevice&&now-lastVideoAt>6500)reconnect();
    lastFrames=frames;lastAt=now;
   }catch{}
  },1000);
  const onPageHide=()=>{release();pc.close()};
  window.addEventListener('pagehide',onPageHide);
  return ()=>{
   closed=true;abort.abort();release();pc.close();
   window.removeEventListener('pagehide',onPageHide);
   window.clearTimeout(retry);window.clearInterval(lease);window.clearInterval(stats);
   if(element)element.srcObject=null;
  };
 },[car,visible,nonce]);

 return <div ref={container} className={'camera-view car-camera'+(large||full?' large-camera':'')}>
  <video ref={video} muted playsInline autoPlay className="car-video" style={{objectFit:full?'cover':'contain'}}/>
  {message&&<div className="camera-unavailable"><Video size={26}/><span>{message}</span></div>}
  <div className="car-camera-bar"><button className="cam-chip" onClick={()=>setFull(value=>!value)}>{full?'还原':'放大'}</button></div>
  <div className="camera-tag">WebRTC · H.264{fps>0?` · ${fps} fps`:''}</div>
  <div className="camera-corner">{car}</div>
 </div>;
}
