import {useEffect,useRef,useState} from 'react';
import type {FormEvent} from 'react';
import {RefreshCw, Trash2, X} from 'lucide-react';
import {api} from './api';
import type {FleetVehicle} from './types';
import './vehicle-enrollment.css';

type Options = {next_name:string; topics:string[]; assigned:Record<string,string>; bridge_ready:boolean};
type SavedVehicle = {id:string;label?:string;deleted?:boolean;mocap_setup?:string;chassis_setup?:string;camera_setup?:string;provision_error?:string};

const setupMessages:Record<string,string> = {
    pending:'车辆已建档，正在部署车端服务。',
    provision_failed:'车端部署未完成。填写密码并保存可重新部署。',
    waiting_pose:'车端动捕接收服务已启动。',
    needs_ros:'车端资源采集已启动。安装 ROS 2 Humble 后，可输入密码重新部署动捕接收。',
    needs_package:'车端资源采集已启动。动捕接收包安装失败，可输入密码重试。',
    failed:'车端资源采集已启动。动捕接收服务启动失败，可输入密码重试。',
};

export function VehicleEnrollment({vehicle,onClose,onSaved}:{
    vehicle:FleetVehicle|null;
    onClose:()=>void;
    onSaved:(vehicle:SavedVehicle)=>void;
}) {
    const dialog=useRef<HTMLDialogElement>(null);
    const [options,setOptions]=useState<Options|null>(null);
    const [name,setName]=useState(vehicle?.label??'');
    const [ip,setIp]=useState(vehicle?.host??'');
    const [username,setUsername]=useState(vehicle?.ssh_username??'sunrise');
    const [topic,setTopic]=useState(vehicle?.pose_topic??'');
    const [loading,setLoading]=useState(true);
    const [pending,setPending]=useState(false);
    const [confirmRemove,setConfirmRemove]=useState(false);
    const [error,setError]=useState('');
    const [setup,setSetup]=useState(vehicle?.mocap_setup??'');
    const passwordRequired=!vehicle||ip.trim()!==(vehicle.host??'')||
        username.trim()!==(vehicle.ssh_username??'sunrise');

    async function refresh() {
        setLoading(true);
        setError('');
        try {
            const result=await api<Options>('/fleet/enrollment');
            setOptions(result);
            setName(current=>current||result.next_name);
        } catch (failure) {
            setError((failure as Error).message);
        } finally {
            setLoading(false);
        }
    }

    useEffect(()=>{
        dialog.current?.showModal();
        void refresh();
    },[]);

    async function submit(event:FormEvent<HTMLFormElement>) {
        event.preventDefault();
        if (pending||confirmRemove) return;
        const form=event.currentTarget;
        const values=Object.fromEntries(new FormData(form));
        setPending(true);
        setError('');
        try {
            const saved=await api<SavedVehicle>(vehicle?'/fleet/vehicles/'+vehicle.id:'/fleet/enrollment',values);
            setSetup(saved.mocap_setup??'');
            onSaved(saved);
        } catch (failure) {
            setError((failure as Error).message);
        } finally {
            const password=form.elements.namedItem('password');
            if (password instanceof HTMLInputElement) password.value='';
            setPending(false);
        }
    }

    async function remove() {
        if (!vehicle||pending) return;
        setPending(true);
        setError('');
        try {
            onSaved(await api<SavedVehicle>('/fleet/vehicles/'+vehicle.id+'/delete',{confirmed:true}));
        } catch (failure) {
            setError((failure as Error).message);
        } finally {
            setPending(false);
        }
    }

    const vehicleTopics=[...new Set([...(options?.topics??[]),...(vehicle?.pose_topic?[vehicle.pose_topic]:[])])];
    const candidateTopics=vehicleTopics.slice().sort((a,b)=>{
        const prefix='/vrpn_mocap/enrolled_'+vehicle?.id+'/';
        return Number(b.startsWith(prefix))-Number(a.startsWith(prefix))||a.localeCompare(b);
    });

    return <dialog ref={dialog} className="vehicle-enrollment" aria-labelledby="vehicle-enrollment-title"
        onCancel={event=>{event.preventDefault();if(!pending)onClose()}}>
        <div className="vehicle-enrollment-head">
            <h2 id="vehicle-enrollment-title">{vehicle?'编辑车辆 · '+vehicle.id:'接入物理车'}</h2>
            <button type="button" className="icon-button" aria-label="关闭" disabled={pending} onClick={onClose}><X size={19}/></button>
        </div>
        <form onSubmit={submit}>
            <fieldset disabled={pending||confirmRemove}>
                <label>车辆名称<input name="name" required maxLength={24} value={name} onChange={e=>setName(e.target.value)}/></label>
                <label>车端 IP<input name="ip" required placeholder="192.168.31.…" inputMode="decimal"
                    maxLength={15} value={ip} onChange={e=>setIp(e.target.value)}/></label>
                <label>SSH 用户名<input name="username" autoComplete="off" required maxLength={32}
                    value={username} onChange={e=>setUsername(e.target.value)}/></label>
                <label>SSH 密码<input name="password" autoComplete="new-password" type="password"
                    required={passwordRequired} maxLength={256} placeholder={passwordRequired?'请输入车端密码':'填写后重新部署车端服务'}/></label>
                {vehicle&&<label className="vehicle-enrollment-topic">动捕刚体话题
                    <span>
                        <select name="pose_topic" value={topic} onChange={e=>setTopic(e.target.value)}>
                            <option value="">暂不绑定</option>
                            {candidateTopics.map(item=><option key={item} value={item}
                                disabled={!!options?.assigned[item]&&options.assigned[item]!==vehicle.id}>
                                {item}{options?.assigned[item]&&options.assigned[item]!==vehicle.id?' · 已绑定 '+options.assigned[item]:
                                    options&&!options.topics.includes(item)?' · 暂未发布':''}
                            </option>)}
                        </select>
                        <button type="button" className="icon-button" aria-label="刷新动捕话题" disabled={loading} onClick={()=>void refresh()}>
                            <RefreshCw size={17}/>
                        </button>
                    </span>
                </label>}
            </fieldset>
            {!vehicle&&<p className="vehicle-enrollment-message">接入后将部署车端采集和动捕接收服务。话题出现后，在车辆编辑中绑定。</p>}
            {vehicle&&!vehicle.pose_valid&&setupMessages[setup]&&<p className="vehicle-enrollment-message">{setupMessages[setup]}</p>}
            {vehicle?.chassis_setup==='failed'&&<p className="vehicle-enrollment-message">底盘服务未就绪，填写密码并保存可重新部署。</p>}
            {vehicle?.chassis_setup==='enabled'&&<p className="vehicle-enrollment-message">底盘服务已设为开机启动，当前沿用已运行的驱动。</p>}
            {vehicle?.camera_setup==='failed'&&<p className="vehicle-enrollment-message">WebRTC 相机服务未就绪，填写密码并保存可重新部署。</p>}
            {vehicle&&options&&!options.bridge_ready&&<p className="vehicle-enrollment-message">动捕桥暂不可用，可先保存车辆信息。</p>}
            {confirmRemove&&<p className="vehicle-enrollment-error" role="alert">将从当前场景和车辆状态中移除 {vehicle?.label}。</p>}
            {error&&<p className="vehicle-enrollment-error" role="alert">{error}</p>}
            {pending&&<p className="vehicle-enrollment-message" role="status">{confirmRemove?'正在删除…':'正在保存车辆信息，首次部署可能需要一分钟…'}</p>}
            <div className="vehicle-enrollment-actions">
                {vehicle&&!confirmRemove&&<button type="button" className="vehicle-remove" disabled={pending}
                    onClick={()=>{setError('');setConfirmRemove(true)}}><Trash2 size={16}/>删除车辆</button>}
                <button type="button" onClick={()=>confirmRemove?setConfirmRemove(false):onClose()} disabled={pending}>取消</button>
                {confirmRemove?
                    <button type="button" className="vehicle-remove" disabled={pending} onClick={()=>void remove()}>确认删除</button>:
                    <button type="submit" className="primary" disabled={pending||!name.trim()}>{vehicle?'保存':'确认接入'}</button>}
            </div>
        </form>
    </dialog>;
}
