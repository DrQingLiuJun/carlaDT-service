import {CarFront} from 'lucide-react';
import type {FleetVehicle, State} from './types';

const vehicleIds = ['Rcar1', 'Rcar2', 'Rcar3'];
const formatValue = (value: number | null | undefined) =>
    value == null || !Number.isFinite(value) ? '—' : value.toFixed(2);
const asPercent = (value: number | null | undefined) =>
    value == null || !Number.isFinite(value) ? null : Math.max(0, Math.min(100, value));

type Tone = 'blue' | 'green' | 'teal' | 'violet' | 'amber' | 'indigo';

function ResourceGauge({owner, label, value, tone, detail}: {
    owner: string;
    label: string;
    value: number | null | undefined;
    tone: Tone;
    detail?: string;
}) {
    const percent = asPercent(value);
    const text = percent == null ? '—' : Math.round(percent) + '%';
    return <div className="fleet-gauge" title={detail}>
        <span className="fleet-gauge-label">{label}</span>
        <span className={'fleet-progress tone-' + tone + (percent == null ? ' unavailable' : '')}
            role="progressbar" aria-label={owner + ' ' + label}
            aria-valuemin={0} aria-valuemax={100} aria-valuenow={percent ?? undefined}
            aria-valuetext={percent == null ? '暂无数据' : text}>
            <i style={{transform: 'scaleX(' + (percent ?? 0) / 100 + ')'}}/>
        </span>
        <span className="fleet-percent">{text}</span>
    </div>;
}

function VehicleCard({vehicle}: {vehicle: FleetVehicle}) {
    const resources = vehicle.resources;
    const battery = asPercent(vehicle.battery);
    const yaw = vehicle.mocap_yaw == null ? null : vehicle.mocap_yaw * 180 / Math.PI;
    return <article className={'fleet-card' + (vehicle.online ? '' : ' is-offline')}
        aria-label={vehicle.label + ' 状态卡片'} data-car-id={vehicle.id}>
        <header className="fleet-card-header">
            <h3><CarFront size={18} aria-hidden="true"/>{vehicle.label}</h3>
            <span className="fleet-ip">{vehicle.host || '—'}</span>
            <span className={'fleet-battery' + (battery != null && battery <= 20 ? ' is-low' : '')}>
                电量 <strong>{battery == null ? '—' : Math.round(battery) + '%'}</strong>
            </span>
            <span className={'fleet-connection ' + (vehicle.online ? 'online' : 'offline')}>
                {vehicle.online ? '在线' : '离线'}
            </span>
        </header>
        <dl className="fleet-pose-grid">
            <div><dt title="车身几何中心（动捕坐标）">X/m</dt><dd>{formatValue(vehicle.mocap_center_x ?? vehicle.mocap_x)}</dd></div>
            <div><dt title="车身几何中心（动捕坐标）">Y/m</dt><dd>{formatValue(vehicle.mocap_center_y ?? vehicle.mocap_y)}</dd></div>
            <div><dt>航向/°</dt><dd>{formatValue(yaw)}</dd></div>
            <div><dt>速度/m/s</dt><dd>{formatValue(vehicle.v)}</dd></div>
        </dl>
        <div className="fleet-resource-grid" role="group" aria-label={vehicle.id + ' 车载资源'}>
            <ResourceGauge owner={vehicle.id} label="CPU" value={resources?.cpu} tone="blue"/>
            <ResourceGauge owner={vehicle.id} label="GPU" value={resources?.gpu} tone="violet"/>
            <ResourceGauge owner={vehicle.id} label="内存" value={resources?.memory_percent} tone="teal"/>
            <ResourceGauge owner={vehicle.id} label="磁盘" value={resources?.disk_percent} tone="amber"/>
        </div>
    </article>;
}

export function FleetCards({vehicles}: {vehicles: FleetVehicle[]}) {
    return <div className="fleet-cards">{vehicleIds.map(id =>
        <VehicleCard key={id} vehicle={vehicles.find(vehicle => vehicle.id === id) ??
            {id, label: id, online: false, battery: null, x: null, y: null, yaw: null, v: null}}/>
    )}</div>;
}

export function ServerResources({resources}: {resources: State['resources']}) {
    const gpu = resources?.gpus?.[0];
    const used = gpu?.memory_used_mb;
    const total = gpu?.memory_total_mb;
    const vram = used != null && total != null && total > 0 ? 100 * used / total : null;
    return <div className="fleet-server-gauges">
        <ResourceGauge owner="d223" label="CPU" value={resources?.cpu} tone="blue"/>
        <ResourceGauge owner="d223" label="GPU" value={resources?.gpu} tone="violet" detail={gpu?.name}/>
        <ResourceGauge owner="d223" label="内存" value={resources?.memory_percent} tone="teal"/>
        <ResourceGauge owner="d223" label="显存" value={vram} tone="indigo"
            detail={vram == null ? undefined : used + ' / ' + total + ' MiB'}/>
        <ResourceGauge owner="d223" label="磁盘" value={resources?.disk_percent} tone="amber"/>
    </div>;
}
