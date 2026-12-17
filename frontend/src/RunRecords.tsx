import {useEffect, useState, type MouseEvent} from 'react';
import {Database, Download, FileSpreadsheet, RefreshCw, ChartNoAxesCombined, ChevronLeft, ChevronRight, Clock3, Radio, Square, Video} from 'lucide-react';
import {State} from './types';
import {api} from './api';
import './run-records.css';

type RecordInfo = {id: string; status: string; started_at: string; duration_s: number; samples: number; rows: number; cars?: string[]; video_status?: string; videos?: Partial<Record<'CARLA' | 'map', string>>; video_errors?: Record<string,string>; config: {mode: string}};
type PlotGroup = {id: string; label: string; title: string};
const modeLabel = (value: string) => ({virtual: '虚拟车', synchronized: '虚实同步', physical: '物理车'}[value] || value);
const dateLabel = (value: string) => new Date(value).toLocaleString('zh-CN', {hour12: false, month: '2-digit', day: '2-digit', hour: '2-digit', minute: '2-digit', second: '2-digit'});

function FigureCard({base, record, group, car, range, revision}: {base: string; record: RecordInfo; group: PlotGroup; car: string; range: {start?: number; end?: number}; revision: number}) {
    const [failed, setFailed] = useState(false), [loading, setLoading] = useState(true), [retry, setRetry] = useState(0);
    const [exporting,setExporting]=useState(''),[exportError,setExportError]=useState('');
    const query = new URLSearchParams({car: group.id === 'pose' ? 'all' : car, group: group.id, format: 'svg', revision: `math-speed-v3-${revision}-${retry}-${record.status === 'recording' ? Math.floor(record.samples / 30) : record.status}`});
    if (range.start != null) query.set('start', String(range.start));
    if (range.end != null) query.set('end', String(range.end));
    const imageUrl = base + '/figure?' + query.toString();
    useEffect(() => {setFailed(false); setLoading(true);}, [imageUrl]);
    const title = group.id === 'pose' ? '三车 XY 轨迹' : `${car} · ${group.label}`;
    async function exportFigure(event:MouseEvent<HTMLAnchorElement>,format:string){
        event.preventDefault();if(exporting)return;
        const url=event.currentTarget.href,filename=event.currentTarget.download;
        setExporting(format);setExportError('');
        try{
            const response=await fetch(url+(format==='pdf'?'&encoded=true':''));if(!response.ok)throw new Error('导出失败，请重试');
            const data=format==='pdf'?Uint8Array.from(atob((await response.json()).data),character=>character.charCodeAt(0)):await response.arrayBuffer();if(data.byteLength<100)throw new Error('导出文件为空，请重试');
            const blob=new Blob([data],{type:'application/octet-stream'}),objectUrl=URL.createObjectURL(blob),link=document.createElement('a');
            link.href=objectUrl;link.download=filename;document.body.appendChild(link);link.click();link.remove();setTimeout(()=>URL.revokeObjectURL(objectUrl),60000);
        }catch(cause){setExportError((cause as Error).message)}finally{setExporting('')}
    }
    return <article className="record-figure-card" data-figure-group={group.id} aria-label={title}>
        <header><h3>{title}</h3><div aria-label={title + ' 导出'}>{['svg', 'pdf', 'png'].map(format => <a key={format} href={base + '/figure?' + new URLSearchParams({...Object.fromEntries(query), format, download: 'true'})} download={`${record.id}-${group.id === 'pose' ? 'all' : car}-${group.id}.${format}`} onClick={event=>exportFigure(event,format)} aria-disabled={!!exporting} aria-label={title + ' ' + format.toUpperCase()}>{exporting===format?'…':format.toUpperCase()}</a>)}</div></header>
        {exportError&&<div role="alert" className="record-export-error">{exportError}</div>}
        <div className="record-paper-figure"><img key={imageUrl} src={imageUrl} alt={group.id === 'pose' ? 'XY trajectories with Reference, Virtual and Physical series' : `${car} ${group.title}; shared time axis; Arial 8-10 pt`} loading="lazy" onLoad={() => setLoading(false)} onError={() => {setFailed(true); setLoading(false);}} className={failed ? 'plot-hidden' : ''}/>{loading && <span className="record-card-loading" role="status">正在绘制…</span>}{failed && <div className="record-card-failure"><span>图形载入失败</span><button onClick={() => setRetry(value => value + 1)}>重试</button></div>}</div>
    </article>;
}

export default function RunRecords({state}: {state: State}) {
    const [records, setRecords] = useState<RecordInfo[]>([]), [groups, setGroups] = useState<PlotGroup[]>([]), [selected, setSelected] = useState('');
    const [car, setCar] = useState('Rcar1'), [page, setPage] = useState(0), [error, setError] = useState(''), [loading, setLoading] = useState(true), [revision, setRevision] = useState(0);
    const [range, setRange] = useState<{start?: number; end?: number}>({}), [start, setStart] = useState(''), [end, setEnd] = useState('');
    const [stopping, setStopping] = useState(false), [stoppedId, setStoppedId] = useState('');
    async function refresh() {
        try {
            const result = await api<{records: RecordInfo[]; groups: PlotGroup[]}>('/run-records');
            setRecords(result.records); setGroups(result.groups); setError('');
            setSelected(previous => result.records.some(record => record.id === previous) ? previous : result.records[0]?.id || '');
            setPage(previous => Math.min(previous, Math.max(0, Math.ceil(result.records.length / 7) - 1)));
        } catch (cause) {setError((cause as Error).message);} finally {setLoading(false);}
    }
    useEffect(() => {refresh(); const timer = setInterval(refresh, 3000); return () => clearInterval(timer);}, []);
    useEffect(() => {setRange({}); setStart(''); setEnd('');}, [selected]);
    const record = records.find(item => item.id === selected), active = state.run_recording?.id !== stoppedId ? state.run_recording : null, base = selected ? '/api/run-records/' + selected : '';
    const cars = record ? record.cars ?? ['Rcar1', 'Rcar2', 'Rcar3'] : [];
    const selectedCar = cars.includes(car) ? car : cars[0] ?? '';
    const ordered = ['pose', 'error', 'speed', 'control'].map(id => groups.find(group => group.id === id)).filter((group): group is PlotGroup => !!group);
    async function stopRecording() {
        if (!active || stopping) return;
        setStopping(true);
        try {
            const result = await api<{record: RecordInfo | null}>('/run-records/stop', {id: active.id});
            setStoppedId(active.id);
            if (result.record) {
                setSelected(result.record.id);
                setPage(0);
            }
            await refresh();
        } catch (cause) {
            setError((cause as Error).message);
        } finally {
            setStopping(false);
        }
    }
    function applyRange() {
        const a = start === '' ? undefined : Number(start), b = end === '' ? undefined : Number(end);
        if ((a != null && (!Number.isFinite(a) || a < 0)) || (b != null && (!Number.isFinite(b) || b < 0)) || (a != null && b != null && b <= a)) {setError('请输入有效的时间范围，结束时间应大于开始时间'); return;}
        setRange({start: a, end: b}); setError('');
    }
    return <div className="run-records-page page-fill">
        <header className="records-page-heading"><div><span className="records-page-symbol"><Database size={23} aria-hidden="true"/></span><div><h1>数据记录</h1><p>车辆轨迹总览 · 论文图矩阵 · CSV 原始数据</p></div></div><div className="records-heading-actions"><span className={'records-live-state ' + (active ? 'active' : '')}><Radio size={17} aria-hidden="true"/>{active ? '正在记录 · ' + active.samples + ' 帧' : '当前未记录'}</span><button className="records-stop-button" disabled={!active || stopping} onClick={stopRecording} title="保存当前 CSV，车辆继续运行"><Square size={14} aria-hidden="true"/>{stopping ? '正在保存…' : '停止记录'}</button></div></header>
        <div className="records-workspace">
            <aside className="records-sidebar" aria-label="运行记录列表"><header><h2><FileSpreadsheet size={18} aria-hidden="true"/>运行记录</h2><button aria-label="刷新运行记录" onClick={() => {refresh(); setRevision(value => value + 1);}}><RefreshCw size={17}/></button></header>
                <div className="records-list">{records.slice(page * 7, page * 7 + 7).map(item => <button key={item.id} className={'record-item ' + (item.id === selected ? 'selected' : '')} aria-current={item.id === selected ? 'true' : undefined} onClick={() => setSelected(item.id)}><span className="record-item-top"><FileSpreadsheet size={17} aria-hidden="true"/><strong>{dateLabel(item.started_at)}</strong><span className={'record-status ' + item.status}>{item.status === 'recording' ? '记录中' : item.status === 'failed' ? '失败' : item.status === 'interrupted' ? '中断' : '已保存'}</span></span><span className="record-item-details"><span>{modeLabel(item.config.mode)}</span><span>{item.duration_s.toFixed(1)} s</span><span>{item.samples} 帧</span></span><span className="record-item-filename">{item.id}.csv</span></button>)}</div>
                {!records.length && <div className="records-list-empty"><Database size={30} aria-hidden="true"/><strong>{loading ? '正在载入记录' : '暂无运行记录'}</strong><span>点击“启动运行”自动开始记录</span><span>停止或任务完成后自动保存</span></div>}
                <footer><span>共 {records.length} 次运行</span><div><button aria-label="上一页记录" disabled={page === 0} onClick={() => setPage(value => value - 1)}><ChevronLeft size={17}/></button><span>{page + 1}/{Math.max(1, Math.ceil(records.length / 7))}</span><button aria-label="下一页记录" disabled={(page + 1) * 7 >= records.length} onClick={() => setPage(value => value + 1)}><ChevronRight size={17}/></button></div></footer>
            </aside>
            <section className="records-detail" aria-label="记录数据可视化"><header className="record-detail-heading"><div><ChartNoAxesCombined size={21} aria-hidden="true"/><div><h2>{record ? dateLabel(record.started_at) + ' · ' + modeLabel(record.config.mode) : '运行曲线'}</h2><span>{record ? `${record.samples} 帧 · ${record.duration_s.toFixed(2)} s · 原始数据保留` : '选择左侧记录查看数据'}</span></div></div><div className="record-downloads"><span className="figure-format-note">8.8 cm · 800:600 · Arial / LaTeX</span><a className={!record ? 'disabled' : ''} href={record ? base + '/csv' : undefined} download><Download size={16} aria-hidden="true"/>CSV</a>{record?.video_status==='processing'&&<span role="status">视频生成中</span>}{(['CARLA','map'] as const).map(kind=>record?.videos?.[kind]&&<a key={kind} href={base+'/video/'+kind} download={record.videos[kind]} aria-label={kind==='CARLA'?'下载 CARLA 俯视视频':'下载地图视频'}><Video size={16} aria-hidden="true"/>{kind==='CARLA'?'CARLA 视频':'地图视频'}</a>)}{record?.video_errors&&Object.keys(record.video_errors).length>0&&<span title={Object.values(record.video_errors).join('；')}>部分视频未生成</span>}</div></header>
                <div className="record-plot-controls"><div className="record-car-tabs" role="tablist" aria-label="选择时序图车辆">{cars.map(name => <button key={name} role="tab" aria-selected={selectedCar === name} onClick={() => setCar(name)}>{name}</button>)}</div><span className="record-scope-note">轨迹图显示本次记录的全部车辆</span><span className="record-color-key"><i className="reference"/>Reference<i className="virtual"/>Virtual<i className="physical"/>Physical</span></div>
                <div className="record-figure-gallery" role="region" aria-label="论文图画廊，可滚动查看" tabIndex={0}>{record ? <div className="record-figure-grid">{ordered.map(group => <FigureCard key={selected + '-' + group.id} base={base} record={record} group={group} car={selectedCar || 'all'} range={range} revision={revision}/>)}</div> : <div className="record-empty-paper"><ChartNoAxesCombined size={48} aria-hidden="true"/><h3>Run data, ready for analysis</h3><p>选择记录查看车辆轨迹与各类曲线</p><p>白底 · 封闭坐标轴 · 内刻度 · SVG / PDF / 600 dpi PNG</p></div>}</div>
                <footer className="record-time-controls"><Clock3 size={17} aria-hidden="true"/><span>时间范围 / s</span><input aria-label="开始时间" type="number" min="0" step="0.1" placeholder="0.0" value={start} onChange={event => setStart(event.target.value)}/><span>—</span><input aria-label="结束时间" type="number" min="0" step="0.1" placeholder={record?.duration_s.toFixed(1) || '结束'} value={end} onChange={event => setEnd(event.target.value)}/><button disabled={!record} onClick={applyRange}>应用</button><button disabled={!record} onClick={() => {setRange({}); setStart(''); setEnd('');}}>全时段</button><span className="record-data-note">m / s / rad · 缺测保留空白</span></footer>
            </section>
        </div>
        {error && <div role="alert" className="record-error">{error}</div>}
    </div>;
}
