import {connect} from './connection.js';
import {CourseMap} from './map.js?v=course-atlas-4';
const byId=id=>document.getElementById(id);
const put=(id,value)=>{byId(id).textContent=value;};
const value=(number,digits=1)=>Number.isFinite(number)?number.toFixed(digits):'—';
const human=word=>word?word.toLowerCase().replaceAll('_',' ').replace(/^./,c=>c.toUpperCase()):'Awaiting mission';
function duration(seconds){if(!Number.isFinite(seconds))return '—:—';const whole=Math.floor(seconds);return `${Math.floor(whole/60).toString().padStart(2,'0')}:${(whole%60).toString().padStart(2,'0')}`;}
let latest=null, map=null, connected=false, lastMessage=0;
const renderDurations=[];
function render(state){
  const renderStarted=performance.now();
  const run=state.workflow;
  put('motion',!state.position?'Awaiting drone':state.stale?'Telemetry unavailable':human(state.motion));
  byId('status-mark').classList.toggle('moving',!state.stale&&state.motion==='moving');
  put('phase',run?human(run.phase):'Waiting for correlated mission status.');
  if(run?.stage==='COMPLETE')put('phase',run.delivery_confirmed?'Delivery confirmed':'Mission complete · physical result unverified');
  put('navigation-time',duration(run?.navigation_elapsed_wall_s));
  put('delivery-time',run?.workflow==='delivery'?`Delivery time ${duration(run.elapsed_wall_s)}`:run?'Navigation-only workflow':'Waiting for mission timing');
  put('speed',value(state.speed_mps,2));put('distance',state.position?value(state.distance_m):'—');
  put('distance-note',state.distance_partial?'m · partial observation':'m · sampled 3D path');
  put('direction',state.heading_deg===null?'—':`${value(state.heading_deg,0)}°`);
  put('altitude',state.position?value(state.position[2]):'—');
  put('vertical',state.vertical_speed_mps===null?'m · drone root':Math.abs(state.vertical_speed_mps)<.02?'m · level':state.vertical_speed_mps>0?'m · ascending':'m · descending');
  put('remaining',`${value(state.distance_to_destination_m)} m`);
  put('position',state.position?`X ${value(state.position[0])}   Y ${value(state.position[1])}   Z ${value(state.position[2])}`:'X —   Y —   Z —');
  put('source-age',state.source_age_s===null?'No source':`${value(state.source_age_s,2)} s old`);
  const avoidance=run?.avoidance_mode;
  put('trial',state.trial?`Trial ${state.trial[1]}${avoidance?' · '+human(avoidance):''}`:'No trial');
  put('map-state',state.stale?'Waiting for live position':'Live physical position');
  const physical=state.physical;
  put('physical',physical?`${physical.package_attached?'Package attached':'Package detached'} · ${physical.collision_observed?'CONTACT: '+physical.contact:'No reported contact'}`:'Waiting for physical course feedback.');
  const diagnostic=avoidance==='heuristic'?null:state.diagnostic;
  const reason=run?.stage==='FAILED'
    ? run.reason||diagnostic?.reason
    : diagnostic?.reason||run?.reason;
  put('reason',reason?human(reason):avoidance==='heuristic'
    ?'Heuristic avoidance · depth planner diagnostics unavailable.'
    :'The dashboard observes flight. View controls do not move the drone.');
  const warnings=[...state.warnings];
  if(state.distance_partial)warnings.push('Distance covers only valid observed movement.');
  if(state.history_omitted)warnings.push('Older display history omitted. Accumulated distance is retained.');
  if(run?.age_s>.5&&!run.terminal)warnings.push('Mission status is stale; elapsed time continues provisionally.');
  byId('warnings').hidden=!warnings.length;put('warnings',warnings.join(' '));
  map?.update(state);
  renderDurations.push(performance.now()-renderStarted);
  if(renderDurations.length>128)renderDurations.shift();
  const sorted=renderDurations.slice().sort((a,b)=>a-b);
  // Bounded QA measurement of DOM/SVG work; this does not measure GPU paint time.
  byId('course-map').dataset.updateP95Ms=sorted[Math.floor(.95*(sorted.length-1))].toFixed(3);
}
async function start(){
  const response=await fetch('/api/course');if(!response.ok)throw new Error('Course map unavailable');
  map=new CourseMap(byId('course-map'),await response.json());
  connect(state=>{latest=state;lastMessage=performance.now();render(state);},(label,isConnected)=>{
    connected=isConnected;put('connection',label);byId('connection').className=`badge ${isConnected?'live':'lost'}`;
  });
  setInterval(()=>{
    if(latest&&(!connected||performance.now()-lastMessage>500)){
      render({...latest,stale:true,speed_mps:null,heading_deg:null,vertical_speed_mps:null,source_age_s:(latest.source_age_s||0)+(performance.now()-lastMessage)/1000});
    }
  },250);
}
byId('fullscreen').onclick=async()=>{
  try {
    if(document.fullscreenElement)await document.exitFullscreen();
    else await document.documentElement.requestFullscreen();
    put('feed','Read-only local observer');
  } catch {
    put('feed','Full screen unavailable here · open in a standard browser');
  }
};
start().catch(error=>{put('connection','Unavailable');put('phase',error.message);byId('connection').className='badge lost';});
