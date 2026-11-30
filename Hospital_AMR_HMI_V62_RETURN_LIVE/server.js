const http=require('http'),net=require('net'),fs=require('fs'),path=require('path');
const HOST=process.env.PLC_HOST||'127.0.0.1', PORT=Number(process.env.PLC_PORT||502), HTTP_PORT=Number(process.env.BRIDGE_PORT||3000);
const DEFAULT_STATE=path.resolve(__dirname,'..','hospital_amr_v58_three_amr_stress_test','hospital_amr_v54_3amr_dynamic_fleet','runtime','states');
const STATE_DIR=process.env.WEBOTS_STATE_DIR||DEFAULT_STATE;
const JOB_DIR=path.resolve(STATE_DIR,'..','job_requests');
const ESTOP_FILE=path.resolve(STATE_DIR,'..','estop.json');
fs.mkdirSync(JOB_DIR,{recursive:true});
function estopLatched(){try{return !!JSON.parse(fs.readFileSync(ESTOP_FILE,'utf8')).active}catch{return false}}
function setEstopLatch(active){fs.writeFileSync(ESTOP_FILE,JSON.stringify({active:!!active,source:'HMI',timestamp:Date.now()},null,2));}
function emergencyStopAll(){let session='';try{session=(JSON.parse(fs.readFileSync(path.join(path.dirname(STATE_DIR),'commands','session.json'),'utf8'))||{}).id||''}catch{} for(const id of ['AMR_1','AMR_2','AMR_3']){try{fs.writeFileSync(path.join(path.dirname(STATE_DIR),'commands',id+'.json'),JSON.stringify({command:'STOP',reason:'HMI_ESTOP',timestamp:Date.now(),session},null,2))}catch{}}}
const DEFAULT_WORLD=path.resolve(__dirname,'..','hospital_amr_v58_three_amr_stress_test','hospital_amr_v54_3amr_dynamic_fleet','worlds','hospital_world_v25.wbt');
const WORLD_FILE=process.env.WEBOTS_WORLD||DEFAULT_WORLD;
const WRITE={EMERGENCY_STOP:4,ICU_REQUEST:1,WARD_REQUEST:2,LAB_REQUEST:3};
const HOME_REQUEST={AMR_1:8215,AMR_2:8216,AMR_3:8217};
const READ={PLC_ESTOP:4,AMR_1_DISPATCH:5,AMR_2_DISPATCH:6,AMR_3_DISPATCH:7,};
let tid=0;
function req(pdu){tid=(tid+1)&65535;const t=tid,p=Buffer.alloc(7+pdu.length);p.writeUInt16BE(t,0);p.writeUInt16BE(0,2);p.writeUInt16BE(pdu.length+1,4);p.writeUInt8(1,6);pdu.copy(p,7);return new Promise((resolve,reject)=>{const s=net.createConnection({host:HOST,port:PORT});let d=Buffer.alloc(0),done=false;const finish=(e,r)=>{if(done)return;done=true;s.destroy();e?reject(e):resolve(r)};s.setTimeout(1800,()=>finish(new Error('Modbus timeout')));s.on('error',e=>finish(e));s.on('connect',()=>s.write(p));s.on('data',c=>{d=Buffer.concat([d,c]);if(d.length<7)return;const len=d.readUInt16BE(4);if(d.length<6+len)return;const b=d.subarray(7,6+len);if(b[0]&128)return finish(new Error(`Modbus exception ${b[1]}`));finish(null,b)});});}
async function readCoil(a){const b=await req(Buffer.from([1,(a-1)>>8,(a-1)&255,0,1]));return !!(b[2]&1)}
async function writeCoil(a,v){await req(Buffer.from([5,(a-1)>>8,(a-1)&255,v?255:0,v?0:0]));}
function jread(file){try{return JSON.parse(fs.readFileSync(file,'utf8'))}catch{return null}}
function stateFresh(file){try{return (Date.now()-fs.statSync(file).mtimeMs)<3500}catch{return false}}
function getStates(){const out={};for(const id of ['AMR_1','AMR_2','AMR_3']){const f=path.join(STATE_DIR,id+'.json');const s=jread(f)||{};const batteryPct=Number.isFinite(Number(s.battery_pct))?Number(s.battery_pct):(Number.isFinite(Number(s.battery))?Number(s.battery):0);out[id]={...s,battery_pct:batteryPct,battery:batteryPct,return_req:false,home:false};out[id]._fresh=stateFresh(f)}return out}
async function snapshot(){
  const addrs=[1,2,3,4,5,6,7];
  const vals=await Promise.all(addrs.map(readCoil));
  const fb=[false,false,false,false,false,false];
  const v=Object.fromEntries(addrs.map((a,i)=>[a,vals[i]]));
  const feedback={AMR1_AVAIL:false,AMR2_AVAIL:false,AMR3_AVAIL:false,ICU_BUSY:false,WARD_BUSY:false,PATH_BUSY:false};
  const states=getStates();
  const homePos={AMR_1:[-8.2,10.0],AMR_2:[-6.9,10.0],AMR_3:[-5.6,10.0]};
  for(const id of ['AMR_1','AMR_2','AMR_3']){
    const s=states[id]; const st=String(s.state||'').toUpperCase();
    let home=false; try{const [hx,hy]=homePos[id];home=Math.hypot(Number(s.x)-hx,Number(s.y)-hy)<=0.30 && ['STANDBY','READY','CHARGING'].includes(st)}catch{}
    s.return_req=['DELIVERED','LOW_BATTERY'].includes(st); s.home=home;
    if(home){ try{ await writeCoil(HOME_REQUEST[id],false); }catch{} }
  }
  feedback.AMR1_AVAIL=['STANDBY','READY'].includes(String(states.AMR_1.state||'').toUpperCase()) && Number(states.AMR_1.battery_pct)>=35; feedback.AMR2_AVAIL=['STANDBY','READY'].includes(String(states.AMR_2.state||'').toUpperCase()) && Number(states.AMR_2.battery_pct)>=35; feedback.AMR3_AVAIL=['STANDBY','READY'].includes(String(states.AMR_3.state||'').toUpperCase()) && Number(states.AMR_3.battery_pct)>=35; feedback.ICU_BUSY=!feedback.AMR1_AVAIL; feedback.WARD_BUSY=!feedback.AMR2_AVAIL; feedback.PATH_BUSY=!feedback.AMR3_AVAIL;
  const webots=Object.values(states).some(s=>s._fresh);for(const s of Object.values(states))delete s._fresh;
  const dispatch=[v[5],v[6],v[7]]; const queue=[];
  const destLabel={ICU_DOCK:'ICU',WARD_DOCK:'GENERAL WARD',PATH_DOCK:'PATHOLOGY'};
  // The fleet is dynamic: display the AMR that actually owns the mission,
  // rather than assuming ICU=AMR1, Ward=AMR2, Pathology=AMR3.
  for(const [id,s] of Object.entries(states)){
    if(s.mission_id&&s.state){
      queue.push({id:s.mission_id,dest:destLabel[s.destination]||s.destination||'—',amr:id,status:s.state});
    }
  }
  // Show request coils only when there is no active mission already representing
  // that destination. A request can remain queued while another robot is
  // RETURNING; RETURNING has released the destination lock.
  const requested=[
    [v[1],'ICU_DOCK','ICU'],[v[2],'WARD_DOCK','GENERAL WARD'],[v[3],'PATH_DOCK','PATHOLOGY']
  ];
  for(const [bit,dest,label] of requested){
    if(!bit) continue;
    const represented=Object.values(states).some(s=>s.mission_id&&String(s.destination||'').toUpperCase()===dest);
    if(!represented) queue.push({id:'PENDING-'+label.replace(/\s+/g,'-'),dest:label,amr:'QUEUED',status:'REQUESTED'});
  }
  const activeState=new Set(['NAVIGATING','PICKUP_WAIT','DELIVERED','LOW_BATTERY','RETURNING']);
  const estop=!!v[4]||estopLatched();
  const tags={PLC_RUNNING:true,EMERGENCY_STOP:estop,
    AMR_1_DISPATCH:activeState.has(String(states.AMR_1.state||'').toUpperCase()),
    AMR_2_DISPATCH:activeState.has(String(states.AMR_2.state||'').toUpperCase()),
    AMR_3_DISPATCH:activeState.has(String(states.AMR_3.state||'').toUpperCase()),
    ICU_REQUEST:v[1],WARD_REQUEST:v[2],LAB_REQUEST:v[3]};
  for(const id of ['AMR_1','AMR_2','AMR_3']){tags[id+'_RETURN_REQ']=states[id].return_req;tags[id+'_HOME']=states[id].home;tags[id+'_RETURN']=String(states[id].state||'').toUpperCase()==='RETURNING';}
  tags.AMR1_AVAIL=feedback.AMR1_AVAIL; tags.AMR2_AVAIL=feedback.AMR2_AVAIL; tags.AMR3_AVAIL=feedback.AMR3_AVAIL; tags.ICU_BUSY=feedback.ICU_BUSY; tags.WARD_BUSY=feedback.WARD_BUSY; tags.PATH_BUSY=feedback.PATH_BUSY;
  const anyAvailable=feedback.AMR1_AVAIL||feedback.AMR2_AVAIL||feedback.AMR3_AVAIL;
  tags.ICU_ELIGIBLE=anyAvailable&&!v[4]; tags.WARD_ELIGIBLE=anyAvailable&&!v[4]; tags.PATH_ELIGIBLE=anyAvailable&&!v[4];
  const logs=[{time:new Date().toLocaleTimeString('en-US',{hour12:false}),msg:'OpenPLC Modbus connected',type:'SUCCESS'}];
  for(const id of ['AMR_1','AMR_2','AMR_3']){if(states[id].return_req)logs.unshift({time:new Date().toLocaleTimeString('en-US',{hour12:false}),msg:`${id} return request asserted`,type:'INFO'});if(states[id].home)logs.unshift({time:new Date().toLocaleTimeString('en-US',{hour12:false}),msg:`${id} HOME feedback asserted`,type:'SUCCESS'});if(tags[id+'_DISPATCH'])logs.unshift({time:new Date().toLocaleTimeString('en-US',{hour12:false}),msg:`PLC dispatch output: ${id}`,type:'INFO'});}
  return {connected:true,webots:{connected:webots,state_dir:STATE_DIR},plc:{running:true,tags,feedback},amrs:states,queue,logs};
}
const MIME={'.html':'text/html; charset=utf-8','.js':'application/javascript; charset=utf-8','.css':'text/css; charset=utf-8','.json':'application/json'};
function serve(req,res){const raw=decodeURIComponent((req.url||'/').split('?')[0]);const rel=raw==='/'?'/index.html':raw;const file=path.normalize(path.join(__dirname,rel));if(!file.startsWith(__dirname+path.sep)||!fs.existsSync(file)||!fs.statSync(file).isFile())return false;res.writeHead(200,{'Content-Type':MIME[path.extname(file)]||'application/octet-stream','Cache-Control':'no-store'});fs.createReadStream(file).pipe(res);return true}
function body(req){return new Promise((resolve,reject)=>{let s='';req.on('data',c=>s+=c);req.on('end',()=>{try{resolve(JSON.parse(s||'{}'))}catch(e){reject(e)}})})}
function json(res,c,x){res.writeHead(c,{'Content-Type':'application/json','Access-Control-Allow-Origin':'*','Cache-Control':'no-store'});res.end(JSON.stringify(x))}
const server=http.createServer(async(req,res)=>{if(req.method==='OPTIONS'){res.writeHead(204,{'Access-Control-Allow-Origin':'*','Access-Control-Allow-Headers':'Content-Type','Access-Control-Allow-Methods':'GET,POST,OPTIONS'});return res.end()}try{if(req.method==='GET'&&req.url==='/api/health'){try{await readCoil(1);return json(res,200,{ok:true,modbus:true,host:HOST,port:PORT,webots_state_dir:STATE_DIR,webots_world:WORLD_FILE,webots_world_exists:fs.existsSync(WORLD_FILE)})}catch(e){return json(res,200,{ok:true,modbus:false,error:e.message,webots_state_dir:STATE_DIR,webots_world:WORLD_FILE,webots_world_exists:fs.existsSync(WORLD_FILE)})}}if(req.method==='GET'&&req.url==='/api/state')return json(res,200,await snapshot());if(req.method==='POST'&&req.url==='/api/write'){const b=await body(req);if(!(b.tag in WRITE))return json(res,400,{ok:false,error:'Unknown tag'});const value=!!b.value;if(b.tag==='EMERGENCY_STOP'){setEstopLatch(value);await writeCoil(WRITE[b.tag],value);if(value)emergencyStopAll();return json(res,200,{ok:true,tag:b.tag,value,latched:true,stopped:value});}await writeCoil(WRITE[b.tag],value);return json(res,200,{ok:true,tag:b.tag,value})}
if(req.method==='POST'&&req.url==='/api/home'){
  const b=await body(req);
  const id=String(b.amr||'').toUpperCase().trim();
  if(!(id in HOME_REQUEST))return json(res,400,{ok:false,error:'Unknown AMR'});
  if(estopLatched())return json(res,409,{ok:false,error:'E-STOP ACTIVE — reset faults before sending GO HOME'});
  const f=path.join(STATE_DIR,id+'.json'); const st=String((jread(f)||{}).state||'').toUpperCase();
  if(['STANDBY','READY','CHARGING'].includes(st))return json(res,200,{ok:true,amr:id,message:'AMR already home/idle'});
  await writeCoil(HOME_REQUEST[id],true);
  return json(res,200,{ok:true,amr:id,tag:'AMR_'+id.slice(4)+'_RETURN_REQ',value:true});
}
if(req.method==='POST'&&req.url==='/api/mission'){
  const b=await body(req);
  const allowed=['DEPOT','ICU_DOCK','WARD_DOCK','PATH_DOCK'];
  const from=String(b.from||'').toUpperCase().trim(), to=String(b.to||'').toUpperCase().trim();
  const missionType=String(b.mission_type||'STANDARD_DELIVERY').toUpperCase().trim();
  const payload=Number(b.payload_kg);
  const priority=Math.max(1,Math.min(4,Number(b.priority||3)));
  if(!allowed.includes(from)||!allowed.includes(to)) return json(res,400,{ok:false,error:'Invalid FROM/TO'});
  if(from===to) return json(res,400,{ok:false,error:'FROM and TO must be different'});
  if(!Number.isFinite(payload)||payload<0||payload>10) return json(res,400,{ok:false,error:'Payload must be between 0 and 10 kg'});
  if(missionType==='ICU_TO_PATH_BLOOD' && !(from==='ICU_DOCK'&&to==='PATH_DOCK')) return json(res,400,{ok:false,error:'Blood sample mission must be ICU to Pathology'});
  const id='HMI-'+Date.now()+'-'+Math.random().toString(36).slice(2,8).toUpperCase();
  const job={id,from,to,mission_type:missionType,payload_kg:payload,priority,created:Date.now()};
  const tmp=path.join(JOB_DIR,id+'.json.tmp'), file=path.join(JOB_DIR,id+'.json');
  fs.writeFileSync(tmp,JSON.stringify(job,null,2)); fs.renameSync(tmp,file);
  return json(res,200,{ok:true,job});
}if(req.method==='GET'&&serve(req,res))return;json(res,404,{ok:false,error:'Not found'})}catch(e){json(res,500,{ok:false,error:e.message})}});server.listen(HTTP_PORT,'127.0.0.1',()=>{console.log(`Hospital AMR HMI bridge listening at http://127.0.0.1:${HTTP_PORT}`);console.log(`OpenPLC Modbus target: ${HOST}:${PORT}`);console.log(`Webots state directory: ${STATE_DIR}`)});
