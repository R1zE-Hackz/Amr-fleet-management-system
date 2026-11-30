class App {
  constructor(){this.ui=new UIController();this.client=null;this.pollTimer=null;}
  async init(){this.client=new PlcClient(CONFIG);try{await this.client.connect();this.ui.updateSystemStatus(true);this.poll();this.pollTimer=setInterval(()=>this.poll(),CONFIG.POLL_INTERVAL);}catch(e){console.error(e);this.ui.updateSystemStatus(false);setTimeout(()=>this.init(),2000);}setInterval(()=>this.ui.updateClock(),1000);this.ui.updateClock();}
  async poll(){if(!this.client?.connected)return;const s=await this.client.readTags();if(!s)return;this.ui.updateSystemStatus(true,s.webots?.connected);this.ui.updateAmrTable(CONFIG.FLEET,s.amrs);this.ui.updateMap(s.amrs);this.ui.updateTelemetry(s.amrs);this.ui.updateQueue(s.queue||[]);this.ui.updateLogs(s.logs||[]);this.ui.updatePlcTags(s.plc?.tags||{},s.webots);}
  async requestMaterial(type){const map={ICU:'ICU_REQUEST',WARD:'WARD_REQUEST',LAB:'LAB_REQUEST'};const tag=map[type];if(!tag)return;await this.client.writeTag(tag,true);setTimeout(()=>this.client.writeTag(tag,false),700);this.ui.flash(`REQUEST SENT: ${type}`);}
  async dispatchCustomMission(){
    const from=document.getElementById('mission-from')?.value;
    const to=document.getElementById('mission-to')?.value;
    const mission_type=document.getElementById('mission-type')?.value||'STANDARD_DELIVERY';
    const payload_kg=Number(document.getElementById('mission-payload')?.value||0);
    const priority=Number(document.getElementById('mission-priority')?.value||3);
    if(!from||!to||from===to){this.ui.flash('FROM and TO must be different');return;}
    if(!Number.isFinite(payload_kg)||payload_kg<0||payload_kg>10){this.ui.flash('Payload must be 0–10 kg');return;}
    try{
      const r=await fetch(`${CONFIG.BRIDGE.URL}/api/mission`,{
        method:'POST',headers:{'Content-Type':'application/json'},
        body:JSON.stringify({from,to,mission_type,payload_kg,priority})
      });
      const data=await r.json();
      if(!r.ok||!data.ok)throw new Error(data.error||'Mission rejected');
      this.ui.flash(`MISSION QUEUED: ${from} → ${to}`);
    }catch(e){console.error(e);this.ui.flash(`MISSION FAILED: ${e.message}`);}
  }
  async goHome(){
    const amr=this.ui.selectedAmr||'AMR_1';
    try{
      const r=await fetch(`${CONFIG.BRIDGE.URL}/api/home`,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({amr})});
      const data=await r.json();
      if(!r.ok||!data.ok)throw new Error(data.error||'GO HOME rejected');
      this.ui.flash(data.message||`GO HOME SENT: ${amr}`);
    }catch(e){console.error(e);this.ui.flash(`GO HOME FAILED: ${e.message}`);}
  }
  async triggerEStop(){const ok=await this.client.writeTag('EMERGENCY_STOP',true);this.ui.flash(ok?'EMERGENCY STOP ACTIVE':'E-STOP COMMAND FAILED');}
  async resetFaults(){const ok=await this.client.writeTag('EMERGENCY_STOP',false);this.ui.flash(ok?'E-STOP RESET — DISPATCH RE-ENABLED':'E-STOP RESET FAILED');}
}
const app=new App();window.addEventListener('DOMContentLoaded',()=>app.init());
