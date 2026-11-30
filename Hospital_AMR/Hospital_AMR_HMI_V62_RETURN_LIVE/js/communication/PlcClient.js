class PlcClient {
  constructor(config) { this.config=config; this.connected=false; this.baseUrl=config.BRIDGE.URL.replace(/\/$/,''); }
  async connect(){ const r=await fetch(`${this.baseUrl}/api/health`,{cache:'no-store'}); if(!r.ok) throw new Error(`Bridge HTTP ${r.status}`); const d=await r.json(); if(!d.modbus) throw new Error('Node bridge cannot reach OpenPLC Modbus TCP'); this.connected=true; return true; }
  disconnect(){this.connected=false;}
  async readTags(){ try{ const r=await fetch(`${this.baseUrl}/api/state`,{cache:'no-store'}); if(!r.ok) throw new Error(`HTTP ${r.status}`); const d=await r.json(); this.connected=!!d.connected; return d; }catch(e){this.connected=false; console.error(e); return null;} }
  async writeTag(tag,value){ if(!this.connected)return false; try{const r=await fetch(`${this.baseUrl}/api/write`,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({tag,value:!!value})}); if(!r.ok)throw new Error(`HTTP ${r.status}`); return (await r.json()).ok===true;}catch(e){console.error(e);return false;}}
}
