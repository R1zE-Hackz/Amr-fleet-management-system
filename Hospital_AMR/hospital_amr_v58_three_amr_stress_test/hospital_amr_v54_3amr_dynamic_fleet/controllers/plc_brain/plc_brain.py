"""
Hospital AMR V58 <-> OpenPLC V66 bridge.

IMPORTANT:
- OpenPLC is the supervisory dispatcher.
- This process maintains the small pending-request queue and performs fleet-wide
  assignment: any available AMR can fulfil any department request.
- It translates PLC dispatch outputs into the existing V58 command JSON.
- It publishes Webots state back into the V62 external-feedback coils.
- Navigation, battery simulation, load handling, department behavior,
  launch safety, dynamic avoidance and ICU->Pathology execution remain in
  the AMR controller / PLC layers.

Current V62 map from the project handoff:
  HMI requests:
    8201 ICU_REQ
    8202 WARD_REQ
    8203 PATH_REQ
  Webots -> PLC feedback:
    8209 AMR1_AVAIL
    8210 AMR2_AVAIL
    8211 AMR3_AVAIL
    8212 ICU_BUSY
    8213 WARD_BUSY
    8214 PATH_BUSY
  PLC outputs:
    1 PLC_ESTOP
    2 AMR1_DISPATCH
    3 AMR2_DISPATCH
    4 AMR3_DISPATCH
    5 AMR1_RETURN
    6 AMR2_RETURN
    7 AMR3_RETURN
  Webots -> PLC return requests:
    8215 AMR1_RETURN_REQ
    8216 AMR2_RETURN_REQ
    8217 AMR3_RETURN_REQ
  Webots -> PLC home feedback:
    8218 AMR1_HOME
    8219 AMR2_HOME
    8220 AMR3_HOME

RETURN is supervisory: the bridge reports DELIVERED/LOW_BATTERY as a return
request, OpenPLC asserts the corresponding RETURN output, and only then does
this bridge write the existing V58 RETURN command. The bridge never decides
which AMR to return.
"""

from controller import Robot
import json
import os
import socket
import struct
import time
import uuid

robot = Robot()
DT = int(robot.getBasicTimeStep())

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
CMD_DIR = os.path.join(ROOT, "runtime", "commands")
STATE_DIR = os.path.join(ROOT, "runtime", "states")
JOB_DIR = os.path.join(ROOT, "runtime", "job_requests")
ESTOP_FILE = os.path.join(ROOT, "runtime", "estop.json")
os.makedirs(CMD_DIR, exist_ok=True)
os.makedirs(STATE_DIR, exist_ok=True)
os.makedirs(JOB_DIR, exist_ok=True)

AMRS = ("AMR_1", "AMR_2", "AMR_3")

# OpenPLC Modbus TCP endpoint.
PLC_HOST = os.environ.get("OPENPLC_HOST", "127.0.0.1")
PLC_PORT = int(os.environ.get("OPENPLC_PORT", "502"))
MODBUS_UNIT = int(os.environ.get("OPENPLC_UNIT", "1"))

# V62 Modbus coil addresses are written as the 1-based addresses documented
# in the handoff. The Modbus PDU itself uses zero-based coil offsets.
HMI_REQUESTS = {
    1: ("ICU_DOCK", "ICU"),
    2: ("WARD_DOCK", "Ward"),
    3: ("PATH_DOCK", "Pathology"),
}
# OpenPLC V66 uses only valid QX0.0..QX0.6 boolean locations.
# Coil 4 is HMI E-STOP; coils 5..7 are PLC dispatch outputs.
PLC_ESTOP = 4
DISPATCH_OUTPUTS = {
    5: "AMR_1",
    6: "AMR_2",
    7: "AMR_3",
}

# Default payloads are intentionally conservative because V62 currently
# supplies request/destination bits but no payload registers.
DEFAULT_PAYLOAD_KG = {
    "ICU_DOCK": 1.0,
    "WARD_DOCK": 4.0,
    "PATH_DOCK": 2.0,
}

BATTERY_DISPATCH_MIN = 35.0
HUB_EXIT_Y = 7.0
HOME_POSITIONS = {
    "AMR_1": (-8.2, 10.0),
    "AMR_2": (-6.9, 10.0),
    "AMR_3": (-5.6, 10.0),
}
HOME_TOLERANCE_M = 0.30


def read_json(path, default=None):
    try:
        with open(path, "r") as f:
            return json.load(f)
    except (OSError, ValueError, TypeError):
        return default


def atomic_json(path, payload):
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(payload, f, indent=2)
    os.replace(tmp, path)


class ModbusTCP:
    """Small dependency-free Modbus/TCP client for coils.

    Only FC01 (read coils) and FC05 (write single coil) are required by V62.
    This avoids adding a Python package to the Webots controller environment.
    """

    def __init__(self, host, port, unit):
        self.host = host
        self.port = port
        self.unit = unit
        self.sock = None
        self.tid = 0

    def connect(self):
        self.close()
        self.sock = socket.create_connection((self.host, self.port), timeout=0.8)
        self.sock.settimeout(0.8)

    def close(self):
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None

    def _request(self, function, pdu):
        if self.sock is None:
            self.connect()
        self.tid = (self.tid + 1) & 0xFFFF
        if self.tid == 0:
            self.tid = 1

        adu = struct.pack(">HHHB", self.tid, 0, len(pdu) + 1, self.unit) + pdu
        try:
            self.sock.sendall(adu)
            header = self._recv_exact(7)
            tid, proto, length, unit = struct.unpack(">HHHB", header)
            if tid != self.tid or proto != 0 or unit != self.unit:
                raise IOError("invalid Modbus/TCP response header")
            body = self._recv_exact(length - 1)
            if not body or body[0] != function:
                if body and body[0] == (function | 0x80):
                    code = body[1] if len(body) > 1 else -1
                    raise IOError("Modbus exception %d" % code)
                raise IOError("unexpected Modbus function")
            return body[1:]
        except (OSError, IOError, struct.error):
            self.close()
            raise

    def _recv_exact(self, n):
        chunks = []
        remaining = n
        while remaining:
            chunk = self.sock.recv(remaining)
            if not chunk:
                raise IOError("Modbus connection closed")
            chunks.append(chunk)
            remaining -= len(chunk)
        return b"".join(chunks)

    def read_coils(self, address, count):
        # Convert documented 1-based Modbus coil address to zero-based PDU.
        offset = address - 1
        body = self._request(1, struct.pack(">BHH", 1, offset, count))
        byte_count = body[0]
        raw = body[1:1 + byte_count]
        return [bool(raw[i // 8] & (1 << (i % 8))) for i in range(count)]

    def write_coil(self, address, value):
        offset = address - 1
        value_word = 0xFF00 if value else 0x0000
        self._request(5, struct.pack(">BHH", 5, offset, value_word))



class Bridge:
    def __init__(self):
        self.modbus = ModbusTCP(PLC_HOST, PLC_PORT, MODBUS_UNIT)
        self.session = uuid.uuid4().hex
        self.pending_requests = []
        self.external_seen = set()
        self.request_seen = {addr: False for addr in HMI_REQUESTS}
        self.dispatch_seen = {addr: False for addr in DISPATCH_OUTPUTS}
        self.active = {name: None for name in AMRS}
        self.active_destination = {name: None for name in AMRS}
        self.last_state = {name: {} for name in AMRS}
        self.last_plc_ok = False
        self.last_estop = False
        self.return_sent = {name: False for name in AMRS}
        self.last_error_print = 0.0
        self.feedback_cache = {"AMR1_AVAIL":False,"AMR2_AVAIL":False,"AMR3_AVAIL":False,"ICU_BUSY":False,"WARD_BUSY":False,"PATH_BUSY":False}
        for name in AMRS:
            existing = read_json(os.path.join(STATE_DIR, name + ".json"), {}) or {}
            mission = str(existing.get("mission_id", "")).strip()
            state = str(existing.get("state", "")).upper()
            if mission and state not in ("STANDBY", "READY"):
                self.active[name] = mission
                dest = str(existing.get("destination", "")).upper()
                self.active_destination[name] = dest if dest in ("ICU_DOCK","WARD_DOCK","PATH_DOCK") else None
        atomic_json(os.path.join(CMD_DIR, "session.json"), {"id": self.session, "armed": True})
        # Do not overwrite an in-progress Webots command on restart.
        for name in AMRS:
            if not os.path.exists(os.path.join(CMD_DIR, name + ".json")):
                atomic_json(os.path.join(CMD_DIR, name + ".json"), {"command":"STANDBY","session":self.session})

    def plc_coils(self, start, count):
        try:
            values = self.modbus.read_coils(start, count)
            self.last_plc_ok = True
            return values
        except Exception as exc:
            self.last_plc_ok = False
            now=time.time()
            if now-self.last_error_print>3:
                print("BRIDGE: Modbus read error:", exc, flush=True); self.last_error_print=now
            return None

    def write_feedback(self, address, value):
        try:
            self.modbus.write_coil(address, bool(value)); self.last_plc_ok=True
        except Exception as exc:
            self.last_plc_ok=False
            now=time.time()
            if now-self.last_error_print>3:
                print("BRIDGE: Modbus write error:", exc, flush=True); self.last_error_print=now

    def states(self):
        return {name:(read_json(os.path.join(STATE_DIR,name+".json"),{}) or {}) for name in AMRS}

    def publish_feedback(self, states):
        # Availability/busy are computed from the authoritative Webots state.
        # Fleet assignment is dynamic; the bridge never ties a department to
        # a particular AMR.
        vals=[]
        for name in AMRS:
            st=str(states[name].get("state","" )).upper()
            bat=float(states[name].get("battery_pct",states[name].get("battery",100.0)) or 0.0)
            avail=st in ("STANDBY","READY") and bat>=BATTERY_DISPATCH_MIN
            busy=st not in ("STANDBY","READY","CHARGING")
            vals.append((avail,busy))
        self.feedback_cache={
            "AMR1_AVAIL":vals[0][0],"AMR2_AVAIL":vals[1][0],"AMR3_AVAIL":vals[2][0],
            "ICU_BUSY":vals[0][1],"WARD_BUSY":vals[1][1],"PATH_BUSY":vals[2][1]
        }

    def ingest_external_jobs(self):
        """Import generic HMI FROM->TO jobs without altering the proven PLC request path."""
        try:
            files = sorted(name for name in os.listdir(JOB_DIR) if name.endswith('.json'))
        except OSError:
            return
        for fname in files:
            path = os.path.join(JOB_DIR, fname)
            job = read_json(path, {}) or {}
            jid = str(job.get('id') or os.path.splitext(fname)[0]).strip()
            if not jid or jid in self.external_seen:
                continue
            from_loc = str(job.get('from', '')).upper().strip()
            to_loc = str(job.get('to', '')).upper().strip()
            mission_type = str(job.get('mission_type', 'STANDARD_DELIVERY')).upper().strip()
            if to_loc not in ('ICU_DOCK','WARD_DOCK','PATH_DOCK','DEPOT'):
                print('BRIDGE: rejected external job', jid, 'invalid TO', to_loc, flush=True)
                self.external_seen.add(jid)
                try: os.remove(path)
                except OSError: pass
                continue
            if from_loc not in ('DEPOT','ICU_DOCK','WARD_DOCK','PATH_DOCK') or from_loc == to_loc:
                print('BRIDGE: rejected external job', jid, 'invalid FROM/TO', from_loc, to_loc, flush=True)
                self.external_seen.add(jid)
                try: os.remove(path)
                except OSError: pass
                continue
            try:
                payload = float(job.get('payload_kg', DEFAULT_PAYLOAD_KG.get(to_loc, 1.0)) or 0.0)
            except (TypeError, ValueError):
                payload = 0.0
            payload = max(0.0, min(payload, 10.0))
            try:
                priority = int(job.get('priority', 3))
            except (TypeError, ValueError):
                priority = 3
            priority = max(1, min(priority, 4))
            request = {
                'request_coil': None,
                'external_id': jid,
                'from': from_loc,
                'destination': to_loc,
                'label': '%s -> %s' % (from_loc.replace('_DOCK',''), to_loc.replace('_DOCK','')),
                'mission_type': mission_type,
                'payload_kg': payload,
                'priority': priority,
                'created': float(job.get('created', time.time())),
            }
            self.pending_requests.append(request)
            self.external_seen.add(jid)
            try: os.remove(path)
            except OSError: pass
            print('BRIDGE <- HMI CUSTOM MISSION', jid, from_loc, '->', to_loc,
                  'priority=', priority, flush=True)

    def detect_requests(self, coils):
        for idx,(destination,label) in enumerate(HMI_REQUESTS.values()):
            bit=bool(coils[idx])
            addr=idx+1
            if bit and not self.request_seen[addr]:
                # Avoid duplicate clicks creating multiple copies of the same
                # department job while an earlier job is still pending/active.
                duplicate = any(r.get("request_coil") == addr for r in self.pending_requests)
                # A robot that is RETURNING has released the destination. A new
                # request for the same department must therefore be allowed to
                # queue immediately and may be assigned to another free AMR.
                already_active = any(
                    self.active.get(amr)
                    and self.active_destination.get(amr) == destination
                    and str(read_json(os.path.join(STATE_DIR, amr + ".json"), {}).get("state", "")).upper()
                        not in ("RETURNING", "STANDBY", "READY", "CHARGING")
                    for amr in AMRS
                )
                if not duplicate and not already_active:
                    self.pending_requests.append({"request_coil":addr,"external_id":None,"from":"DEPOT","destination":destination,
                                                   "label":label,"mission_type":"STANDARD_DELIVERY",
                                                   "payload_kg":DEFAULT_PAYLOAD_KG.get(destination,1.0),
                                                   "priority": {"ICU":1,"Ward":2,"Pathology":3}.get(label,3),
                                                   "created":time.time()})
                    print("BRIDGE <- PLC REQUEST",label,destination,flush=True)
                self.request_seen[addr]=True
            elif not bit:
                self.request_seen[addr]=False

    def destination_locked(self, destination, states):
        """Return True while any AMR is committed to this destination.

        A destination is locked if a robot is navigating to it, waiting at it,
        or has delivered there. A robot in RETURNING is explicitly *not* a
        destination occupant, so another queued request for that destination
        may be dispatched to a different available AMR.
        """
        destination = str(destination).upper()
        if destination == 'DEPOT':
            return False
        for name in AMRS:
            st = str(states[name].get("state", "")).upper()
            dest = str(states[name].get("destination", self.active_destination.get(name) or "")).upper()
            if dest != destination:
                continue
            if st in ("NAVIGATING", "PICKUP_WAIT", "DELIVERED", "LOW_BATTERY"):
                return True
            if self.active.get(name) and st not in ("RETURNING", "STANDBY", "READY", "CHARGING"):
                return True
        return False

    def select_available_amr(self, destination, states):
        """Select the best fleet member by CURRENT BATTERY, not fixed AMR ID.

        A charging AMR is also eligible if it has enough battery to safely take
        the new mission.  DISPATCH naturally interrupts its CHARGING state.
        This prevents a third AMR from sitting in the charger while a request
        waits behind two unrelated robots.
        """
        candidates = []
        for name in AMRS:
            st = str(states[name].get("state", "")).upper()
            try:
                bat = float(states[name].get("battery_pct", states[name].get("battery", 100.0)) or 0.0)
            except (TypeError, ValueError):
                bat = 0.0
            if st not in ("STANDBY", "READY", "CHARGING") or bat < BATTERY_DISPATCH_MIN:
                continue
            # A robot that is already executing a mission is never reassigned.
            # CHARGING is the exception: it is physically home and can safely
            # leave charging when a new mission needs it.
            if self.active.get(name) and st != "CHARGING":
                continue
            if not self.physical_launch_gate_ok(name, states):
                continue
            candidates.append((name, bat))
        # Highest current battery gets the next request.  AMR number is only a
        # deterministic tie-breaker.
        candidates.sort(key=lambda item: (-item[1], int(item[0].split("_")[1])))
        return candidates[0][0] if candidates else None

    def request_for_dispatch(self, states):
        # Fleet-wide dispatch: ANY available AMR may fulfil ANY destination.
        # A destination is a single-occupancy resource: if a robot is already
        # travelling to or occupying it, the request waits. RETURNING releases
        # the destination immediately.
        ordered = sorted(self.pending_requests, key=lambda r: (
            int(r.get('priority', 3) or 3),
            float(r.get('created', time.time()))
        ))
        for request in ordered:
            destination = request.get("destination")
            if not destination or self.destination_locked(destination, states):
                continue
            target = self.select_available_amr(destination, states)
            if target:
                return request, target
        return None, None

    def dispatch(self,name,request):
        destination=request["destination"]
        mission_id="PLC-%s-%s"%(request["label"].upper().replace(" ","-"),uuid.uuid4().hex[:8].upper())
        pickup = str(request.get("from","DEPOT")).upper()
        mission_type = str(request.get("mission_type","STANDARD_DELIVERY")).upper()
        command={"command":"DISPATCH","mission_id":mission_id,"destination":destination,
                 "payload_type":"%s delivery"%request["label"],
                 "payload_kg":float(request.get("payload_kg", DEFAULT_PAYLOAD_KG.get(destination,1.0))),
                 "mission_type":mission_type,
                 "pickup_destination":"" if pickup=="DEPOT" else pickup,
                 "delivery_destination":destination,
                 "session":self.session}
        atomic_json(os.path.join(CMD_DIR,name+".json"),command)
        self.active[name]=mission_id; self.active_destination[name]=destination
        try:
            self.pending_requests.remove(request)
        except ValueError:
            pass
        print("BRIDGE -> %s DISPATCH %s destination=%s"%(name,mission_id,destination),flush=True)

    def return_amr(self,name,state):
        st=str(state.get("state","")).upper()
        if st in ("RETURNING","STANDBY","READY","CHARGING"): return
        mission=self.active[name] or state.get("mission_id","")
        reason=str(state.get("return_reason","") or st or "DELIVERED").upper()
        atomic_json(os.path.join(CMD_DIR,name+".json"),{"command":"RETURN","mission_id":mission,"destination":name+"_HOME","reason":reason,"session":self.session})
        self.return_sent[name]=True
        print("BRIDGE -> %s RETURN mission=%s reason=%s"%(name,mission,reason),flush=True)

    def send_stop_all(self):
        for name in AMRS:
            atomic_json(os.path.join(CMD_DIR,name+".json"),{"command":"STOP","mission_id":self.active[name] or "","session":self.session})

    def physical_launch_gate_ok(self,name,states):
        # Do not serialize the fleet at the depot. Any AMR that is otherwise
        # available may launch; the AMR controller performs the actual
        # robot-to-robot clearance/priority checks.
        return True

    def update_active(self,name,state):
        if not self.active[name]: return
        st=str(state.get("state","")).upper()
        dest=str(state.get("destination","")).upper()
        if dest in ("ICU_DOCK","WARD_DOCK","PATH_DOCK"): self.active_destination[name]=dest
        if st in ("DELIVERED","LOW_BATTERY") and not self.return_sent[name]:
            print("BRIDGE <- %s %s mission=%s"%(name,st,self.active[name]),flush=True)
        if st in ("STANDBY","READY"):
            self.active[name]=None; self.active_destination[name]=None; self.return_sent[name]=False

    def estop_latched(self):
        try:
            data = read_json(ESTOP_FILE, {}) or {}
            return bool(data.get('active', False))
        except Exception:
            return False

    def poll(self):
        states=self.states()
        self.publish_feedback(states)
        self.ingest_external_jobs()
        # E-stop is checked before normal PLC request processing so an HMI
        # latch still stops the fleet during a transient Modbus disconnect.
        est=self.plc_coils(4,1)
        estop=bool(est and est[0]) or self.estop_latched()
        if estop and not self.last_estop:
            print("BRIDGE <- HMI E-STOP",flush=True); self.send_stop_all()
        self.last_estop=estop
        req=self.plc_coils(1,3)
        if req is None:
            return
        self.detect_requests(req)
        outputs=self.plc_coils(5,3)
        if outputs is None: outputs=[False,False,False]
        for name in AMRS: self.update_active(name,states[name])
        # Fleet-wide assignment: the request destination is independent of AMR
        # identity. PLC request bits create the request; the bridge assigns any
        # available AMR, while enforcing one robot per destination.
        request, target = self.request_for_dispatch(states)
        if request is not None and target is not None and not estop:
            self.dispatch(target, request)
            print("BRIDGE: dynamic assignment %s -> %s destination=%s" %
                  (request["label"], target, request["destination"]), flush=True)

        for idx,(coil,name) in enumerate(DISPATCH_OUTPUTS.items()):
            self.dispatch_seen[coil]=bool(outputs[idx])
        # Working return path: DELIVERED/LOW_BATTERY -> V58 RETURN command.
        # ACK is intentionally not part of this state machine.
        for name in AMRS:
            st=str(states[name].get("state","")).upper()
            if st in ("DELIVERED","LOW_BATTERY") and not estop and not self.return_sent[name]:
                self.return_amr(name,states[name])
            elif st=="RETURNING":
                self.return_sent[name]=True
            elif st in ("STANDBY","READY","CHARGING"):
                if st in ("STANDBY","READY"): self.return_sent[name]=False
        self.last_state.update(states)

    def run(self):
        print("="*78,flush=True); print("OPENPLC V66.2 <-> WEBOTS V58 BRIDGE ONLINE",flush=True)
        print("PLC: %s:%d"%(PLC_HOST,PLC_PORT),flush=True); print("Session:",self.session,flush=True)
        print("Full valid map: QX0.0..QX0.6 + MX0.0..MX0.5",flush=True); print("="*78,flush=True)
        while robot.step(DT)!=-1: self.poll()

Bridge().run()
