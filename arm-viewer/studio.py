"""Hardware-first Arm Studio entry point. Original toolkit and viewer stay read-only."""
import sys
sys.dont_write_bytecode = True
import argparse, socket, threading, time, webbrowser, queue
from serial.tools import list_ports
import viewer as v
from viewer import tk, HERE, encode, np

def ports():
    return {p.device:p.description for p in list_ports.comports()}

class Session(tk.ArmApp):
    def __init__(self):
        # Only the calibration and relay fields from ArmApp. No Tk or second reader.
        self.lengths=v.lengths
        self.banner_dirty=threading.Event()
        self.lock=threading.RLock()
        self.reader=None
        self.port=None
        self.driver_sock=None
        self.clear()

    def clear(self):
        self.calibration=()
        self.cal_complete=False
        self.cal_step=0
        self.quats=[[],[],[]]
        self.latest=self.frame=self.errors=None
        self.pressed=self.pending_trigger=False
        self.last_edge=-10
        self.last=self.stamp=-10
        self.note=''
        self.relay(False)

    def relay(self,on):
        if self.driver_sock:
            self.driver_sock.close()
            self.driver_sock=None
        if on:
            if not self.cal_complete or not self.fresh():
                raise ValueError('Calibrate with a live signal first.')
            sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
            sock.connect((tk.HOST,tk.PORT))
            self.driver_sock=sock

    def fresh(self):
        return self.latest is not None and time.monotonic()-self.stamp<1

    def advance(self,restart=False):
        if not self.fresh():
            raise ValueError('Waiting for all three right-arm sensors.')
        now=time.monotonic()
        if now-self.last<.45: return
        self.last=now
        if restart: self.cal_step=0
        before=self.cal_step
        self._calibrate_stage(self.latest)
        self.pending_trigger=False
        self.last_edge=-10
        self.note=''
        self.errors=self.frame=None
        self.relay(False)
        if before==3 and self.cal_step==1:
            self.note='Poses too similar or inconsistent. Repeat all three.'
        if self.cal_complete:
            self.errors=[]
            for samples,(g,m) in zip(self.quats,self.calibration):
                directions=(g*tk.R.from_quat(samples)*m).apply(tk.BONE_LOCAL_AXIS)
                dots=(directions*tk.CALIBRATION_TARGETS).sum(axis=1)
                self.errors.append(np.degrees(np.arccos(np.clip(dots,-1,1))).round(1).tolist())
            self.update_frame()

    def update_frame(self):
        points,rots=self._forward_kinematics(self.latest)
        self.frame=[np.round(points,7).tolist(),[r.as_quat().tolist() for r in rots],
                    self.latest.packet.sequence_number]

    def receive(self,p):
        with self.lock:
            if p.side or p.packet.sensor_count!=3: return
            try:
                for sensor in p.packet.sensors: self._raw_rotation(sensor)
            except ValueError: return
            self.latest=p
            self.stamp=time.monotonic()
            pressed=bool(p.packet.button_pressed)
            if pressed and not self.pressed:
                interval=self.stamp-self.last_edge
                if self.cal_step in (0,4):
                    if interval>=.04:
                        self.last_edge=self.stamp
                        if interval<=.45:
                            self.advance()
                        else:
                            self.pending_trigger=self.cal_complete
                else:
                    self.advance()
            elif not pressed:
                self.pending_trigger=False
            self.pressed=pressed
            if self.cal_complete:
                self.update_frame()
                if self.driver_sock:
                    try: self._relay(p)
                    except OSError:
                        self.relay(False)
                        self.note='Driver send failed. Check SteamVR.'

    def connect(self,port):
        if self.reader: raise ValueError('Disconnect first.')
        if port not in ports(): raise ValueError('Refresh and select a connected receiver.')
        reader=v.Reader(None,serial_path=port)
        try: reader.activate()
        except Exception:
            reader.ser.close()
            raise
        self.clear()
        self.reader,self.port=reader,port
        def process():
            while self.reader is reader:
                try: p=reader.q.get(timeout=.2)
                except queue.Empty: continue
                with self.lock:
                    if self.reader is reader: self.receive(p)
        threading.Thread(target=process,daemon=True).start()

    def disconnect(self):
        with self.lock:
            reader,self.reader=self.reader,None
            self.port=None
            self.clear()
            if reader:
                try: reader.stop()
                finally: reader.ser.close()

    def state(self):
        with self.lock:
            ok=self.fresh()
            return dict(port=self.port,age=round(time.monotonic()-self.stamp,2) if self.latest else None,step=self.cal_step,ready=ok,stale=not ok,
                        frame=self.frame if ok else None,errors=self.errors,
                        relay=bool(self.driver_sock),note=self.note)

session=Session()

class Handler(v.Handler):
    def reply(self,data):
        raw=encode(data)
        self.send_response(200)
        self.send_header('Content-Type','application/json')
        self.send_header('Cache-Control','no-store')
        self.send_header('Content-Length',str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self):
        if self.path=='/live': return self.reply(session.state())
        if self.path=='/ports': return self.reply(ports())
        super().do_GET()

    def do_POST(self):
        origin=f'http://127.0.0.1:{self.server.server_port}'
        if self.headers.get('Origin')!=origin or self.headers.get('X-Studio')!='1':
            return self.send_error(403)
        try:
            with session.lock:
                if self.path=='/connect': session.connect(self.headers.get('X-Port'))
                elif self.path=='/disconnect': session.disconnect()
                elif self.path=='/capture': session.advance()
                elif self.path=='/restart': session.advance(True)
                elif self.path=='/send': session.relay(True)
                elif self.path=='/stop': session.relay(False)
                else: return self.send_error(404)
            self.reply(session.state())
        except (ValueError,OSError) as exc: self.reply(dict(error=str(exc)))

def run(port,launch):
    with v.locks,v.ThreadingHTTPServer(('127.0.0.1',port),Handler) as server:
        # Reuse the existing 3D renderer. Supply a hardware-only control panel.
        shell=(HERE/'index.html').read_text(encoding='utf8')
        shell=shell.replace('<footer>',(HERE/'panel.html').read_text(encoding='utf8')+'<footer hidden>')
        renderer=(HERE/'app.js').read_text(encoding='utf8')
        prefix,sep,_=renderer.partition('async function poll()')
        if not sep: raise RuntimeError('Viewer initialization changed. Check studio.py.')
        script=prefix+(HERE/'hardware.js').read_text(encoding='utf8')
        v.routes={'/':('text/html; charset=utf-8',shell.encode()),
                  '/app.js':('text/javascript',script.encode()),
                  '/data':('application/json',encode(dict(mesh=v.build(v.lengths),frames=[],
                          serial=True,errors=[[0,0,0]]*3,lengths=v.lengths)))}
        for url,path in {'/three.module.js':'build/three.module.js','/three.core.js':'build/three.core.js',
                         '/OrbitControls.js':'examples/jsm/controls/OrbitControls.js'}.items():
            v.routes[url]=('text/javascript',(HERE/'node_modules/three'/path).read_bytes())
        url=f'http://127.0.0.1:{port}/'
        print(url,flush=True)
        if launch: webbrowser.open(url)
        try: server.serve_forever()
        except KeyboardInterrupt: pass
        finally: session.disconnect()

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--port',type=int,default=8766)
    parser.add_argument('--no-open',action='store_true')
    args=parser.parse_args()
    run(args.port,not args.no_open)
