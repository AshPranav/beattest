"""Standalone, read-only adapter. No Tk window, driver socket or relay."""
import sys
sys.dont_write_bytecode=True
import argparse, ast, ctypes, json, threading, time, webbrowser
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from types import SimpleNamespace
from contextlib import ExitStack
import numpy as np
from mesh import build

HERE=Path(__file__).resolve().parent
KIT=HERE.parent.parent/'arm-driver'/'driver_toolkit'
DATA=HERE.parent/'test_data'
if not (KIT/'tk.py').is_file():
    raise SystemExit('Missing arm-driver/driver_toolkit. Follow the setup steps in arm-viewer/README.md.')
locks=ExitStack()

def lock(path):
    if sys.platform=='win32':
        from ctypes import wintypes as wt
        create=ctypes.WinDLL('kernel32',use_last_error=True).CreateFileW
        create.argtypes=[wt.LPCWSTR,wt.DWORD,wt.DWORD,wt.LPVOID,wt.DWORD,wt.DWORD,wt.HANDLE]
        create.restype=wt.HANDLE
        handle=create(str(path),0x80000000,1,None,3,128,None)
        if handle==wt.HANDLE(-1).value:
            raise ctypes.WinError(ctypes.get_last_error())
        locks.callback(ctypes.windll.kernel32.CloseHandle,wt.HANDLE(handle))
    else:
        locks.enter_context(path.open('rb'))

for source in (*KIT.glob('*.py'), *DATA.glob('*.txt')):
    lock(source)
sys.path.insert(0,str(KIT))
import tk
from reader import Reader, MAGIC, PACKET_SIZE, usb_wire_format

# Read the literal from ArmApp without calling its GUI/socket constructor.
tree=ast.parse((KIT/'tk.py').read_text(encoding='utf8'))
lengths=next(ast.literal_eval(n.value) for n in ast.walk(tree)
             if isinstance(n,ast.Assign) and any(isinstance(t,ast.Attribute) and t.attr=='lengths' for t in n.targets))
arm=SimpleNamespace(lengths=lengths,calibration=(),_raw_rotation=tk.ArmApp._raw_rotation)
R=tk.R

def packets(name):
    raw=(DATA/(name+'.txt')).read_bytes()
    step=len(MAGIC)+PACKET_SIZE
    for i in range(0,len(raw),step):
        if not raw.startswith(MAGIC,i) or i+step>len(raw):
            raise ValueError(f'{name}: bad packet at byte {i}')
        p=usb_wire_format.from_buffer_copy(raw,i+len(MAGIC))
        if not p.side and p.packet.sensor_count==3:
            yield p

def calibrate(poses):
    offsets=[]
    errors=[]
    for i in range(3):
        q=[R.from_quat([arm._raw_rotation(p.packet.sensors[i]).as_quat() for p in ps]).mean().as_quat() for ps in poses]
        g,m=tk.ArmApp._compute_calibration(q)
        offsets.append((g,m))
        directions=(g*R.from_quat(q)*m).apply(tk.BONE_LOCAL_AXIS)
        errors.append(np.degrees(np.arccos(np.clip((directions*tk.CALIBRATION_TARGETS).sum(1),-1,1))))
    arm.calibration=tuple(offsets)
    return np.round(errors,1).tolist()

def pose(p):
    points,rots=tk.ArmApp._forward_kinematics(arm,p)
    if len(rots)!=3: return None
    return [np.round(points,7).tolist(),[r.as_quat().tolist() for r in rots],p.packet.sequence_number]

live=None
def receiver(port):
    global live
    poses=[]
    pressed=False
    last=0
    prompts=['Hold down and press','Extend right and press','Point forward and press']
    def receive(p):
        nonlocal pressed,last
        global live
        if p.side or p.packet.sensor_count!=3: return
        now=time.monotonic()
        down=bool(p.packet.button_pressed)
        edge=down and not pressed and now-last>.45
        pressed=down
        if edge:
            last=now
            if len(poses)==3:
                poses.clear()
                live={'status':prompts[0]}
                return
            poses.append([p])
            if len(poses)<3:
                live={'status':prompts[len(poses)]}
                return
            try:
                live={'errors':calibrate(poses)}
            except ValueError:
                poses.clear()
                live={'status':'Retry: '+prompts[0]}
                return
        if len(poses)==3:
            f=pose(p)
            if f: live={'frame':f,'errors':live['errors'],'stamp':now}
    live={'status':prompts[0]}
    reader=Reader(receive,serial_path=port)
    reader.activate()
    def drain():
        while True: reader.q.get()
    threading.Thread(target=drain,daemon=True).start()
    return reader

def encode(data):
    return json.dumps(data,separators=(',',':'),allow_nan=False).encode()

class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args): pass
    def do_GET(self):
        if self.path=='/live' and live is not None:
            state=live
            body=encode(dict(state,stale=time.monotonic()-state.get('stamp',0)>1))
            mime='application/json'
        elif self.path in routes:
            mime,body=routes[self.path]
        else:
            return self.send_error(404)
        self.send_response(200)
        self.send_header('Content-Type',mime)
        self.send_header('Content-Length',str(len(body)))
        self.send_header('Cache-Control','no-store')
        self.end_headers()
        self.wfile.write(body)

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--serial',help='Right receiver port, e.g. COM4')
    parser.add_argument('--port',type=int,default=8765)
    parser.add_argument('--no-open',action='store_true')
    args=parser.parse_args()
    with locks, ThreadingHTTPServer(('127.0.0.1',args.port),Handler) as server:
        errors=calibrate([list(packets('straight_'+n)) for n in ['down','sideways','forward']])
        frames=[pose(p) for p in packets('simulated_received')]
        print(len(frames),'frames, invalid:',frames.count(None),'calibration:',errors,flush=True)
        routes={'/data':('application/json',encode(dict(mesh=build(lengths),frames=frames,
                errors=errors,serial=args.serial,lengths=lengths)))}
        for url,path in {'/':'index.html','/app.js':'app.js','/three.module.js':'node_modules/three/build/three.module.js',
                '/three.core.js':'node_modules/three/build/three.core.js',
                '/OrbitControls.js':'node_modules/three/examples/jsm/controls/OrbitControls.js'}.items():
            routes[url]=('text/html; charset=utf-8' if url=='/' else 'text/javascript',(HERE/path).read_bytes())
        reader=receiver(args.serial) if args.serial else None
        url=f'http://127.0.0.1:{server.server_port}/'
        print(url,flush=True)
        if not args.no_open: webbrowser.open(url)
        try: server.serve_forever()
        except KeyboardInterrupt: pass
        finally:
            if reader: reader.stop()
