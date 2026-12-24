"""Simulate only the device and UDP destination. Keep the real toolkit calibration."""
import sys
sys.dont_write_bytecode=True
import studio as s
from unittest.mock import Mock
import time, threading
from viewer import packets,PACKET_SIZE,MAGIC,Reader
import serial

class Fake(Reader):
    def __init__(self,callback,serial_path):
        super().__init__(callback,serial_path='loop://')
    def activate(self):
        super().activate()
        def feed():
            clips=[list(packets('straight_'+n))[100] for n in ['down','sideways','forward']]
            while self.ser.is_open:
                p=clips[max(0,min(s.session.cal_step-1,2))]
                try:self.ser.write(MAGIC+bytes(p))
                except serial.SerialException:return
                time.sleep(.03)
        threading.Thread(target=feed,daemon=True).start()

def check():
    a=s.Session()
    first=list(packets('straight_down'))[100]
    for i,p in enumerate([first,first,list(packets('straight_sideways'))[100],list(packets('straight_forward'))[100]]):
        a.last=-10
        if i==0:
            p.packet.button_pressed=1
            a.receive(p)
            assert a.cal_step==0
            p.packet.button_pressed=0
            a.receive(p)
            a.last_edge-=.2
        p.packet.button_pressed=1
        a.receive(p)
        a.receive(p)
        assert a.cal_step==i+1
        p.packet.button_pressed=0
        a.receive(p)
    assert a.state()['frame']
    a.driver_sock=Mock()
    a.receive(p)
    assert len(a.driver_sock.send.call_args.args[0])==34
    for button in [1,0]:
        p.packet.button_pressed=button
        a.receive(p)
        assert a.cal_complete and a.driver_sock.send.call_args.args[0][-1]==button
    a.stamp=-10
    assert a.state()["frame"] is None
    a.last_edge-=.2
    a.last=-10
    p.packet.button_pressed=1
    a.receive(p)
    assert a.cal_step==1 and not a.driver_sock
    a.disconnect()
    print('Hardware button, stale signal and 34-byte relay passed',flush=True)
if __name__=='__main__':
    check()
    if '--browser' in sys.argv:
        s.ports=lambda:{'COM_TEST':'Simulated receiver'}
        s.v.Reader=Fake
        s.run(18766,False)
