"""Exercise real packet parsing and calibration without serial hardware."""
from unittest.mock import patch
import numpy as np
import viewer as v

with v.locks, patch.object(v.Reader,'activate'), patch.object(v.time,'monotonic',side_effect=range(1,100)):
    r=v.receiver('COM4')
    def feed(p,pressed):
        p.packet.button_pressed=pressed
        r._enqueue_packet(bytes(p))
    for name in ['down','sideways','forward']:
        packet=list(v.packets('straight_'+name))[100]
        feed(packet,1)
        feed(packet,0)
    sample=list(v.packets('simulated_received'))[73]
    feed(sample,0)
    assert v.live['frame']==v.pose(sample)
    np.testing.assert_allclose(np.linalg.norm(np.diff(v.live['frame'][0],axis=0),axis=1),v.lengths,atol=1e-6)
    feed(sample,1)
    assert 'status' in v.live
    print('Receiver calibration, right-arm pose, lengths and restart passed.')
