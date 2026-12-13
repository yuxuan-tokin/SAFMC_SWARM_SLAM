"""Deterministic token faults using the same host DLL as the arena runs."""
import ctypes as C
import os
from pathlib import Path
from network import Network


def trial(lib, fault):
    net = Network([lib]*3, None, 0, False)
    attempts = []

    def send(i,j,kind):
        if kind == 'token':
            attempts.append((i,j))
            if (i,j) == (0,1) and len(attempts) <= 3:
                return fault == 'ack'
        if kind == 'ack' and fault == 'ack' and len(attempts) <= 3:
            return False
        if kind == 'reply' and fault == 'silent' and len(attempts) == 3:
            return False
        return True

    net.send = send
    net.advance(400,0)
    assert attempts[:3] == [(0,1)]*3
    if fault == 'silent':
        assert len(attempts) == 3 and net.stats['unanswered'] == 1
        net.advance(6600,0)
        assert net.stats['recoveries'] == 1 and net.states[0].generation == 2
    elif fault == 'ack':
        assert attempts[3] == (1,2) and net.stats['confirmed_received'] == 1
    else:
        assert attempts[3:6] == [(0,2),(2,0),(0,1)]
        assert net.stats['confirmed_skips'] == 1


if __name__ == '__main__':
    runtime = os.add_dll_directory(str(Path.home()/'miniforge3/envs/cde1302-laptop/Library/bin'))
    dll = C.CDLL(str(Path('build/host.dll').resolve()))
    for case in ('missing','ack','silent'):
        trial(dll,case)
    print('Three forced handover tests passed')
