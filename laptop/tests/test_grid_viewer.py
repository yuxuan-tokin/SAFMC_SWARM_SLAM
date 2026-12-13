import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from grid_viewer import HEADER, Receiver, CHUNKS


def packet(i, run=10, revision=1, drone=7, group=2):
    return HEADER.pack(0x31445247,run,revision,i,CHUNKS,drone,group,5,0)+bytes([i])*1024


def test_reordering_loss_group_filter_and_restart():
    rx=Receiver(7,2)
    for i in range(CHUNKS-1,0,-1):
        assert rx.feed(packet(i)) is None
    for bad in (packet(0,group=1),packet(0,drone=8),packet(0)[:-1],packet(5)):
        assert rx.feed(bad) is None
    assert rx.feed(packet(0))==(2,1,b"".join(bytes([i])*1024 for i in range(CHUNKS)))
    assert rx.feed(packet(0)) is None
    rx.feed(packet(0,run=11))
    rx.feed(packet(0,run=10,revision=2))
    assert rx.session==11
