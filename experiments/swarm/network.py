"""Simulated radio events in milliseconds, independent of measurement RNG."""
from collections import Counter
import ctypes as C
import math
import random


def probability(metres):
    return min(.85, .01 + .001 * metres**2)


class Turn(C.Structure):
    _fields_ = [(key,C.c_uint32) for key in
                ('generation','round','received','forwarded','holding')]


class Network:
    def __init__(self, libs, tracks, seed, lossy):
        self.libs = libs
        self.tracks = tracks
        self.lossy = lossy
        self.rng = random.Random(seed + 7000)
        self.stats = Counter()
        self.pairs = [(i,j) for i in range(3) for j in range(3) if i != j]
        self.seen = {}
        self.scan = Counter()
        self.pose = Counter()
        self.received = set()
        self.now = self.poll = self.count = self.revision = 0
        self.states = [Turn(1,0,0,0,int(i==0)) for i in range(3)]
        for lib in libs:
            for name in ('peer_accept','peer_verify','peer_sync'):
                getattr(lib,name).restype = C.c_bool
        self.events = self.turns()

    def send(self, i, j, kind):
        frame = min(self.now*24//1000, self.tracks.shape[1]-1)
        d = math.dist(self.tracks[i,frame], self.tracks[j,frame])
        band = 'near' if d < 5 else 'mid' if d < 10 else 'far'
        lost = self.lossy and self.rng.random() < probability(d)
        for key in ('total', kind, band):
            self.stats[key+'_sent'] += 1
            self.stats[key+'_lost'] += int(lost)
        return not lost

    def online(self, i, j):
        return self.now - self.seen.get((i,j), -3500) < 3500

    def advance(self, deadline, count):
        # Resume pending retries only when simulated time reaches them.
        while min(self.now,self.poll) < deadline:
            if self.poll <= self.now:
                resume = self.now
                self.now = self.poll
                for i,j in self.pairs:
                    if not self.send(i,j,'query'):
                        continue
                    self.libs[j].peer_sync(C.byref(self.states[j]),self.states[i].generation)
                    if self.send(j,i,'reply'):
                        self.libs[i].peer_sync(C.byref(self.states[i]),self.states[j].generation)
                        self.seen[i,j] = self.now
                self.poll += 1000
                self.now = resume
            else:
                self.now += next(self.events)
        self.count = count

    def deliver(self, i, j, kind):
        received = False
        for attempt in range(3):
            self.stats['retries'] += int(attempt > 0)
            if self.send(i,j,kind):
                if kind == 'token':
                    t = self.states[i]
                    if not self.libs[j].peer_accept(C.byref(self.states[j]),t.generation,t.round,int(j==0)):
                        yield 45
                        continue
                received = True
                if self.send(j,i,'ack'):
                    yield 2
                    return True, True
            yield 45
        return received, False

    def publish(self, i, j, update):
        pair = (i,j)
        k = self.pose[pair] if update else self.scan[pair]
        record = C.create_string_buffer(1436)
        self.libs[i].export_node(k,record)
        self.revision += 1
        chunks = 1 if update else 2
        for part in range(chunks):
            got, ack = yield from self.deliver(i,j,'pose' if update else 'scan')
            if got and part == chunks-1:
                if not self.libs[j].receive(i,k,self.revision,record,update):
                    raise RuntimeError('Rejected peer record')
                self.received.add((i,j,k))
            if not ack:
                return
        if update:
            self.pose[pair] = (k+1) % self.scan[pair]
        else:
            self.scan[pair] += 1

    def turns(self):
        owner = 0
        last = [0]*3
        while True:
            if self.now < last[owner]+100:
                yield last[owner]+100-self.now
            state = self.states[owner]
            assert state.holding
            if owner == 0:
                state.round += 1
            for j in range(3):
                if j == owner:
                    continue
                if not self.online(owner,j):
                    self.stats['offline_skips'] += 1
                    continue
                if self.scan[owner,j] < self.count:
                    yield from self.publish(owner,j,False)
                if self.scan[owner,j]:
                    yield from self.publish(owner,j,True)
            last[owner] = self.now
            state.holding = 0
            for dest in [*range(owner+1,3),0]:
                if dest == owner:
                    state.holding = 1
                    break
                if not self.online(owner,dest):
                    continue
                got,ack = yield from self.deliver(owner,dest,'token')
                if not ack:
                    self.stats['token_ack_timeouts' if got else 'failed_token_transfers'] += 1
                    self.stats['verification_queries'] += 1
                    answer = None
                    if self.send(owner,dest,'query'):
                        target = self.states[dest]
                        accepted = (self.libs[dest].peer_verify(C.byref(target),state.generation,state.round)
                                    if dest else target.received == state.round)
                        if self.send(dest,owner,'reply'):
                            self.seen[owner,dest] = self.now
                            answer = accepted
                    yield 2 if answer is not None else 45
                    if answer is False:
                        self.stats['confirmed_negative'] += 1
                        if dest:
                            self.stats['confirmed_skips'] += 1
                        continue
                    if answer is None:
                        self.stats['unanswered'] += 1
                        # No new grant. A recipient that already accepted can proceed.
                        if not got:
                            break
                    else:
                        self.stats['confirmed_received'] += 1
                        state.forwarded = state.round
                else:
                    state.forwarded = state.round
                owner = dest
                break
            if not self.states[owner].holding:
                yield max(1,last[0]+6401-self.now)
                self.stats['recoveries'] += 1
                owner = 0
                leader = self.states[0]
                self.libs[0].peer_sync(C.byref(leader),leader.generation+1)
                leader.holding = 1
