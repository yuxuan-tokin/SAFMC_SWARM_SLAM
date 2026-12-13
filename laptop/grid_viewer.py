"""Display a single drone's onboard group grid. No SLAM or fusion runs here."""
import argparse
import socket
import struct
import time

HEADER = struct.Struct("<IIIHHBBBB")
SIDE = 640
CHUNKS = 100


class Receiver:
    def __init__(self, drone, group=None):
        self.drone, self.group = drone, group
        self.session = self.revision = None
        self.parts = {}
        self.retired = set()

    def feed(self, data):
        if len(data) != HEADER.size + 1024:
            return
        magic, run, rev, i, total, drone, group, cm, _ = HEADER.unpack_from(data)
        if (magic != 0x31445247 or total != CHUNKS or i >= total or cm != 5
                or drone != self.drone or run in self.retired
                or (self.group is not None and group != self.group)):
            return
        if run != self.session:
            if self.session is not None:
                self.retired.add(self.session)
            self.session, self.revision = run, 0
            self.parts.clear()
        if rev <= self.revision:
            return
        parts = self.parts.setdefault(rev, {})
        parts[i] = data[HEADER.size:]
        if len(self.parts) > 3:
            del self.parts[min(self.parts)]
        if len(parts) == total:
            self.revision = rev
            self.parts = {k: v for k, v in self.parts.items() if k > rev}
            return group, rev, b"".join(parts[j] for j in range(total))


def main():
    import numpy as np
    import matplotlib.pyplot as plt
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--drone", type=int, required=True, choices=range(31))
    ap.add_argument("--group", type=int)
    args = ap.parse_args()
    receiver = Receiver(args.drone, args.group)
    fig, ax = plt.subplots()
    pic = ax.imshow(np.full((SIDE, SIDE), 205), cmap="gray", vmin=0, vmax=255,
                    origin="lower", extent=(-16, 16, -16, 16), interpolation="nearest")
    ax.set(xlabel="East (m)", ylabel="North (m)", title="Waiting for onboard grid")
    last = time.monotonic()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("", 5010))
        sock.settimeout(.03)
        while plt.fignum_exists(fig.number):
            try:
                frame = receiver.feed(sock.recv(2048))
            except socket.timeout:
                frame = None
            if frame:
                group, rev, data = frame
                packed = np.frombuffer(data, dtype=np.uint8)
                cells = ((packed[:, None] >> np.arange(0, 8, 2)) & 3).reshape(SIDE, SIDE)
                pic.set_data(np.array([205, 254, 0, 205], dtype=np.uint8)[cells])
                ax.set_title(f"Drone {args.drone} · Group {group} · Grid {rev}")
            if time.monotonic() - last > .05:
                plt.pause(.001)
                last = time.monotonic()


if __name__ == "__main__":
    main()
