"""Read global joint poses captured by the two demo rigs."""

import numpy as np


def load(file):
    with open(file + ".txt", encoding="utf8") as stream:
        frames, fps = map(int, stream.readline().split())
        rigs = []
        for expected in (65, 112):
            count = int(stream.readline())
            if count != expected:
                raise ValueError(f"Expected {expected} joints, found {count}")
            names = []
            rows = []
            for _ in range(count):
                name, parent, x, y, z = stream.readline().split()
                names.append(name)
                rows.append([float(parent), float(x), float(y), float(z)])
            rigs.append((names, np.array(rows)))
        data = np.loadtxt(stream).reshape(frames, sum(len(r[0]) for r in rigs), 7)
    if not np.isfinite(data).all() or fps <= 0:
        raise ValueError(f"Invalid data in {file}.txt")
    return frames, fps, rigs, np.split(data, [len(rigs[0][0])], axis=1)
