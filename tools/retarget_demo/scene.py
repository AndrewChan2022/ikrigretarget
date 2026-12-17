"""Convert joint samples to the two ellipsoid models used in the blog."""

import numpy as np


def unit(v):
    return v / np.linalg.norm(v)


def matrix(q):
    x, y, z, w = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def basis(up, right):
    z = unit(up)
    y = unit(np.cross(z, right))
    return np.array([np.cross(y, z), y, z])


Z = np.array([0.0, 0.0, 1.0])
X = np.array([1.0, 0.0, 0.0])
blue, orange, joint, pearl, glass, glow, rubber = range(7)


def build(idx, p, head_rotation, head_basis):
    objects = []
    hue = [blue, orange][idx]
    factor = [1.0, 0.90][idx]

    def oval(pos, axes, sizes, material):
        objects.append(np.r_[pos, axes.ravel(), sizes, material])

    def ball(pos, r, material):
        oval(pos, np.eye(3), [r] * 3, material)

    def limb(a, b, r, mat, start=0.0, end=1.0, width=1.0):
        mid = a + (b - a) * ((start + end) / 2)
        axis = b - a
        t = unit(axis)
        ref = Z if abs(t[2]) < 0.95 else X
        oval(
            mid,
            basis(axis, ref),
            [r * width, r, np.linalg.norm(axis) * (end - start) / 2],
            mat,
        )

    # Upper arm, elbow, wrist, middle finger, thigh, knee, ankle, toe for each side.
    left_side, right_side = [
        [(8, 9, 10, 21, 55, 56, 57, 58), (32, 33, 34, 45, 60, 61, 62, 63)],
        [(52, 66, 94, 107, 18, 23, 70, 71), (35, 38, 41, 55, 10, 13, 16, 17)],
    ][idx]
    neck, head, upper = [(4, 5, 3), (6, 9, 5)][idx]
    hip = (p[left_side[4]] + p[right_side[4]]) * 0.5
    shoulder = (p[left_side[0]] + p[right_side[0]]) * 0.5
    chest = shoulder * 0.55 + p[upper] * 0.45
    if idx:
        chest = shoulder * 0.76 + p[upper] * 0.24
    back = basis(p[neck] - p[upper], p[right_side[0]] - p[left_side[0]])
    hips = basis(p[1 if not idx else 2] - hip, p[right_side[4]] - p[left_side[4]])
    oval(hip * 0.55 + p[0] * 0.45, hips, [0.154, 0.109, 0.11], joint)
    oval(p[0], hips, [0.151, 0.11, 0.091], hue)
    limb(p[0], chest, 0.108 * factor, joint, -0.15, 1.18, 1.08)
    for k in range(1, 4):
        oval(
            p[0] + (chest - p[0]) * (k * 0.145),
            back,
            [0.118 * factor, 0.094 * factor, 0.052 * factor],
            rubber,
        )
    oval(
        chest - back[2] * 0.045,
        back,
        [0.177 * factor, 0.119 * factor, 0.177 * factor],
        hue,
    )
    oval(
        chest + back[1] * 0.029,
        back,
        [0.169 * factor, 0.109 * factor, 0.118 * factor],
        pearl,
    )
    oval(chest + back[1] * 0.135, back, [0.036, 0.008, 0.036], joint)
    oval(chest + back[1] * 0.142, back, [0.024, 0.006, 0.024], hue)
    limb(shoulder, p[head], 0.056, joint, -0.2, 1.35)
    axes = (head_rotation @ head_basis.T).T
    a, b, c = axes
    center = p[head] + c * 0.085 + b * 0.021
    size = 1.03 if idx else 1.0
    oval(center, axes, np.array([0.105, 0.107, 0.129]) * size, pearl)
    oval(center + b * 0.049, axes, np.array([0.107, 0.088, 0.087]) * size, glass)
    for sign in [-1, 1]:
        oval(
            center + b * 0.133 * size + a * 0.035 * sign,
            axes,
            [0.012, 0.007, 0.024],
            glow,
        )
        oval(center + a * 0.101 * sign * size, axes, [0.019, 0.049, 0.05], hue)
    for side in [left_side, right_side]:
        arm, elbow, wrist, finger, leg, knee, ankle, toe = p[list(side)]
        s = factor
        ball(arm, 0.070 * s, hue)
        limb(arm, elbow, 0.046 * s, joint, -0.13, 1.13)
        limb(arm, elbow, 0.059 * s, pearl, 0.065, 0.91)
        ball(elbow, 0.048 * s, joint)
        limb(elbow, wrist, 0.04 * s, joint, -0.09, 1.09)
        limb(elbow, wrist, 0.058 * s, hue, 0.06, 0.97)
        limb(elbow, wrist, 0.056 * s, pearl, 0.16, 0.96)
        ball(wrist, 0.040 * s, rubber)
        limb(wrist, finger, 0.045 * s, joint, -0.08, 1.15, 0.83)
        limb(wrist, finger, 0.046 * s, hue, 0.08, 0.67, 0.8)
        ball(leg, 0.076, joint)
        limb(leg, knee, 0.065 * s, joint, -0.06, 1.04)
        limb(leg, knee, 0.091 * s, pearl, -0.045, 0.93)
        limb(leg, knee, 0.079 * s, hue, 0.5, 0.957)
        ball(knee, 0.065 * s, joint)
        limb(knee, ankle, 0.047 * s, joint, -0.12, 1.15)
        limb(knee, ankle, 0.076 * s, hue, 0.03, 0.98)
        limb(knee, ankle, 0.070 * s, pearl, 0.12, 1.0)
        ball(ankle, 0.05, joint)
        forward = unit(toe - ankle)
        right = unit(np.cross(forward, unit(knee - ankle)))
        normal = unit(np.cross(right, forward))
        forward = unit(forward + 0.49 * normal)
        normal = unit(np.cross(right, forward))
        shoe = np.array([right, forward, normal])
        anchor = ankle * 0.33 + toe * 0.67 - normal * 0.005
        oval(anchor - normal * 0.031, shoe, [0.067, 0.147, 0.026], rubber)
        oval(anchor, shoe, [0.066, 0.143, 0.052], hue)
        oval(
            anchor + normal * 0.019 - forward * 0.04, shoe, [0.061, 0.090, 0.056], pearl
        )
    return np.asarray(objects, dtype=np.float32)


def export(name, rigs, poses, start):
    # Use the same neutral head alignment for both clips.
    z = unit(start[1][0, 87, :3] - start[1][0, 9, :3])
    initial = basis(z, start[1][0, 85, :3] - start[1][0, 86, :3])
    with open(name + ".bin", "wb") as stream:
        for i, head in enumerate((5, 9)):
            local = initial @ matrix(start[i][0, head, 3:])
            height = rigs[i][1][0, 3]
            for row in poses[i]:
                points = row[:, :3] / height
                objects = build(i, points, matrix(row[head, 3:]), local)
                if objects.shape != (61, 16) or not np.all(np.isfinite(objects)):
                    raise ValueError("Invalid scene geometry")
                objects.tofile(stream)
