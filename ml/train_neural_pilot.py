"""
Trains the neural pilot by imitation learning (DAgger).

Teacher: Dijkstra with the complete map. Student: a small neural network that only knows what the
drone's scanner has seen so far. The student flies, the teacher says what it would have done at every
step, and the student is retrained on everything collected. Network and optimiser are plain numpy.

    pip install numpy numba
    python train_neural_pilot.py
"""
import json, math, os, sys, time
import numpy as np
sys.path.append(os.path.dirname(os.path.abspath(__file__)))
from environment import *

HIDDEN = 128
ROUNDS, FLIGHTS = 9, 1200
HERE = os.path.dirname(os.path.abspath(__file__))


class Network:
    """67 inputs, two tanh layers of 128, 2 outputs: the direction to fly, relative to the goal."""

    def __init__(self, rng):
        sizes = [INPUTS, HIDDEN, HIDDEN, 2]
        self.p = []
        for a, b in zip(sizes, sizes[1:]):
            self.p += [rng.normal(0, math.sqrt(1 / a), (b, a)), np.zeros(b)]
        self.m = [np.zeros_like(q) for q in self.p]
        self.v = [np.zeros_like(q) for q in self.p]
        self.t = 0

    def predict(self, X):
        W1, b1, W2, b2, W3, b3 = self.p
        return np.tanh(np.tanh(X @ W1.T + b1) @ W2.T + b2) @ W3.T + b3

    def step(self, X, Y, lr):
        W1, b1, W2, b2, W3, b3 = self.p
        h1 = np.tanh(X @ W1.T + b1)
        h2 = np.tanh(h1 @ W2.T + b2)
        e = h2 @ W3.T + b3 - Y
        g = 2 * e / len(X)
        d2 = (g @ W3) * (1 - h2 ** 2)
        d1 = (d2 @ W2) * (1 - h1 ** 2)
        grads = [d1.T @ X, d1.sum(0), d2.T @ h1, d2.sum(0), g.T @ h2, g.sum(0)]
        self.t += 1
        for q, m, v, gr in zip(self.p, self.m, self.v, grads):     # Adam
            m += .1 * (gr - m); v += .001 * (gr * gr - v)
            q -= lr * (m / (1 - .9 ** self.t)) / (np.sqrt(v / (1 - .999 ** self.t)) + 1e-8)
        return float((e ** 2).sum(1).mean())


def tasks(rng, count, per_arena=4):
    """
    (arena, teacher field, start, goal, yaw, step at which an obstacle drops) for random flights. Flights that even the teacher cannot
    finish with the safety layer on (gaps narrower than the drone needs) are left out.
    """
    X, Y, none = np.zeros((MAX_STEPS, INPUTS)), np.zeros((MAX_STEPS, 2)), Network(rng).p
    while count > 0:
        grid, pads = random_arena(rng)
        for _ in range(per_arena):
            a, b = rng.choice(6, 2, replace=False)
            (sx, sy), (gx, gy) = pads[a], pads[b]
            field = cost_to_go(grid, cell(gx), cell(gy))
            if not np.isfinite(field[cell(sy), cell(sx)]): continue
            flight = (grid, field, sx, sy, gx, gy, rng.uniform(-np.pi, np.pi), int(rng.integers(8, 30)) if rng.random() < .7 else -1)
            if not fly(*flight, 1, 0.0, 0.0, 1, *none, X, Y)[0]: continue
            yield flight
            count -= 1
            if count == 0: return


def evaluate(flights, net, mode):
    X, Y = np.zeros((MAX_STEPS, INPUTS)), np.zeros((MAX_STEPS, 2))
    r = np.array([fly(*f, mode, 0.0, 0.0, 1, *net.p, X, Y) for f in flights], dtype=float)
    ok = r[:, 0] == 1
    return ok, r[:, 2], 100 * r[:, 3].sum() / r[:, 1].sum()


def main():
    rng = np.random.default_rng(7)
    net = Network(rng)
    print("parameters:", sum(q.size for q in net.p))
    validation = list(tasks(np.random.default_rng(1001), 200))
    test = list(tasks(np.random.default_rng(2002), 500))
    DX, DY, history, best = [], [], [], (0, None, 0, 0)
    for k in range(ROUNDS):
        began = time.time()
        beta = 1.0 if k == 0 else 0.5 ** k
        X, Y = np.zeros((MAX_STEPS, INPUTS)), np.zeros((MAX_STEPS, 2))
        for i, f in enumerate(tasks(rng, FLIGHTS)):
            _, steps, _, _ = fly(*f, 0, beta, 0.25 if i % 2 else 0.0, int(rng.integers(1 << 31)), *net.p, X, Y)
            DX.append(X[:steps].astype(np.float32)); DY.append(Y[:steps].astype(np.float32))
        AX, AY = np.concatenate(DX), np.concatenate(DY)
        batches = 7000 if k < ROUNDS - 1 else 35000
        for j in range(batches):
            idx = rng.integers(0, len(AX), 256)
            loss = net.step(AX[idx], AY[idx], (1e-3 if k < ROUNDS - 1 else 8e-4) * (1 - .95 * j / batches))
        ok, _, _ = evaluate(validation, net, 0)
        history.append({"round": k + 1, "samples": len(AX), "loss": round(loss, 4), "validation_success": float(ok.mean())})
        if ok.mean() >= best[0]: best = (ok.mean(), [q.copy() for q in net.p], k + 1, len(AX))
        print(history[-1], f"{time.time() - began:.0f}s", flush=True)
    net.p = best[1]

    results = {"parameters": int(sum(q.size for q in net.p)), "training_samples": best[3], "selected_round": best[2], "test_flights": len(test), "history": history}
    teacher_ok, teacher_m, teacher_over = evaluate(test, net, 1)
    for name, mode in (("teacher", 1), ("neural", 0), ("straight_line", 2)):
        ok, metres, over = evaluate(test, net, mode)
        both = ok & teacher_ok
        results[name] = {"success": float(ok.mean()), "path_length_vs_teacher": float((metres[both] / teacher_m[both]).mean()), "percent_of_steps_over_obstacles": over}
    print(json.dumps(results, indent=1))
    json.dump(results, open(os.path.join(HERE, "results.json"), "w"), indent=1)

    X = np.concatenate(DX)[rng.integers(0, len(AX), 5)].astype(np.float64)
    model = {"inputs": INPUTS, "hidden": HIDDEN,
             "weights": [np.round(q, 5).ravel().tolist() for q in net.p]}
    json.dump(model, open(os.path.join(HERE, "..", "src", "sim", "ml", "neural-pilot.json"), "w"), separators=(",", ":"))
    json.dump({"inputs": X.tolist(), "outputs": net.predict(X).tolist()}, open(os.path.join(HERE, "..", "tests", "neural-fixture.json"), "w"))


if __name__ == "__main__":
    main()
