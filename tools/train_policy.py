#!/usr/bin/env python3
"""
train_policy.py - distil the ReflexGate AI trajectory policy and export it as
an int8-quantized MLP C header (src/common/rg_mlp_weights.h).

What it does (reproducible, seed fixed, numpy only):
  1. Samples 2-DOF arm states across the workspace: joint angles, joint
     velocities, Cartesian target error, obstacle (human) distance and the
     requested grip force.
  2. Labels them with an "expert" smooth-motion policy: damped-least-squares
     resolved-rate control + joint damping + anticipatory slow-down near a
     human (speed & separation monitoring) + a grip-force schedule.
  3. Behaviour-clones it into an 8-48-48-3 tanh MLP (Adam, full numpy backprop).
  4. Post-training quantization: symmetric per-tensor int8 weights, int8
     activations (scale 1/127), float bias, int32 accumulate.
  5. Emits weights + golden test vectors so the C forward pass is verified
     bit-for-bit-ish in the host unit tests.

    python3 tools/train_policy.py            # rewrites src/common/rg_mlp_weights.h
"""
import os, sys, time
import numpy as np

L1, L2 = 0.40, 0.30
VMAX, GRIP_MAX = 1.5, 40.0
E_NORM, PROX_NORM = 0.30, 0.30
H = 48
rng = np.random.default_rng(20261201)

def fk(q1, q2):
    return (L1*np.cos(q1) + L2*np.cos(q1+q2), L1*np.sin(q1) + L2*np.sin(q1+q2))

def features(q1, q2, dq1, dq2, ex, ey, d, grip):
    f = np.stack([q1/np.pi, q2/np.pi, dq1/VMAX, dq2/VMAX, ex/E_NORM, ey/E_NORM,
                  np.clip(d/PROX_NORM, 0, 1)*2-1, grip/GRIP_MAX*2-1], axis=1)
    return np.clip(f, -1, 1).astype(np.float32)

def expert(q1, q2, dq1, dq2, ex, ey, d, grip):
    s1, c1 = np.sin(q1), np.cos(q1); s12, c12 = np.sin(q1+q2), np.cos(q1+q2)
    a = -L1*s1 - L2*s12; b = -L2*s12; c = L1*c1 + L2*c12; dd = L2*c12
    lam2 = 0.04**2; K = 8.0
    # v = J^T (J J^T + lam^2 I)^-1 (K e)
    m00 = a*a + b*b + lam2; m01 = a*c + b*dd; m11 = c*c + dd*dd + lam2
    det = m00*m11 - m01*m01
    ux = K*ex; uy = K*ey
    wx = ( m11*ux - m01*uy)/det; wy = (-m01*ux + m00*uy)/det
    v1 = a*wx + c*wy - 0.15*dq1
    v2 = b*wx + dd*wy - 0.15*dq2
    s = np.clip((d - 0.05)/(0.20 - 0.05), 0, 1)          # slow down near a human
    v1 *= s; v2 *= s
    n = np.maximum(np.maximum(np.abs(v1), np.abs(v2))/1.2, 1.0)   # keep direction
    v1 /= n; v2 /= n
    en = np.sqrt(ex*ex + ey*ey)
    g = grip*(0.4 + 0.6*np.exp(-(en/0.03)**2))            # close firmly on arrival
    return np.stack([v1/VMAX, v2/VMAX, g/GRIP_MAX*2-1], axis=1).astype(np.float32)

def sample(n):
    q1 = rng.uniform(-1.6, 1.6, n); q2 = rng.uniform(0.25, 2.4, n)
    dq1 = rng.uniform(-1.5, 1.5, n); dq2 = rng.uniform(-1.5, 1.5, n)
    r = 0.3*np.sqrt(rng.uniform(0, 1, n)); th = rng.uniform(-np.pi, np.pi, n)
    ex = r*np.cos(th); ey = r*np.sin(th)
    d = np.where(rng.uniform(0, 1, n) < 0.5, rng.uniform(0, 0.3, n), rng.uniform(0.3, 1.0, n))
    grip = rng.uniform(0, GRIP_MAX, n)
    args = (q1, q2, dq1, dq2, ex, ey, d, grip)
    return features(*args), expert(*args)

def init(fan_in, fan_out):
    return (rng.standard_normal((fan_out, fan_in))*np.sqrt(1.0/fan_in)).astype(np.float32), np.zeros(fan_out, np.float32)

def forward(P, X):
    W1,b1,W2,b2,W3,b3 = P
    z1 = X@W1.T + b1; h1 = np.tanh(z1)
    z2 = h1@W2.T + b2; h2 = np.tanh(z2)
    return h1, h2, h2@W3.T + b3

def train(X, Y, steps=24000, bs=2048, lr=3e-3):
    P = list(init(8, H) + init(H, H) + init(H, 3))
    m = [np.zeros_like(p) for p in P]; v = [np.zeros_like(p) for p in P]
    b1_, b2_, eps = 0.9, 0.999, 1e-8
    for t in range(1, steps+1):
        idx = rng.integers(0, len(X), bs); x = X[idx]; y = Y[idx]
        W1,b1,W2,b2,W3,b3 = P
        h1, h2, out = forward(P, x)
        g = 2*(out - y)/bs
        gW3 = g.T@h2; gb3 = g.sum(0)
        d2 = (g@W3)*(1-h2*h2); gW2 = d2.T@h1; gb2 = d2.sum(0)
        d1 = (d2@W2)*(1-h1*h1); gW1 = d1.T@x;  gb1 = d1.sum(0)
        grads = [gW1,gb1,gW2,gb2,gW3,gb3]
        lr_t = lr*(0.5*(1+np.cos(np.pi*t/steps)))+1e-5
        for i,(p,gr) in enumerate(zip(P, grads)):
            m[i] = b1_*m[i] + (1-b1_)*gr; v[i] = b2_*v[i] + (1-b2_)*gr*gr
            mh = m[i]/(1-b1_**t); vh = v[i]/(1-b2_**t)
            P[i] = (p - lr_t*mh/(np.sqrt(vh)+eps)).astype(np.float32)
        if t % 4000 == 0:
            print(f"  step {t:5d}  batch mse {np.mean((out-y)**2):.6f}", file=sys.stderr)
    return P

def quantize(P):
    Q = []
    for W, b in ((P[0],P[1]),(P[2],P[3]),(P[4],P[5])):
        s = float(np.max(np.abs(W)))/127.0
        Wq = np.clip(np.round(W/s), -127, 127).astype(np.int8)
        Q.append((Wq, np.float32(s), b.astype(np.float32)))
    return Q

def qact(x):   # mirrors rg_mlp.c: (int)floorf(x*127 + 0.5) clamped to [-127,127]
    return np.clip(np.floor(x.astype(np.float32)*np.float32(127)+np.float32(0.5)), -127, 127).astype(np.int32)

def qforward(Q, X):
    a = qact(X)
    for li,(Wq, s, b) in enumerate(Q):
        acc = a@Wq.astype(np.int32).T
        z = (acc.astype(np.float32)*np.float32(s*(1.0/127.0)) + b).astype(np.float32)
        if li < 2: a = qact(np.tanh(z).astype(np.float32))
        else: return z

def c_arr(name, arr, ctype, per=16, fmt=None):
    flat = arr.flatten(); out = [f"static const {ctype} {name}[{len(flat)}] = {{"]
    for i in range(0, len(flat), per):
        chunk = flat[i:i+per]
        out.append("    " + ", ".join((fmt or "{}").format(x) for x in chunk) + ",")
    out.append("};"); return "\n".join(out)

def main():
    t0 = time.time()
    X, Y = sample(200000); Xv, Yv = sample(20000)
    print("training 8-48-48-3 tanh MLP (behaviour cloning)...", file=sys.stderr)
    P = train(X, Y)
    fmse = float(np.mean((forward(P, Xv)[2]-Yv)**2))
    Q = quantize(P)
    qmse = float(np.mean((qforward(Q, Xv)-Yv)**2))
    print(f"validation mse float={fmse:.6f} int8={qmse:.6f} ({time.time()-t0:.1f}s)", file=sys.stderr)
    G = Xv[:8]; Gout = qforward(Q, G)
    here = os.path.dirname(os.path.abspath(__file__))
    path = os.path.join(here, "..", "src", "common", "rg_mlp_weights.h")
    f6 = "{:.8e}f"
    with open(path, "w") as f:
        f.write("/* AUTO-GENERATED by tools/train_policy.py - do not edit by hand.\n"
                " * ReflexGate AI trajectory policy: 8-48-48-3 MLP, tanh hidden, linear out.\n"
                " * Behaviour-cloned from a DLS resolved-rate + human-aware slow-down expert,\n"
                " * then post-training quantized: int8 weights (per-tensor scale), int8\n"
                f" * activations (1/127), float bias, int32 accumulate.\n"
                f" * Validation MSE (normalized outputs): float {fmse:.6f}, int8 {qmse:.6f}\n"
                f" * Params: {sum(p.size for p in P)}  int8 weight bytes: {sum(q[0].size for q in Q)}\n */\n")
        f.write("#ifndef RG_MLP_WEIGHTS_H\n#define RG_MLP_WEIGHTS_H\n#include <stdint.h>\n\n")
        f.write(f"#define RG_MLP_IN  8\n#define RG_MLP_H   {H}\n#define RG_MLP_OUT 3\n")
        f.write(f"#define RG_MLP_VAL_MSE_FLOAT {fmse:.6f}f\n#define RG_MLP_VAL_MSE_INT8  {qmse:.6f}f\n")
        f.write(f"#define RG_FEAT_E_NORM    {E_NORM:.2f}f\n#define RG_FEAT_PROX_NORM {PROX_NORM:.2f}f\n\n")
        for i,(Wq,s,b) in enumerate(Q, 1):
            f.write(c_arr(f"rg_mlp_w{i}", Wq, "int8_t", 16) + "\n")
            f.write(f"static const float rg_mlp_s{i} = {f6.format(s)};\n")
            f.write(c_arr(f"rg_mlp_b{i}", b, "float", 4, f6) + "\n\n")
        f.write("/* golden vectors: features -> expected int8 forward output (unit tests) */\n")
        f.write(f"#define RG_MLP_N_GOLDEN {len(G)}\n")
        f.write(c_arr("rg_mlp_golden_in", G, "float", 4, f6) + "\n")
        f.write(c_arr("rg_mlp_golden_out", Gout, "float", 3, f6) + "\n")
        f.write("\n#endif /* RG_MLP_WEIGHTS_H */\n")
    print("wrote", os.path.normpath(path), file=sys.stderr)

if __name__ == "__main__":
    main()
