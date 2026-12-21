"""Check the local first-order approximation of the bundled ONNX policy."""
from pathlib import Path
import json
import numpy as np
import onnxruntime as ort

root = Path(__file__).resolve().parents[1]
options = ort.SessionOptions()
options.intra_op_num_threads = 1
session = ort.InferenceSession(str(root / 'checkpoints/policy_humanoid.onnx'),
                              sess_options=options, providers=['CPUExecutionProvider'])
key = session.get_inputs()[0].name

def policy(o):
    return session.run(None, {key: o.astype(np.float32)[None]})[0].reshape(-1)

# Zero command and joint offsets, gravity pointing downward, no previous action.
o = np.zeros(75, dtype=np.float32)
o[8] = -1
base = policy(o)
eps = 1e-3
jac = np.column_stack([(policy(o + eps * e) - policy(o - eps * e)) / (2 * eps)
                       for e in np.eye(75, dtype=np.float32)])
rng = np.random.default_rng(2026)
direction = rng.normal(size=75).astype(np.float32)
direction /= np.linalg.norm(direction)
errors = []
for size in (0.01, 0.005):
    delta = size * direction
    error = float(np.linalg.norm(policy(o + delta) - base - jac @ delta))
    assert np.isfinite(error), error
    errors.append(error)
assert errors[1] < errors[0], errors
print(json.dumps({'jacobian_shape': list(jac.shape), 'perturbations': [0.01, 0.005],
                  'linearization_errors': errors, 'seed': 2026}, indent=2))
print('PASS: local approximation only; not an equilibrium or stability test.')
