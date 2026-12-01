"""Export the frozen V3 arrays to a Qt resource; no simulator connection.

Run with the workspace root as the optional argument. PCHIP slopes are exported
at the original knots, so the native Hermite evaluation is the same function.
"""
from pathlib import Path
import hashlib
import json
import struct
import sys
import zlib
import numpy as np
from scipy.interpolate import PchipInterpolator

HERE = Path(__file__).resolve().parent
ROOT = Path(sys.argv[1]) if len(sys.argv) > 1 else next(p for p in HERE.parents if (p/'Agent').is_dir())
SOURCE = ROOT/'outputs/rg_kinematic_fit_v3_20261110/motion_model.npz'
EXPECTED = 'a5360a2c1b8a160b00582104604d425b1f709e5bdd19616abf444d15103ae3b5'
if hashlib.sha256(SOURCE.read_bytes()).hexdigest() != EXPECTED:
    raise ValueError('Frozen model hash mismatch')
experiment = json.loads((ROOT/'outputs/rg_kinematic_fit_20261110/experiment.json').read_text(encoding='utf8'))
data = np.load(SOURCE, allow_pickle=False)
assert json.loads(str(data['options'])) == dict(representation='arc_clock', slope='pooled', cnt_interpolation='linear', q_speed='log')
payload = []
meta = dict(version=3, sha256=EXPECTED, grid=len(data['grid']), cnts=data['cnts'].tolist(),
            tool=experiment['tool']['frame'], user_frame=experiment['UF2']['frame'], windows=[])
for i, name in enumerate(data['ids']):
    clip = next(c for c in experiment['clips'] if c['id'] == name)
    window = dict(id=str(name), source_start=clip['source_start'], controls=clip['frames_UF2'], nodes=[])
    for j, cnt in enumerate(data['cnts']):
        speeds = data[f'{i}_{j}_speeds']; order = np.argsort(speeds)
        x = np.log(speeds[order]); q = data[f'{i}_{j}_q'][order]
        slopes = PchipInterpolator(x, q, axis=0).derivative()(x)
        window['nodes'].append(dict(speeds=np.exp(x).tolist()))
        payload.extend([np.asarray(q, dtype='<f8').tobytes(), np.asarray(slopes, dtype='<f8').tobytes()])
    meta['windows'].append(window)
header = json.dumps(meta, separators=(',', ':'), ensure_ascii=True).encode('utf8')
raw = b'RWSCNT3\0' + struct.pack('<I', len(header)) + header + b''.join(payload)
# qCompress wire format: big-endian uncompressed size, then a zlib stream.
target = HERE/'calibrated_cnt_v3.bin'
target.write_bytes(struct.pack('>I', len(raw)) + zlib.compress(raw, 9))
(HERE/'manifest.json').write_text(json.dumps(dict(model_sha256=EXPECTED,
    resource_sha256=hashlib.sha256(target.read_bytes()).hexdigest(), raw_bytes=len(raw),
    options=json.loads(str(data['options'])), windows=[w['id'] for w in meta['windows']],
    scope='Three fixed 17-pose ED windows; geometry only; no time calibration installed'), indent=2)+'\n', encoding='utf8')
print(json.dumps(dict(resource=str(target), compressed_bytes=target.stat().st_size, raw_bytes=len(raw))))
