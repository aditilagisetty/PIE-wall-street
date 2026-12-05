"""Make a web-sized copy of an Onshape assembly .glb.

Keeps only the parts whose occurrence name matches KEEP, bakes each part's
node transform, merges all of a part's primitives into one, simplifies it by
vertex clustering (cell size EPS metres), drops normals/uvs (the page
recomputes normals) and writes a small .glb with one node per part.

usage (needs numpy):
  python tools/slim_glb.py media/model/Motor_3115.glb media/model/parts/motor-3115.glb
"""
import json, struct, sys, re
import numpy as np

KEEP = re.compile(r'Base_Mount|Shaft|Stator_Core|Stator_Ring|Bell_Housing|Bell_Cap', re.I)
EPS = 0.0003

src, dst = sys.argv[1], sys.argv[2]
raw = open(src, 'rb').read()
jlen = struct.unpack('<I', raw[12:16])[0]
g = json.loads(raw[20:20 + jlen])
bin_off = 20 + jlen + 8
binbuf = raw[bin_off:]

COMP = {5126: (np.float32, 4), 5125: (np.uint32, 4), 5123: (np.uint16, 2), 5121: (np.uint8, 1)}
NCOMP = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}

def read_acc(i):
    a = g['accessors'][i]
    bv = g['bufferViews'][a['bufferView']]
    dt, size = COMP[a['componentType']]
    n = NCOMP[a['type']]
    start = bv.get('byteOffset', 0) + a.get('byteOffset', 0)
    stride = bv.get('byteStride', 0) or size * n
    if stride == size * n:
        arr = np.frombuffer(binbuf, dtype=dt, count=a['count'] * n, offset=start).reshape(a['count'], n)
    else:
        arr = np.stack([np.frombuffer(binbuf, dtype=dt, count=n, offset=start + k * stride) for k in range(a['count'])])
    return arr

def node_matrix(nd):
    if 'matrix' in nd:
        return np.array(nd['matrix'], dtype=np.float64).reshape(4, 4).T
    m = np.eye(4)
    if 'scale' in nd: m = np.diag(list(nd['scale']) + [1]) @ m
    if 'rotation' in nd:
        x, y, z, w = nd['rotation']
        r = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                      [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                      [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
        rm = np.eye(4); rm[:3, :3] = r; m = rm @ m
    if 'translation' in nd:
        t = np.eye(4); t[:3, 3] = nd['translation']; m = t @ m
    return m

parts = {}   # name -> {'pos': [...], 'idx': [...], 'mat': material index}
def walk(i, parent_m, part):
    nd = g['nodes'][i]
    m = parent_m @ node_matrix(nd)
    name = nd.get('name', '')
    mm = re.match(r'occurrence of (.+)', name)
    if mm: part = mm.group(1)
    if 'mesh' in nd and part and KEEP.search(part):
        rec = parts.setdefault(part, {'pos': [], 'idx': [], 'n': 0, 'mat': None})
        for prim in g['meshes'][nd['mesh']]['primitives']:
            p = read_acc(prim['attributes']['POSITION']).astype(np.float64)
            p = (np.c_[p, np.ones(len(p))] @ m.T)[:, :3]
            idx = read_acc(prim['indices']).reshape(-1).astype(np.int64) if 'indices' in prim else np.arange(len(p))
            rec['pos'].append(p); rec['idx'].append(idx + rec['n']); rec['n'] += len(p)
            if rec['mat'] is None and 'material' in prim: rec['mat'] = prim['material']
    for c in nd.get('children', []):
        walk(c, m, part)
for r in g['scenes'][g.get('scene', 0)]['nodes']:
    walk(r, np.eye(4), None)

out_bin = bytearray()
views, accs, meshes, nodes, mats, mat_map = [], [], [], [], [], {}
def add_view(data, target):
    while len(out_bin) % 4: out_bin.append(0)
    views.append({'buffer': 0, 'byteOffset': len(out_bin), 'byteLength': len(data), 'target': target})
    out_bin.extend(data)
    return len(views) - 1

total_before = total_after = 0
for name, rec in parts.items():
    P = np.concatenate(rec['pos']); I = np.concatenate(rec['idx']).reshape(-1, 3)
    total_before += len(I)
    cells = np.floor(P / EPS).astype(np.int64)
    _, inv, counts = np.unique(cells, axis=0, return_inverse=True, return_counts=True)
    inv = inv.reshape(-1)
    newP = np.zeros((len(counts), 3)); np.add.at(newP, inv, P); newP /= counts[:, None]
    T = inv[I]
    T = T[(T[:, 0] != T[:, 1]) & (T[:, 1] != T[:, 2]) & (T[:, 0] != T[:, 2])]
    T = np.unique(np.sort(T, axis=1), axis=0, return_index=True)[1]
    T = inv[I][(inv[I][:, 0] != inv[I][:, 1]) & (inv[I][:, 1] != inv[I][:, 2]) & (inv[I][:, 0] != inv[I][:, 2])]
    # drop duplicate triangles but keep winding
    key = np.sort(T, axis=1)
    _, first = np.unique(key, axis=0, return_index=True)
    T = T[np.sort(first)]
    used = np.unique(T)
    remap = -np.ones(len(newP), dtype=np.int64); remap[used] = np.arange(len(used))
    V = newP[used].astype(np.float32); T = remap[T].astype(np.uint32)
    total_after += len(T)
    pv = add_view(V.tobytes(), 34962)
    accs.append({'bufferView': pv, 'componentType': 5126, 'count': len(V), 'type': 'VEC3',
                 'min': V.min(0).tolist(), 'max': V.max(0).tolist()})
    pa = len(accs) - 1
    iv = add_view(T.reshape(-1).tobytes(), 34963)
    accs.append({'bufferView': iv, 'componentType': 5125, 'count': int(T.size), 'type': 'SCALAR'})
    ia = len(accs) - 1
    prim = {'attributes': {'POSITION': pa}, 'indices': ia}
    if rec['mat'] is not None:
        if rec['mat'] not in mat_map:
            mat_map[rec['mat']] = len(mats); mats.append(g['materials'][rec['mat']])
        prim['material'] = mat_map[rec['mat']]
    meshes.append({'name': name, 'primitives': [prim]})
    nodes.append({'name': name, 'mesh': len(meshes) - 1})
    print(f'{name:16s} {len(I):8d} -> {len(T):7d} tris')

nodes.append({'name': 'Motor_3115', 'children': list(range(len(nodes)))})
while len(out_bin) % 4: out_bin.append(0)
doc = {'asset': {'version': '2.0', 'generator': 'slim_glb.py (from Onshape Motor_3115.glb)'},
       'scene': 0, 'scenes': [{'nodes': [len(nodes) - 1]}], 'nodes': nodes, 'meshes': meshes,
       'materials': mats, 'accessors': accs, 'bufferViews': views, 'buffers': [{'byteLength': len(out_bin)}]}
js = json.dumps(doc, separators=(',', ':')).encode()
while len(js) % 4: js += b' '
glb = struct.pack('<III', 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(out_bin))
glb += struct.pack('<II', len(js), 0x4E4F534A) + js + struct.pack('<II', len(out_bin), 0x004E4942) + bytes(out_bin)
open(dst, 'wb').write(glb)
print(f'total {total_before} -> {total_after} tris, {len(glb)/1e6:.2f} MB')
