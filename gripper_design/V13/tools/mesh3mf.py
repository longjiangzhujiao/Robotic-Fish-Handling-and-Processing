"""Read a Bambu Studio / generic 3MF file (or an unzipped 3MF folder) into numpy meshes.

load(path) -> list of (object_id, V[n,3] mm, F[m,3]) in build-plate coordinates.
Bambu stores vertices scaled (1e6 or 1e3) and undoes it in the item/component transforms,
so both transforms are applied. 12-triangle boxes are Bambu "negative parts" (cut tools), ignore them.
"""
import io, zipfile, os
import numpy as np, xml.etree.ElementTree as ET

def _T(s):
    a = [float(x) for x in s.split()]
    m = np.eye(4); m[:3, :3] = np.array(a[:9]).reshape(3, 3).T; m[:3, 3] = a[9:]
    return m

def _open(path):
    """Return a function name -> bytes for the 3MF package."""
    if os.path.isdir(path):
        return lambda n: open(os.path.join(path, n), 'rb').read()
    z = zipfile.ZipFile(path)
    return lambda n: z.read(n)

def load(path):
    rd = _open(path)
    root = ET.parse(io.BytesIO(rd("3D/3dmodel.model"))).getroot(); n = root.tag.split('}')[0][1:]
    meshes = {}
    def take_meshes(r):
        nn = r.tag.split('}')[0][1:]
        for o in r.iter(f"{{{nn}}}object"):
            m = o.find(f"{{{nn}}}mesh")
            if m is None: continue
            vs = np.array([[float(v.get('x')), float(v.get('y')), float(v.get('z'))] for v in m.find(f"{{{nn}}}vertices")])
            fs = np.array([[int(t.get('v1')), int(t.get('v2')), int(t.get('v3'))] for t in m.find(f"{{{nn}}}triangles")])
            meshes[o.get('id')] = (vs, fs)
    take_meshes(root)
    try:
        take_meshes(ET.parse(io.BytesIO(rd("3D/Objects/object_1.model"))).getroot())
    except KeyError:
        pass
    comps = {}
    for o in root.iter(f"{{{n}}}object"):
        cs = [(c.get('objectid'), _T(c.get('transform') or "1 0 0 0 1 0 0 0 1 0 0 0")) for c in o.iter(f"{{{n}}}component")]
        comps[o.get('id')] = cs if cs else [(o.get('id'), np.eye(4))]
    parts = []
    for it in root.iter(f"{{{n}}}item"):
        ti = _T(it.get('transform') or "1 0 0 0 1 0 0 0 1 0 0 0")
        for oid, tc in comps[it.get('objectid')]:
            if oid not in meshes: continue
            vs, fs = meshes[oid]; M = ti @ tc
            vh = np.c_[vs, np.ones(len(vs))] @ M.T
            parts.append((oid, vh[:, :3], fs))
    return parts

def volume(V, F):
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    return abs(np.einsum('ij,ij->i', a, np.cross(b, c)).sum() / 6)

def body(path):
    """The printed part itself (largest mesh), skipping Bambu negative-part boxes."""
    return max(load(path), key=lambda p: len(p[2]))

if __name__ == "__main__":
    import sys
    for p in sys.argv[1:]:
        oid, V, F = body(p)
        mn, mx = V.min(0), V.max(0)
        print(f"{os.path.basename(p)}: tris={len(F)} size={np.round(mx-mn,1)} mm vol={volume(V,F)/1000:.0f} cm3")
