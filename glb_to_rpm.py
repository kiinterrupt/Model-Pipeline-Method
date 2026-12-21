#!/usr/bin/env python3
"""Convert a rigged glTF-binary (.glb) into the RPM1 container the cheat loads.

Doing this offline keeps a JSON parser and glTF's accessor/bufferView
indirection out of the cheat.  The runtime loader stays the one already tested
against a real asset.

Handedness: glTF is right-handed (+Z toward the viewer), Unity/Rust are
left-handed (+Z away).  Everything is converted by negating Z --
    vertices/normals   p' = (x, y, -z)
    matrices           M' = S M S,  S = diag(1, 1, -1, 1)
Matrices are converted rather than quaternions because S M S is exact, while
the quaternion equivalent has two plausible sign conventions and only one is
correct.  Skipping the conversion mirrors the model: the left hand ends up on
the right arm and every bone is driven by its opposite number.

Usage:
    python glb_to_rpm.py input.glb output.rpm
"""
import json
import struct
import sys
from pathlib import Path

COMP = {5120: ("b", 1), 5121: ("B", 1), 5122: ("h", 2),
        5123: ("H", 2), 5125: ("I", 4), 5126: ("f", 4)}
NCOMP = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}


def read_glb(path):
    d = Path(path).read_bytes()
    if d[:4] != b"glTF":
        raise SystemExit("not a .glb (missing glTF magic)")
    ver, _ = struct.unpack_from("<II", d, 4)
    if ver != 2:
        raise SystemExit(f"glTF version {ver} unsupported (need 2)")
    o, js, bin_ = 12, None, b""
    while o < len(d):
        clen, ctype = struct.unpack_from("<I4s", d, o)
        o += 8
        chunk = d[o:o + clen]
        if ctype == b"JSON":
            js = json.loads(chunk.decode("utf-8"))
        elif ctype[:3] == b"BIN":
            bin_ = chunk
        o += clen + ((4 - clen % 4) % 4)
    if js is None:
        raise SystemExit("no JSON chunk")
    return js, bin_


def accessor(J, blob, idx):
    """Read accessor `idx` as a list of tuples, honouring byteStride."""
    a = J["accessors"][idx]
    if "sparse" in a:
        raise SystemExit("sparse accessors unsupported")
    fmt, size = COMP[a["componentType"]]
    n = NCOMP[a["type"]]
    bv = J["bufferViews"][a["bufferView"]]
    base = bv.get("byteOffset", 0) + a.get("byteOffset", 0)
    stride = bv.get("byteStride") or (size * n)
    out = []
    for i in range(a["count"]):
        out.append(struct.unpack_from("<%d%s" % (n, fmt), blob, base + i * stride))
    return out


def trs_matrix(t, r, s):
    """Column-major 4x4 from translation / quaternion / scale (glTF order)."""
    x, y, z, w = r
    m = [
        (1 - 2 * (y * y + z * z)) * s[0], (2 * (x * y - z * w)) * s[1], (2 * (x * z + y * w)) * s[2], t[0],
        (2 * (x * y + z * w)) * s[0], (1 - 2 * (x * x + z * z)) * s[1], (2 * (y * z - x * w)) * s[2], t[1],
        (2 * (x * z - y * w)) * s[0], (2 * (y * z + x * w)) * s[1], (1 - 2 * (x * x + y * y)) * s[2], t[2],
        0.0, 0.0, 0.0, 1.0,
    ]
    return m


def flip_z(m):
    """M' = S M S with S = diag(1,1,-1,1): negate where exactly one index is 2.

    The condition is symmetric in i/j, so this is correct whether the flat array
    is read row-major or column-major.
    """
    out = list(m)
    for i in range(4):
        for j in range(4):
            if (i == 2) != (j == 2):
                out[i * 4 + j] = -out[i * 4 + j]
    return out


def to_disk_layout(f):
    """Transpose into the layout the runtime loader expects.

    glTF stores matrices column-major, which read as a flat row-major array puts
    the translation in the BOTTOM ROW -- already the row-vector form the renderer
    uses.  The .rpm container instead holds the translation in the 4th COLUMN,
    and BuildBind transposes on load to reach row-vector.  Feeding glTF data in
    unchanged means that transpose moves the translation into a slot row-vector
    math never reads, so every bone silently loses its translation and the mesh
    smears across the screen.

    Transposing here keeps ONE convention on disk, so the loader stays uniform.
    """
    return [f[j * 4 + i] for i in range(4) for j in range(4)]


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    src, dst = sys.argv[1], sys.argv[2]
    J, blob = read_glb(src)

    if not J.get("skins"):
        raise SystemExit("model has no skin -- it is not rigged, nothing to drive")
    skin = J["skins"][0]
    joints = skin["joints"]
    nodes = J["nodes"]

    # node index -> joint index, so parents can be expressed in joint space
    j_of_node = {nd: i for i, nd in enumerate(joints)}
    parent_of_node = {}
    for ni, nd in enumerate(nodes):
        for c in nd.get("children", []):
            parent_of_node[c] = ni

    # Joints must be written parent-before-child; the loader enforces it and the
    # bind walk depends on it.  glTF does not guarantee that ordering.
    order, seen = [], set()

    def emit(j):
        if j in seen:
            return
        seen.add(j)
        p = parent_of_node.get(joints[j])
        if p is not None and p in j_of_node:
            emit(j_of_node[p])
        order.append(j)

    for j in range(len(joints)):
        emit(j)
    remap = {old: new for new, old in enumerate(order)}

    bones = []
    for j in order:
        nd = nodes[joints[j]]
        name = nd.get("name", f"joint{j}")
        p = parent_of_node.get(joints[j])
        parent = remap[j_of_node[p]] if (p is not None and p in j_of_node) else -1
        t = nd.get("translation", [0, 0, 0])
        r = nd.get("rotation", [0, 0, 0, 1])
        s = nd.get("scale", [1, 1, 1])
        # Local TRS is only a fallback -- the authored inverse bind matrices
        # below are what the renderer actually uses -- but keep it consistent.
        bones.append((name, parent, (t[0], t[1], -t[2]),
                      (-r[0], -r[1], r[2], r[3]), tuple(s)))

    prim = J["meshes"][0]["primitives"][0]
    if prim.get("mode", 4) != 4:
        raise SystemExit("primitive is not TRIANGLES")
    at = prim["attributes"]
    pos = accessor(J, blob, at["POSITION"])
    nrm = accessor(J, blob, at["NORMAL"]) if "NORMAL" in at else [(0, 1, 0)] * len(pos)
    uv = accessor(J, blob, at["TEXCOORD_0"]) if "TEXCOORD_0" in at else [(0, 0)] * len(pos)
    jt = accessor(J, blob, at["JOINTS_0"])
    wt = accessor(J, blob, at["WEIGHTS_0"])
    idx = [v[0] for v in accessor(J, blob, prim["indices"])]

    ibm_raw = accessor(J, blob, skin["inverseBindMatrices"])
    # glTF stores matrices column-major; our container and the renderer's
    # transpose-on-load expect the same, so only the Z flip is applied.
    ibm = [to_disk_layout(flip_z(list(ibm_raw[j]))) for j in order]

    # Base colour texture -> PNG bytes
    png = b""
    try:
        ti = J["materials"][0]["pbrMetallicRoughness"]["baseColorTexture"]["index"]
        img = J["images"][J["textures"][ti]["source"]]
        bv = J["bufferViews"][img["bufferView"]]
        off = bv.get("byteOffset", 0)
        png = blob[off:off + bv["byteLength"]]
    except (KeyError, IndexError):
        print("  warning: no base colour texture found, model will render white")

    out = bytearray()
    out += b"RPM1" + struct.pack("<II", 1, len(bones))
    for name, parent, t, r, s in bones:
        nb = name.encode("utf-8")[:255]
        out += struct.pack("<B", len(nb)) + nb
        out += struct.pack("<i", parent)
        out += struct.pack("<3f", *t)
        out += struct.pack("<4f", *r)
        out += struct.pack("<3f", *s)

    out += struct.pack("<I", 1)
    mn = b"custom"
    out += struct.pack("<B", len(mn)) + mn
    out += b"\x00\x02\x00"                       # 3 pad bytes the loader skips
    out += struct.pack("<III", len(pos), len(idx), len(bones))

    nb = len(bones)
    for i in range(len(pos)):
        p, n, u = pos[i], nrm[i], uv[i]
        b4 = [remap.get(x, 0) if x in remap else 0 for x in jt[i]]
        b4 = [min(v, nb - 1) for v in b4]
        w4 = list(wt[i])
        tot = sum(w4)
        w4 = [x / tot for x in w4] if tot > 1e-8 else [1.0, 0.0, 0.0, 0.0]
        out += struct.pack("<3f", p[0], p[1], -p[2])
        out += struct.pack("<3f", n[0], n[1], -n[2])
        out += struct.pack("<2f", u[0], u[1])
        out += struct.pack("<4H", *b4)
        out += struct.pack("<4f", *w4)

    # Negating Z mirrors the mesh, which reverses triangle winding.  Swap two
    # indices per triangle to restore it, or every face points inward.
    for i in range(0, len(idx) - 2, 3):
        out += struct.pack("<3I", idx[i], idx[i + 2], idx[i + 1])

    out += struct.pack("<%dH" % nb, *range(nb))
    for m in ibm:
        out += struct.pack("<16f", *m)
    out += png

    Path(dst).write_bytes(out)
    print(f"wrote {dst}")
    print(f"  bones   {len(bones)}")
    print(f"  verts   {len(pos)}")
    print(f"  tris    {len(idx)//3}")
    print(f"  texture {len(png):,} bytes")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
