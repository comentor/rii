#!/usr/bin/env python3
"""Ship a model update as the fewest bytes (scripts/model-delivery.sh). Standard library + the `zstd` program only.

  model_delivery.py stage  MODEL.toml OUT_DIR           OUT_DIR/model.onnx + model.toml: what the conda package holds
  model_delivery.py send   OLD.onnx NEW.onnx OUT_DIR    encode the update three ways, print the real bytes, keep the smallest
  model_delivery.py apply  OLD.onnx PAYLOAD_DIR OUT     the receiving side: rebuild the new file from the old one
  model_delivery.py check  FILE.onnx MODEL.toml         exit 0 only when FILE's SHA-256 is the one MODEL.toml names

The three ways (a "payload" is exactly the files that would cross the network):
  full      NEW compressed alone with zstd -19                          full.zst
  patch     zstd --patch-from=OLD                                       patch.zst
  fastcdc   cut both files with FastCDC; send the manifest (the new file's chunk list) and, in one zstd frame,
            only the chunks the old file does not have                  fastcdc.manifest + fastcdc.chunks.zst
The smallest wins (a tie goes to the full file: it needs nothing on the other side). `apply` rebuilds the file and
refuses it unless its SHA-256 is the one in PAYLOAD_DIR/choice.json, which `send` took from the new model's own toml.
"""
import hashlib
import json
import os
import re
import struct
import subprocess
import sys

MASK64 = (1 << 64) - 1


def _gear():  # a fixed table: sender and receiver must cut the same way
    t, x = [], 0x9E3779B97F4A7C15
    for _ in range(256):
        x = (x * 6364136223846793005 + 1442695040888963407) & MASK64
        t.append(x ^ (x >> 29))
    return t


GEAR = _gear()


def fastcdc(data, avg):
    """FastCDC (Xia et al. 2016): gear hash, normalized chunking (level 2), min avg/4, max avg*4. -> [(start, end)]"""
    bits = avg.bit_length() - 1
    mn, mx = avg // 4, avg * 4
    mask_s = ((1 << (bits + 2)) - 1) << (64 - bits - 2)   # stricter before the average size
    mask_l = ((1 << (bits - 2)) - 1) << (64 - bits + 2)   # looser after it
    n, i, out = len(data), 0, []
    while i < n:
        end, fp, p = min(i + mx, n), 0, i + mn
        if end - i <= mn:
            out.append((i, end)); i = end; continue
        cut = end
        mid = min(i + avg, end)
        while p < mid:
            fp = ((fp << 1) + GEAR[data[p]]) & MASK64
            p += 1
            if not fp & mask_s:
                cut = p; break
        else:
            while p < end:
                fp = ((fp << 1) + GEAR[data[p]]) & MASK64
                p += 1
                if not fp & mask_l:
                    cut = p; break
        out.append((i, cut)); i = cut
    return out


def cid(b):
    return hashlib.sha256(b).digest()[:16]


def sha(b):
    return hashlib.sha256(b).hexdigest()


def zstd(args, data=None):
    r = subprocess.run(["zstd", "-q", "-c"] + args, input=data, capture_output=True)
    if r.returncode:
        sys.exit("zstd failed: " + r.stderr.decode(errors="replace"))
    return r.stdout


def fcd_encode(old, new, avg):
    have = {cid(old[a:b]) for a, b in fastcdc(old, avg)}
    chunks = fastcdc(new, avg)
    man = [b"FCD1", struct.pack("<II", avg, len(chunks)), hashlib.sha256(new).digest()]
    miss, sent = [], set()
    for a, b in chunks:
        c = cid(new[a:b])
        man.append(c + struct.pack("<I", b - a))
        if c not in have and c not in sent:
            sent.add(c); miss.append(new[a:b])
    manifest = b"".join(man)
    return manifest, zstd(["-19", "--ultra"], b"".join(miss)), len(chunks), len(sent)


def fcd_decode(old, manifest, blob):
    if manifest[:4] != b"FCD1":
        sys.exit("not a FastCDC manifest")
    avg, n = struct.unpack("<II", manifest[4:12])
    store = {cid(old[a:b]): old[a:b] for a, b in fastcdc(old, avg)}
    new_chunks = [(manifest[44 + 20 * k:60 + 20 * k], struct.unpack("<I", manifest[60 + 20 * k:64 + 20 * k])[0]) for k in range(n)]
    sent = zstd(["-d"], blob)
    pos, out = 0, []
    for c, ln in new_chunks:
        if c not in store:
            store[c] = sent[pos:pos + ln]; pos += ln
        out.append(store[c])
    if pos != len(sent):
        sys.exit("the FastCDC payload has %d bytes left over" % (len(sent) - pos))
    return b"".join(out)


def read(p):
    with open(p, "rb") as f:
        return f.read()


def write(p, b):
    with open(p, "wb") as f:
        f.write(b)


def toml_sha(path):
    m = re.search(r'^\s*sha256\s*=\s*"([0-9a-f]{64})"', read(path).decode(), re.M)
    if not m:
        sys.exit("%s has no onnx sha256" % path)
    return m.group(1)


def stage(toml, out):
    """The package's files: the model under a fixed name and its config (threshold and the rest) pointing at it."""
    text = read(toml).decode()
    src = re.search(r'^file\s*=\s*"([^"]+)"', text, re.M).group(1)
    onnx = os.path.join(os.path.dirname(toml), src)
    if sha(read(onnx)) != toml_sha(toml):
        sys.exit("%s does not match the sha256 in %s" % (onnx, toml))
    text = re.sub(r'^file\s*=\s*"[^"]+"', 'file = "model.onnx"', text, flags=re.M)
    text = re.sub(r'^golden(_sha256)?\s*=.*\n', "", text, flags=re.M)   # the golden frame is not part of this package
    os.makedirs(out, exist_ok=True)
    write(os.path.join(out, "model.onnx"), read(onnx))
    write(os.path.join(out, "model.toml"), text.encode())


def send(old_p, new_p, out):
    old, new = read(old_p), read(new_p)
    os.makedirs(out, exist_ok=True)
    want = toml_sha(os.path.join(os.path.dirname(new_p), "model.toml"))   # what the new model's own config says
    if sha(new) != want:
        sys.exit("%s does not match the sha256 in its model.toml" % new_p)
    cands = {}
    cands["full"] = {"full.zst": zstd(["-19", "--ultra"], new)}
    cands["patch"] = {"patch.zst": zstd(["-19", "--ultra", "--long=27", "--patch-from=" + old_p, new_p])}
    best = None
    rows = []
    for avg in (2048, 8192, 32768):
        m, blob, n, ns = fcd_encode(old, new, avg)
        rows.append((avg, n, ns, len(m), len(blob)))
        if best is None or len(m) + len(blob) < best[0]:
            best = (len(m) + len(blob), avg, m, blob)
    _, avg, m, blob = best
    cands["fastcdc"] = {"fastcdc.manifest": m, "fastcdc.chunks.zst": blob}
    size = {k: sum(len(v) for v in f.values()) for k, f in cands.items()}
    pick = min(("full", "patch", "fastcdc"), key=lambda k: size[k])   # a tie goes to the full file (listed first)
    for f in cands[pick].items():
        write(os.path.join(out, f[0]), f[1])
    json.dump({"method": pick, "sha256": want, "files": sorted(cands[pick])}, open(os.path.join(out, "choice.json"), "w"))
    on_disk = sum(os.path.getsize(os.path.join(out, f)) for f in cands[pick])   # the bytes that really are in OUT_DIR
    print("update boat-evening-blind -> boat-good  (new file %d bytes, old %d bytes)" % (len(new), len(old)))
    print("%-34s %12s %8s" % ("what crosses the network", "bytes", "of full"))
    print("%-34s %12d %7.1f%%" % ("uncompressed ONNX", len(new), 100.0))
    print("%-34s %12d %7.1f%%" % ("full ONNX, zstd -19", size["full"], 100.0 * size["full"] / size["full"]))
    print("%-34s %12d %7.1f%%" % ("zstd -19 --patch-from=old", size["patch"], 100.0 * size["patch"] / size["full"]))
    print("%-34s %12d %7.1f%%   (manifest %d + chunks %d)" % ("FastCDC avg %d B, manifest incl." % avg, size["fastcdc"],
          100.0 * size["fastcdc"] / size["full"], len(m), len(blob)))
    print("FastCDC by average chunk size (chunks in the new file, sent as new, manifest B, chunk bytes after zstd):")
    for r in rows:
        print("  avg %6d B: %5d chunks, %5d sent, manifest %6d, chunks %9d, total %9d" % (r[0], r[1], r[2], r[3], r[4], r[3] + r[4]))
    print("chosen: %s (%d bytes on the wire, files: %s)" % (pick, on_disk, ", ".join(sorted(cands[pick]))))


def apply(old_p, payload, out):
    ch = json.load(open(os.path.join(payload, "choice.json")))
    p = lambda n: os.path.join(payload, n)
    if ch["method"] == "full":
        new = zstd(["-d"], read(p("full.zst")))
    elif ch["method"] == "patch":
        new = zstd(["-d", "--long=27", "--patch-from=" + old_p, p("patch.zst")])
    else:
        new = fcd_decode(read(old_p), read(p("fastcdc.manifest")), read(p("fastcdc.chunks.zst")))
    if sha(new) != ch["sha256"]:
        sys.exit("REFUSED: the rebuilt file has sha256 %s, expected %s" % (sha(new), ch["sha256"]))
    write(out, new)
    print("rebuilt %s by %s, sha256 %s matches" % (out, ch["method"], ch["sha256"]))


def check(onnx, toml):
    got, want = sha(read(onnx)), toml_sha(toml)
    if got != want:
        sys.exit("REFUSED: %s has sha256 %s, %s names %s" % (onnx, got, toml, want))
    print("sha256 ok: %s  %s" % (got, onnx))


if __name__ == "__main__":
    a = sys.argv[1:]
    if len(a) == 3 and a[0] == "check":
        check(a[1], a[2])
        sys.exit(0)
    if len(a) == 3 and a[0] == "stage":
        stage(a[1], a[2])
    elif len(a) == 4 and a[0] == "send":
        send(a[1], a[2], a[3])
    elif len(a) == 4 and a[0] == "apply":
        apply(a[1], a[2], a[3])
    else:
        sys.exit(__doc__)
