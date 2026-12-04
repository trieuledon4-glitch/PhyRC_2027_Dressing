"""Doc PNG (RGB/RGBA 8 bit) chi bang zlib + numpy (may khong co PIL/cv2)."""
import zlib, struct, numpy as np


def doc_png(f):
    b = open(f, 'rb').read(); i = 8; idat = b''; w = h = ct = None
    while i < len(b):
        n, typ = struct.unpack('>I4s', b[i:i + 8]); d = b[i + 8:i + 8 + n]; i += 12 + n
        if typ == b'IHDR':
            w, h, bd, ct = struct.unpack('>IIBB', d[:10])
        elif typ == b'IDAT':
            idat += d
    c = {2: 3, 6: 4, 0: 1}[ct]; raw = np.frombuffer(zlib.decompress(idat), np.uint8).reshape(h, 1 + w * c)
    out = np.zeros((h, w * c), np.int32); prev = np.zeros(w * c, np.int32)
    for y in range(h):
        ft, row = raw[y, 0], raw[y, 1:].astype(np.int32)
        if ft == 0:
            cur = row
        elif ft == 2:
            cur = (row + prev) & 255
        else:
            cur = np.zeros_like(row)
            for x in range(w * c):
                a = cur[x - c] if x >= c else 0; up = prev[x]; ul = prev[x - c] if x >= c else 0
                if ft == 1:
                    p = a
                elif ft == 3:
                    p = (a + up) // 2
                else:
                    pa, pb, pc = abs(up - ul), abs(a - ul), abs(a + up - 2 * ul)
                    p = a if pa <= pb and pa <= pc else (up if pb <= pc else ul)
                cur[x] = (row[x] + p) & 255
        out[y] = cur; prev = cur
    return out.reshape(h, w, c)[..., :3].astype(np.uint8)
