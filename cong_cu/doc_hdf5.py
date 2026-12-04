#!/usr/bin/env python3
"""CHI KHI PHAT TRIEN: in cau truc 1 file hdf5 (ten, shape, dtype, attrs ngan). ./run.sh python /project/cong_cu/doc_hdf5.py /output/.../audit.hdf5"""
import sys, h5py
def xem(n, o):
    if isinstance(o, h5py.Dataset):
        print(f"{n}  {o.shape} {o.dtype}")
    else:
        a = {k: str(v)[:80] for k, v in list(o.attrs.items())[:4]}
        if a: print(f"{n}/  attrs {a}")
with h5py.File(sys.argv[1], 'r') as f:
    f.visititems(xem)
