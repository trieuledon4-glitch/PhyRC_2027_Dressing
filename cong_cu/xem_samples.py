#!/usr/bin/env python3
"""Doc samples.jsonl cua bo cham (CHI KHI PHAT TRIEN): tay trong ong ao chua, ban tay ra khoi co tay ao, do phu canh tay,
lo co (neck) theo thoi gian. In 1 dong tai moi thoi diem yeu cau (policy t), hoac moi khi trang thai doi.
Dung: python3 cong_cu/xem_samples.py <thu_muc_evaluation_hoac_samples.jsonl> --t0 324.0 [--t 326.0 327.1 ...]
  --t0 = thoi diem policy luc nap moc (samples time_s tinh tu 0 luc nap).
"""
import argparse, glob, json, os

ap = argparse.ArgumentParser()
ap.add_argument('src')
ap.add_argument('--t0', type=float, default=0.0)
ap.add_argument('--t', type=float, nargs='*', default=None)
a = ap.parse_args()
f = a.src if a.src.endswith('.jsonl') else sorted(glob.glob(os.path.join(a.src, '**', 'samples.jsonl'), recursive=True))[-1]
S = [json.loads(l) for l in open(f)]


def dong(x):
    w, h, c = x['wrist_in_sleeve'], x['hand_out_of_sleeve'], x['arm_coverage']
    nk = x['geometry_diagnostics'].get('neck', {})
    return (f"tay ong ao T {'CO' if w['left'] else '-'}/P {'CO' if w['right'] else '-'} | ban tay ra T {'CO' if h['left'] else '-'}/P {'CO' if h['right'] else '-'} | "
            f"phu tay T {c['left']:.2f}/P {c['right']:.2f} | neck_out {x['neck_out']} (nguc,co,dau trong ao {nk.get('chest_neck_head_inside')}, "
            f"dau tren co ao {nk.get('head_min_clearance_above_collar_m')})")


print(f'=== {f}')
if a.t:
    for tq in a.t:
        x = min(S, key=lambda s: abs(a.t0 + s['time_s'] - tq))
        print(f"  t={tq:.1f}: {dong(x)}")
else:
    cu = None
    for x in S:
        d = dong(x)
        k = d.split(' | neck_out')[0].rsplit('| phu', 1)[0] + str(x['neck_out'])
        if k != cu:
            print(f"  t={a.t0 + x['time_s']:.2f}: {d}")
            cu = k
