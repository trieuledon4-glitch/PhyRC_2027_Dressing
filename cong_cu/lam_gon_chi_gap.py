#!/usr/bin/env python3
"""LAM GON policy cho ban CHI GAP (grasp_only) bang phan tich cu phap (AST) - KHONG sua tay, chay lai duoc.
1) Co dinh co: GRASP_ONLY=True, NHIN_NGUOI=False, LUU_MOC=False, SNAP=False, VID_FPS=0 -> rut gon cac 'if' theo co.
2) Policy.step: chi giu nhanh che do SCAN / GRASP (che do khac khong bao gio vao khi chi gap).
3) Arm.step: chi giu trang thai co the toi (tu cac lenh go("...") con lai).
4) Lap: bo moi ham / phuong thuc / hang so / dong apply_params khong con ai dung.
Dung: python3 cong_cu/lam_gon_chi_gap.py <policy goc> <policy gon ra>
"""
import ast, sys
sys.setrecursionlimit(20000)

CO = {"GRASP_ONLY": True, "NHIN_NGUOI": False, "LUU_MOC": False, "SNAP": False, "VID_FPS": 0.0}
GIU_MODE = {"SCAN", "GRASP"}
PHA = None          # None = chua phan tich xt_pha
PHA_TEN = {"self.xt_pha"}   # + bien tam CHI nhan gia tri tu self.xt_pha
STEP_KHOA = None    # khoa co trong cac buoc json (xo_vao/xo_buoc/xo_sau); None = khong gap B_.get
KHONG_GAN = set()   # thuoc tinh self.X khong bao gio duoc gan (tinh lai moi vong)
KHOA_JSON = set()   # khoa co trong checkpoint.json


def la_hang(n):
    return isinstance(n, ast.Constant)


class GapCo(ast.NodeTransformer):
    """Thay ten co bang hang so + rut gon bieu thuc logic / if."""
    def visit_Name(self, n):
        if isinstance(n.ctx, ast.Load) and n.id in CO:
            return ast.copy_location(ast.Constant(CO[n.id]), n)
        return n

    def visit_UnaryOp(self, n):
        self.generic_visit(n)
        if isinstance(n.op, ast.Not) and la_hang(n.operand):
            return ast.copy_location(ast.Constant(not n.operand.value), n)
        return n

    def visit_BoolOp(self, n):
        self.generic_visit(n)
        vs = []
        for v in n.values:
            if la_hang(v) and isinstance(v.value, bool):
                if isinstance(n.op, ast.And):
                    if not v.value:
                        return ast.copy_location(ast.Constant(False), n)
                    continue
                if v.value:
                    return ast.copy_location(ast.Constant(True), n)
                continue
            vs.append(v)
        if not vs:
            return ast.copy_location(ast.Constant(isinstance(n.op, ast.And)), n)
        if len(vs) == 1:
            return vs[0]
        n.values = vs
        return n

    def _cmp(self, n):
        self.generic_visit(n)
        tap = {"self.mode": GIU_MODE}
        if PHA is not None:
            for t_ in PHA_TEN:
                tap[t_] = PHA
        if STEP_KHOA is not None and len(n.ops) == 1 and isinstance(n.ops[0], (ast.In, ast.NotIn)) and la_hang(n.left) \
                and isinstance(n.left.value, str) and ast.unparse(n.comparators[0]) == "B_" and n.left.value not in STEP_KHOA:
            return ast.copy_location(ast.Constant(isinstance(n.ops[0], ast.NotIn)), n)
        L_ = ast.unparse(n.left)
        if len(n.ops) == 1 and L_ in tap and la_hang(n.comparators[0]) and isinstance(n.comparators[0].value, str):
            v = n.comparators[0].value
            if isinstance(n.ops[0], ast.Eq) and v not in tap[L_]:
                return ast.copy_location(ast.Constant(False), n)
            if isinstance(n.ops[0], ast.NotEq) and v not in tap[L_]:
                return ast.copy_location(ast.Constant(True), n)
        if len(n.ops) == 1 and L_ in tap and isinstance(n.ops[0], (ast.In, ast.NotIn)) \
                and isinstance(n.comparators[0], (ast.Tuple, ast.List, ast.Set)) and all(la_hang(e) for e in n.comparators[0].elts):
            co_ = any(e.value in tap[L_] for e in n.comparators[0].elts)
            if not co_:
                return ast.copy_location(ast.Constant(isinstance(n.ops[0], ast.NotIn)), n)
        if len(n.ops) == 1 and la_hang(n.left) and la_hang(n.comparators[0]) and isinstance(n.ops[0], (ast.Eq, ast.NotEq)) \
                and isinstance(n.left.value, str) and isinstance(n.comparators[0].value, str):
            r_ = n.left.value == n.comparators[0].value
            return ast.copy_location(ast.Constant(r_ if isinstance(n.ops[0], ast.Eq) else not r_), n)
        if la_hang(n.left) and len(n.ops) == 1 and isinstance(n.ops[0], (ast.Is, ast.IsNot)) and la_hang(n.comparators[0]) \
                and n.comparators[0].value is None:
            r_ = n.left.value is None
            return ast.copy_location(ast.Constant(r_ if isinstance(n.ops[0], ast.Is) else not r_), n)
        if la_hang(n.left) and len(n.ops) == 1 and la_hang(n.comparators[0]) and isinstance(n.left.value, (int, float)) \
                and isinstance(n.comparators[0].value, (int, float)):
            a, b = n.left.value, n.comparators[0].value
            f = {ast.Gt: a > b, ast.Lt: a < b, ast.GtE: a >= b, ast.LtE: a <= b, ast.Eq: a == b, ast.NotEq: a != b}.get(type(n.ops[0]))
            if f is not None:
                return ast.copy_location(ast.Constant(bool(f)), n)
        return n

    def visit_Compare(self, n):  # noqa (thay ban duoi)
        return self._cmp(n)

    def visit_Call(self, n):
        self.generic_visit(n)
        if STEP_KHOA is not None and isinstance(n.func, ast.Attribute) and n.func.attr == "get" and ast.unparse(n.func.value) == "B_" \
                and n.args and la_hang(n.args[0]) and isinstance(n.args[0].value, str) and n.args[0].value not in STEP_KHOA:
            return n.args[1] if len(n.args) > 1 else ast.copy_location(ast.Constant(None), n)
        if PHA is not None and isinstance(n.func, ast.Attribute) and n.func.attr == "startswith" and ast.unparse(n.func.value) in PHA_TEN and n.args:
            a0 = n.args[0]
            tt = [a0.value] if la_hang(a0) and isinstance(a0.value, str) else \
                ([e.value for e in a0.elts] if isinstance(a0, ast.Tuple) and all(la_hang(e) and isinstance(e.value, str) for e in a0.elts) else None)
            if tt is not None and not any(v.startswith(tuple(tt)) for v in PHA):
                return ast.copy_location(ast.Constant(False), n)
        if isinstance(n.func, ast.Name) and n.func.id == "getattr" and len(n.args) == 3 and ast.unparse(n.args[0]) == "self" \
                and la_hang(n.args[1]) and n.args[1].value in KHONG_GAN:
            return n.args[2]
        return n

    def visit_If(self, n):
        self.generic_visit(n)
        if la_hang(n.test) and isinstance(n.test.value, bool) or (la_hang(n.test) and n.test.value in (0, 0.0)):
            body = n.body if n.test.value else n.orelse
            return body if body else None
        return n

    def visit_IfExp(self, n):
        self.generic_visit(n)
        if la_hang(n.test) and isinstance(n.test.value, bool):
            return n.body if n.test.value else n.orelse
        return n


def so_sanh_chuoi(test, ten):
    """test co dang <ten> == "X" (ten: chuoi ma nguon cua ve trai) -> "X"."""
    if isinstance(test, ast.Compare) and len(test.ops) == 1 and isinstance(test.ops[0], ast.Eq) \
            and ast.unparse(test.left) == ten and la_hang(test.comparators[0]) and isinstance(test.comparators[0].value, str):
        return test.comparators[0].value
    return None


def cat_chuoi_if(stmts, ten, giu):
    """Trong danh sach lenh: chuoi if/elif theo <ten> == "X" -> bo nhanh X khong thuoc giu."""
    out = []
    for s in stmts:
        if isinstance(s, ast.If) and so_sanh_chuoi(s.test, ten) is not None:
            nhanh, du = [], None
            cur = s
            while True:
                x = so_sanh_chuoi(cur.test, ten)
                if x is None:
                    du = [cur]; break
                nhanh.append((x, cur.body))
                if len(cur.orelse) == 1 and isinstance(cur.orelse[0], ast.If):
                    cur = cur.orelse[0]; continue
                du = cur.orelse; break
            con = [(x, b) for x, b in nhanh if x in giu]
            tail = du or []
            node = tail
            for x, b in reversed(con):
                t = ast.Compare(left=ast.parse(ten, mode='eval').body, ops=[ast.Eq()], comparators=[ast.Constant(x)])
                node = [ast.If(test=t, body=b, orelse=node)]
            out.extend(node)
        else:
            out.append(s)
    return out


def bo_docstring(T):
    for n in ast.walk(T):
        for k in ("body", "orelse"):
            b = getattr(n, k, None)
            if isinstance(b, list):
                b[:] = [x for x in b if not (isinstance(x, ast.Expr) and la_hang(x.value) and isinstance(x.value.value, str))] or \
                    ([ast.Pass()] if b else b)


def bo_sau_return(T):
    for n in ast.walk(T):
        for k in ("body", "orelse", "finalbody"):
            b = getattr(n, k, None)
            if isinstance(b, list):
                for i, x in enumerate(b):
                    if isinstance(x, (ast.Return, ast.Continue, ast.Break, ast.Raise)):
                        del b[i + 1:]; break


def khoa_cua(s):
    ks = set()
    for n in ast.walk(s):
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == "get" and ast.unparse(n.func.value) == "p" \
                and n.args and la_hang(n.args[0]):
            ks.add(n.args[0].value)
        if isinstance(n, ast.Subscript) and ast.unparse(n.value) == "p" and la_hang(n.slice):
            ks.add(n.slice.value)
        if isinstance(n, ast.Compare) and len(n.ops) == 1 and isinstance(n.ops[0], ast.In) and ast.unparse(n.comparators[0]) == "p" and la_hang(n.left):
            ks.add(n.left.value)
    return ks


def gon_apply(T):
    ap = next(tim(T, "apply_params"))
    def loc(body):
        out = []
        for s in body:
            ks = khoa_cua(s)
            if ks and not (ks & KHOA_JSON):
                continue
            for k in ("body", "orelse"):
                if isinstance(getattr(s, k, None), list) and getattr(s, k):
                    setattr(s, k, loc(getattr(s, k)) or [ast.Pass()])
            out.append(s)
        return out
    ap.body = loc(ap.body)


def tinh_khong_gan(T):
    gan = set()
    for n in ast.walk(T):
        if isinstance(n, ast.Attribute) and isinstance(n.ctx, (ast.Store, ast.Del)):
            gan.add(n.attr)
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == "setattr" and len(n.args) >= 2 and la_hang(n.args[1]):
            gan.add(n.args[1].value)
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == "update" and ast.unparse(n.func.value).endswith("__dict__"):
            gan |= {k.arg for k in n.keywords}
    doc = set()
    for n in ast.walk(T):
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == "getattr" and len(n.args) == 3 and la_hang(n.args[1]):
            doc.add(n.args[1].value)
    KHONG_GAN.clear(); KHONG_GAN.update(doc - gan)


def tim(T, ten):
    for n in ast.walk(T):
        if isinstance(n, (ast.FunctionDef, ast.ClassDef)) and n.name == ten:
            yield n


def ten_dung(T, bo_qua=()):
    """Tap ten duoc DUNG (doc): Name Load, thuoc tinh, chuoi hang (de chac chan)."""
    u = {}
    for n in ast.walk(T):
        if any(n is b for b in bo_qua):
            continue
        if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load):
            u[n.id] = u.get(n.id, 0) + 1
        elif isinstance(n, ast.Attribute):
            u[n.attr] = u.get(n.attr, 0) + 1
        elif isinstance(n, ast.Constant) and isinstance(n.value, str):
            for w in n.value.replace('"', ' ').split():
                u[w] = u.get(w, 0) + 1
    return u


def ten_gan(s):
    if isinstance(s, (ast.Assign, ast.AnnAssign, ast.AugAssign)):
        ts = s.targets if isinstance(s, ast.Assign) else [s.target]
        out = []
        for t in ts:
            if isinstance(t, ast.Name):
                out.append(t.id)
            elif isinstance(t, ast.Tuple) and all(isinstance(e, ast.Name) for e in t.elts):
                out += [e.id for e in t.elts]
            else:
                return None
        return out
    if isinstance(s, (ast.FunctionDef, ast.ClassDef)):
        return [s.name]
    return None


def dung_ngoai(T, ten, chu):
    """So lan ten duoc dung NGOAI cac lenh gan/dinh nghia chinh no (chu: danh sach node bo qua)."""
    c = 0
    bo = set(id(x) for x in chu)

    def di(n, trong):
        nonlocal c
        trong = trong or id(n) in bo
        if not trong:
            if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load) and n.id == ten:
                c += 1
            elif isinstance(n, ast.Attribute) and n.attr == ten:
                c += 1
            elif isinstance(n, ast.Constant) and isinstance(n.value, str) and ten in n.value.split():
                c += 1
        for ch in ast.iter_child_nodes(n):
            di(ch, trong)
    di(T, False)
    return c


def tach_gan_bo(T):
    """(A, B) = (x, y) -> A = x; B = y  (khi ve phai khong doc ten ben trai)."""
    for n in ast.walk(T):
        for k in ("body", "orelse"):
            b = getattr(n, k, None)
            if not isinstance(b, list):
                continue
            out = []
            for s in b:
                if isinstance(s, ast.Assign) and len(s.targets) == 1 and isinstance(s.targets[0], ast.Tuple) and isinstance(s.value, ast.Tuple) \
                        and len(s.targets[0].elts) == len(s.value.elts) and all(isinstance(e, ast.Name) for e in s.targets[0].elts) \
                        and isinstance(n, ast.Module):
                    tl = {e.id for e in s.targets[0].elts}
                    if not any(isinstance(c, ast.Name) and c.id in tl for c in ast.walk(s.value)):
                        for e, v in zip(s.targets[0].elts, s.value.elts):
                            out.append(ast.Assign(targets=[ast.Name(e.id, ast.Store())], value=v))
                        continue
                out.append(s)
            setattr(n, k, out)


def don_chet(T):
    """1 vong: bo dinh nghia / gan khong ai dung. Tra ve so muc da bo."""
    bo = 0
    ap = next(tim(T, "apply_params"))
    pol_cls = None
    lp = next(tim(T, "load_policy"))
    for c in lp.body:
        if isinstance(c, ast.ClassDef):
            pol_cls = c
    # ung vien: lenh cap module, lenh gan trong apply_params, phuong thuc cua Policy / Arm
    khoi = [("mod", T.body), ("ap", ap.body), ("pol", pol_cls.body)]
    arm = next(tim(T, "Arm"))
    khoi.append(("arm", arm.body))
    for loai, body in khoi:
        for s in list(body):
            ts = ten_gan(s)
            if not ts or loai in ("pol", "arm") and not isinstance(s, ast.FunctionDef):
                continue
            if any(t.startswith("__") for t in ts) or (loai in ("pol", "arm") and s.name in ("step", "reset", "go")):
                continue
            if loai == "mod" and any(t in ("load_policy",) for t in ts):
                continue
            # moi lenh gan cung ten (module + apply_params) deu coi la 'dinh nghia'
            chu = [x for _, b in khoi for x in b if (ten_gan(x) or []) and set(ten_gan(x)) & set(ts)]
            if all(dung_ngoai(T, t, chu) == 0 for t in ts):
                body.remove(s); bo += 1
    # bien toan cuc CHI duoc ghi (ke ca trong ham co 'global'), khong ai doc -> bo moi lenh ghi + keyword cung ten (vd dict(B6_TAY=..))
    par = {}
    for n in ast.walk(T):
        for c in ast.iter_child_nodes(n):
            par[c] = n
    glob_ham = {}
    for f in ast.walk(T):
        if isinstance(f, ast.FunctionDef):
            for g in f.body:
                if isinstance(g, ast.Global):
                    for x in g.names:
                        glob_ham.setdefault(x, set()).add(id(f))
    def ham_cua(n):
        while n in par:
            n = par[n]
            if isinstance(n, ast.FunctionDef):
                return n
        return None
    for s in list(T.body):
        ts = ten_gan(s)
        if not ts or len(ts) != 1 or not isinstance(s, ast.Assign) or ts[0].startswith("__"):
            continue
        K = ts[0]
        defs = []
        for n in ast.walk(T):
            if isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id == K for t in n.targets) and len(n.targets) == 1:
                f = ham_cua(n)
                if f is None or id(f) in glob_ham.get(K, ()):
                    defs.append(n)
            if isinstance(n, ast.keyword) and n.arg == K:
                defs.append(n)
        if dung_ngoai(T, K, defs) == 0:
            for d_ in defs:
                pa = par.get(d_)
                if isinstance(d_, ast.keyword) and isinstance(pa, ast.Call):
                    pa.keywords.remove(d_); bo += 1
                elif pa is not None:
                    for k_ in ("body", "orelse", "finalbody"):
                        b_ = getattr(pa, k_, None)
                        if isinstance(b_, list) and d_ in b_:
                            b_.remove(d_); bo += 1
    # global: bo ten khong con
    con = set()
    for s in T.body:
        con |= set(ten_gan(s) or [])
    for n in ast.walk(T):
        if isinstance(n, ast.FunctionDef):
            for s in list(n.body):
                if isinstance(s, ast.Global):
                    s.names = [x for x in s.names if x in con]
                    if not s.names:
                        n.body.remove(s); bo += 1
    return bo


def la_gan_thuoc_tinh(n, ten):
    """Gia tri chuoi duoc gan cho <ten> (vd self.xt_pha) boi node n (gan don hoac gan bo)."""
    if isinstance(n, ast.Assign):
        out = set()
        for t in n.targets:
            if ast.unparse(t) == ten:
                out |= {c.value for c in ast.walk(n.value) if la_hang(c) and isinstance(c.value, str)}
            elif isinstance(t, ast.Tuple) and ten in [ast.unparse(e) for e in t.elts]:
                i = [ast.unparse(e) for e in t.elts].index(ten)
                v = n.value.elts[i] if isinstance(n.value, ast.Tuple) else n.value
                out |= {c.value for c in ast.walk(v) if la_hang(c) and isinstance(c.value, str)}
        return out
    return set()


def pha_toi_duoc(T):
    """Do thi pha con xt_pha: nhanh 'self.xt_pha == X' -> cac pha no gan; goc = gan ngoai moi nhanh do."""
    # bien tam: moi lenh gan cho ten do deu lay tu self.xt_pha
    gan = {}
    for n in ast.walk(T):
        if isinstance(n, ast.Assign):
            for t_ in n.targets:
                if isinstance(t_, ast.Name):
                    gan.setdefault(t_.id, []).append(ast.unparse(n.value))
                elif isinstance(t_, ast.Tuple):
                    for e in t_.elts:
                        if isinstance(e, ast.Name):
                            gan.setdefault(e.id, []).append("?")
        elif isinstance(n, (ast.For, ast.comprehension)):
            for e in ast.walk(n.target):
                if isinstance(e, ast.Name):
                    gan.setdefault(e.id, []).append("?")
        elif isinstance(n, ast.arg):
            gan.setdefault(n.arg, []).append("?")
    PHA_TEN.clear(); PHA_TEN.add("self.xt_pha")
    PHA_TEN.update(k for k, v in gan.items() if v and all(x == "self.xt_pha" for x in v))
    def pha_test(te):
        """Tap pha ma nhanh nay CHI chay khi xt_pha thuoc tap (None = khong rang buoc)."""
        if isinstance(te, ast.BoolOp) and isinstance(te.op, ast.And):
            r_ = None
            for v in te.values:
                x_ = pha_test(v)
                if x_ is not None:
                    r_ = x_ if r_ is None else (r_ & x_)
            return r_
        if isinstance(te, ast.BoolOp) and isinstance(te.op, ast.Or):
            xs_ = [pha_test(v) for v in te.values]
            if all(x_ is not None for x_ in xs_):
                return set().union(*xs_)
            return None
        for t_ in PHA_TEN:
            x = so_sanh_chuoi(te, t_)
            if x is not None:
                return {x}
            if isinstance(te, ast.Call) and isinstance(te.func, ast.Attribute) and te.func.attr == "startswith" and ast.unparse(te.func.value) == t_ and te.args:
                a0 = te.args[0]
                tt = [a0.value] if la_hang(a0) and isinstance(a0.value, str) else \
                    ([e.value for e in a0.elts] if isinstance(a0, ast.Tuple) and all(la_hang(e) and isinstance(e.value, str) for e in a0.elts) else None)
                if tt is not None:
                    return {v for v in TAT_CA if v.startswith(tuple(tt))}
            if isinstance(te, ast.Compare) and len(te.ops) == 1 and isinstance(te.ops[0], ast.In) and ast.unparse(te.left) == t_ \
                    and isinstance(te.comparators[0], (ast.Tuple, ast.List, ast.Set)) and all(la_hang(e) for e in te.comparators[0].elts):
                return {e.value for e in te.comparators[0].elts}
        return None
    TAT_CA = set()
    for m in ast.walk(T):
        TAT_CA |= la_gan_thuoc_tinh(m, "self.xt_pha")
    canh, goc_ = {}, set()

    def di(n, rb):          # rb: tap pha thoa MOI dieu kien bao ngoai (None = khong rang buoc)
        v_ = la_gan_thuoc_tinh(n, "self.xt_pha")
        if v_:
            if rb is None:
                goc_.update(v_)
            else:
                for x in rb:
                    canh.setdefault(x, set()).update(v_)
        if isinstance(n, ast.If):
            xs = pha_test(n.test)
            rb2 = rb if xs is None else (set(xs) if rb is None else (rb & xs))
            for c in n.body:
                di(c, rb2)
            for c in n.orelse:
                di(c, rb)
            di(n.test, rb)
            return
        for c in ast.iter_child_nodes(n):
            di(c, rb)
    di(T, None)
    goc = set(goc_)
    toi, moi = set(goc), list(goc)
    while moi:
        x = moi.pop()
        for y in canh.get(x, ()):
            if y not in toi:
                toi.add(y); moi.append(y)
    return toi


def la_set_mode(n):
    """Tra ve tap che do duoc dat boi node (self.set_mode("X", ..) hoac self.mode = "X")."""
    if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == "set_mode" and n.args:
        return {c.value for c in ast.walk(n.args[0]) if la_hang(c) and isinstance(c.value, str)}
    if isinstance(n, ast.Assign) and any(ast.unparse(t) == "self.mode" for t in n.targets):
        return {c.value for c in ast.walk(n.value) if la_hang(c) and isinstance(c.value, str)}
    if isinstance(n, ast.Assign) and any(isinstance(t, ast.Tuple) and any(ast.unparse(e) == "self.mode" for e in t.elts) for t in n.targets) \
            and isinstance(n.value, ast.Tuple):
        t = [t for t in n.targets if isinstance(t, ast.Tuple)][0]
        i = [ast.unparse(e) for e in t.elts].index("self.mode")
        return {c.value for c in ast.walk(n.value.elts[i]) if la_hang(c) and isinstance(c.value, str)}
    return set()


def mode_toi_duoc(T):
    """Do thi che do: nhanh 'self.mode == X' -> cac che do no dat; goc = che do dat NGOAI moi nhanh."""
    canh, trong = {}, set()
    for n in ast.walk(T):
        if isinstance(n, ast.If) and so_sanh_chuoi(n.test, "self.mode") is not None:
            x = so_sanh_chuoi(n.test, "self.mode")
            for s in n.body:
                for m in ast.walk(s):
                    canh.setdefault(x, set()).update(la_set_mode(m)); trong.add(id(m))
    goc = set()
    for m in ast.walk(T):
        if id(m) not in trong:
            goc |= la_set_mode(m)
    toi, moi = set(goc), list(goc)
    while moi:
        x = moi.pop()
        for y in canh.get(x, ()):
            if y not in toi:
                toi.add(y); moi.append(y)
    return toi


def main():
    src, dst = sys.argv[1], sys.argv[2]
    day_du = len(sys.argv) > 3 and sys.argv[3] == "day_du"
    import json, os, importlib.util, io, contextlib
    ck = os.path.join(os.path.dirname(src), "checkpoint.json")
    KHOA_JSON.update(json.load(open(ck)).keys())
    if day_du:
        global STEP_KHOA
        cj = json.load(open(ck)); STEP_KHOA = set()
        for L_ in ("xo_vao", "xo_buoc", "xo_sau"):
            for b_ in cj.get(L_, []) or []:
                STEP_KHOA |= set(b_)
    T = ast.parse(open(src).read())
    if day_du:     # co = moi bien HOA bool/None sau khi nap checkpoint, chi duoc gan trong apply_params
        CO.clear()
        sp = importlib.util.spec_from_file_location("goc_", src); M = importlib.util.module_from_spec(sp)
        with contextlib.redirect_stdout(io.StringIO()):
            sp.loader.exec_module(M); M.apply_params(ck)
        doi = set()
        for f in ast.walk(T):
            if isinstance(f, ast.FunctionDef) and f.name != "apply_params":
                for g in ast.walk(f):
                    if isinstance(g, ast.Global):
                        doi |= set(g.names)
        for k in dir(M):
            v = getattr(M, k)
            if k.isupper() and k not in doi and (isinstance(v, (bool, str)) or v is None):
                CO[k] = v
    bo_docstring(T)
    tach_gan_bo(T)
    if day_du:     # luot dau: coi MOI che do co the toi (chua tinh do thi)
        GIU_MODE.clear()
        for n in ast.walk(T):
            x = so_sanh_chuoi(n, "self.mode") if isinstance(n, ast.Compare) else None
            if x:
                GIU_MODE.add(x)
            GIU_MODE.update(la_set_mode(n))
    T = GapCo().visit(T); ast.fix_missing_locations(T)
    if day_du:
        GIU_MODE.clear(); GIU_MODE.update(mode_toi_duoc(T))
        print("che do toi duoc:", sorted(GIU_MODE))
    # Policy.step: chi giu che do toi duoc
    for f in tim(T, "step"):
        if any(isinstance(n, ast.Attribute) and n.attr == "mode" for n in ast.walk(f)):
            for n in ast.walk(f):
                for k in ("body", "orelse"):
                    if isinstance(getattr(n, k, None), list):
                        setattr(n, k, cat_chuoi_if(getattr(n, k), "self.mode", GIU_MODE))
    # lap: don chet + cat trang thai Arm khong toi duoc
    for vong in range(30):
        ast.fix_missing_locations(T)
        gon_apply(T); tinh_khong_gan(T)
        T = GapCo().visit(T); ast.fix_missing_locations(T); bo_sau_return(T)
        st = {"IDLE"}
        for n in ast.walk(T):
            if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == "go" and n.args:
                st |= {c.value for c in ast.walk(n.args[0]) if la_hang(c) and isinstance(c.value, str)}   # ca 'A' if x else 'B'
            if isinstance(n, ast.Assign) and any(ast.unparse(t).endswith(".s") for t in n.targets):
                st |= {c.value for c in ast.walk(n.value) if la_hang(c) and isinstance(c.value, str)}
        arm_step = [f for f in tim(T, "step") if not any(isinstance(n, ast.Attribute) and n.attr == "mode" for n in ast.walk(f))]
        for f in arm_step:
            for n in ast.walk(f):
                for k in ("body", "orelse"):
                    if isinstance(getattr(n, k, None), list):
                        setattr(n, k, cat_chuoi_if(getattr(n, k), "s", st))
        if day_du:
            global PHA
            p2 = pha_toi_duoc(T)
            if p2 != PHA:
                PHA = p2; print("pha xt_pha toi duoc:", sorted(PHA))
            m2 = mode_toi_duoc(T)
            if m2 != GIU_MODE:
                GIU_MODE.clear(); GIU_MODE.update(m2)
                for f in tim(T, "step"):
                    for n in ast.walk(f):
                        for k in ("body", "orelse"):
                            if isinstance(getattr(n, k, None), list):
                                setattr(n, k, cat_chuoi_if(getattr(n, k), "self.mode", GIU_MODE))
        ast.fix_missing_locations(T)
        b = don_chet(T)
        if b == 0:
            break
    for n in ast.walk(T):                                   # khoi rong -> pass
        if isinstance(n, (ast.FunctionDef, ast.ClassDef, ast.For, ast.While, ast.With, ast.Try, ast.ExceptHandler)) and not n.body:
            n.body = [ast.Pass()]
        if isinstance(n, ast.If) and not n.body:
            n.body = [ast.Pass()]
    ast.fix_missing_locations(T)
    dau = ('# PhyRC 2027 - policy CHI GAP (ban gon, tao tu dong bang cong_cu/lam_gon_chi_gap.py tu participant/policy_ot.py).\n'
           '# Chi dung obs duoc phep: rgb + depth camera, joint_position, base_pose_world, fingertip_position_base, simulation_time_s.\n'
           '# 2 robot tim ao tren ban bang camera, gap 2 goc gau ao, nang len va giu. Khong doc trang thai noi bo mo phong.\n')
    if day_du:
        dau = ('# PhyRC 2027 - policy DAY DU (ban gon, tao tu dong bang cong_cu/lam_gon_chi_gap.py ... day_du, tu participant/policy_ot.py).\n'
               '# Chi dung obs duoc phep: rgb + depth camera, joint_position, base_pose_world, fingertip_position_base, simulation_time_s.\n'
               '# Gap ao bang camera; uoc luong nguoi bang camera dau; dua tay nguoi vao ao theo duong di lan lai lai4 (du lieu teleop CONG KHAI)\n'
               '# trong khung nguoi uoc luong bang camera. Khong doc trang thai noi bo mo phong. Nguon so lieu: docs/nguon_goc_moc.md.\n')
    open(dst, "w").write(dau + ast.unparse(T) + "\n")
    print(f"xong: {vong + 1} vong, {len(open(dst).read().splitlines())} dong")


if __name__ == "__main__":
    main()
