"""Tao ban nop GON tu participant/policy.py + 1 file json tham so.

  python3 participant/lam_sach_nop.py participant/policy.py participant/gd4_tranh.json submission/policy.py

Lam gi (tu dong, khong sua tay):
  1. Nap policy.py, goi apply_params(json) -> lay gia tri CUOI cua moi tham so, ghi cung vao code (khong can checkpoint.json).
  2. Bo apply_params, bo moi ghi chu (#) va docstring.
  3. Cac if/else ma dieu kien chi phu thuoc tham so co dinh -> giu nhanh duoc chay, xoa nhanh khong bao gio chay.
  4. Xoa ham/bien/thuoc tinh khong con ai dung, lenh sau return, ham rong.
  5. Thuoc tinh chi cong cu phat trien dat (vao_lai, dung_ngoai) -> gia tri mac dinh khi nop.
Ket qua phai chay Y HET ban goc voi json do (kiem bang test offline + chay song song trong sim).
"""
import ast
import builtins
import copy
import importlib.util
import sys

import numpy as np

SRC, JSN, OUT = sys.argv[1], sys.argv[2], sys.argv[3]
DEV_ATTR = {"vao_lai": False, "dung_ngoai": None}       # chi chay_moc.py dat -> khi nop luon la mac dinh
SNAP_OFF = {"SNAP": False, "LUU_MOC": False, "VID_FPS": 0.0, "ANH_CHI": None}
PURE_CALLS = {"len", "abs", "float", "int", "bool", "str", "isinstance", "getattr", "hasattr", "min", "max", "tuple", "round"}
SCALAR = (bool, int, float, str, type(None))

# ---------- 1. gia tri tham so ----------
spec = importlib.util.spec_from_file_location("_goc", SRC)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)
def _cp(v):
    try:
        return copy.deepcopy(v)
    except Exception:
        return v


g0 = {k: _cp(v) for k, v in vars(mod).items() if not k.startswith("__")}
mod.apply_params(JSN)
for k, v in SNAP_OFF.items():
    setattr(mod, k, v)
g1 = {k: v for k, v in vars(mod).items() if not k.startswith("__")}

tree = ast.parse(open(SRC).read())
ap = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "apply_params")
set_ap = set()
for n in ast.walk(ap):
    if isinstance(n, ast.Global):
        set_ap |= set(n.names)
set_ap |= set(SNAP_OFF)


def _khac(a, b):
    try:
        if isinstance(a, np.ndarray) or isinstance(b, np.ndarray):
            return not (isinstance(a, np.ndarray) and isinstance(b, np.ndarray) and a.shape == b.shape and np.array_equal(a, b))
        return bool(a != b) or type(a) != type(b)
    except Exception:
        return True


# ten bi apply_params sua tai cho (vd KEO_N[0] = ...) -> cung phai ghi cung
for k, v in g1.items():
    if k in g0 and not callable(v) and not isinstance(v, type(np)) and _khac(g0[k], v):
        set_ap.add(k)

# ten bi doi luc chay (global trong ham khac apply_params) hoac bi gan cuc bo o dau do -> khong gap
mut, local_store = set(), set()
for f in ast.walk(tree):
    if isinstance(f, (ast.FunctionDef, ast.Lambda)) and f is not ap:
        for n in ast.walk(f):
            if isinstance(n, ast.Global):
                mut |= set(n.names)
            if isinstance(n, ast.Name) and isinstance(n.ctx, (ast.Store, ast.Del)):
                local_store.add(n.id)
            if isinstance(n, ast.arg):
                local_store.add(n.arg)
# bien bi sua tai cho (X.append, X[i] = ...) -> khong gap
inplace = set()
for n in ast.walk(tree):
    if isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name) and n.attr in ("append", "extend", "pop", "update", "insert", "remove", "clear", "sort"):
        inplace.add(n.value.id)
    if isinstance(n, ast.Subscript) and isinstance(n.ctx, ast.Store) and isinstance(n.value, ast.Name):
        inplace.add(n.value.id)


def foldable(v):
    if isinstance(v, SCALAR):
        return True
    if isinstance(v, (tuple, list)):
        return all(foldable(x) for x in v)
    return False


CONST = {k: v for k, v in g1.items()
         if k not in mut and k not in local_store and k not in inplace and foldable(v) and not callable(v)}


def lit(v):
    """gia tri python/numpy -> bieu thuc AST."""
    if isinstance(v, np.ndarray):
        return ast.parse(f"np.array({v.tolist()!r}, dtype=np.{v.dtype})", mode="eval").body
    if isinstance(v, (np.floating, np.integer, np.bool_)):
        return lit(v.item())
    if isinstance(v, SCALAR):
        if isinstance(v, float) and not np.isfinite(v):
            return ast.parse(f"float({str(v)!r})", mode="eval").body
        return ast.Constant(v)
    if isinstance(v, tuple):
        return ast.Tuple([lit(x) for x in v], ast.Load())
    if isinstance(v, list):
        return ast.List([lit(x) for x in v], ast.Load())
    if isinstance(v, dict):
        return ast.Dict([lit(k) for k in v], [lit(x) for x in v.values()])
    if isinstance(v, set):
        return ast.Set([lit(x) for x in v]) if v else ast.parse("set()", mode="eval").body
    raise TypeError(f"khong ghi duoc gia tri kieu {type(v)}")


# ---------- 2. danh gia tung phan ----------
class K:                                   # hang so da biet
    def __init__(self, v):
        self.v = v


def pure(n):
    for x in ast.walk(n):
        if isinstance(x, (ast.Call,)):
            if not (isinstance(x.func, ast.Name) and x.func.id in PURE_CALLS):
                return False
        if isinstance(x, (ast.NamedExpr, ast.Yield, ast.Await)):
            return False
    return True


CMP = {ast.Is: lambda a, b: a is b, ast.IsNot: lambda a, b: a is not b, ast.Eq: lambda a, b: a == b,
       ast.NotEq: lambda a, b: a != b, ast.Lt: lambda a, b: a < b, ast.Gt: lambda a, b: a > b,
       ast.LtE: lambda a, b: a <= b, ast.GtE: lambda a, b: a >= b, ast.In: lambda a, b: a in b,
       ast.NotIn: lambda a, b: a not in b}


def ev(n, loc):
    """-> K(gia tri) neu biet chac, nguoc lai None."""
    if isinstance(n, ast.Constant):
        return K(n.value)
    if isinstance(n, ast.Name):
        if n.id in loc:
            return K(loc[n.id])
        if n.id in CONST:
            return K(CONST[n.id])
        return None
    if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == "getattr" and len(n.args) == 3 \
            and isinstance(n.args[0], ast.Name) and n.args[0].id == "self" and isinstance(n.args[1], ast.Constant) \
            and n.args[1].value in DEV_ATTR:
        return K(DEV_ATTR[n.args[1].value])
    if isinstance(n, ast.Tuple):
        xs = [ev(x, loc) for x in n.elts]
        return K(tuple(x.v for x in xs)) if all(xs) else None
    if isinstance(n, ast.UnaryOp):
        a = ev(n.operand, loc)
        if a is None:
            return None
        if isinstance(n.op, ast.Not):
            return K(not a.v)
        if isinstance(n.op, ast.USub) and isinstance(a.v, (int, float)):
            return K(-a.v)
        return None
    if isinstance(n, ast.Compare):
        vals = [ev(x, loc) for x in [n.left] + n.comparators]
        if not all(vals) or not all(type(o) in CMP for o in n.ops):
            return None
        try:
            ok = all(CMP[type(o)](vals[i].v, vals[i + 1].v) for i, o in enumerate(n.ops))
        except TypeError:
            return None
        return K(ok)
    if isinstance(n, ast.BoolOp):
        vals = [ev(x, loc) for x in n.values]
        if all(vals):
            r = vals[0].v
            for x in vals[1:]:
                r = (r and x.v) if isinstance(n.op, ast.And) else (r or x.v)
            return K(r)
        return None
    return None


def simp_test(n, loc):
    """Rut gon bieu thuc dung lam dieu kien (chi quan tam dung/sai). -> K hoac node."""
    k = ev(n, loc)
    if k is not None:
        return K(bool(k.v))
    if isinstance(n, ast.UnaryOp) and isinstance(n.op, ast.Not):
        r = simp_test(n.operand, loc)
        return K(not r.v) if isinstance(r, K) else ast.UnaryOp(ast.Not(), r)
    if isinstance(n, ast.BoolOp):
        is_and = isinstance(n.op, ast.And)
        out = []
        for v in n.values:
            r = simp_test(v, loc)
            if isinstance(r, K):
                if r.v == is_and:              # and True / or False -> bo
                    continue
                if all(pure(x) for x in out):   # and False / or True -> quyet dinh
                    return K(not is_and) if not out else K(not is_and)
                out.append(ast.Constant(r.v))
                break
            out.append(r)
        if not out:
            return K(is_and)
        return out[0] if len(out) == 1 else ast.BoolOp(n.op, out)
    return n


# ---------- 3. bien doi cau lenh ----------
def local_consts(fn):
    """bien cuc bo gan DUNG 1 lan bang gia tri biet truoc -> {ten: gia tri}."""
    cnt, val = {}, {}
    for n in ast.walk(fn):
        if isinstance(n, ast.Name) and isinstance(n.ctx, (ast.Store, ast.Del)):
            cnt[n.id] = cnt.get(n.id, 0) + 1
        if isinstance(n, ast.arg):
            cnt[n.arg] = cnt.get(n.arg, 0) + 2
    for n in ast.walk(fn):
        if isinstance(n, ast.Assign) and len(n.targets) == 1 and isinstance(n.targets[0], ast.Name):
            k = ev(n.value, {})
            if k is not None and isinstance(k.v, SCALAR):
                val[n.targets[0].id] = k.v
    return {k: v for k, v in val.items() if cnt.get(k) == 1}


def is_docstr(s):
    return isinstance(s, ast.Expr) and isinstance(s.value, ast.Constant) and isinstance(s.value.value, str)


def block(stmts, loc):
    out = []
    for s in stmts:
        if is_docstr(s):
            continue
        r = stmt(s, loc)
        out.extend(r)
        if out and isinstance(out[-1], (ast.Return, ast.Raise, ast.Continue, ast.Break)):
            break                                    # lenh sau return khong bao gio chay
    return out


def nonempty(b):
    return b if b else [ast.Pass()]


def stmt(s, loc):
    if isinstance(s, ast.If):
        t = simp_test(s.test, loc)
        if isinstance(t, K):
            return block(s.body if t.v else s.orelse, loc)
        body, orelse = block(s.body, loc), block(s.orelse, loc)
        if not body and not orelse:
            return [ast.Expr(t)] if not pure(t) else []
        if not body:
            return [ast.If(ast.UnaryOp(ast.Not(), t), orelse, [])]
        return [ast.If(t, body, orelse)]
    if isinstance(s, ast.While):
        t = simp_test(s.test, loc)
        if isinstance(t, K) and not t.v:
            return block(s.orelse, loc)
        s.body = nonempty(block(s.body, loc))
        s.orelse = block(s.orelse, loc)
        return [s]
    if isinstance(s, (ast.FunctionDef, ast.AsyncFunctionDef)):
        if s.name == "apply_params":
            return []
        l2 = dict(loc)
        l2.update(local_consts(s))
        s.body = nonempty(block(s.body, l2))
        return [s]
    if isinstance(s, ast.ClassDef):
        s.body = nonempty(block(s.body, loc))
        return [s]
    for f in ("body", "orelse", "finalbody"):
        if hasattr(s, f) and isinstance(getattr(s, f), list) and getattr(s, f) and isinstance(getattr(s, f)[0], ast.stmt):
            b = block(getattr(s, f), loc)
            setattr(s, f, nonempty(b) if f == "body" else b)
    if isinstance(s, ast.Try):
        for h in s.handlers:
            h.body = nonempty(block(h.body, loc))
    # dieu kien IfExp / so sanh co the gap trong bieu thuc
    s = ExprFold(loc).visit(s)
    if isinstance(s, ast.Expr) and isinstance(s.value, ast.Call) and isinstance(s.value.func, ast.Name) \
            and s.value.func.id == "apply_params":
        return []
    return [s]


class ExprFold(ast.NodeTransformer):
    def __init__(self, loc):
        self.loc = loc

    def visit_FunctionDef(self, n):
        return n                                     # da xu ly rieng

    def visit_IfExp(self, n):
        self.generic_visit(n)
        t = simp_test(n.test, self.loc)
        if isinstance(t, K):
            return n.body if t.v else n.orelse
        n.test = t
        return n

    def visit_Call(self, n):
        self.generic_visit(n)
        k = ev(n, self.loc)
        if k is not None and isinstance(n.func, ast.Name) and n.func.id == "getattr":
            return ast.Constant(k.v)
        return n


# ---------- 4. don cai khong dung ----------
def used_names(t):
    names, attrs = set(), set()
    for n in ast.walk(t):
        if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load):
            names.add(n.id)
        if isinstance(n, ast.Attribute) and isinstance(n.ctx, ast.Load):
            attrs.add(n.attr)
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id in ("getattr", "hasattr", "setattr") \
                and len(n.args) >= 2 and isinstance(n.args[1], ast.Constant):
            attrs.add(n.args[1].value)               # getattr(self, "ten")
        if isinstance(n, ast.AugAssign):             # x += 1 cung la doc x
            if isinstance(n.target, ast.Attribute):
                attrs.add(n.target.attr)
            if isinstance(n.target, ast.Name):
                names.add(n.target.id)
    return names, attrs


def noop_methods(t):
    out, busy = set(), set()
    for n in ast.walk(t):
        if isinstance(n, ast.FunctionDef):
            b = [s for s in n.body if not isinstance(s, ast.Pass)]
            if not b or (len(b) == 1 and isinstance(b[0], ast.Return) and b[0].value is None):
                out.add(n.name)
            else:
                busy.add(n.name)
    return out - busy


def prune(t):
    names, attrs = used_names(t)
    noop = noop_methods(t)

    def keep_stmt(s, top):
        if isinstance(s, ast.FunctionDef) and not s.name.startswith("__") and s.name not in ("reset", "load_policy"):
            if s.name not in names and s.name not in attrs:
                return False
        if isinstance(s, ast.Expr) and isinstance(s.value, ast.Call):
            f = s.value.func
            fname = f.attr if isinstance(f, ast.Attribute) else (f.id if isinstance(f, ast.Name) else None)
            if fname in noop and fname not in ("print",):
                return False
        if isinstance(s, ast.Assign) and pure(s.value):
            tg = s.targets[0] if len(s.targets) == 1 else None
            els = tg.elts if isinstance(tg, ast.Tuple) else ([tg] if tg is not None else [])
            if els and all(isinstance(e, ast.Attribute) and isinstance(e.value, ast.Name) and e.value.id == "self"
                           and e.attr not in attrs for e in els):
                return False
            if top and els and all(isinstance(e, ast.Name) and e.id not in names for e in els):
                return False
        return True

    def walk(body, top):
        out = []
        for s in body:
            if not keep_stmt(s, top):
                continue
            for f in ("body", "orelse", "finalbody"):
                b = getattr(s, f, None)
                if isinstance(b, list) and b and isinstance(b[0], ast.stmt):
                    nb = walk(b, False)
                    setattr(s, f, nb if (nb or f != "body") else [ast.Pass()])
            if isinstance(s, ast.Try):
                for h in s.handlers:
                    h.body = walk(h.body, False) or [ast.Pass()]
            if isinstance(s, ast.If) and all(isinstance(x, ast.Pass) for x in s.body) and not s.orelse and pure(s.test):
                continue
            out.append(s)
        return out

    t.body = walk(t.body, True)
    return t


# ---------- 5. ghi cung tham so ----------
def bake(t):
    """bo gan mac dinh cua cac tham so apply_params, them khoi gia tri cuoi truoc load_policy."""
    names = sorted(k for k in set_ap if k in g1 and not callable(g1[k]))
    # ten nao duoc doc o code cap module (chay luc import) -> giu gan mac dinh
    top_read = set()
    for s in t.body:
        if not isinstance(s, (ast.FunctionDef, ast.ClassDef)):
            for n in ast.walk(s):
                if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load):
                    top_read.add(n.id)
    fdefs = {s.name: s for s in t.body if isinstance(s, ast.FunctionDef)}
    for s in t.body:                                 # ham duoc goi luc import -> ten no doc cung tinh
        if not isinstance(s, (ast.FunctionDef, ast.ClassDef)):
            for n in ast.walk(s):
                if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id in fdefs:
                    for m in ast.walk(fdefs[n.func.id]):
                        if isinstance(m, ast.Name) and isinstance(m.ctx, ast.Load):
                            top_read.add(m.id)
    newbody = []
    for s in t.body:
        if isinstance(s, ast.Assign) and len(s.targets) == 1:
            tg = s.targets[0]
            els = tg.elts if isinstance(tg, ast.Tuple) else [tg]
            if all(isinstance(e, ast.Name) for e in els) and all(e.id in names and e.id not in top_read for e in els):
                continue
        newbody.append(s)
    i = next(j for j, s in enumerate(newbody) if isinstance(s, ast.FunctionDef) and s.name == "load_policy")
    khoi = [ast.Assign([ast.Name(k, ast.Store())], lit(g1[k])) for k in names]
    t.body = newbody[:i] + khoi + newbody[i:]
    return t


t = tree
t.body = block(t.body, {})
t = bake(t)
for _ in range(10):
    s0 = ast.unparse(ast.fix_missing_locations(t))
    t = ast.parse(s0)
    t.body = block(t.body, {})
    t = prune(t)
    ast.fix_missing_locations(t)
    if ast.unparse(t) == s0:
        break
ast.fix_missing_locations(t)
code = ast.unparse(t) + "\n"
_n, _a = used_names(ast.parse(code))
_imp = [m for m in ("os", "time", "zlib", "struct") if m in _n]
code = code.replace("import os, time, zlib, struct\n", ("import " + ", ".join(_imp) + "\n") if _imp else "", 1)
compile(code, OUT, "exec")
open(OUT, "w").write(code)
print(f"{SRC}: {len(open(SRC).read().splitlines())} dong -> {OUT}: {len(code.splitlines())} dong")
