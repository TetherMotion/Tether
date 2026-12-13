#!/usr/bin/env python3
"""fit_tc_spline.py — generate the thermocouple inverse-spline tables in
include/tether/control/thermal/ThermocoupleSplineTables.hpp.

Self-contained: parses the ITS-90 forward coefficient tables from
Thermocouple.hpp, builds a dense (t, E) reference by evaluating the forward
polynomials, computes the fold singularities (real zeros of the cold-piece
derivative) that dictate the sqrt-element coordinate, runs a greedy
mixed-family spline fit, verifies the result in simulated float32 arithmetic
and emits the coefficient tables as a C++ header.

Requires: numpy. Runtime: a few minutes (greedy bisection search).

Usage: python3 tools/control/fit_tc_spline.py [--check]
"""
import numpy as np
import re
import sys
import os
import multiprocessing as mp

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
TC_HEADER = os.path.join(ROOT, 'include/tether/control/thermal/Thermocouple.hpp')
OUT_HEADER = os.path.join(ROOT, 'include/tether/control/thermal/ThermocoupleSplineTables.hpp')

src = open(TC_HEADER).read()

def coeffs(name):
    m = re.search(name + r'\s*=\s*\{([^}]*)\}', src)
    return np.array([float(x.strip()) for x in
                     m.group(1).replace('\n', ' ').split(',') if x.strip()])

K_EXP = coeffs('kTcK_exp')  # amplitude, coefficient, offset for t > 0

TYPES = "BEJKNRST"
RANGES = {'B': (42.14, 1820.0), 'E': (-270, 1000), 'J': (-210, 1200),
          'K': (-270, 1372), 'N': (-270, 1300), 'R': (-50, 1768.1),
          'S': (-50, 1768.1), 'T': (-270, 400)}
# interior forward-piece joints in t: inverse is piecewise-analytic there
JOINTS = {'B': [630.615], 'E': [0.0], 'J': [760.0], 'K': [0.0], 'N': [0.0],
          'R': [1064.18, 1664.5], 'S': [1064.18, 1664.5], 'T': [0.0]}
# piecewise forward boundaries in t per type: list of (tmax, coeff-name)
FORWARD_PIECES = {
    'B': [(630.615, 'kTcB_f1'), (1e9, 'kTcB_f2')],
    'E': [(0.0, 'kTcE_f1'), (1e9, 'kTcE_f2')],
    'J': [(760.0, 'kTcJ_f1'), (1e9, 'kTcJ_f2')],
    'K': [(0.0, 'kTcK_f1'), (1e9, 'kTcK_f2')],
    'N': [(0.0, 'kTcN_f1'), (1e9, 'kTcN_f2')],
    'R': [(1064.18, 'kTcR_f1'), (1664.5, 'kTcR_f2'), (1e9, 'kTcR_f3')],
    'S': [(1064.18, 'kTcS_f1'), (1664.5, 'kTcS_f2'), (1e9, 'kTcS_f3')],
    'T': [(0.0, 'kTcT_f1'), (1e9, 'kTcT_f2')],
}

def forward(ty, t):
    """evaluate ITS-90 forward emf in mV at temperature t (numpy)."""
    t = np.asarray(t, dtype=float)
    out = np.empty_like(t)
    for tmax, name in FORWARD_PIECES[ty]:
        m = t <= tmax
        if not np.any(m):
            continue
        c = coeffs(name)
        out[m] = np.polyval(c[::-1], t[m])
        if ty == 'K' and tmax > 0.0:
            d = t[m] - K_EXP[2]
            out[m] += K_EXP[0] * np.exp(K_EXP[1] * d * d)
        t = t.copy()
        t[m] = np.inf  # consumed
        if np.all(np.isinf(t)):
            break
    return out

def cold_fold(ty):
    """real zero of the cold-piece derivative nearest below the range start."""
    name = FORWARD_PIECES[ty][0][1]
    c = coeffs(name)
    dc = np.array([i * c[i] for i in range(1, len(c))])
    rts = np.roots(dc[::-1])
    lo = RANGES[ty][0]
    real = sorted(r.real for r in rts if abs(r.imag) < 1e-7 and r.real < lo + 25.0)
    # pick the nearest one below (or nearest overall if none below)
    below = [r for r in real if r < lo]
    tf = below[-1] if below else real[0]
    cf = coeffs(name)
    ef = float(np.polyval(cf[::-1], tf))
    return tf, ef

def build_reference(ty, n=200001):
    lo, hi = RANGES[ty]
    t = np.linspace(lo, hi, n)
    e = forward(ty, t)
    o = np.argsort(e)
    return e[o].copy(), t[o].copy()

def coord(ea, eb, fam, ef, ev):
    if fam == 'pow':
        return 2 * (ev - ea) / (eb - ea) - 1
    u = np.sqrt(np.maximum(ev - ef, 1e-300))
    ua = np.sqrt(ea - ef)
    ub = np.sqrt(eb - ef)
    return 2 * (u - ua) / (ub - ua) - 1

def fit_err_only(es, ts, ea, eb, fam, deg, ef):
    from numpy.polynomial import chebyshev as C
    m = (es >= ea) & (es <= eb)
    if m.sum() < deg + 2:
        return np.inf
    ee, tt = es[m], ts[m]
    x = coord(ea, eb, fam, ef, ee)
    ox = np.argsort(x)
    x, ttx = x[ox], tt[ox]
    nn = deg + 1
    xn = np.cos((2 * np.arange(nn) + 1) * np.pi / (2 * nn))
    yn = np.interp(xn, x, ttx)
    cf = C.chebfit(xn, yn, deg)
    return float(np.abs(C.chebval(x, cf) - ttx).max())

def fit_elem(es, ts, ea, eb, fam, deg, ef):
    """final normalized-y Chebyshev fit; returns coeffs in power basis, meta."""
    from numpy.polynomial import chebyshev as C
    m = (es >= ea - 1e-9) & (es <= eb + 1e-9)
    ee, tt = es[m], ts[m]
    x = coord(ea, eb, fam, ef, ee)
    ox = np.argsort(x)
    xx, ttx = x[ox], tt[ox]
    tmid = 0.5 * (ttx.max() + ttx.min())
    tscale = 0.5 * (ttx.max() - ttx.min())
    y = (ttx - tmid) / tscale
    nn = deg + 1
    xn = np.cos((2 * np.arange(nn) + 1) * np.pi / (2 * nn))
    yn = np.interp(xn, xx, y)
    cf = C.chebfit(xn, yn, deg)
    pw = C.cheb2poly(cf)  # ascending powers, x in [-1,1]
    pred = tmid + tscale * C.chebval(xx, cf)
    err = float(np.abs(pred - ttx).max())
    return pw, tmid, tscale, err

def max_width(es, ts, i0, fam, deg, ef, tol, imax):
    def err_at(i1):
        return fit_err_only(es[i0:i1], ts[i0:i1], es[i0],
                            es[min(i1 - 1, imax - 1)], fam, deg, ef)
    lo = min(i0 + deg + 3, imax - 1)
    step = 32
    feas = None
    infeas = None
    probe = lo
    while probe <= imax:
        if err_at(probe) <= tol:
            feas = probe
            if probe >= imax:
                return imax
            probe = min(probe + step, imax)
            step = min(step * 2, 4096)
        else:
            infeas = probe
            break
    if feas is None:
        return i0 + deg + 2
    if infeas is None:
        return feas
    a, b = feas, infeas
    while b - a > 4:
        mid = (a + b) // 2
        if err_at(mid) <= tol:
            a = mid
        else:
            b = mid
    return a

def build_type(ty, tol=3e-4):
    es, ts = build_reference(ty)
    imax = len(es)
    elo, ehi = es[0], es[-1]
    o = np.argsort(ts)
    tss, ess = ts[o], es[o]
    forced = []
    for tj in JOINTS[ty]:
        ej = float(np.interp(tj, tss, ess))
        if elo + 1e-9 < ej < ehi - 1e-9:
            forced.append(ej)
    tf, ef = cold_fold(ty)
    fams = [('pow', d) for d in (2, 3, 4, 5, 6, 8, 10, 12)] + \
           [('sqrt', d) for d in (4, 6, 8, 10, 12, 14)]
    elems = []
    i0 = 0
    while i0 < imax - 8:
        cap = imax
        for fj in forced:
            if fj > es[i0] + 1e-12:
                cap = min(cap, int(np.searchsorted(es, fj)))
                break
        best = None
        for fam, deg in fams:
            i1 = max_width(es, ts, i0, fam, deg, ef, tol, cap)
            width = i1 - i0
            cost = deg + 1 + (8 if fam == 'sqrt' else 0)
            key = (width, -cost)
            if best is None or key > (best[0], -best[2]):
                best = (width, i1, cost, fam, deg)
        width, i1, cost, fam, deg = best
        if width < 9:
            i0 += 1
            continue
        ea = es[i0]
        eb = es[min(i1 - 1, imax - 1)]
        pw, tmid, tscale, err = fit_elem(es, ts, ea, eb, fam, deg, ef)
        elems.append(dict(ea=float(ea), eb=float(eb), fam=fam, deg=deg,
                          pw=[float(v) for v in pw], tmid=float(tmid),
                          tscale=float(tscale), ef=float(ef), err=err))
        i0 = i1
    return ty, elems, tf, ef

# -------------------------------------------------------------------
# float32 verification of the complete evaluation pipeline
# -------------------------------------------------------------------
def elem_affine(el):
    """float32 affine constants x = z*k1 + k0."""
    if el['fam'] == 'pow':
        k1 = np.float32(2.0 / (el['eb'] - el['ea']))
        k0 = np.float32(-1.0) - np.float32(el['ea']) * k1
    else:
        ua = np.sqrt(el['ea'] - el['ef'])
        ub = np.sqrt(el['eb'] - el['ef'])
        k1 = np.float32(2.0 / (ub - ua))
        k0 = np.float32(-1.0) - np.float32(ua) * k1
    return float(k1), float(k0)


def eval32(el, ev):
    ev = np.float32(ev)
    k1v, k0v = elem_affine(el)
    k1 = np.float32(k1v)
    k0 = np.float32(k0v)
    if el['fam'] == 'pow':
        x = np.float32(ev * k1 + k0)
    else:
        ef = np.float32(el['ef'])
        u = np.float32(np.sqrt(np.float32(ev - ef)))
        x = np.float32(u * k1 + k0)
    y = np.float32(0.0)
    for c in reversed(el['pw']):
        y = np.float32(y * x + np.float32(c))
    return float(np.float32(np.float32(el['tmid']) + np.float32(el['tscale']) * y))

def eval64(el, ev):
    if el['fam'] == 'pow':
        x = 2 * (ev - el['ea']) / (el['eb'] - el['ea']) - 1
    else:
        u = np.sqrt(ev - el['ef'])
        ua = np.sqrt(el['ea'] - el['ef'])
        ub = np.sqrt(el['eb'] - el['ef'])
        x = 2 * (u - ua) / (ub - ua) - 1
    y = 0.0
    for c in reversed(el['pw']):
        y = y * x + c
    return el['tmid'] + el['tscale'] * y

def verify(ty, elems):
    es, ts = build_reference(ty)
    idx = np.arange(0, len(es), 11)
    e64 = e32 = 0.0
    worst32 = 0.0
    for i in idx:
        ev = es[i]
        tv = ts[i]
        hit = None
        for el in elems:
            if el['ea'] - 1e-9 <= ev <= el['eb'] + 1e-9:
                hit = el
                break
        if hit is None:
            # nearest element (microscopic tiling gap)
            hit = min(elems, key=lambda q: min(abs(ev - q['ea']), abs(ev - q['eb'])))
        e64 = max(e64, abs(eval64(hit, ev) - tv))
        e = abs(eval32(hit, ev) - tv)
        if e > e32:
            e32 = e
            worst32 = float(tv)
    return e64, e32, worst32

def fmt_elem_tables(ty, elems):
    """emit C++ constexpr tables for one type."""
    lines = []
    coef_flat = []
    rows = []
    for el in elems:
        off = len(coef_flat)
        coef_flat.extend(el['pw'])
        rows.append((el, off))
    name = f'kTcSpline{ty}'
    lines.append(f'inline constexpr TcSplineCoef {name}Coefs[] = {{')
    for i in range(0, len(coef_flat), 4):
        grp = ', '.join(f'{v:.9e}F' for v in coef_flat[i:i + 4])
        lines.append('    ' + grp + ',')
    lines.append('};')
    lines.append(f'inline constexpr TcSplineElem {name}Elems[] = {{')
    for el, off in rows:
        isq = 1 if el['fam'] == 'sqrt' else 0
        k1v, k0v = elem_affine(el)
        lines.append('    {' +
                     f'{el["ea"]:.9e}F, {el["eb"]:.9e}F, {el["ef"]:.9e}F, '
                     f'{k1v:.9e}F, {k0v:.9e}F, '
                     f'{el["tmid"]:.9e}F, {el["tscale"]:.9e}F, '
                     f'{isq}, {off}, {len(el["pw"])}' + '},')
    lines.append('};')
    lines.append(f'inline constexpr TcSplineTable {name} = '
                 f'{{{name}Elems, {name}Coefs, '
                 f'{len(rows)}, {elems[0]["ea"]:.9e}F, {elems[-1]["eb"]:.9e}F}};')
    return '\n'.join(lines)

def main():
    print('fitting (this takes a few minutes)...', flush=True)
    with mp.Pool(min(8, mp.cpu_count())) as pool:
        results = pool.map(build_type, list(TYPES))
    results.sort(key=lambda r: TYPES.index(r[0]))
    report = []
    out = []
    for ty, elems, tf, ef in results:
        e64, e32, worst = verify(ty, elems)
        nc = sum(len(el['pw']) for el in elems)
        report.append((ty, len(elems), nc, e64, e32, worst, tf, ef))
        out.append((ty, elems))
    print(f"\n{'ty':3}{'elems':>6}{'coeffs':>7}{'err64':>10}{'err32':>10}{'worst@t':>9}")
    for ty, ne, nc, e64, e32, worst, tf, ef in report:
        print(f'{ty:3}{ne:6d}{nc:7d}{e64:10.2e}{e32:10.2e}{worst:9.1f}')
    hdr = []
    hdr.append('// Generated by tools/control/fit_tc_spline.py — do not edit by hand.')
    hdr.append('// Mixed pow/sqrt-fold spline inverse for ITS-90 thermocouples;')
    hdr.append('// float32-verified max error vs the forward reference:')
    for ty, ne, nc, e64, e32, worst, tf, ef in report:
        hdr.append(f'//   {ty}: {ne} elements, {nc} coeffs, '
                   f'f64 {e64:.1e} C, f32 {e32:.1e} C')
    hdr.append('')
    hdr.append('#pragma once')
    hdr.append('')
    hdr.append('#include <cstddef>')
    hdr.append('#include <cstdint>')
    hdr.append('')
    hdr.append('namespace tether::control::thermal::detail {')
    hdr.append('')
    hdr.append('struct TcSplineElem {')
    hdr.append('    float ea, eb;      // emf coverage [mV]')
    hdr.append('    float ef;          // fold emf for sqrt elements')
    hdr.append('    float k1, k0;      // coordinate affine: x = z*k1 + k0 in [-1,1]')
    hdr.append('    float tmid, tscale;// output reconstruction t = tmid + tscale*y')
    hdr.append('    std::uint8_t sqrt; // 1: z = sqrt(e-ef), 0: z = e')
    hdr.append('    std::uint8_t coefOff;')
    hdr.append('    std::uint8_t coefCnt;')
    hdr.append('};')
    hdr.append('')
    hdr.append('struct TcSplineTable {')
    hdr.append('    const TcSplineElem* elems;')
    hdr.append('    const float* coefs;')
    hdr.append('    std::size_t nElems;')
    hdr.append('    float eMin, eMax;')
    hdr.append('};')
    hdr.append('')
    hdr.append('using TcSplineCoef = float;')
    hdr.append('')
    for ty, elems in out:
        hdr.append(fmt_elem_tables(ty, elems))
        hdr.append('')
    hdr.append('} // namespace tether::control::thermal::detail')
    hdr.append('')
    open(OUT_HEADER, 'w').write('\n'.join(hdr))
    print(f'\nwrote {OUT_HEADER}')
    worst32 = max(r[4] for r in report)
    if worst32 > 1e-3:
        print(f'WARNING: worst float32 error {worst32:.2e} exceeds 1e-3 C target')
        return 1
    return 0

if __name__ == '__main__':
    sys.exit(main())
