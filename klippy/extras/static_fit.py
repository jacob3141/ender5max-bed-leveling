# Ausgleichsrechnung fuer statische Mesh-Laeufe (wird von prtouch_v2 STATIC_MESH_AVG benutzt).
# Modell pro gueltigem Messwert: z = m_Punkt + o_Lauf (+ c * (T - T_ref))
# Ungueltige Messungen (Fallback / flache Kontaktsteigung) werden ausgelassen.
import numpy as np


def fit(runs, nx, ny, use_temp, t_ref=70.):
    """runs: Liste von dicts {(i, j): (z, T, ok)}.
    Rueckgabe: dict mit mesh (ny x nx, Niveau = Mittel der Laeufe, auf t_ref bezogen),
    sd (Einzelstreuung), c (mm/C), offs (Versatz je Lauf, Summe 0), nvalid (ny x nx), missing (Liste)."""
    keys = [(i, j) for j in range(ny) for i in range(nx)]
    kidx = dict((k, n) for n, k in enumerate(keys))
    R = len(runs)
    ncol = len(keys) + (R - 1) + (1 if use_temp else 0)
    rows, rhs = [], []
    nvalid = dict((k, 0) for k in keys)
    for r_i, run in enumerate(runs):
        for k in keys:
            z, T, ok = run[k]
            if not ok:
                continue
            row = np.zeros(ncol)
            row[kidx[k]] = 1.
            if r_i > 0:
                row[len(keys) + r_i - 1] = 1.
            if use_temp:
                row[-1] = T - t_ref
            rows.append(row)
            rhs.append(z)
            nvalid[k] += 1
    missing = [k for k in keys if nvalid[k] == 0]
    # Punkte ohne gueltigen Wert: Spalte bleibt leer -> separat behandeln
    A = np.array(rows)
    b = np.array(rhs)
    used = [n for n in range(ncol) if n >= len(keys) or nvalid[keys[n]] > 0]
    A2 = A[:, used]
    sol2, _, rank, _ = np.linalg.lstsq(A2, b, rcond=None)
    sol = np.zeros(ncol)
    sol[used] = sol2
    res = b - A2.dot(sol2)
    dof = max(1, len(b) - rank)
    sd = float(np.sqrt((res ** 2).sum() / dof))
    offs = np.concatenate([[0.], sol[len(keys):len(keys) + R - 1]])
    level = float(offs.mean())
    c = float(sol[-1]) if use_temp else 0.
    mesh = [[0.] * nx for _ in range(ny)]
    for k in keys:
        i, j = k
        if nvalid[k] > 0:
            mesh[j][i] = float(sol[kidx[k]]) + level
        else:
            # Notbehelf: Median aller (auch ungueltiger) Werte, temperaturkorrigiert (robust gegen Ausreisser)
            vals = sorted(run[k][0] - c * (run[k][1] - t_ref) for run in runs)
            n = len(vals)
            mesh[j][i] = vals[n // 2] if n % 2 else 0.5 * (vals[n // 2 - 1] + vals[n // 2])
    return {'mesh': mesh, 'sd': sd, 'c': c, 'offs': [float(o - level) for o in offs],
            'nvalid': [[nvalid[(i, j)] for i in range(nx)] for j in range(ny)], 'missing': missing,
            'n': len(b)}


def best(runs, nx, ny, mode='auto', t_ref=70., min_gain=0.0005):
    """mode: 'auto' (Temperatur nur, wenn sie die Streuung deutlich senkt), 'on', 'off'."""
    f0 = fit(runs, nx, ny, False, t_ref)
    if mode == 'off':
        return f0, f0, None
    f1 = fit(runs, nx, ny, True, t_ref)
    if mode == 'on' or f1['sd'] < f0['sd'] - min_gain:
        return f1, f0, f1
    return f0, f0, f1
