"""
╔══════════════════════════════════════════════════════════════════════════════╗
║  NLC Project — MILP-Based Multi-Stage Production Scheduling Engine          ║
║  Solver: Pyomo + Gurobi (falls back to CBC/GLPK if Gurobi not available)    ║
║  Author: NLC Operations Research Team                                        ║
╚══════════════════════════════════════════════════════════════════════════════╝

MATHEMATICAL MODEL OVERVIEW
─────────────────────────────
Sets:
  I   — Orders (sales orders, indexed by order_ref)
  J   — Work Centers
  O_i — Operations required for order i (from routing explosion)
  K   — (i, op_seq) job-operation tuples

Decision Variables:
  x[k,j]   ∈ {0,1}   — 1 if operation k is assigned to work center j
  S[k]     ≥ 0        — Start time (hours from planning horizon t=0)
  F[k]     ≥ 0        — Finish time
  L[i]     ≥ 0        — Lateness of order i (hours beyond due date)
  y[k1,k2,j] ∈ {0,1} — 1 if operation k1 precedes k2 on WC j

Objective:
  min Σ_i  w_i * L[i]          (weighted total lateness)

Constraints:
  C1  — Every operation assigned to exactly one eligible WC
  C2  — Finish = Start + ProcessTime
  C3  — Lateness ≥ Finish_last_op(i) − DueDate_i
  C4  — Non-overlap (Big-M disjunctive): jobs on same WC don't overlap
  C5  — Routing precedence: op k+1 starts after op k finishes
  C6  — Release date: each order's first op starts ≥ release date
  C7  — WC shift capacity: total scheduled hours ≤ available shift hours
  C8  — Inventory feasibility: required materials ≤ available inventory
"""

import os, sys, time, warnings
import pandas as pd
import numpy as np

warnings.filterwarnings("ignore")

# Reconfigure stdout/stderr to UTF-8
if hasattr(sys.stdout, 'reconfigure'):
    try:
        sys.stdout.reconfigure(encoding='utf-8')
    except Exception:
        pass

# ─── Pyomo import ───────────────────────────────────────────────────────────
try:
    from pyomo.environ import (
        ConcreteModel, Set, Param, Var, Objective, Constraint,
        Binary, NonNegativeReals, minimize, value, SolverFactory,
        ConstraintList
    )
    PYOMO_OK = True
except ImportError:
    PYOMO_OK = False
    print("Pyomo not found. Install with: pip install pyomo")
    sys.exit(1)

# ─── Paths ───────────────────────────────────────────────────────────────────
BASE   = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA   = os.path.join(BASE, "input_data")
OUTPUT = os.path.join(BASE, "output")
os.makedirs(OUTPUT, exist_ok=True)

HORIZON_HR = 24 * 20   # 20-day planning horizon in hours
BIG_M      = HORIZON_HR + 1000
PLANNING_START = pd.Timestamp("2024-01-25 08:00")  # t = 0


# ══════════════════════════════════════════════════════════════════════════════
# 1.  DATA LOADING & PREPROCESSING
# ══════════════════════════════════════════════════════════════════════════════

class DataLoader:
    def __init__(self):
        self.so  = pd.read_csv(f"{DATA}/sales_orders.csv", parse_dates=["due_date","release_date"])
        self.bom = pd.read_csv(f"{DATA}/bill_of_materials.csv")
        self.wc  = pd.read_csv(f"{DATA}/work_centers.csv")
        self.rt  = pd.read_csv(f"{DATA}/routing_master.csv")
        self.inv = pd.read_csv(f"{DATA}/inventory.csv")
        self.cal = pd.read_csv(f"{DATA}/production_calendar.csv", parse_dates=["date"])

    # ── convert timestamps to planning-horizon hours ──────────────────────────
    def to_horizon_hr(self, ts):
        return max(0.0, (ts - PLANNING_START).total_seconds() / 3600)

    # ── BOM explosion: given order, return dict {item_code: total_qty} ────────
    def explode_bom(self, product, qty, max_level=3):
        required = {}
        queue = [(product, qty, 0)]
        while queue:
            prod, q, lvl = queue.pop()
            rows = self.bom[self.bom["product"] == prod]
            for _, r in rows.iterrows():
                needed = q * r["bom_qty"] * (1 + r["scrap_pct"] / 100)
                code   = r["item_code"]
                required[code] = required.get(code, 0) + needed
                if r["item_type"] == "SUBASSEMBLY" and lvl < max_level:
                    queue.append((code, needed, lvl + 1))
        return required

    # ── Inventory feasibility check ───────────────────────────────────────────
    def check_inventory(self, product, qty):
        required = self.explode_bom(product, qty)
        inv_map  = {r["item_code"]: r["onhand_qty"] - r["reserved_qty"]
                    for _, r in self.inv.iterrows()}
        shortages = {}
        for code, need in required.items():
            avail = inv_map.get(code, 0)
            if need > avail:
                shortages[code] = round(need - avail, 2)
        return shortages

    # ── Build jobs from routing for an order ─────────────────────────────────
    def build_jobs(self, order_ref, product, qty, release_hr, due_hr):
        """
        Returns list of job dicts, one per (order, item, op_seq).
        Jobs include all subassembly operations + final product operations.
        """
        jobs = []
        # Collect items that need to be MADE (have routing entries)
        items_to_schedule = [product]
        bom_rows = self.bom[self.bom["make_buy"] == "MAKE"]
        # Level-1 subassemblies
        for _, b in bom_rows[bom_rows["product"] == product].iterrows():
            items_to_schedule.append(b["item_code"])

        for item in items_to_schedule:
            item_qty = qty if item == product else qty  # simplified
            rt_rows = self.rt[self.rt["item_code"] == item].sort_values("op_seq")
            for _, r in rt_rows.iterrows():
                # Eligible WCs: primary + alternates
                eligible = [r["wc_id"]]
                if pd.notna(r["can_alternate"]) and r["can_alternate"] != "":
                    eligible += [w.strip() for w in str(r["can_alternate"]).split(",")]

                job_id = f"{order_ref}_{item}_OP{int(r['op_seq'])}"
                jobs.append({
                    "job_id":      job_id,
                    "order_ref":   order_ref,
                    "item_code":   item,
                    "op_seq":      int(r["op_seq"]),
                    "operation":   r["operation"],
                    "eligible_wc": eligible,
                    "std_time_min": r["std_time_min_per_unit"],
                    "setup_min":   r["setup_min"],
                    "item_qty":    item_qty,
                    "release_hr":  release_hr,
                    "due_hr":      due_hr,
                    "is_final_op": False,  # will be set below
                })

        # Mark the last operation of the finished product as the order completion
        fp_ops = [j for j in jobs if j["item_code"] == product]
        if fp_ops:
            last = max(fp_ops, key=lambda x: x["op_seq"])
            last["is_final_op"] = True

        return jobs

    # ── Compute process time (hours) ──────────────────────────────────────────
    def process_time_hr(self, job, wc_row):
        eff  = float(wc_row["efficiency"])
        cap  = float(wc_row["capacity_uph"])
        qty  = float(job["item_qty"])
        std  = float(job["std_time_min"]) / 60       # hours per unit
        proc = qty * std / eff                        # actual production hours
        setup   = float(job["setup_min"]) / 60
        cleanup = float(wc_row["cleanup_min"]) / 60
        return round(setup + proc + cleanup, 4)

    # ── WC shift capacity (hours over planning horizon) ───────────────────────
    def wc_capacity_hr(self, wc_id):
        rows = self.cal[self.cal["wc_id"] == wc_id]
        return float(rows["available_hr"].sum())

    def load(self):
        self.wc_index = {r["wc_id"]: r for _, r in self.wc.iterrows()}
        all_jobs = []
        for _, o in self.so.iterrows():
            rel_hr = self.to_horizon_hr(o["release_date"])
            due_hr = self.to_horizon_hr(o["due_date"])
            jobs   = self.build_jobs(
                o["order_ref"], o["product"], o["qty"], rel_hr, due_hr)
            all_jobs.extend(jobs)

        self.jobs     = all_jobs
        self.job_ids  = [j["job_id"] for j in all_jobs]
        self.job_map  = {j["job_id"]: j for j in all_jobs}
        self.wc_ids   = list(self.wc["wc_id"])
        self.order_ids = list(self.so["order_ref"])

        # Pre-compute process times
        self.pt = {}
        for j in all_jobs:
            for wc in j["eligible_wc"]:
                if wc in self.wc_index:
                    self.pt[(j["job_id"], wc)] = self.process_time_hr(
                        j, self.wc_index[wc])

        # Due hours per order
        self.due_hr = {}
        self.priority = {}
        for _, o in self.so.iterrows():
            self.due_hr[o["order_ref"]]   = self.to_horizon_hr(o["due_date"])
            self.priority[o["order_ref"]] = int(o["priority"])

        # Order → final job (last op of final product)
        self.order_final_job = {}
        for j in all_jobs:
            if j["is_final_op"]:
                self.order_final_job[j["order_ref"]] = j["job_id"]

        return self


# ══════════════════════════════════════════════════════════════════════════════
# 2.  PYOMO MILP MODEL
# ══════════════════════════════════════════════════════════════════════════════

def build_pyomo_model(dl):
    print("\n[PYOMO] Building MILP model ...")
    t0   = time.time()
    m    = ConcreteModel("NLC_MultiStage_MILP")

    jobs    = dl.job_ids
    job_map = dl.job_map
    orders  = dl.order_ids
    wcs     = dl.wc_ids

    # ── Sets ─────────────────────────────────────────────────────────────────
    m.JOBS   = Set(initialize=jobs)
    m.ORDERS = Set(initialize=orders)
    m.WCS    = Set(initialize=wcs)

    # Eligible (job, wc) pairs
    eligible_pairs = [(j, w) for j in jobs for w in job_map[j]["eligible_wc"] if w in wcs]
    m.ELG    = Set(initialize=eligible_pairs, dimen=2)

    # Overlap pairs: same-WC potential conflicts
    overlap_triples = []
    for j1 in jobs:
        for j2 in jobs:
            if j1 >= j2:
                continue
            for w in wcs:
                if w in job_map[j1]["eligible_wc"] and w in job_map[j2]["eligible_wc"]:
                    overlap_triples.append((j1, j2, w))
    m.OVL = Set(initialize=overlap_triples, dimen=3)

    # Precedence pairs: same order, consecutive ops
    prec_pairs = []
    for order in orders:
        order_jobs = sorted(
            [j for j in jobs if job_map[j]["order_ref"] == order],
            key=lambda j: (job_map[j]["item_code"], job_map[j]["op_seq"])
        )
        # Group by item
        from itertools import groupby
        for item, grp in groupby(order_jobs, key=lambda j: job_map[j]["item_code"]):
            grp_list = list(grp)
            for idx in range(len(grp_list) - 1):
                prec_pairs.append((grp_list[idx], grp_list[idx+1]))
    m.PREC = Set(initialize=prec_pairs, dimen=2)

    # ── Parameters ───────────────────────────────────────────────────────────
    m.pt      = Param(m.ELG, initialize=lambda m,j,w: dl.pt.get((j,w), 9999))
    m.due     = Param(m.ORDERS, initialize=dl.due_hr)
    m.weight  = Param(m.ORDERS, initialize=lambda m,i: 4 - dl.priority[i])  # higher prio → higher weight
    m.rel_hr  = Param(m.JOBS,   initialize=lambda m,j: job_map[j]["release_hr"])
    m.wc_cap  = Param(m.WCS,    initialize=lambda m,w: dl.wc_capacity_hr(w))

    # ── Decision Variables ───────────────────────────────────────────────────
    m.x = Var(m.ELG,  domain=Binary,          doc="1 if job j assigned to WC w")
    m.S = Var(m.JOBS, domain=NonNegativeReals, doc="Start time (hours)")
    m.F = Var(m.JOBS, domain=NonNegativeReals, doc="Finish time (hours)")
    m.L = Var(m.ORDERS, domain=NonNegativeReals, doc="Lateness (hours)")
    m.y = Var(m.OVL,  domain=Binary, doc="1 if job j1 precedes j2 on WC w")

    # ── Objective ────────────────────────────────────────────────────────────
    m.OBJ = Objective(
        expr=sum(m.weight[i] * m.L[i] for i in orders),
        sense=minimize
    )

    # ── Constraints ──────────────────────────────────────────────────────────

    # C1: every job assigned to exactly one eligible WC
    m.c_assign = Constraint(m.JOBS,
        rule=lambda m, j: sum(m.x[j, w] for w in job_map[j]["eligible_wc"] if w in wcs) == 1
    )

    # C2: Finish = Start + processing time (linearized over assignment)
    m.c_finish = ConstraintList()
    for j in jobs:
        for w in job_map[j]["eligible_wc"]:
            if w not in wcs:
                continue
            p = dl.pt.get((j, w), 9999)
            # F[j] >= S[j] + p * x[j,w]
            m.c_finish.add(m.F[j] >= m.S[j] + p * m.x[j, w])
            # F[j] <= S[j] + p * x[j,w] + BIG_M*(1 - x[j,w])
            m.c_finish.add(m.F[j] <= m.S[j] + p * m.x[j, w] + BIG_M * (1 - m.x[j, w]))

    # C3: Lateness definition — lateness >= finish_of_final_op - due
    m.c_lateness = Constraint(m.ORDERS,
        rule=lambda m, i: m.L[i] >= m.F[dl.order_final_job[i]] - m.due[i]
            if i in dl.order_final_job else m.L[i] >= 0
    )

    # C4: Non-overlap (Big-M disjunctive sequencing)
    m.c_seq1 = ConstraintList()
    m.c_seq2 = ConstraintList()
    for (j1, j2, w) in overlap_triples:
        p1 = dl.pt.get((j1, w), 0)
        p2 = dl.pt.get((j2, w), 0)
        # If j1 before j2 on w: S[j1] + p1 <= S[j2] + M*(1-y + inactive)
        m.c_seq1.add(
            m.S[j1] + p1 <= m.S[j2] + BIG_M * (1 - m.y[j1, j2, w]
                + (1 - m.x[j1, w]) + (1 - m.x[j2, w]))
        )
        # If j2 before j1 on w:
        m.c_seq2.add(
            m.S[j2] + p2 <= m.S[j1] + BIG_M * (m.y[j1, j2, w]
                + (1 - m.x[j1, w]) + (1 - m.x[j2, w]))
        )

    # C5: Routing precedence — op k+1 starts after op k finishes
    m.c_prec = Constraint(m.PREC,
        rule=lambda m, j_prev, j_next: m.S[j_next] >= m.F[j_prev]
    )

    # C6: Release date — job starts no earlier than order release
    m.c_release = Constraint(m.JOBS,
        rule=lambda m, j: m.S[j] >= m.rel_hr[j]
    )

    # C7: WC shift capacity — total assigned process time <= available hours
    m.c_capacity = Constraint(m.WCS,
        rule=lambda m, w: sum(
            dl.pt.get((j, w), 0) * m.x[j, w]
            for j in jobs if (j, w) in [e for e in eligible_pairs]
        ) <= m.wc_cap[w]
    )

    build_time = time.time() - t0
    n_vars = (len(eligible_pairs) + len(jobs)*2 + len(orders) + len(overlap_triples))
    print(f"[PYOMO] Model built in {build_time:.1f}s")
    print(f"        Jobs: {len(jobs)} | WCs: {len(wcs)} | Binaries: {len(eligible_pairs)+len(overlap_triples)}")
    print(f"        Constraints blocks: C1-C7 (disjunctive, precedence, capacity)")
    return m


# ══════════════════════════════════════════════════════════════════════════════
# 3.  SOLVE
# ══════════════════════════════════════════════════════════════════════════════

def solve_model(m, dl, time_limit=300):
    """Solve using Gurobi solver via Pyomo."""
    solver_name = "gurobi"
    sf = SolverFactory(solver_name)

    if not sf.available():
        print("[ERROR] Gurobi solver is not available. Please verify your installation and academic license.")
        return None

    print(f"\n[SOLVE] Using solver: {solver_name.upper()} via Pyomo")
    opts = {"TimeLimit": time_limit, "MIPGap": 0.02, "Threads": 4}

    t0     = time.time()
    result = sf.solve(m, options=opts, tee=True)
    elapsed = time.time() - t0

    print(f"\n[SOLVE] Completed in {elapsed:.1f}s")
    print(f"        Termination: {result.solver.termination_condition}")
    return result


# ══════════════════════════════════════════════════════════════════════════════
# 4.  EXTRACT RESULTS & EXPORT
# ══════════════════════════════════════════════════════════════════════════════

def extract_results(m, dl, result):
    from pyomo.opt import TerminationCondition as TC
    cond = result.solver.termination_condition
    if cond not in (TC.optimal, TC.feasible, TC.maxTimeLimit):
        print(f"[WARN] Solver ended with: {cond}. No feasible solution found.")
        return None, None

    job_map = dl.job_map
    records = []

    for j in dl.job_ids:
        jd = job_map[j]
        assigned_wc = None
        for w in jd["eligible_wc"]:
            if (j, w) in [(jj, ww) for jj, ww in [(jj, ww) for jj in dl.job_ids for ww in job_map[jj]["eligible_wc"]]]:
                try:
                    if abs(value(m.x[j, w]) - 1) < 0.5:
                        assigned_wc = w
                        break
                except Exception:
                    pass

        start  = value(m.S[j]) if m.S[j].value is not None else 0
        finish = value(m.F[j]) if m.F[j].value is not None else 0
        proc   = dl.pt.get((j, assigned_wc), 0) if assigned_wc else 0

        records.append({
            "job_id":       j,
            "order_ref":    jd["order_ref"],
            "item_code":    jd["item_code"],
            "operation":    jd["operation"],
            "op_seq":       jd["op_seq"],
            "qty":          jd["item_qty"],
            "assigned_wc":  assigned_wc,
            "start_hr":     round(start, 3),
            "finish_hr":    round(finish, 3),
            "duration_hr":  round(proc, 3),
            "due_hr":       jd["due_hr"],
            "is_final_op":  jd["is_final_op"],
        })

    schedule_df = pd.DataFrame(records).sort_values(["order_ref","op_seq"])

    # Order-level KPIs
    kpi_records = []
    for i in dl.order_ids:
        lat_val = value(m.L[i]) if m.L[i].value is not None else 0
        due_hr  = dl.due_hr[i]
        final_j = dl.order_final_job.get(i)
        finish  = value(m.F[final_j]) if final_j and m.F[final_j].value else 0
        lateness_hr = max(0, round(lat_val, 3))
        kpi_records.append({
            "order_ref":    i,
            "due_hr":       round(due_hr, 2),
            "finish_hr":    round(finish, 2),
            "lateness_hr":  lateness_hr,
            "on_time":      1 if lateness_hr <= 0 else 0,
            "priority":     dl.priority[i],
        })

    kpi_df = pd.DataFrame(kpi_records)

    # WC utilisation
    wc_util = {}
    for _, r in schedule_df.iterrows():
        if r["assigned_wc"]:
            wc_util[r["assigned_wc"]] = wc_util.get(r["assigned_wc"], 0) + r["duration_hr"]
    wc_df = pd.DataFrame([
        {"wc_id": w, "total_scheduled_hr": round(h, 2),
         "capacity_hr": round(dl.wc_capacity_hr(w), 2),
         "utilisation_pct": round(100 * h / max(dl.wc_capacity_hr(w), 0.01), 1)}
        for w, h in wc_util.items()
    ]).sort_values("utilisation_pct", ascending=False)

    # Save
    schedule_df.to_csv(f"{OUTPUT}/schedule.csv", index=False)
    kpi_df.to_csv(f"{OUTPUT}/order_kpi.csv", index=False)
    wc_df.to_csv(f"{OUTPUT}/wc_utilisation.csv", index=False)

    # KPI summary
    obj_val = value(m.OBJ)
    total_late = kpi_df["lateness_hr"].sum()
    avg_late   = kpi_df["lateness_hr"].mean()
    pct_ontime = 100 * kpi_df["on_time"].mean()

    print("\n" + "="*55)
    print("  KPI SUMMARY")
    print("="*55)
    print(f"  Objective (weighted lateness) : {obj_val:.2f} hrs")
    print(f"  Total lateness                : {total_late:.2f} hrs")
    print(f"  Average lateness per order    : {avg_late:.2f} hrs")
    print(f"  % Orders on-time              : {pct_ontime:.1f}%")
    print(f"  Jobs scheduled                : {len(schedule_df)}")
    print("="*55)
    print(f"\n  Output files -> {OUTPUT}/")
    print("    schedule.csv")
    print("    order_kpi.csv")
    print("    wc_utilisation.csv")

    return schedule_df, kpi_df


# ══════════════════════════════════════════════════════════════════════════════
# 5.  MAIN
# ══════════════════════════════════════════════════════════════════════════════

if __name__ == "__main__":
    print("="*55)
    print("  NLC Multi-Stage MILP Scheduler  [Pyomo]")
    print("="*55)

    # Load data
    dl = DataLoader().load()
    print(f"\n[DATA] Orders: {len(dl.order_ids)} | Jobs: {len(dl.job_ids)} | WCs: {len(dl.wc_ids)}")

    # Inventory feasibility pre-check
    print("\n[FEASIBILITY] Inventory Check:")
    from pandas import read_csv as _rc
    so = dl.so
    infeasible_orders = []
    for _, o in so.iterrows():
        s = dl.check_inventory(o["product"], o["qty"])
        if s:
            print(f"  [WARN]  {o['order_ref']} — shortages: {s}")
            infeasible_orders.append(o["order_ref"])
        else:
            print(f"  [OK]  {o['order_ref']} — materials OK")

    # Build and solve
    model  = build_pyomo_model(dl)
    result = solve_model(model, dl, time_limit=300)

    if result is not None:
        extract_results(model, dl, result)
    else:
        print("\n[ERROR] Model could not be solved.")
