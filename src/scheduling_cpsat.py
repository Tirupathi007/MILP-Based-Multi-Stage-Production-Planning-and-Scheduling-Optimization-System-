"""
╔══════════════════════════════════════════════════════════════════════════════╗
║  NLC Project — Constraint Programming (CP-SAT) Multi-Stage Scheduling Engine ║
║  Solver: Google OR-Tools CP-SAT                                              ║
║  Author: NLC Operations Research Team                                        ║
╚══════════════════════════════════════════════════════════════════════════════╝

MATHEMATICAL MODEL OVERVIEW
─────────────────────────────
CP-SAT is configured with:
- Start/End integer variables scaled by 1000 to maintain 3-decimal precision.
- Optional Interval variables on each Work Center.
- Built-in disjunctive sequencing via AddNoOverlap constraints.
- Routing precedence start_next >= end_prev.
- Work center capacity constraints.
- Lateness minimized using weighted sum of lateness variables.
"""

import os
import sys
import time
import warnings
import pandas as pd
import numpy as np

warnings.filterwarnings("ignore")

# Reconfigure stdout/stderr to UTF-8
if hasattr(sys.stdout, 'reconfigure'):
    try:
        sys.stdout.reconfigure(encoding='utf-8')
    except Exception:
        pass

# Add src to system path to import milp_multistage_pyomo DataLoader
BASE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(BASE, "src"))

try:
    from ortools.sat.python import cp_model
except ImportError:
    print("[ERROR] Google OR-Tools not installed. Run: pip install ortools")
    sys.exit(1)

from milp_multistage_pyomo import DataLoader, PLANNING_START

DATA = os.path.join(BASE, "input_data")
OUTPUT = os.path.join(BASE, "output_cpsat")
os.makedirs(OUTPUT, exist_ok=True)


# ══════════════════════════════════════════════════════════════════════════════
# CP-SAT MODEL FORMULATION
# ══════════════════════════════════════════════════════════════════════════════

def build_and_solve_cpsat(dl, time_limit=300):
    model = cp_model.CpModel()
    
    # Scale factor (CP-SAT works exclusively with integers)
    SCALE = 1000
    
    # Planning horizon in hours (20 days)
    HORIZON_HR = 24 * 20
    HORIZON_SCALED = int(HORIZON_HR * SCALE)
    
    jobs = dl.job_ids
    job_map = dl.job_map
    orders = dl.order_ids
    wcs = dl.wc_ids
    
    # Variables mapping
    x = {}           # (job_id, wc_id) -> BoolVar (1 if assigned to WC)
    start_vars = {}  # job_id -> IntVar (scaled start time)
    end_vars = {}    # job_id -> IntVar (scaled finish time)
    
    # Optional intervals list by work center (for disjunctive overlap constraint)
    wc_intervals = {w: [] for w in wcs}
    
    print("\n[CP-SAT] Formulating scheduling model variables ...")
    
    for j_id in jobs:
        jd = job_map[j_id]
        release_val = int(round(jd["release_hr"] * SCALE))
        due_val = int(round(jd["due_hr"] * SCALE))
        
        # Main job start and end time variables
        start_vars[j_id] = model.NewIntVar(release_val, HORIZON_SCALED, f"start_{j_id}")
        end_vars[j_id] = model.NewIntVar(release_val, HORIZON_SCALED, f"end_{j_id}")
        
        # Eligible work centers
        eligible_wcs = [w for w in jd["eligible_wc"] if w in wcs]
        
        # Setup assignment boolean variables and optional intervals for each eligible WC
        is_assigned = {}
        for w in eligible_wcs:
            is_assigned[w] = model.NewBoolVar(f"assign_{j_id}_{w}")
            x[(j_id, w)] = is_assigned[w]
            
            # Scaled process time on this specific WC
            pt_val = int(round(dl.pt.get((j_id, w), 0) * SCALE))
            
            # Optional interval start/end variables on this WC
            start_w = model.NewIntVar(release_val, HORIZON_SCALED, f"start_{j_id}_{w}")
            end_w = model.NewIntVar(release_val, HORIZON_SCALED, f"end_{j_id}_{w}")
            
            # Define the optional interval variable
            interval = model.NewOptionalIntervalVar(
                start_w, pt_val, end_w, is_assigned[w], f"interval_{j_id}_{w}"
            )
            wc_intervals[w].append(interval)
            
            # Link overall job start/end to this optional start/end if active
            model.Add(start_vars[j_id] == start_w).OnlyEnforceIf(is_assigned[w])
            model.Add(end_vars[j_id] == end_w).OnlyEnforceIf(is_assigned[w])
            
        # C1: Every job must be assigned to exactly one eligible work center
        model.Add(sum(is_assigned.values()) == 1)
        
    # C4: Non-overlap constraints on each work center (Disjunctive scheduling)
    for w in wcs:
        if wc_intervals[w]:
            model.AddNoOverlap(wc_intervals[w])
            
    # C5: Precedence constraint (routing sequence within an order)
    prec_pairs = []
    for order in orders:
        order_jobs = sorted(
            [j for j in jobs if job_map[j]["order_ref"] == order],
            key=lambda j: (job_map[j]["item_code"], job_map[j]["op_seq"])
        )
        from itertools import groupby
        for item, grp in groupby(order_jobs, key=lambda j: job_map[j]["item_code"]):
            grp_list = list(grp)
            for idx in range(len(grp_list) - 1):
                prec_pairs.append((grp_list[idx], grp_list[idx+1]))
                
    for j_prev, j_next in prec_pairs:
        model.Add(start_vars[j_next] >= end_vars[j_prev])
        
    # C7: Work Center Shift Capacity Constraint
    for w in wcs:
        jobs_w = [j_id for j_id in jobs if (j_id, w) in dl.pt]
        if jobs_w:
            pt_sum = sum(int(round(dl.pt.get((j_id, w), 0) * SCALE)) * x[(j_id, w)] for j_id in jobs_w)
            cap_val = int(round(dl.wc_capacity_hr(w) * SCALE))
            model.Add(pt_sum <= cap_val)
            
    # Lateness definitions and Objective
    lateness_vars = {}
    for order in orders:
        lateness_vars[order] = model.NewIntVar(0, HORIZON_SCALED, f"lateness_{order}")
        
        final_job = dl.order_final_job.get(order)
        if final_job:
            due_val = int(round(dl.due_hr[order] * SCALE))
            # lateness_i >= end_final_op - due_i
            model.Add(lateness_vars[order] >= end_vars[final_job] - due_val)
            
    # Objective: minimize weighted lateness sum (higher priority = lower number, so weight is 4 - priority)
    model.Minimize(sum((4 - dl.priority[i]) * lateness_vars[i] for i in orders))
    
    # Configure Solver
    solver = cp_model.CpSolver()
    solver.parameters.max_time_in_seconds = time_limit
    solver.parameters.num_search_workers = 4  # Utilise multi-threading
    
    print("[CP-SAT] Solving multi-stage scheduling model ...")
    t0 = time.time()
    status = solver.Solve(model)
    elapsed = time.time() - t0
    
    print(f"\n[CP-SAT] Completed in {elapsed:.2f}s")
    print(f"         Status: {solver.StatusName(status)}")
    
    if status in (cp_model.OPTIMAL, cp_model.FEASIBLE):
        return solver, start_vars, end_vars, lateness_vars, x, SCALE
    else:
        return None, None, None, None, None, SCALE


# ══════════════════════════════════════════════════════════════════════════════
# RESULTS EXTRACTION & EXPORT
# ══════════════════════════════════════════════════════════════════════════════

def extract_results(solver, start_vars, end_vars, lateness_vars, x, scale, dl):
    job_map = dl.job_map
    records = []
    
    for j in dl.job_ids:
        jd = job_map[j]
        assigned_wc = None
        for w in jd["eligible_wc"]:
            if w in dl.wc_ids and (j, w) in x:
                if solver.Value(x[(j, w)]) > 0.5:
                    assigned_wc = w
                    break
                    
        start = solver.Value(start_vars[j]) / scale
        finish = solver.Value(end_vars[j]) / scale
        proc = dl.pt.get((j, assigned_wc), 0) if assigned_wc else 0
        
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
        lat_val = solver.Value(lateness_vars[i]) / scale
        due_hr = dl.due_hr[i]
        final_j = dl.order_final_job.get(i)
        finish = solver.Value(end_vars[final_j]) / scale if final_j else 0
        lateness_hr = max(0.0, round(lat_val, 3))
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
    
    # Save CSV outputs
    schedule_df.to_csv(f"{OUTPUT}/schedule.csv", index=False)
    kpi_df.to_csv(f"{OUTPUT}/order_kpi.csv", index=False)
    wc_df.to_csv(f"{OUTPUT}/wc_utilisation.csv", index=False)
    
    # Consolidate outputs to multi-sheet Excel
    excel_path = os.path.join(OUTPUT, "final_schedule_report.xlsx")
    with pd.ExcelWriter(excel_path, engine="openpyxl") as writer:
        schedule_df.to_excel(writer, sheet_name="Schedule", index=False)
        kpi_df.to_excel(writer, sheet_name="Order KPIs", index=False)
        wc_df.to_excel(writer, sheet_name="WC Utilisation", index=False)
        
    # Print console summary
    obj_val = solver.ObjectiveValue() / scale
    total_late = kpi_df["lateness_hr"].sum()
    avg_late = kpi_df["lateness_hr"].mean()
    pct_ontime = 100 * kpi_df["on_time"].mean()
    
    print("\n" + "="*55)
    print("  KPI SUMMARY (CP-SAT)")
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
    print("    final_schedule_report.xlsx")
    
    return schedule_df, kpi_df


# ══════════════════════════════════════════════════════════════════════════════
# MAIN
# ══════════════════════════════════════════════════════════════════════════════

if __name__ == "__main__":
    print("="*55)
    print("  NLC Multi-Stage CP-SAT Scheduler")
    print("="*55)
    
    # Load data from standard input_data directory
    dl = DataLoader().load()
    print(f"\n[DATA] Orders: {len(dl.order_ids)} | Jobs: {len(dl.job_ids)} | WCs: {len(dl.wc_ids)}")
    
    # Solve CP-SAT
    solver, start_vars, end_vars, lateness_vars, x, scale = build_and_solve_cpsat(dl, time_limit=300)
    
    if solver is not None:
        extract_results(solver, start_vars, end_vars, lateness_vars, x, scale, dl)
    else:
        print("\n[ERROR] CP-SAT model could not be solved.")
