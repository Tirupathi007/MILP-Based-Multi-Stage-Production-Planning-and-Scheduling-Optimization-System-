# NLC — MILP Multi-Stage Production Scheduling Engine

## Overview
A Mixed-Integer Linear Program (MILP) that solves the multi-stage production scheduling
problem: assign manufacturing operations to work centers, sequence them without overlap,
and minimize weighted order lateness — across the full fabrication-to-packaging routing chain.

## Project Directory Structure
```
NLC_Scheduling_full_assumed/
│
├── run_pipeline.py                 # E2E pipeline script (recommended entry point)
├── README.md                       # Project documentation
├── NLC_MILP_Technical_Report.docx  # Full technical report
│
├── src/                            # Engine Python source code
│   ├── generate_inputs.py          # Data generator script
│   └── milp_multistage_pyomo.py    # Pyomo MILP solver (configured for Gurobi)
│
├── input_data/                     # Directory containing generated input CSV files
│   ├── sales_orders.csv
│   ├── bill_of_materials.csv
│   ├── work_centers.csv
│   ├── routing_master.csv
│   ├── inventory.csv
│   ├── production_calendar.csv
│   └── setup_matrix.csv
│
└── output/                         # Directory containing scheduling results & reports
    ├── schedule.csv
    ├── order_kpi.csv
    ├── wc_utilisation.csv
    └── final_schedule_report.xlsx  # Consolidated Excel workbook (all reports in one)
```

## Usage

### 1. Run the Full Orchestration Pipeline (Recommended)
The root-level `run_pipeline.py` script automatically runs the full end-to-end process:
1. Calls `src/generate_inputs.py` to generate the fresh inputs in `input_data/`.
2. Runs the solver (`src/milp_multistage_pyomo.py` configured to solve using Gurobi).
3. Consolidates output CSVs into a single Excel sheet (`output/final_schedule_report.xlsx`).
4. Prints a KPI summary directly to the terminal.

```bash
python run_pipeline.py
```

### 2. Run Steps Individually (Optional)

#### A. Generate Input Data
```bash
python src/generate_inputs.py
```

#### B. Run Solver
```bash
python src/milp_multistage_pyomo.py
```

## Outputs (in `output/`)
| File | Description |
|------|-------------|
| final_schedule_report.xlsx | Consolidated Excel workbook containing Schedule, Order KPIs, and WC Utilisation |
| schedule.csv | 73-job schedule with WC assignment, start/finish times |
| order_kpi.csv | Per-order lateness, on-time flag, priority |
| wc_utilisation.csv | Work-center utilisation summary |
| NLC_MILP_Technical_Report.docx | Full technical report |

## Model Summary
- **Objective**: min Σ w_i · L_i (weighted lateness)
- **Variables**: x_{k,j} (assignment), S_k, F_k (timing), L_i (lateness), y_{k1,k2,j} (sequencing)
- **Constraints**: C1 Assignment | C2 Finish Time | C3 Lateness | C4 Non-Overlap | C5 Routing Precedence | C6 Release Date | C7 Capacity

## Dependencies
```bash
pip install pyomo pandas openpyxl gurobipy
# A valid Gurobi license is required for the solver.
```
