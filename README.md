# NLC — Multi-Stage Production Scheduling & Optimization Engine

## Overview
A production scheduling optimization engine that solves the multi-stage manufacturing scheduling problem: assign operations to eligible work centers, sequence them without overlap, and minimize weighted order lateness across the fabrication-to-packaging routing chain.

The codebase features two distinct scheduling models:
1. **MILP Engine**: A Mixed-Integer Linear Program utilizing Pyomo with a Gurobi solver backend.
2. **CP-SAT Engine**: A Constraint Programming solver using Google OR-Tools CP-SAT (ideal for fast sequencing and scheduling).

## Project Directory Structure
```
NLC_Scheduling_full_assumed/
│
├── run_pipeline.py                 # MILP E2E pipeline script (recommended MILP entry point)
├── README.md                       # Project documentation
├── NLC_MILP_Technical_Report.docx  # Full technical report
│
├── src/                            # Engine Python source code
│   ├── generate_inputs.py          # Input data generator script
│   ├── milp_multistage_pyomo.py    # Pyomo MILP solver (configured for Gurobi)
│   └── scheduling_cpsat.py         # Google OR-Tools CP-SAT scheduling model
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
├── output/                         # Directory containing MILP scheduling results
│   ├── schedule.csv
│   ├── order_kpi.csv
│   ├── wc_utilisation.csv
│   └── final_schedule_report.xlsx  # Consolidated Excel report (MILP)
│
└── output_cpsat/                   # Directory containing CP-SAT scheduling results
    ├── schedule.csv
    ├── order_kpi.csv
    ├── wc_utilisation.csv
    └── final_schedule_report.xlsx  # Consolidated Excel report (CP-SAT)
```

## Usage

### 1. Run the MILP Pipeline
This runs the full input generation, executes the Pyomo MILP model, and produces consolidated Excel outputs in `output/`:
```bash
python run_pipeline.py
```

### 2. Run the CP-SAT Engine
To run the Constraint Programming model, execute the script directly. It reads the same inputs and generates outputs in `output_cpsat/`:
```bash
python src/scheduling_cpsat.py
```

### 3. Run Steps Individually (Optional)

#### A. Generate Input Data
```bash
python src/generate_inputs.py
```

#### B. Run Pyomo Solver Directly
```bash
python src/milp_multistage_pyomo.py
```

## Outputs comparison (`output/` vs `output_cpsat/`)
Both solvers produce the following identical output files:
* **`schedule.csv`**: Detailed operations schedule containing machine assignments and start/finish times.
* **`order_kpi.csv`**: Lateness KPIs, priorities, and on-time statistics per customer order.
* **`wc_utilisation.csv`**: Work center capacity and utilization summary.
* **`final_schedule_report.xlsx`**: A consolidated multi-sheet workbook containing all three sheets.

## Dependencies
```bash
pip install pyomo pandas openpyxl gurobipy ortools
# A valid Gurobi license is required for the MILP solver.
# OR-Tools is required for the CP-SAT solver.
```
