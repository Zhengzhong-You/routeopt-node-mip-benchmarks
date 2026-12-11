"""Validate the route and dual mappings, and re-solve only the LP relaxation."""
from argparse import ArgumentParser
from collections import Counter
from pathlib import Path
import csv
import json
import math

import gurobipy as gp
from gurobipy import GRB


def close(a, b, abs_tol=1e-5):
    return math.isclose(a, b, rel_tol=1e-9, abs_tol=abs_tol)


def rows(path):
    with path.open(newline="") as source:
        return list(csv.DictReader(source))


def dual_metrics(model, duals, coefficients, rhs, senses):
    if len(duals) != len(rhs) or any(not math.isfinite(value) for value in duals):
        raise ValueError("Incomplete dual vector")
    dual_objective = math.fsum(value * price for value, price in zip(rhs, duals))
    violation = max((max(0.0, -price) if sense == ">" else max(0.0, price) if sense == "<" else 0.0
                     for sense, price in zip(senses, duals)), default=0.0)
    reduced_costs = [
        variable.Obj - math.fsum(duals[index] * coef for index, coef in column)
        for variable, column in zip(model.getVars(), coefficients)
    ]
    return {"dual_objective": dual_objective, "max_dual_sign_violation": violation,
            "min_reduced_cost": min(reduced_costs)}


def validate(folder, env):
    meta = json.loads((folder / "node.json").read_text())
    row_data = rows(folder / "duals.csv")
    route_data = rows(folder / "routes.csv")
    branch_data = rows(folder / "branches.csv")
    if meta["incumbent_objective"] >= 1e9:
        raise ValueError("A finite incumbent must be available")
    if meta["routeopt_mip_cutoff"] >= meta["incumbent_objective"]:
        raise ValueError("Expected an improving-objective cutoff")
    if not 0 < meta["mip_columns"] <= 10000:
        raise ValueError("Model exceeds the RouteOpt MIP trigger")
    with gp.read(str(folder / "node.mps"), env=env) as model:
        constraints, variables = model.getConstrs(), model.getVars()
        assert model.ModelSense == GRB.MINIMIZE and close(model.ObjCon, 0.0)
        assert len(constraints) == len(row_data) == meta["rows"]
        assert len(variables) == len(route_data) == meta["mip_columns"]
        row_index = {c.ConstrName: c.index for c in constraints}
        route_by_name = {record["mps_column"]: record for record in route_data}
        row_by_name = {record["mps_row"]: record for record in row_data}
        assert set(row_index) == set(row_by_name) and len(row_by_name) == len(row_data)
        assert {v.VarName for v in variables} == set(route_by_name) and len(route_by_name) == len(route_data)
        assert all(v.VType == GRB.BINARY and close(v.LB, 0) and close(v.UB, 1) for v in variables)
        assert len(branch_data) == meta["depth"]
        assert all(r["mps_row"] in ("", *row_index) for r in branch_data)
        customer_rows = {c.index: int(row_by_name[c.ConstrName]["customer"])
                         for c in constraints if row_by_name[c.ConstrName]["kind"] == "customer"}
        assert set(customer_rows.values()) == set(range(1, meta["customers"] + 1))
        assert all(constraints[index].Sense == "=" and close(constraints[index].RHS, 1)
                   for index in customer_rows)

        coefficients = []
        for v in variables:
            route = route_by_name[v.VarName]
            assert close(v.Obj, float(route["cost"]))
            customers = Counter(map(int, route["customers"].split()))
            assert customers and set(customers) <= set(customer_rows.values())
            column = model.getCol(v)
            entries = [(column.getConstr(k).index, column.getCoeff(k)) for k in range(column.size())]
            coefficients.append(entries)
            actual = {customer_rows[index]: value for index, value in entries if index in customer_rows}
            assert actual == customers, (v.VarName, actual, customers)
            if route["source"] == "artificial":
                assert v.VarName == "col_0" and v.Obj > meta["incumbent_objective"]
            else:
                assert route["source"] in ("master", "enumerated") and v.Obj >= 0
        assert sum(r["source"] == "artificial" for r in route_data) == 1
        assert sum(r["source"] == "enumerated" for r in route_data) == len(variables) - meta["master_columns"]

        rhs = model.getAttr("RHS", constraints)
        senses = model.getAttr("Sense", constraints)
        with model.relax() as lp:
            for v in lp.getVars():
                v.UB = GRB.INFINITY
            lp.Params.Threads = 1
            lp.optimize()
            if lp.Status != GRB.OPTIMAL:
                raise ValueError(f"Pool LP status {lp.Status}")
            bound = lp.ObjVal
            pool_pi = {c.ConstrName: c.Pi for c in lp.getConstrs()}
        expected = [pool_pi[c.ConstrName] for c in constraints]
        checks = {"pool_lp_value": bound,
                  "routeopt_node_bound_matches_pool_lp": close(meta["routeopt_node_bound"], bound, 5e-5),
                  "pool_lp_dual": dual_metrics(model, expected, coefficients, rhs, senses)}

        for field in ("routeopt_pricing_dual", "master_solver_dual"):
            captured = [row_by_name[c.ConstrName][field] for c in constraints]
            if all(captured):
                checks[field] = dual_metrics(model, list(map(float, captured)), coefficients, rhs, senses)
                metrics = checks[field]
                metrics["matches_pool_lp"] = (
                    close(metrics["dual_objective"], bound, 5e-5)
                    and metrics["min_reduced_cost"] >= -5e-5
                    and metrics["max_dual_sign_violation"] <= 5e-5
                )
    with (folder / "pool_lp_duals.csv").open("w", newline="") as sink:
        writer = csv.writer(sink)
        writer.writerow(("mps_row", "pool_lp_dual"))
        writer.writerows((name, format(value, ".17g")) for name, value in pool_pi.items())
    (folder / "validation.json").write_text(json.dumps(checks, indent=2) + "\n")
    return checks


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    folders = [args.folder] if (args.folder / "node.json").exists() else sorted(
        record.parent for record in args.folder.rglob("node.json")
    )
    if not folders:
        parser.error("No complete snapshots found")
    errors = 0
    with gp.Env(params={"OutputFlag": 0}) as env:
        for folder in folders:
            try:
                checks = validate(folder, env)
                print(json.dumps({"node": folder.as_posix(), **checks}), flush=True)
            except (gp.GurobiError, AssertionError, OSError, ValueError) as error:
                print(json.dumps({"node": folder.as_posix(), "error": repr(error)}), flush=True)
                errors += 1
    raise SystemExit(int(bool(errors)))


if __name__ == "__main__":
    main()
