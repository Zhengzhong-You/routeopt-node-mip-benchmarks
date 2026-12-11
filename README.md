# RouteOpt Node MIP Benchmarks

This collection contains route-pool mixed-integer programs (MIPs) captured during branch-price-and-cut for the capacitated vehicle routing problem (CVRP) and the vehicle routing problem with time windows (VRPTW). Each snapshot records the model that RouteOpt would pass to its MIP solver at an enumerated node, together with the route sequences, node duals, and incumbent cutoff. The fixed snapshots allow paired tests of a node-screening procedure and direct solution of the same MIP.

## Benchmark instances and incumbent initialization

We selected instances from three groups, the CVRPLIB X set of Uchoa et al. (2017), the 100-customer Solomon benchmark, and the 200-customer Homberger–Gehring benchmark. We supplied the proven optimal objective reported by CVRPLIB as the initial incumbent value. For each candidate we checked that the corresponding published routes covered every customer exactly once, satisfied capacity and time windows where applicable, and reproduced the objective under RouteOpt's conventions. RouteOpt uses the nearest integer distance for CVRP and distances truncated to one decimal for VRPTW. The VRPTW objective is total distance. The `-u` argument initializes the incumbent value before search. [CVRPLIB CVRP](https://galgos.inf.puc-rio.br/cvrplib/index.php/en/instances) · [CVRPLIB VRPTW](https://galgos.inf.puc-rio.br/cvrplib/index.php/en/vrptw/instances)

## Construction of the node models

We used [RouteOpt revision `c3f943f`](https://github.com/Zhengzhong-You/RouteOpt/commit/c3f943f65f347d562d4eb8368bf037301f6c2914) with Gurobi 12.0.3 on Windows. The CVRP build uses the source defaults. The VRPTW build changes the application type to VRPTW and uses the source-default single-resource mode. Both builds use the supplied two-stage learning-to-branch models, default cutting and pricing rules, and a single Gurobi thread. [RouteOpt](https://doi.org/10.1287/ijoc.2025.1415) · [Two-stage learning to branch](https://doi.org/10.1287/opre.2023.0615)

A node is eligible when enumeration has succeeded, the node remains active, and the number of current master columns plus the number of valid columns remaining in the enumeration pool is at most 10,000. We capture the model at the call to `terminateByMIP()`. RouteOpt refreshes the enumeration matrix and appends its valid columns. The exporter then copies the resulting model, applies the binary variable types used by the MIP, and assigns stable row and column names. The matrix retains the customer equations, vehicle lower bound, active cuts, and explicit branch rows. Branch decisions enforced through route filtering are recorded separately. For each instance, the exporter records up to the first eight eligible nodes in processing order. At each eligible node, RouteOpt skips the MIP and continues the search using the supplied global optimum. The resulting traces are conditional on a known optimal incumbent. [MIP eligibility rule](https://github.com/Zhengzhong-You/RouteOpt/blob/c3f943f65f347d562d4eb8368bf037301f6c2914/packages/application/cvrp/src/node/include/node.hpp#L302-L307) · [Model construction](https://github.com/Zhengzhong-You/RouteOpt/blob/c3f943f65f347d562d4eb8368bf037301f6c2914/packages/application/cvrp/src/main/src/solve_mip.cpp#L32-L55)

## Files and numerical checks

The [manifest](manifest.csv) identifies the source instance and node for each MIP. Each node directory contains the following files.

| File | Contents |
| --- | --- |
| `node.mps` | The MPS for the binary route-pool model. |
| `routes.csv` | The route sequence and cost for each MPS column. Customer IDs use RouteOpt's internal numbering. The depot is implicit at both ends. Column `col_0` is the artificial master column. |
| `duals.csv` | The RouteOpt pricing multipliers, the pre-expansion solver duals when available, and the type of each row. The multipliers use Gurobi's sign convention. |
| `pool_lp_duals.csv` | Duals from independently solving the continuous master over all columns in the exported MPS. |
| `branches.csv` | The edge decisions along the path to the node. A blank row name indicates a decision enforced without an explicit row in the captured MIP. |
| `node.json` | The recorded node lower bound, the supplied incumbent objective, the numerical cutoff used for the MIP, node depth, and model dimensions. |
| `validation.json` | The re-solved pool LP value and numerical checks for the available dual vectors. |

Let $U$ be the incumbent objective and $L$ the re-solved pool LP value. The incumbent gap in the manifest is $100(U-L)/U$. For the cutoff used by the MIP solver, RouteOpt subtracts one objective unit from $U$ and adds its numerical tolerance. The objective unit is 1 for CVRP and 0.1 for VRPTW. It is recorded separately because MPS does not store solver parameters. The artificial column is retained for model fidelity. Its cost exceeds $U$ and the costs of the other columns are nonnegative, so the artificial column cannot appear in an integer solution that improves $U$.

We reread each exported MPS and checked the variable bounds, objective coefficients, customer coefficients, dimensions, and name mappings against the sidecar files. We solved only the LP relaxation, computed the signs and reduced costs of the row duals against the exported matrix, and compared the value with the lower bound recorded by RouteOpt. For a comparison based on optimal pricing for the exported pool, use `pool_lp_duals.csv` together with the corresponding `pool_lp_value`. The original multipliers record the search state. A dual vector from the restricted master can assign negative reduced costs to columns added to the MIP later. These checks establish that each model can be loaded and that the recorded node lower bound agrees with the LP over its route pool.

## Corpus

The collection contains 24 node MIPs from 17 instances. Of these, 11 were captured after branching. The captured pricing duals agree with the re-solved pool LP on 24 of the 24 models within the stated numerical tolerance.

| Family | Instances | Node MIPs | Customers | Depth | MIP columns | Gap (%) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| CVRPLIB X (CVRP) | 6 | 12 | 105–218 | 0–6 | 4671–9983 | 0.021–0.222 |
| Solomon (VRPTW) | 10 | 11 | 100 | 0–2 | 497–8423 | 0.014–0.352 |
| Homberger–Gehring (VRPTW) | 1 | 1 | 200 | 0 | 3971 | 0.065 |

The set contains only nodes that reached RouteOpt's route-pool MIP trigger within the collection limit of 900 seconds per instance. Conditioning on this trigger concentrates the collection on opportunities for replacing a MIP call. The [screening roster](screening.csv) records the candidate instances, including runs still active or queued at the collection freeze.

## Reproduction

Check out the pinned RouteOpt revision and apply [the capture patch](reproduction/routeopt-export.patch). Build the target from `packages/application/cvrp` with Gurobi, and set the application type to `APPLICATION_TYPE::VRPTW` for the VRPTW build. Run from the application directory so the bundled branching models resolve. Set `ROUTEOPT_EXPORT_DIR` to a fresh directory and run `cvrp.exe PATH_TO_INSTANCE -u KNOWN_OPTIMUM`. Use capture mode with a proven global optimum. To repeat the independent matrix and LP checks, install `gurobipy` and run `python reproduction/validate.py nodes`.

For comparisons of a standalone solver and another cutoff test, use the same MPS and the value of `routeopt_mip_cutoff` for both. The exported model preserves the coefficient matrix and variable types. A cold MPS read starts with new solver state. The in-search route enumeration, LP basis, and related search state affect the cost of a live integration experiment.

The capture patch follows RouteOpt's GPL-3.0 license. The generated models, original metadata, and documentation are available under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), to the extent of the contributor's rights. The original routing instances and reference solutions are cited in the manifest.

## Citation

You, Zhengzhong (Ricky). 2026. *RouteOpt Node MIP Benchmarks*. Version 1.0.0. [GitHub release](https://github.com/Zhengzhong-You/routeopt-node-mip-benchmarks/releases/tag/v1.0.0).

## References

- Uchoa, E., D. Pecin, A. Pessoa, M. Poggi, T. Vidal, and A. Subramanian (2017). New benchmark instances for the capacitated vehicle routing problem. *European Journal of Operational Research* 257(3), 845–858. [Article](https://www.sciencedirect.com/science/article/pii/S0377221716306270)
- Solomon, M. M. (1987). Algorithms for the vehicle routing and scheduling problems with time window constraints. *Operations Research* 35(2), 254–265. [Article](https://doi.org/10.1287/opre.35.2.254)
- Homberger, J., and H. Gehring (2005). A two-phase hybrid metaheuristic for the vehicle routing problem with time windows. *European Journal of Operational Research* 162(1), 220–238. [Article](https://www.sciencedirect.com/science/article/abs/pii/S0377221704000736)
