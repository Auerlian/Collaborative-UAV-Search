# Fleet coordination figures

Four figures for an IEEE single-column report, generated with Python and Matplotlib. PDF and SVG are vector graphics; SVG text remains editable. The PNG previews are 450 dpi. The source illustration scripts used for the report's existing architecture and world-generation figures were not found in this checkout; the shared style approximates the supplied examples.

## Reproduce

From the repository root, install Python 3, NumPy and Matplotlib, then run:

```sh
python3 -m pip install numpy matplotlib
python3 publication_figures/figure1_spatial.py
python3 publication_figures/figure2_allocation.py
python3 publication_figures/figure3_passage.py
python3 publication_figures/figure4_roles.py
```

All figures are written to `publication_figures/output/` as PDF, SVG and PNG. The included extracted JSON lets the figures be reproduced without the original mission recordings. To use another recorded run, first replace the extracted data:

```sh
python3 publication_figures/extract.py \
  --live mission_runs/missions/<mission-id>/live --time 60
```

The extractor chooses the closest map snapshot to the requested simulation time and then the closest mission frame to that map; it rejects a mission-time mismatch greater than 0.5 s by default. Set `--max-skew` to change that threshold. The samples' mission timestamps can match without their constituent sensor messages having been acquired simultaneously. Extraction also saves a timeline ending at the first recorded mission-finished frame. Do not interpret absent observations as measured values. A different recording may have missing fields or data unsuitable for a figure; review it before publication.

## Provenance and limitations

Figure 1 uses `mission-20261203T174259Z-ec4245` at 340.456 s simulation time, while Figure 4 uses `mission-20261203T010402Z-ba7622`; both are three-UAV recordings. Figure 1 uses a map and frame with matching timestamps; the included JSON records source filenames and SHA-256 hashes. The map represents the mission planner's 2D projection and the UAV positions are navigation estimates, not simulator ground truth. Task symbols show recorded pending or active tasks; they do not establish completion or assignment by themselves. Frontier cells represent the planner’s recorded estimated free/unknown boundary, not verified building edges; separate exploration task goals need not coincide with the displayed frontier cells. Coarse snapshot cells prioritise occupied over frontier, and frontier over coverage, so some detail is lost. Risk reflects the recorded classifier, not verified physical hazard.

Figure 2 is an explanatory schematic based on the implementation, not a recorded matrix or an experiment. Its highlighted diagonal is an illustrative one-to-one assignment. The recorded frames do not expose the actual matrix. Here $L_f$ is frontier length and $q_f$ its quality factor; the 3 m factor is the implementation's frontier depth. $A_{free}$ and $A_{searched}$ are estimated free and searched areas; $V_j$ is task value, $F_{ijk}$ are utility factors, $D_{ij}$ is estimated distance, $v_{ref}$ a reference speed and $T_j$ a task-time estimate. The equations are compact summaries: feasibility checks, role policies, weighting and priority handling are more detailed in the code. The ordinary-task linear assignment maximises the constructed matrix before subsequent goal-spacing checks; it is not proof of a globally optimal full mission. The linear assignment implementation uses SciPy's solver; “Hungarian/Kuhn–Munkres” describes the assignment problem, not necessarily the precise solver algorithm.

Figure 3 is a schematic, not a recorded flight, and its geometry, order and waypoint positions are illustrative. The planner's code uses shorter waypoint legs for constrained routes (general limits include 3 m in constrained areas and 5 m in open areas), with additional doorway-specific handling. These are limits, not a claim of a fixed speed or measured spacing in the illustration. The passage coordination logic also considers proximity, priority and reservation; the diagram does not prove an actual reservation took place.

Figure 4 shows the roles and estimated work in the recorded frames through the first mission-finished frame. Grey denotes states other than `flying`, including landed and unknown; it does not claim a particular failure. Short gaps in sampling may be connected as steps; gaps longer than two seconds in the role timeline are left blank. Workload values are mission-node estimates, not independently measured remaining searchable area. A role assignment does not establish that a UAV completed work.

## Captions and LaTeX

Copy the relevant PDF into the LaTeX project or adjust the path. The following examples require `\usepackage{graphicx}`.

### Figure 1 — Shared spatial representations

```latex
\begin{figure}[t]
  \centering
  \includegraphics[width=\columnwidth]{figure1_spatial.pdf}
  \caption{Recorded mission-node spatial representations at 340.456 s: (a) estimated search coverage and frontiers, (b) candidate tasks, and (c) operational risk. All panels use the same map extent and estimated UAV positions.}
  \label{fig:shared-spatial}
\end{figure}
```

### Figure 2 — Dynamic specialisation and task allocation

```latex
\begin{figure}[t]
  \centering
  \includegraphics[width=\columnwidth]{figure2_allocation.pdf}
  \caption{Schematic of estimated exploration and search work, role specialisation, pairwise task utility and linear assignment. Highlighted matrix entries illustrate a possible assignment; they are not recorded utility values. Priority checks and confirmations are handled separately from ordinary tasks.}
  \label{fig:fleet-allocation}
\end{figure}
```

### Figure 3 — Cooperative risk management

```latex
\begin{figure}[t]
  \centering
  \includegraphics[width=\columnwidth]{figure3_passage.pdf}
  \caption{Schematic passage coordination: (a) UAVs approach a doorway from opposing directions; (b) one route is reserved while the other UAV yields. The marked risk area and shortened waypoint legs illustrate the planner's treatment of constrained space; they are not recorded trajectories.}
  \label{fig:passage-coordination}
\end{figure}
```

### Figure 4 — Dynamic roles over time

```latex
\begin{figure}[t]
  \centering
  \includegraphics[width=\columnwidth]{figure4_roles.pdf}
  \caption{Recorded role assignments and mission-node workload estimates for a three-UAV mission. Grey indicates a UAV not recorded as flying or with unknown state. Exploration and search work are estimates derived from the evolving map.}
  \label{fig:roles-timeline}
\end{figure}
```
