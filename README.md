# Tractor Path Optimization

How much fuel can a tractor save by changing the order in which it finishes a field? In this one-hectare simulation, grouping unfinished strips by field edge cuts travel by **1,075 m** and estimated fuel use by **8.21%** while covering all 10,000 m².

![Accelerated simulation showing the two headlands and forward exit](assets/simulation.gif)

## Results

Both routes use the same tractor, starting point and forward exit. The baseline alternates between opposite edges with 13 m headlands. The selected route completes one edge at a time with 12.5 m headlands.

| Metric | Baseline | Selected | Reduction |
|---|---:|---:|---:|
| Distance (m) | 4,789.07 | 3,713.80 | 22.45% |
| Estimated fuel (L) | 23.4092 | 21.4864 | 8.21% |
| Travel time (min) | 48.93 | 45.68 | 6.65% |
| Geometric coverage | 100% | 100% | — |
| Sampled boundary violations | 0 | 0 | — |

Most savings come from the route change. At the original 13 m depth, grouping strips already lowers fuel use to 21.5614 L. Reducing the depth to 12.5 m saves another 0.075 L. The tractor spends more distance turning but makes far fewer straight transfers.

## Run locally

Tested with Python 3.12. From the project root in Windows PowerShell, run the following commands. Activation is optional.

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe main.py
```

With a configured Python environment, use these commands on any platform.

```sh
python main.py --no-show
python -m unittest discover -v
python main.py --export
```

The first command prints the comparison without opening a window. The second runs the regression suite. The third regenerates the GIF and [route map](assets/optimized_path.png). In interactive mode, press **Space** to pause or resume, **+ / −** to adjust playback and **R** to restart.

## Model and search

The tractor measures 5 × 2.5 m and works a 5 m strip. Its minimum turn radius is 5 m. Twenty vertical lanes cover the 100 × 100 m square. Lane sequences are predefined for this layout. A pair of tangent quarter circles aligns the tractor with the gate for a forward exit.

For distances in metres, estimated fuel in litres is

$$
J(h)=0.008d_{work}+0.002d_{move}+0.003d_{turn}+0.004d_{reverse}.
$$

Travel time sums distance divided by absolute speed. Working, transfer, turning and reversing speeds are 2, 3, 1 and 0.8 m/s respectively. The model omits acceleration, soil variability and idle consumption.

The search evaluates eleven headland depths from 10 to 15 m in 0.5 m steps. Each candidate must cover the field, respect footprint checks and return to the entrance. Candidates that could improve the best valid result undergo a second audit with samples at most 0.25 m apart. The best tested depth is 12.5 m. Other lane orders and continuous depths remain unexplored.

## Reading the checks

- Coverage uses the union of worked rectangles clipped to the field. Repeated passes cannot inflate it.
- The rear midpoint starts and ends at (2.5, 0) m. Heading changes from north to south. Only the final forward straight can use a tractor-width corridor beyond the gate.
- The audit checks sampled footprints and local changes in heading. These checks do not certify continuous vehicle dynamics or real-world operation.

## Code guide

| Module | Responsibility |
|---|---|
| `src/path.py`, `src/completion.py` | Generate passes, turns and completion sequences |
| `src/forward_exit.py` | Align the tractor with the gate and restrict the exit corridor |
| `src/optimization.py`, `src/validation.py` | Evaluate coverage, search depths and audit candidates |
| `src/animation.py`, `src/visualization.py` | Interactive playback, GIF and route map |
| `tests/test_routes.py` | Regression checks for fuel, coverage, gate direction and infeasible paths |
