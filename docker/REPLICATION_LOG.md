---
venue: IROS
year: 2023
repo: micros-uav__CoFlyers
url: https://github.com/micros-uav/CoFlyers
commit: ac9e6e5
paper: "CoFlyers: A Universal Platform for Collective Flying of Swarm Drones"
languages: MATLAB (+ Simulink, C++ for Tello/Crazyswarm, ROS 1 launch files)
ros: none (ROS 1 / PX4 / Gazebo verification system not run)
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/octave/run_demo.m, docker/octave/compat/ (read_parameter_xml.m Octave port, read_map_param_struct.m, stlread.m, vecnorm.m, pagemtimes.m, heaviside.m, datetime.m, getCurrentTask.m, coflyers_numbers.m, +coder/)
base_image: gnuoctave/octave:11.1.0 (+ Octave statistics 2.1.4, datatypes 1.6.3)
gpu_required: "no"
data: bundled (12 XML scenarios, STL obstacles, terrain PNG)
demo: "GNU Octave run of the unmodified prototype simulator: parses all 12 XML scenarios and checks the generated parameter files against the committed MATLAB ones, rapid prototyping of the default 64-quadcopter Vasarhelyi flock (20 s), and a 2x2 batch-processing grid (velocity noise x upper control period)"
run_command: docker build --progress=plain -t osrr/micros-uav__coflyers:demo . && docker run --rm --name osrr_coflyers --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/micros-uav__coflyers:demo
result: partial
result_detail: "Prototype simulator runs headless on Octave: 12/12 XML scenarios parse and simulate (2 s each); 23/23 generated parameter files numerically identical to the committed MATLAB-generated ones (incl. 1204 shill agents); 64-quadcopter Vasarhelyi flock 20 s: phi_corr 0.896, phi_vel 0.949, phi_coll 0, phi_wall 0; batch grid: phi_corr 0.90 (no noise, 0.1 s) vs 0.03 (1.0 s) vs -0.01 (noise 0.5); Simulink verification, GUIs, auto-tuning and PX4/Tello/Crazyswarm not run"
fixes: "Octave port of read_parameter_xml.m (no MATLAB string class / xmlread; own XML tokenizer, same evaluation order and generated files); read_map_param_struct with cellstr STL names; stlread, pagemtimes, heaviside, datetime, getCurrentTask, coder.target/varsize stand-ins; vectorised vecnorm (Octave's built-in made runs 3x slower); Couzin2002 module copied with variable 'do' renamed (Octave keyword); terrain PNG resolved on the load path for imread; statistics/datatypes pkgs downloaded with curl (pkg -forge times out, statistics 2.x needs datatypes)"
image_size: 3.82 GB
build_minutes: 3
work_minutes: 80
date: "2026-12-18"
---

## Summary

CoFlyers is a MATLAB/Simulink platform for swarm-drone algorithms. Its MATLAB **prototype
simulator** (rapid prototyping, batch processing, auto-tuning) is the part that can run without
licences or hardware; the **verification system** needs Simulink plus ROS/PX4/Gazebo or real
Tello/Crazyflie drones with OptiTrack, and the two GUIs are App Designer `.mlapp` files.

The image runs the unmodified prototype simulator on GNU Octave 11. The one heavily MATLAB-specific
piece, `read_parameter_xml.m` (MATLAB string arrays, `xmlread` through Java, `contains`, `strlength`),
was ported to Octave in `docker/octave/compat/`. It keeps the same semantics: XML values are MATLAB
expressions, references are resolved in the same pass order, the map is generated when only map
references remain, and it writes the same `*_parameters.m` / dispatcher files. A strong check: the
23 parameter files generated from `parameters.xml` match the copies committed upstream (written by
MATLAB) number for number, including the 2x1204 shill-agent array built from the arena walls.
All 12 bundled scenarios (Vasarhelyi, Vicsek 1995, Couzin 2002, PSO, obstacle crossing, terrain) parse
and simulate. The default flock forms in 20 s (velocity correlation 0.90, no collisions, no wall
hits), and the batch-processing trend shown in the README figure appears too: correlation collapses
with velocity noise or with a long upper-control period.

Result **partial**: the prototype-simulator part of the paper is reproduced (shorter runs, no plots).
Not run: the Simulink verification system (the paper's central contribution, together with
ROS/PX4/Gazebo and the real-drone experiments), the GUIs, and auto-tuning (`ga`/`particleswarm` from
MATLAB's Global Optimization Toolbox with a parallel pool). The paper gives no numbers to compare
against.

## Repository

- `matlab_simulink_ws/Prototype_Simulator/`: `main_rapid_prototyping.m`, `main_batch_processing.m`,
  `main_auto_tuning.m`, `combine_modules/model_swarm.m` (simulation loop), `lower_layers/*_module`
  (motion: point_mass, point_mass_rotation, quadcopter; swarm algorithms; evaluation; noise; map;
  lidar sensor; visual), `xml_config_files/*.xml` (12 scenarios), `utils/xml_read/`.
- `matlab_simulink_ws/Simulink_Module/` (Simulink `.slx` + UDP interface), `ros_ws/` (ROS 1 PX4 SITL
  bridge), `for_external_projects/` (PX4 and Crazyswarm files), `tello_optitrack_win/` (Visual Studio).
- Triage: MATLAB 344 files, C++ 41, no upstream Docker, no deep learning.

## Steps

1. Read README and the simulator. `main_rapid_prototyping.m` -> `model_swarm` ->
   `initialize_parameters_states` -> `read_parameter_xml` (writes parameter .m files) -> loop.
   The lower layers are plain numeric MATLAB, but the XML layer depends on the MATLAB string class
   (`"..."` string arrays concatenated into 2xN matrices, `string([])`, `contains`, `strlength`)
   and on `xmlread` (Java DOM), so it cannot run on Octave as it is.
2. Base image `gnuoctave/octave` + statistics (`pdist`, `normrnd`). `pkg install -forge statistics`
   timed out (`Timeout was reached` on the GitHub release redirect) -> download with curl. Octave 9.4
   cannot satisfy the latest statistics, and statistics 2.1.4 / 1.9.4 need `datatypes`
   (`statistics needs datatypes >= 1.5.0`) -> Octave 11.1.0 + datatypes 1.6.3 + statistics 2.1.4
   (`MAKEFLAGS=-j3`).
3. Wrote the Octave port `compat/read_parameter_xml.m` (regex XML tokenizer with comment stripping
   and attribute whitespace normalisation, struct built in XML order so the generated function output
   order matches, deferred-reference loop, map generation trigger, writers for setting/module
   parameter files and the swarm/evaluation dispatchers). First issues:
   - Octave `regexp(...,'tokens')` drops empty optional groups (`tk(4): out of bound`) -> named tokens.
   - `pos_shill` came out empty: I had predefined `map3d_faces = []`, so the shill-agent expression
     evaluated before the map existed -> leave it undefined like upstream; afterwards the generated
     files equal the committed ones.
   - Couzin scenarios: `unknown type 'Couzin2002_eva'`: an empty `<Couzin2002_eva> </Couzin2002_eva>`
     element is an (empty) sub-module under `xmlread` -> non-self-closing elements always become structs.
4. Runtime gaps found by running each scenario: `model_stls` string array (-> cellstr port of
   `read_map_param_struct.m`, `stlread.m` for the ASCII STL files), `'pagemtimes' undefined`
   (quadcopter rotation, point_mass_rotation), `'heaviside' undefined` (fitness function), `datetime`,
   `coder.target/varsize`, `getCurrentTask`; `syntax error ... Couzin2002_module_generate_desire.m`
   (variable named `do`, an Octave keyword) -> sed-renamed copy in `/opt/coflyers-overlay` built in the
   Dockerfile; terrain `imread: unable to find file 'canyon_snow_sub.png'` (Octave's imread does not
   search the load path) -> resolved with `file_in_loadpath`.
5. Profiling: Octave's `vecnorm` (cellfun over columns, 6.4 M calls) took 16 of 46 s -> vectorised
   `compat/vecnorm.m`, 3x faster overall. The 64-quadcopter default (dynamics step 0.0025 s) now runs
   at about 2.5x slower than real time on 3 cores.
6. Demo script `docker/octave/run_demo.m`, non-root user `coflyers` (the simulator rewrites files in
   its own tree, so `/opt/CoFlyers` is owned by that user), outputs in `COFLYERS_OUT` or a `tempname`
   folder. Every container ran with `--cpus=3` and `-e NVIDIA_VISIBLE_DEVICES=void` (CPU only); the
   packages were built with `MAKEFLAGS=-j3`.

## Result

Default run plus `COFLYERS_ALL_CONFIGS=1` (about 9 min on 3 CPUs; the default alone takes about 5 min):

```
[demo] parsed 12/12 XML configurations
[demo] generated parameter files identical to the committed MATLAB ones: 23/23 (max |diff| 0)
[demo] 2 s run parameters.xml                                 OK   11.9 s  metrics [0.7802 0.4853 0.4529 0 0 0.2337]
[demo] 2 s run parameters_PSO.xml                             OK   12.4 s  metrics [0.3984 0.3984]
[demo] 2 s run parameters_couzin2002_torus.xml                OK    0.2 s  metrics [0.003696 0.1279 0.02891]
[demo] 2 s run parameters_obstacles.xml                       OK   62.4 s  metrics [1 0.8951 0.2673 0 0.4286 0.6671]
[demo] 2 s run parameters_terrain.xml                         OK   11.2 s  metrics [0.9387 0.4984 0.123 0 0 0.08395]
[demo] 2 s run parameters_viscek95_l_d_l_n.xml                OK    5.7 s  metrics [0.1275 0.1275]
   ... (all 12 OK)
[demo] === 2. Rapid prototyping: parameters.xml, 20 s ===
[demo]   F         = 0.1490
[demo]   phi_corr  = 0.8964
[demo]   phi_vel   = 0.9493
[demo]   phi_coll  = 0.0000
[demo]   phi_wall  = 0.0000
[demo]   phi_MND   = 0.2380
[demo]   wall time 50.4 s
[demo] === 3. Batch processing: velocity noise x upper control period (point-mass, 40 s each) ===
[demo]   noise 0.00  T_upper 0.10 s  ->  F 0.1641  phi_corr 0.9011  phi_vel 0.9276  phi_coll 0.0000  phi_wall 0.0000  (60 s)
[demo]   noise 0.00  T_upper 1.00 s  ->  F 0.9825  phi_corr 0.0330  phi_vel 0.5288  phi_coll 0.0000  phi_wall 0.0000  (13 s)
[demo]   noise 0.50  T_upper 0.10 s  ->  F 1.0000  phi_corr -0.0084  phi_vel 0.2127  phi_coll 0.0000  phi_wall 0.0000  (63 s)
[demo]   noise 0.50  T_upper 1.00 s  ->  F 1.0000  phi_corr -0.0093  phi_vel 0.7318  phi_coll 0.0000  phi_wall 0.0000  (13 s)
[demo]   results written to /out/batch_processing.csv
[demo]   order check phi_corr(no noise, 0.1 s) 0.9011 > phi_corr(noise 0.5, 1.0 s) -0.0093: true
[demo] RESULT: PASS
```

(F is the Vasarhelyi fitness cost of `fitness_function_combine`, lower is better.) After a final
rebuild, a short run (`COFLYERS_T_RP=2 COFLYERS_T_BP=5`) also printed `RESULT: PASS`.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/micros-uav__CoFlyers.git
cd micros-uav__CoFlyers
docker build --progress=plain -t osrr/micros-uav__coflyers:demo .
docker run --rm --cpus=3 osrr/micros-uav__coflyers:demo
# longer runs / all scenarios / keep the CSV:
mkdir -p <out> && chmod 777 <out>
docker run --rm --cpus=3 -e COFLYERS_T_RP=60 -e COFLYERS_T_BP=100 -e COFLYERS_ALL_CONFIGS=1 \
  -e COFLYERS_OUT=/out -v <out>:/out osrr/micros-uav__coflyers:demo
```

## Limitations / notes

- Octave, not MATLAB: the XML reader is a port (it still uses `eval`, because the XML values are MATLAB
  expressions by design); the other compatibility files only stand in for missing MATLAB built-ins.
  `main_*.m` scripts are not run as they are (they use Windows paths `xml_config_files\parameters.xml` and
  `clc`/figures); the demo calls `model_swarm` / `model_swarm_repeat` directly, as the GUI and batch driver do.
- Shortened runs (20 s instead of 401 s; 2x2 batch grid with 40 s runs and point-mass dynamics instead of
  the 26x26 grid with quadcopters). The visual module is disabled (`activate_plot=0`), so no figures/videos.
- Not run: Simulink verification system (UDP to PX4/Gazebo, Tello, Crazyswarm), both GUIs, auto-tuning
  (`ga`/`particleswarm`, `parpool`), lidar-heavy obstacle scenario beyond 2 s (slow: 62 s for 2 s).
- Generated parameter files are written into the simulator tree inside the container (upstream design).
- The host GPU was unavailable; nothing here needs one.

## Reviewer note (2026-12-18)

Checked:
- Only new files were added to the repository; no upstream file is modified.
- The full run log shows 23/23 generated parameter files identical to the committed MATLAB ones (max |diff| 0). The Vasarhelyi 64-agent flock reaches phi_corr 0.8964.
- In the 2x2 batch, phi_corr is 0.9011 with no noise and a 0.1 s period. It falls to 0.0330 with a 1.0 s period, and to -0.0084/-0.0093 with noise 0.5. The run ends in `[demo] RESULT: PASS`.
- A shorter quick run gives lower phi_corr values (0.4853 for the flock, 0.5216 for the best grid cell). The ordering is the same and it also passes.

The result stays partial:
- The Simulink verification system (the paper's main contribution), auto-tuning, the GUIs and the ROS/PX4/hardware paths were not run.
- The paper reports no numbers for the parts that ran; only the README figure's trend is reproduced.
- The upstream XML reader was replaced by an Octave port, validated through identical generated parameter files.
