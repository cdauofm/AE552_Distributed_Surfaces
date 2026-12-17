# AE552_Distributed_Surfaces

This is the code that was used for the final project of UMich course AEROSP 552 by students Christian Anderson and Madison Johnston

This code was written and tested on macOS Ventura 13.2.1, using MATLAB r2025b. It requires AVL (https://web.mit.edu/drela/Public/web/avl/). The code was written for AVL 3.40b executable for ARM macOS, but it should work on any device as long as a correctly named AVL executable is present in the local directory. This guide is not intended to explain how to download and use AVL, since the AVL user primer (https://web.mit.edu/drela/Public/web/avl/AVL_User_Primer.pdf) already does a very good job of that.

To make this code run, have the following MATLAB files on the path:
- AVL_case.m
- AVL_eval_sections.m
- AVL_geo.m
- AVL_main_opt.m
- AVL_main_real.m
- AVL_results.m
- AVL_run.m
- AVL_strips.m
- Lift_dist.m
- Plot_dist.m
- Section_Loads.m
In addition, in the current directory, have an executable of AVL, named either:
- avl.sh (macOS or Linux), or
- avl.exe (Windows)
Other file names and locations of AVL could be used by updating the variable "avl_file" in AVL_run.m

A brief overview of each file, to aid in debugging:
- AVL_case.m
      Generates the run case used by AVL. Basically lets the MATLAB script adjust the control surface deflections.
      Also adjusts the flight conditions.
- AVL_eval_sections.m
      Runs AVL and returns the loads for each section
- AVL_geo.m
      Generates the aircraft geometry file for use by AVL.
- AVL_main_opt.m
      The main function to return lift distribution plots. Takes advantage of AVL being linear to guarantee convergence (if possible)
      with lower run times. It is recommended to always run a new case here, before AVL_main_real.m, to ensure feasibility.
- AVL_main_real.m
      The main function to simulate the intended controller operation in flight. Incorporates a proportional controller to converge surface
      deflection to match the desired load distribution. Incorporates artificial noise; no external information is given to the system.
- AVL_results.m
      Reads AVL output files and returns the aerodynamic results for use in other functions.
- AVL_run.m
      Uses the results from AVL_case and AVL_geo to call and run AVL
- AVL_strips.m
      Returns the aerodynamic strip information from AVL results.
- Lift_dist.m
      Takes in the geometry and desired lift and roll moment to return the target lift distribution. Can be used in three modes:
      1 - Default, roll achieved through wingtip load variations
      2 - Efficiency, roll achieved through a sinusoidal load distribution
      3 - Moment, roll achieved through wing root load variation, and baseline lift distribution adjusted to reduce wingtip loads
- Plot_dist.m
      Plots the lift distribution from both the controller (target) and AVL return.
      Also shows the sectional lift, i.e. what the sensors would be measuring, and deflection of each surface
- Section_Loads.m
      Returns the measured and target load on each section of the wing


