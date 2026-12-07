# Attitude_Controller
Using 4 flywheels aranged in a pyramid to control spacecraft attitude

# Note's from Ozzy
## Setup in MATLAB

```adcs_constants.m```
Load many constants from paper. Many motor parameters had to be estimated from typical motor values or infered from the paper.

Even then, the paper doesn't describe a consistent motor. With Km = Kb = 0.0063, the no-load speed at 12 V would be about 12 / 0.0063 ≈ 1900 rad/s,compared to the stated 370 rad/s limit. To make 12 V correspond to 370 rad/s need Kb ≈ 0.032, but then 3 A would give about 0.1 N·m, five times the paper's implied capacity
```adcs_ctrl.m```
Homes the actual attitude controller 
``` adcs_plant.m```
Simluates dynamics
```adcs_no_simulink.m```
Run this file for the actual simluation. Plots euler angles over time
