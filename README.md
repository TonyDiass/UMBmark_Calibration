# UMBmark  Calibration

A MATLAB script to calibrate and correct differential drive robot odometry using the **[UMBmark (University of Michigan Benchmark) method](https://johnloomis.org/ece445/topics/odometry/borenstein/paper60.pdf)**. Based on data from a robot driving a 1x1 m square in both directions, the script calculates 3 correction factors:

* `C_L` and `C_R`: Multipliers to correct the effective wheel diameters.
* `b_actual`: The actual kinematic wheelbase (track width).

I originally developed this script for a course project to calibrate my own robot. Raw data files (`.csv`) are included in this repository.

If you want to use this script for your own robot, here is the required odometry format (columns: Left Ticks, Right Ticks, X, Y, Theta):

```csv
Ticks_left,Ticks_right,x,y,Theta (θ)
0.0000,0.0000,0.0000,0.0000,0.0000
-1.0000,-21.0000,0.0065,0.0003,3.9831
-1.0000,-23.0000,0.0071,0.0003,4.3176
...