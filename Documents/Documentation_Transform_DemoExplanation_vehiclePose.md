# Demo: from three GPS antennas to the pose of the vehicle

*Script `DemoScripts/script_demo_Transform_vehiclePose.m`; it shows `fcn_Transform_estimateVehiclePoseinENU` and `fcn_Transform_constructOrthonormalBasis_GPSCoordinateSystem`. Menu option 2 of `script_demo_Transform`. Units: positions in meters, yaw in degrees, time in seconds.*

## How to run it

After `script_demo_Transform` has run once (it sets the path), type:
```
script_demo_Transform_vehiclePose
```
To open it at a panel, for example panel 5:
```
demoStartPanel = 5; script_demo_Transform_vehiclePose
```

## Panel by panel

| Panel | What it shows | What to notice |
|---|---|---|
| 1 of 7 | The goal: where a vehicle is, and which way it points | |
| 2 of 7 | Three GPS antennas on the roof, with their positions | Positions only: no receiver measures a direction |
| 3 of 7 | The GPS frame: x (red) forward, y (green) left | It starts at the rear right antenna |
| 4 of 7 | The vehicle origin (red star) | It is 0.65 m ahead of the rear right antenna and 0.75 m to its left |
| 5 of 7 | The pose: x = 400.0 m, y = 200.0 m, yaw = 28.6 degrees | Yaw is measured from east, turning left |
| 6 of 7 (20 steps) | The pose at each time of a 1.9 s drive | |
| 7 of 7 | The summary: the first and last position | The vehicle always points along its path |

## The idea

Three points that are not on one line fix a frame in space. The y-axis goes from the rear right antenna to the rear left one. The z-axis is at right angles to the plane of the three antennas, and the x-axis to the other two. The calibration then says where that frame sits on the vehicle: `antennaOffset` is the place of the rear right antenna, and `M_GPSToVehicle` is how the frame is turned.

```
vehiclePose = fcn_Transform_estimateVehiclePoseinENU(frontENU, rearLeftENU, rearRightENU, antennaOffset, M_GPSToVehicle);
```
Each row of `vehiclePose` is `[x y z roll pitch yaw]`, in meters and radians. The vehicle frame is x forward, y left, z up.

## The last panel

![The last panel of the demo: the vehicle seen from above at the start and the end of the drive, its path in black, the three antennas in yellow, the vehicle origin as a red star, and a blue arrow forward](../Images/DemoExplanation_vehiclePose_lastPanel.png)

## Try this

- Change `antennaOffset` to `[0 0 0]`: the origin moves to the rear right antenna, and yaw stays the same.
- Set `frontENU(5,:) = NaN;` before the pose is computed: only the fifth pose is missing.

## Where it is tested

`Functions/script_test_fcn_Transform_estimateVehiclePoseinENU.m`.
