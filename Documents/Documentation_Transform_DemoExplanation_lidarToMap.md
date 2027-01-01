# Demo: from LiDAR scans to one map

*Script `DemoScripts/script_demo_Transform_lidarToMap.m`; it shows `fcn_Transform_transformLiDARToVehicle`, `fcn_Transform_filterPointCloudInROI` and `fcn_Transform_transformVehicleToENU`. Menu option 3 of `script_demo_Transform`. Units: positions in meters.*

## How to run it

After `script_demo_Transform` has run once (it sets the path), type:
```
script_demo_Transform_lidarToMap
```
To open it at a panel, for example panel 3:
```
demoStartPanel = 3; script_demo_Transform_lidarToMap
```

## Panel by panel

| Panel | What it shows | What to notice |
|---|---|---|
| 1 of 6 | The goal: one map from many scans | |
| 2 of 6 | One scan from the side, in the LiDAR's own frame | The level ground looks tilted by 30 degrees |
| 3 of 6 | The same points in the vehicle frame | The ground is level again, and behind the vehicle |
| 4 of 6 | The box around the vehicle: 47 of 84 points are kept | Points more than 10 m behind are left out (grey) |
| 5 of 6 (20 steps) | Each scan moved to ENU, seen from above | Orange circles land on points that are already there |
| 6 of 6 | The finished map, with 1105 points | The vehicle moved about 19 m; the points did not |

## The idea

Each LiDAR point is known only in the LiDAR's own frame, which moves with the vehicle. Two steps bring it to the map. The first uses the calibration, which never changes; the second uses the pose of the vehicle at the time of the scan.

```
lidarVehicle = fcn_Transform_transformLiDARToVehicle(lidar, antennaOffset, M_GPSToVehicle, M_LidarToGPS);
lidarKept    = fcn_Transform_filterPointCloudInROI(lidarVehicle, regionOfInterest);
lidarENU     = fcn_Transform_transformVehicleToENU(lidarKept, frontENU, rearLeftENU, rearRightENU, antennaOffset, M_GPSToVehicle);
```
For recorded data, `fcn_Transform_makePointCloudMap` does these steps, and lines up the times of GPS and LiDAR first.

## The last panel

![The last panel of the demo: the map from above, with the points of the ground and the wall in blue, and the path of the vehicle in red](../Images/DemoExplanation_lidarToMap_lastPanel.png)

## Try this

- Make the box smaller, for example `'X_lim',[-3 3]`: each scan adds fewer points.
- Change `M_LidarToGPS(1,4)` by 0.5 (meters), a wrong calibration: the whole map shifts by about 0.5 m, but the points of the scans still nearly overlap. So points that overlap do not prove that the calibration is right; that needs a point whose true position is known.

## Where it is tested

`Functions/script_test_fcn_Transform_transformLiDARToVehicle.m`, `script_test_fcn_Transform_filterPointCloudInROI.m`, `script_test_fcn_Transform_transformVehicleToENU.m` and `script_test_fcn_Transform_makePointCloudMap.m`.
