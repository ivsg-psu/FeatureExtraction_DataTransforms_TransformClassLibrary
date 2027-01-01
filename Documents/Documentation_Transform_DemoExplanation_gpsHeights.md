# Demo: from a GPS altitude to a height in ENU

*Script `DemoScripts/script_demo_Transform_gpsHeights.m`; it shows `fcn_Transform_convertAltitudeToEllipsoidHeight` and `fcn_Transform_convertLLA2ENU`. Menu option 1 of `script_demo_Transform`. Units: heights in meters.*

## How to run it

After `script_demo_Transform` has run once (it sets the path), type:
```
script_demo_Transform_gpsHeights
```
To open it at a panel, for example panel 4:
```
demoStartPanel = 4; script_demo_Transform_gpsHeights
```

## Panel by panel

| Panel | What it shows | What to notice |
|---|---|---|
| 1 of 6 | The goal: how high an antenna is above the base station | |
| 2 of 6 | The altitude from the receiver, 372.4 m (blue) | It is measured from sea level |
| 3 of 6 | GeoSep, -34.5 m (orange arrow) | It is negative: here, sea level is below the ellipsoid |
| 4 of 6 | Altitude plus GeoSep: 337.9 m (green) | This is the height above the WGS84 ellipsoid |
| 5 of 6 | The base station at 344.2 m (black), and zUp = -6.3 m | Both heights are now measured from the same surface |
| 6 of 6 | The summary, with the wrong answer in red | Without GeoSep, the antenna would seem to be 28.2 m above the base station |

## The idea

A GPS receiver gives its altitude above sea level. The base station's height, and MATLAB's `lla2enu`, use the WGS84 ellipsoid, a smooth shape that is close to the Earth's. Sea level is not at the same height as the ellipsoid; GeoSep says how far above it sea level is. In the contiguous United States it is negative. So:

```
ellipsoidHeight = fcn_Transform_convertAltitudeToEllipsoidHeight(gpsUnit); % Altitude + GeoSep
```
`fcn_Transform_convertLLA2ENU` and `fcn_Transform_fillGPSENUFields` do this themselves. If GeoSep is missing, they stop with an error, because the height would then be wrong without any other sign.

## The last panel

![The last panel of the demo: a scale of heights with the altitude in blue, GeoSep as an orange arrow down to the antenna's height in green, the base station in black, zUp as a short green arrow, and the wrong answer without GeoSep as a long red arrow](../Images/DemoExplanation_gpsHeights_lastPanel.png)

## Try this

- After `sampleData = fcn_Transform_fillSampleDrive;`, set `sampleData.GPS_SparkFun_Front.GeoSep(:) = 0;` in the script: the function warns, and zUp becomes 28.2 m.
- Take GeoSep out, with `rmfield`: the function stops and says what to do.

## Where it is tested

`Functions/script_test_fcn_Transform_convertAltitudeToEllipsoidHeight.m`, and, against a second receiver on a real recording, `Functions/script_test_fcn_Transform_fillGPSENUFields.m`.
