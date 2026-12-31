# Take pictures from a flight

Give a simulated vehicle a camera, and get the pictures with the true place of each, for work on visual navigation.

## Before you start

Have a config for [`brant fly`](fly.md) with a mission or a ground station. The pictures show what
[its surroundings](surroundings.md) have, so [real ground](surroundings.md#fly-over-real-ground) with a picture is what makes them look
real.

## Steps

1. Add the camera to the sensors of the config:

    ```toml
    [sensors.camera]
    width_px = 640
    height_px = 480
    field_of_view_deg = 70.0
    tilt_down_deg = 90.0   # straight down. 0 is ahead
    interval_s = 0.5
    ```

2. Run it with `brant fly <config.toml>`.

## Check the result

The output folder has a folder `camera` beside the log:

| File | What it has |
|---|---|
| `000001.jpg` and so on | the pictures |
| `pictures.csv` | for each its time in `time_us`, as in the log, and where the camera truly was: `north_m`, `east_m` and `up_m` from the origin of the surroundings, and `qw`, `qx`, `qy` and `qz`, which turn the axes of the camera into north, east and down |
| `camera.toml` | how the camera maps a place to a pixel, the latitude and longitude of the origin, and whom to thank for the picture of the ground |

A new flight replaces the pictures of the older one when it has come to its end, together with the log. The pictures of a flight that fails are in
`failed-camera`, beside `failed-flight.mcap`.

The axes of the camera are as in OpenCV: to the right in the picture, down in it, and ahead. With `tilt_down_deg = 90`, the front of the
vehicle is at the top.

![Six pictures of a flight over a valley, the last two during its landing](../../figures/camera.png)

*Contains data sourced from the LINZ Data Service licensed for reuse under CC BY 4.0.*

The same config gives the same pictures. A new flight into the same folder takes those of the last one away.

## Limits

- **The estimator doesn't use the pictures.** They are for a program of your own, after the flight.
- **It is a perfect camera but for its noise.** It has no distortion, no blur and no exposure, and takes the whole picture at one moment.
- **Trees and houses are flat**, since they are only painted on the ground. Add a `[[block]]` for a house that has to stand.
- **Close to the ground, the picture of it gets soft**: nothing shows more than its pixels have. What has no picture has a made-up
  pattern, which stays where it is.
- **The light never changes**, and the shadows are those of the day when the picture of the ground was taken.
- **Pictures take time**: about 0.1 s each at 640 by 480 pixels on four cores, far more than the flight itself.
- **It sees no water**, so `brant sail` refuses it, as does `brant drive`. A flight along `[[leg]]` can't have one, since it has no
  surroundings.
- **[`brant-view`](view.md) shows where the camera was**, but not its pictures.

## Next

- Look up the keys of `[sensors.camera]` in the [`fly` reference](../../reference/config-fly.md).
- Read the pictures' places [from the log](../../reference/world-records.md) instead.
