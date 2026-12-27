# Tags

`tags` says where pictures were taken, by the AprilTags in them. Use it to check a camera and the places of your tags before a vehicle
[flies by them](../guides/extending/tags.md).

```bash
brant setup tags -o tags.toml
brant tags tags.toml pictures/*.png
```

```text
 north (m)   east (m)     up (m)  heading (°)  +- (m)  tags  picture
      2.80       0.40       1.30           25    0.03     2  seen.png
away.png: no tag of the map is seen
```

Say in the file where the tags hang, how the camera sits on the vehicle, and where the calibration of the camera is:

```toml
calibration = "camera.yaml"

[mounting]
forward_m = 0.1

[[tags]]
number = 3
size_m = 0.2
north_m = 5.0
east_m = 1.0
height_m = 1.5
on = "wall"
direction_deg = 180.0
```

??? note "Every option"

    ```toml
    --8<-- "crates/brant-cli/templates/tags.toml"
    ```

The pictures are PNG or JPEG files, as the camera has taken them: not cut, not made smaller, and with the bend of the lens still in them.

## When a picture doesn't say it

It gets a line with the reason:

- **No tag of the map is seen.** The tag is too small in the picture, of another family, cut off, or not in the file. A tag that is in the
  picture twice doesn't count.
- **Two poses fit equally well.** Both are printed. [A second tag](../guides/extending/tags.md#when-one-tag-looks-the-same-from-two-places) decides
  it.
- **The corners are some pixels off.** A tag hangs somewhere else than the file says, or the calibration is for another camera.

The exit code is 0 all the same. It is 1 if a file can't be read, or if a picture has another size than the calibration.
