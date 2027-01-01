# brant::devices

Simulated devices that send the same bytes as real ones. A driver can't tell the difference, so it can be tested without hardware.

- `Ld19`: the 2D lidar LD19. It sees what a lidar of `brant::world` sees.
- `OptiTrack`: motion capture. It answers requests, and sends where a vehicle is in a hall, with noise.
- `Rplidar`: the 2D lidar RPLIDAR C1. It sees the same, but only after it was told to measure.
- `Create2`: the robot base iRobot Create 2. It drives as it is told, counts its wheels, and goes on if nobody talks to it any more.
- `TagCamera`: a camera that looks at printed AprilTags. It gives pictures, not bytes.
- `UBlox`: a GNSS receiver of u-blox. It takes settings, answers, and forgets them without power.
- `Icm42688`: the IMU chip ICM-42688-P, register by register. It notes what a driver does that the real one doesn't allow.
- `BadLine`: flips bits, loses bytes and holds them back, as a bad cable or a USB adapter does.
- `PseudoTerminal`: a serial port of Linux that isn't one, with a cable that can be pulled. Any program can open it.

They share no code with `brant-drivers` and `brant::tags`, so that a mistake in one shows. A mistake in reading the manual can still be in both.
So each driver is also tested on the examples that the manual gives.

[The guide](../../../../docs/guides/extending/drivers.md) has an example, and says what a simulated device can't show.

## License

MIT or Apache-2.0, at your option.
