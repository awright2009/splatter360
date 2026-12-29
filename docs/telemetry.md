# GPS, time and motion

GPS and motion export are independently disabled by default. Use a new directory for each recording. These switches read the complete source video even if the training clip is shorter. A staged rig has no embedded metadata. Run inspection on the original recording in that case.

```powershell
.\bin\splatter360.exe -i first.360 --inspect --work-dir first --gps --imu
.\bin\splatter360.exe -i second.360 --inspect --work-dir second --gps --imu
```

Omit either switch to suppress its file. These files contain private data. Share them only when intentional. Standard inspection may still report container tags such as file creation time. Use the fix times for capture dating.

## GPS

The MAX2 reader implements the [GoPro GPS9 layout](https://github.com/gopro/gpmf-parser#hero11-black-and-hero11-mini-adds-or-changes) with seven signed 32-bit fields and two unsigned 16-bit fields. Other layouts such as GPS5 aren't supported. The report includes sample counts, fix counts, time base and first and last fixed UTC. An absent stream or unsupported requested format produces an explicit failure.

Each gps.csv record preserves decoded latitude, longitude, height, horizontal and 3D speed, days since 2000-01-01, seconds since midnight, dilution of precision and fix quality. The UTC column uses ISO 8601 with milliseconds and Z. Unfixed samples retain camera fields and leave UTC blank. The MSLV altitude reference means mean sea level. Do not feed this height directly to a calculation requiring ellipsoidal height.

The video_s estimate places samples uniformly within each metadata packet. The CSV includes packet PTS and duration in stream ticks and the zero-based sample index. Camera UTC and packet timing can differ, especially around acquisition. These fields support later synchronization. They do not establish absolute shutter timing.

## Motion

imu.csv contains one row per sensor batch. ACCL and GYRO contain acceleration and angular rate in m/s² and rad/s after division by scale. MAGN, GRAV, CORI and IORI preserve magnetometer, gravity and orientation data if present. Preserve each component in camera order, including any fourth magnetometer value. The axes column copies ORIN where present. Packet PTS times time_base_s gives seconds. stamp_us and total_samples preserve STMP and TSMP when available, with -1 for absence. To unpack the lossless big-endian signed 16-bit samples from a CSV row in Python, use

```python
import numpy as np
raw = bytes.fromhex(row["raw_be_i16_hex"])
samples = np.frombuffer(raw, dtype=">i2").reshape(int(row["count"]), int(row["components"]))
values = samples.astype(float) / int(row["scale"])
```

The trainer does not yet fuse motion measurements.

## Relating the original PLY to geography

The native trainer writes camera-centers.csv in its work directory. Each row contains an image name with its video timestamp in microseconds and a center in exported PLY units. The optional offline Python tool needs NumPy. It also accepts timed .ply.views files with video seconds and local XYZ as the first four columns.

```powershell
python .\bin\georeference.py scene.ply.work\camera-centers.csv first second -o scene.ply.geo.json
```

Supply contiguous chapters in video order, beginning at the same time origin as the pose timestamps. For an independently reconstructed chapter with local timestamps supply that chapter alone. The script uses 3D fixes with DOP at most 10, skips gaps over 0.5 seconds and requires six matched poses. Fit local sections spanning 10 m to 5 km separately. Keep the full tracks for future alignment.

The sidecar contains capture_utc, an interpolated matched_camera reference, the estimated location of local zero and a robust similarity fit. For column vectors compute ENU meters as meters_per_unit × rotation_to_east_north_up × local_xyz + translation_enu_m. Add east and north divided by meters_per_degree_lon_lat to the anchor longitude and latitude. Add up to its recorded height. The approximation uses local WGS84 radii. No vertices are transformed on disk.

Use matched_camera for discovery. Treat projected origins far from the camera path cautiously. Straight paths leave roll poorly constrained. Residuals quantify agreement with the fitted track and cannot establish absolute accuracy. Capture dates help identify changes across visits. Independent visual correspondences or control points are still needed before merging scenes.
