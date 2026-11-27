# Health of one image stream of a camera, as measured on the host (see CameraStatus).

string name                    # e.g. "rgb", "stereo"
string topic                   # the camera_info topic it was measured on
float32 expected_hz
float32 rate_hz                # over the monitor's window (default 10 s)
float32 max_gap_s              # largest gap between capture stamps, or the current silence
float32 seconds_since_last
float32 age_p50_ms             # arrival time minus capture stamp (mid-exposure)
float32 age_p95_ms
uint64 frames
uint32 stamp_regressions       # stamps that did not increase: time mapping problem
