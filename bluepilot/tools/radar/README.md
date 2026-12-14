# In-lane nudge tools (CAN-FD Fords)

The code on the car lives in `bluepilot/selfdrive/controls/radar/`:

| File | What it does |
|---|---|
| `mrr_tracker.py` | Takes each 20 Hz scan's detections from opendbc's `RadarFrontEnd` (`radar_canfd.py`, shared with Ford Radar Leads: range rate unfolded, the side as this platform's left / right, nothing in Reverse), merges them per object, tracks them, and reports each vehicle's side returns (`side_tracks`) for the nudge. No tracks, and no nudge (`gate` 9), until the radar's side is known. |
| `lane_nudge.py` | The policy: which vehicle counts, how long it is, how close its near edge is to our lane line, how far to move and how fast. Pure logic on plain values. |
| `radard_bp.py` | The radard loop used when `BPLaneNudge` is on: runs the tracker and the policy and publishes `laneNudgeBP`. RadarD still gets `radarTracks` exactly as stock radard gets it, so leads do not change. |

`openpilot/selfdrive/controls/radard.py` hands over to `radard_bp.main()` when `lane_nudge_enabled(CP)` (CAN-FD Ford, radar present,
`BPLaneNudge` set when radard starts). With the setting off, nothing changes.

modeld reads `laneNudgeBP` and passes the offset to Blendful (`nudge=`), which centers on lane center + offset. controlsd_ext copies
it into `LateralInputs.inLaneNudge` for the car code (the cluster icon).

## Tools

```bash
# extract the MRR frames and context of every route segment in a folder, once
python -m bluepilot.tools.radar.nudge_extract ROUTE_DIR out/
# replay the policy over the extracted data
python -m bluepilot.tools.radar.nudge_replay out/ ROUTE_DIR
```

`nudge_replay` runs exactly what `radard_bp` runs on the car, so a tuning change can be tried against logged drives.
