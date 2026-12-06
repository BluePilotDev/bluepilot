/**
 * BluePilot Ford lateral-control extensions: the library's mutable safety state.
 * The host keeps one FordBpSafetyState in each of its redundant safety state copies (upstream's SafetyState,
 * as `bp`), so both copies run every check on their own state and the redundancy check compares it. The
 * library reaches it through BP_HOST_STATE (lateral_declarations.h). Only standard types here: the host
 * includes this from its declarations, before its own types exist.
 */

#ifndef BLUEPILOT_LATERAL_SAFETY_FORD_STATE_H
#define BLUEPILOT_LATERAL_SAFETY_FORD_STATE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
  // last commanded values for the path_angle / path_offset rate-of-change checks
  int desired_path_angle_last;
  int desired_path_offset_last;
  // angle mode's shadow curvature from Lane_Assist_Data1, wire units, scale 1e-6 1/m (LANE_ASSIST_DATA1.md)
  int16_t shadow_curvature_raw;
  // row of ford_pinion_geometry for the pinion angle_meas source, 0 (the invalid row) while it is off
  uint8_t pinion_geometry_index;
  bool lateral;             // SP safety-param bit 5: BP 4-signal lateral checks instead of stock
  bool pinion_curvature;    // the pinion angle_meas source is on (bit 0, with a valid geometry index)
  bool angle_mode_engaged;  // angle mode, from Lane_Assist_Data1's unused bits
} FordBpSafetyState;

#endif  // BLUEPILOT_LATERAL_SAFETY_FORD_STATE_H
