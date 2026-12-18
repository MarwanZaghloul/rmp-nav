# Multi-resolution obstacle cells extracted from the wavemap occupancy map.
# Published by rmp_wavemap_node and consumed by the RMP planner.
# Cell centers are expressed in the frame given by header.frame_id.

std_msgs/Header header
float32[] cell_widths          # Cell width [m] of each resolution level (index = level)
geometry_msgs/Point[] centers  # Flattened list of obstacle cell centers
int32[] level_indices          # Resolution level of each center (same length as centers)
