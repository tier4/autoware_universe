# Boundary Departure Checker

## 1. Introduction

The Boundary Departure Checker is a trajectory validation module designed to prevent the autonomous vehicle from crossing uncrossable road boundaries. It continuously evaluates the ego vehicle's predicted path and outputs a departure severity status to the planning system to ensure safe lane following.

## 2. Input and Output

### Input

- **Vehicle Information (`vehicle_info`):** Used to generate geometric footprints and filter boundaries based on the vehicle's elevation.
- **Kinematic State (`/localization/kinematic_state`):** Provides ego vehicle velocity, used to calculate the minimum physical braking distance.
- **Acceleration (`/localization/acceleration`):** Used alongside velocity to calculate the minimum braking distance.
- **Candidate Trajectories (`/planning/generator/concatenated/candidate_trajectories`):** The predicted paths to be evaluated, requiring accurate time-from-start values.
- **Vector Map (`/map/vector_map`):** The Lanelet2 map used to extract uncrossable boundary locations, such as `road_border`.

### Output

- **Status:** The departure severity classification (`NONE`, `APPROACHING_DEPARTURE`, or `CRITICAL_DEPARTURE`).
- **Score:** A numerical value used for trajectory cost evaluation.
- **Processing Time:** Execution time in milliseconds for system monitoring.
- **Debug Markers:** Visualizations for the ego footprint, boundaries, and geometric projections.

## 3. What the Module Does

The module evaluates whether the ego vehicle's predicted trajectory will safely stay within the road boundaries. It splits the vehicle's footprint into distinct left and right sides to evaluate the environment asymmetrically. By computing the geometric intersection between the vehicle's predicted footprint and mapped uncrossable boundaries, it classifies the trajectory's safety based on physical braking limits and predefined time thresholds. It also applies time-based hysteresis to prevent status flickering caused by noisy trajectory predictions.

## 4. Parameters

The module uses a structured parameter configuration to define thresholds, footprint margins, and buffer times. Below is a high-level representation of the parameter schema:

{{ json_to_markdown("common/autoware_boundary_departure_checker/schema/boundary_departure_checker.schema.json") }}

## 5. Process Overview

1. **Ego pose alignment:** The trajectory start states the pose that the ego vehicle holds now, and localization measures that pose. The module moves the trajectory start onto the measured pose, and the correction decreases to nothing over the front overhang. A trajectory point inside that distance sits under the front body of the ego vehicle, ahead of no wheel, so the ego vehicle cannot have steered there yet. The trajectory therefore keeps its own shape and its own heading changes, and a trajectory that already starts at the measured pose does not change. A pose error from the trajectory generator therefore cannot raise a departure near the ego vehicle, and a measured departure still raises one. The module takes the align distance from the vehicle, so the distance has no parameter. The `enable_align_to_ego_pose` parameter turns the alignment off, and the module then evaluates the trajectory that the generator gives.
2. **Footprint Generation:** The module generates geometric footprints for the ego vehicle at every point along the candidate trajectory. It expands the footprint size using margins to account for localization uncertainty. The module also generates a low boundary footprint at each point. It adds each value of `low_boundary.footprint_offset` to the matching side of the vehicle, and a negative value makes that side smaller.
3. **Boundary Extraction and Filtering:** Uncrossable boundaries (e.g., `road_border`) are extracted from the Lanelet2 map and stored in a spatial R-tree. Boundaries significantly above or below the vehicle's Z-axis height are filtered out to prevent false positives from overpasses.
4. **Distance Calculation:** The system calculates the shortest lateral distance from the left and right footprint segments to the nearest filtered boundary.
   - At each trajectory point, the module takes the height of each boundary segment. The height is the segment z at the point closest to the trajectory point, minus the z of the trajectory point.
   - If `low_boundary.height_threshold_m` is more than 0.0 and the height is less than it, the segment is a low boundary, for example a curb.
   - The module measures a low boundary from the low boundary footprint, and any other boundary from the original footprint. It keeps the smaller distance.
   - A threshold of 0.0 turns this off. The module then measures every boundary from the original footprint.
   - The module selects the candidate segments with the original footprint. A positive offset makes the low boundary footprint larger, but it does not find a boundary that only the larger footprint is near.
   - One segment is low or tall as a whole at each trajectory point. A segment that rises from curb height to wall height therefore uses one footprint, and the error is at most the offset.
   - The height comes from the map z. A map that draws a wall line at the foot of the wall gives that wall a height of 0.0 m.
5. **Severity Evaluation:** A minimum physical braking distance is dynamically calculated using current speed, acceleration, maximum allowed deceleration, jerk, and brake delay. The departure severity is assigned as follows:
   - **NONE:** The footprint lateral distance is greater than the critical lateral margin.
   - **APPROACHING:** A departure is detected, but it is farther than the braking distance AND the time to departure is greater than the cutoff threshold.
   - **CRITICAL:** A departure is detected within the braking distance OR before the cutoff time expires.
6. **Hysteresis Logic:** To ensure stability, an **ON-Time buffer** suppresses the `CRITICAL` state until the departure is continuously detected for a set duration. If a collision is imminent, this buffer is bypassed. An **OFF-Time buffer** ensures the status does not revert to `NONE` until the trajectory is continuously evaluated as safe.

## 6. Possible Scenarios and Expected Behavior

- **Scenario 1:** The ego vehicle's footprint overlaps with a map boundary that does not have the `road_border` tag (or other defined uncrossable tags).
  - **Expected Behavior:** Evaluated as safe (`NONE`).
- **Scenario 2:** The ego vehicle's footprint does not overlap the defined lateral gap to the `road_border`.
  - **Expected Behavior:** Evaluated as safe (`NONE`).
- **Scenario 3:** The footprint overlaps the lateral gap to the `road_border`, AND the arc length to the overlap is less than the minimum braking distance, AND the time to reach it is less than the cutoff time.
  - **Expected Behavior:** Evaluated as a departure (`CRITICAL_DEPARTURE`).
- **Scenario 4:** The footprint overlaps the lateral gap, and the time to reach the overlap is less than the cutoff time, even if the arc length is greater than the minimum braking distance.
  - **Expected Behavior:** Evaluated as a departure (`CRITICAL_DEPARTURE`).
- **Scenario 5:** The footprint overlaps the lateral gap, and the arc length to the overlap is less than the minimum braking distance, even if the time to reach the overlap exceeds the cutoff time.
  - **Expected Behavior:** Evaluated as a departure (`CRITICAL_DEPARTURE`).
- **Scenario 6:** The footprint overlaps the lateral gap, the longitudinal distance to the overlap is greater than the minimum braking distance, and the time to reach it is greater than the cutoff time.
  - **Expected Behavior:** Evaluated as approaching departure (`APPROACHING_DEPARTURE`)

| Scenario            | Condition / Description             | Lateral Overlap? | Lon > Braking Dist? | Time > Cutoff? | Expected Result |
| ------------------- | ----------------------------------- | ---------------- | ------------------- | -------------- | --------------- |
| **1: Wrong Tag**    | Boundary lacks `road_border` tag    | N/A              | N/A                 | N/A            | **NONE**        |
| **2: Safe Lateral** | Vehicle stays within lateral gap    | No               | N/A                 | N/A            | **NONE**        |
| **3: Imminent**     | Too close and too fast              | Yes              | No                  | No             | **CRITICAL**    |
| **4: Late Warning** | Low time buffer to crossing         | Yes              | Yes                 | **No**         | **CRITICAL**    |
| **5: High Speed**   | Insufficient braking distance       | Yes              | **No**              | Yes            | **CRITICAL**    |
| **6: Approaching**  | Within margin, but buffers are safe | Yes              | **Yes**             | **Yes**        | **APPROACHING** |
