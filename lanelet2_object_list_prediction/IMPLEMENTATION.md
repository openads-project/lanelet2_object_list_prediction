# Implementation

This document describes how the features of `lanelet2_object_list_prediction` work. For an overview of the node, its topics and its parameters, see the [README](README.md).

The node first creates the routes of all objects. It then predicts each object along its routes, yielding to the routes of all objects, and finally once more, following the predictions of the other objects. So the result does not depend on the order of the objects, and slowing down behind a leader does not propagate to further followers.

## Participant-specific matching

The object's most likely classification selects the Lanelet2 traffic rules used for matching and routing. A separate routing graph is built for each set of rules.

| Classification | Traffic rules |
| --- | --- |
| `PEDESTRIAN`, `VRU` | Pedestrian |
| `BICYCLE`, `MICRO` | Bicycle |
| `MOTORCYCLE` | Bicycle on bicycle lanes, vehicle elsewhere |
| all others | Vehicle |

If a two-wheeler matches several lanelets, legal matches beat matches against the lanelet's direction, and bicycle lanes beat other lanelets. Only the best-ranked matches are kept.

Routing graphs only contain legal directions. With `allow_opposite_direction`, routes against a lanelet's direction are therefore built backwards along its legal predecessors.

With `enable: false`, `PEDESTRIAN` objects are not matched, and all other objects use the vehicle rules.

## Motion limits

The predicted speed along each path is limited in curves so that the lateral acceleration stays below `max_lateral_acceleration_mps2`. The curvature comes from the centerline heading, median-filtered to remove kinks of the map centerlines, e.g. at crossings:

1. The raw heading at every meter is the direction of a chord of `kHeadingChordLengthM` around it.
2. The median over the raw headings within ± `kHeadingMedianHalfWidth` m ignores short steps and kinks, which only tilt a few of them. In a turn, the headings change steadily, so the median keeps it.
3. The curvature at every meter is the change of the median heading per meter, from 1 m before to 1 m after it.
4. Drivers are assumed to cut curves from the outer to the inner side of the lane, as far as the lane width minus the object's width allows. This flattens the curvature, mainly in tight curves like roundabouts.

<p align="center">
  <img src="../assets/curvature_median_filter.svg" alt="Curvature from the median-filtered centerline heading and the path driven through the lane" width="800"/>
</p>

Before a curve, the object brakes with at most `max_longitudinal_deceleration_mps2`, and after it regains its current speed with at most `max_longitudinal_acceleration_mps2`. Predictions never get faster than the object is now. Both longitudinal limits are top-level parameters, as yielding and following use them as well. A path is infeasible if the object is too fast to brake down for a curve ahead, see [Infeasible and duplicate paths](#infeasible-and-duplicate-paths).

With `enable: false`, objects keep their current speed along each path.

## Yielding

A route yields to a Lanelet2 `RightOfWay` rule whose yield lanelet is on the route or just before it, as the stop line can lie beyond the lanelet the rule is set on. The object stops with its front at the stop line, or at the end of the yield lanelet without one.

Priority lanelets are the rule's right-of-way lanelets and the lanelets directly following them. The conflict area is made up of the route's lanelets beyond the stop that are not priority lanelets. The object yields if another object's route, or ego's route from `~/route` along its suggested lanes, passes a priority lanelet and then overlaps the conflict area. Conflicts are checked in space only, so the object stays stopped for the rest of the prediction horizon. Ego's route is used rather than its trajectory, which already reacts to the predictions.

The object brakes with at most `max_longitudinal_deceleration_mps2`. If it is too fast to stop in time, the path is infeasible, as the object rather takes another path, e.g. drives straight on instead of turning across priority traffic, see [Infeasible and duplicate paths](#infeasible-and-duplicate-paths).

With `enable: false`, objects do not yield.

## Following

Each object slows down behind leaders on its routes: the other objects' predictions without following, and ego's planned trajectory from `~/ego_data` at the prediction times. A leader is on a route while it is inside the route's lanelets and heads along it within `lanelet_match_max_yaw_diff_deg`, so crossing and oncoming traffic is ignored. When it enters the route, it must be ahead of where the follower's front can be by then at its current speed, so traffic catching up from behind or turning in behind is ignored. Per route, the closest leader counts.

Behind a leader, the speed is limited so that braking with at most `max_longitudinal_deceleration_mps2` reaches the leader's speed `min_distance_m` behind its rear, assuming the leader keeps its speed. When the leader leaves the route or speeds up, the follower regains its current speed with at most `max_longitudinal_acceleration_mps2`.

A path is infeasible if the object runs into a leader despite braking while faster than it, see [Infeasible and duplicate paths](#infeasible-and-duplicate-paths). Getting closer than `min_distance_m`, or reaching a leader while slower than it, e.g. after a cut-in, keeps the path feasible.

With `enable: false`, objects do not follow.

## Lane coverage matching

Instead of all lanelets within `lanelet_match_max_distance_m`, an object is matched to its nearest lanelets that pass the direction and traffic rule checks: usually the lanelet it lies on, and several where lanelets overlap, e.g. in junctions.

A nearest lanelet only counts if at least `min_coverage` of the object's footprint, its box along the tracker's yaw, lies on it together with the connected lanelets ahead and behind under the footprint. So a vehicle across the joint of two consecutive lanelets counts fully, but not one across the boundary of two neighboring lanes.

For objects driving at least `unusable_area_min_speed_mps`, the part of the footprint on lanelets they may not use in either direction counts as covered too. That means a car partly or fully on the bicycle lane next to its lane, is still matched to its lane. Slower objects may be parked or stopped there and are not pulled into the lane. Objects without a footprint are matched to their nearest lanelets within `lanelet_match_max_distance_m`.

With `enable: false`, objects are matched to all lanelets within `lanelet_match_max_distance_m`.

## Lane offset

With `keep_lane_offset`, predictions keep the object's lateral position in its lane instead of following the centerline: 0 on the centerline and ±1 on the left or right bound, relative to the distance from the centerline to that bound and limited to the lane. So predictions follow changes of the lane width. The position is measured again with every object list. Speeds, curves, yield lines and leaders are still evaluated along the centerline.

## Infeasible and duplicate paths

These rules apply to the paths of all features and cannot be switched off.

A path is infeasible if the object is too fast to brake for a curve or to stop at a yield line, or runs into a leader. Each infeasible path gets `infeasible_prediction_probability`, and the feasible paths share the rest. With 0.0, infeasible paths are not published. If no path is feasible:

1. If one of them runs into a leader, `unmatched_object_prediction_mode` is used instead.
2. Otherwise, the object is too fast to yield wherever it goes: it ignores the yield lines closer than its braking distance and drives on.
3. If still no path is feasible, the path for which the object is the least too fast counts as feasible, e.g. for a car taking a roundabout slightly faster than the limits allow.

Predictions within 1.5 m of each other at every sample, about half a lane width, show the same path, e.g. routes branching beyond the prediction horizon or routes from overlapping lanelets. Each path is published once and gets one share of the probability. The most feasible prediction is kept, on a tie the one matched to the lanelet best aligned with the object.
