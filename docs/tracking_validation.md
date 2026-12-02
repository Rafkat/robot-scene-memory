# Cluster Tracking Validation

## Overview

The `ClusterTracker` module implements short-term LiDAR cluster tracking using greedy nearest-neighbor data association.

Observations are cluster centroids transformed into the `odom` coordinate frame.

## Validation Results

| Scenario | Result |
|---|---|
| Stationary robot | Track IDs remained stable |
| Forward movement | Track IDs remained stable |
| Rotation by 90° and 180° | Track IDs remained stable |
| Extended object disappearance | Previous track was removed; reappearance created a new ID |
| Observation order permutation | Unit test confirmed order-dependent associations |

## Algorithm

- Distance metric: Euclidean distance between centroids
- Default matching threshold: 0.5 m
- Default maximum missed frames: 5
- Association: Greedy nearest neighbor
- Position update: Latest observation replaces previous estimate
- Track removal: After more than `max_missed_frames` consecutive missed updates

## Known Limitations

1. **Order-dependent association:** Different observation orders can produce different assignments in ambiguous cases.
2. **Limited track lifetime:** Tracks are deleted after prolonged absence.
3. **Viewpoint-dependent centroids:** LiDAR measures visible surfaces; the centroid does not necessarily coincide with the physical object's center.
4. **Cluster fragmentation:** A single physical object may produce multiple clusters and therefore multiple IDs.
5. **Odometry drift:** Tracking positions are expressed in `odom`, which may accumulate localization errors.
6. **No motion model:** The tracker does not predict object motion.
7. **No temporal filtering:** Track positions are replaced by the latest measurements without smoothing.

## Conclusion

The current tracker is suitable as a baseline for short-term geometric tracking in simple simulated environments.

It is not yet a persistent object memory system. Persistent object identities, map-frame localization, and accumulated geometry will be addressed in later project stages.