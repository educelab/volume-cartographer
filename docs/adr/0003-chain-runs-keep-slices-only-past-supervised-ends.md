---
status: accepted
---

# Chain segmentation runs keep existing slices only past a supervised end

A chain segmentation run computes the slices between two ends. An end is
**supervised** if its curve was given as input, so the result is guaranteed to
meet that curve. When a run's result is combined with an existing segmentation:

- **Past a supervised end**, existing slices are kept.
- **Past an unsupervised end**, existing slices are removed.

A **one-ended run** goes from a starting curve to a target slice, in either
direction. Only the start is supervised, so every existing slice past the start
in the direction of the run is replaced or removed, including those beyond the
target. A **two-ended run** goes between two given curves. Both ends are
supervised, so only the slices between them are replaced.

For existing slices 1 to 182:

| Run | Supervised ends | Result |
|---|---|---|
| 100 to 150 | 100 | 1 to 150 |
| 100 to 50 | 100 | 50 to 182 |
| Between 50 and 100 | 50 and 100 | 1 to 182, with 51 to 99 replaced |

Each slice of a chain segmentation is computed from the one before it, so errors
compound. By the target, a one-ended run has probably drifted from the existing
surface, and joining the two would leave a break in the surface.

## Scope

This applies only to chain segmentation, where a curve moves through the volume
one step at a time (`ChainSegmentationAlgorithm`). It implies nothing about other
kinds of segmentation, such as region growing in several directions.

## Considered Options

- **Keep slices only past supervised ends (chosen).**
- **Replace only the slices that the run computed.** Rejected: at an
  unsupervised end, the old and new surfaces are unlikely to line up.
- **Keep slices past an unsupervised end if they happen to line up.** Rejected:
  this needs a tolerance, and a close match on one slice doesn't show that both
  surfaces follow the same layer.

## Consequences

- One-ended runs can discard slices that took a long time to compute. Correct
  results matter more than saving that work.
- Changing part of a segmentation while keeping both sides needs a two-ended
  run. Only `OpticalFlowSegmentation` supports these, through its
  re-segmentation chain, and no app uses that yet.
- The algorithms return only the slices of their own run. Whatever combines them
  with an existing segmentation has to apply this rule. For one-ended runs, use
  `ChainSegmentationAlgorithm::CombineRun`, as `vc_segment` and `VC` do.
