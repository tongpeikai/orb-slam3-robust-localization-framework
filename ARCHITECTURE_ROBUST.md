# Architecture notes

The RGB-D call path is: input integrity/timestamp guard -> grayscale conversion -> quality metrics and conditional CLAHE -> reusable ORB extractor with a runtime cap -> existing `Frame`/`Tracking` pipeline. The depth image is only checked for shape and scale conversion; enhancement is never applied to depth.

`RuntimeTelemetry` and `FailureDiagnostics` use bounded deques protected by a mutex. They do not print per frame. `KeyframeBackpressure` is a two-watermark state machine and only suppresses a not-yet-submitted keyframe; it never removes an item from LocalMapping's queue.

The opt-in boundary is the `ORBSLAM3_ROBUST=1` environment variable, keeping baseline behavior unchanged when unset. The legacy public pose API cannot express an invalid pose, so rejected frames do not call `Track()` or append trajectory entries; callers should inspect the emitted diagnostic event.
