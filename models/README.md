# models/

Detector and classifier models (Phase 5).

- Commit **ONNX** exports and a `manifest.yaml` per model: name, version, training dataset
  manifest (from `data/`), input size, classes, metrics on the held-out set, date.
- Large files go through Git LFS (`git lfs track "models/**/*.onnx"`) or a release asset whose
  URL and SHA-256 are in the manifest.
- **TensorRT engines are never committed**: they are built on the Jetson for its exact
  TensorRT version (`asv_tools` will provide the build command) and cached under
  `models/engines/` (git-ignored).
