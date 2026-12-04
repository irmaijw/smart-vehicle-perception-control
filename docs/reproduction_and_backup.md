# Reproduction and backup

## Reproduce from a public Git clone

Use the [installation guide](reproduction_guide.md) and [pinned direct dependencies](../requirements.txt). The validated Windows stack used Python 3.11.18 x64, CARLA client 0.9.16, PyTorch 2.7.1+cu128, torchvision 0.22.1+cu128, Ultralytics 8.4.225 and NumPy 1.26.4. Install the CUDA wheels using the documented publisher channel. An environment name is a local choice.

Run the following from a history-bearing clone containing the protected baseline commit. The offline harness loads that baseline and exercises the production controller and CARLA Python actuator interface. It requires neither a running simulator nor model weights. It regenerates its scenario evidence in the local checkout.

```powershell
git cat-file -t 281d3b4030323fc32b6473828af657f87bc29766
python -B -m pip check
python -B -m pytest -q -p no:cacheprovider
python -B -m scripts.phase_10c2_offline_control
```

Obtain simulator software and the separately distributed checkpoint from the maintainers. The [third-party inventory](../THIRD_PARTY_NOTICES.md) provides licenses, versions and the verified model hash. The existing live showcase instructions describe the historical configuration. The current acquisition blocker can prevent that run from reproducing.

## Historical data boundary

The public CSV, JSON and plots are evidence of earlier tests. Exact Phase 2 recorded replay, Phase 4 detection re-evaluation, Phase 5/5B fusion and tracking replay, and recorded Phase 7 analysis need the associated private captures, manifest paths and labels. A new acquisition is a separate experiment. Preserve the private corpus alongside the original metadata if exact replay is an owner requirement. The Phase 5B holdout contains nine scenes, and its distance, velocity and tracking results were reproduced from those private files during release validation.

## Preserve and restore private evidence

1. Check available storage on independent media before copying. Include the complete working tree with untracked engineering evidence, Git metadata, publication worktrees, original reports and numeric evidence, calibration, model provenance, and the recording tree. Preserve any separately stored local media and diagnostic state. Export the project environments' package builds and pip versions privately.
2. Copy without mirroring or deleting existing data. Generate a relative-path SHA-256 manifest and compare counts and hashes at the destination. Verify Git history and refs from the backup. Record where protected source and release commits resolve.
3. Restore into unused directories. Verify the hashes again, repair linked worktree paths if the restored root changed, and recover the recording paths used by the private manifest before claiming replay equivalence. Recreate environments separately using the pins and archived package records. Validate imports and dependencies before running a replay.
4. Treat identical installation archives and duplicate simulator installs as replaceable only after recovery media and dependencies are checked. Preserve the original project environments, model information and unique capture evidence. The local Phase 9C audit records measured storage, exact machine-specific paths and gated commands. Private backup payloads and manifests stay off GitHub.

[Public evidence index](engineering_evidence_index.md) · [Final validation](../reports/phase_10d_final_validation.md)
