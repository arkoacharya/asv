# data/

Dataset **manifests** and labelling configs only; no images, bags or raw data in git
(they are git-ignored under `data/raw/`, `data/bags/`).

- `datasets/<name>.yaml`: where the frames came from (bag names and time ranges from the
  execution log), how they were sampled, labelling tool config, class list, train/val/test split.
- `bags.md`: index of recorded runs worth keeping (date, place, conditions, what each is good
  for: replay fixture, training, system ID). Copy the relevant line into the execution log of
  `PROJECT_MEMORY.md` when recording.
