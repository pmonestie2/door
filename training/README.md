# Retraining on the Mac

Training code lives here; image datasets remain in
`~/Documents/code/CATDOOR_TRAINING/{samples,validation}/{obstructed,unobstructed}`.
The existing Mac virtual environment remains in `CATDOOR_TRAINING/.venv`.
No training photos, virtual environments, backups, or generated runs are committed.
The deployed weights are in `../obstruction_model/`. **SCNN is the default door
model**; its training loop is in [`../scratch_cnn/`](../scratch_cnn/README.md).
The scripts in this directory train the alternative **FT_MOBILENET** model.
Running `improve_margin.py` does not retrain SCNN or change the active model.

## Retrain the default SCNN

1. Copy useful Pi captures from `camera_images/` to the Mac before their 72-hour
   retention expires. A filename ending in `_obs` or `_clear` is the model's
   prediction, not a verified label: inspect each photo before labeling it.
2. Put labeled training images in `samples/{obstructed,unobstructed}/` under the
   data root above. Keep validation images in the matching `validation/` folders.
   Keep near-identical frames from the same visit together; exact duplicates
   across the splits are rejected by training.
3. Fine-tune from the deployed checkpoint with the command below, or omit
   `--initial-checkpoint` to train from random weights. Fine-tuning architecture
   and preprocessing options must match the starting checkpoint.

```sh
cd ~/Documents/PI3/door/scratch_cnn
~/Documents/code/CATDOOR_TRAINING/.venv/bin/python train.py \
  --initial-checkpoint ../obstruction_model/scnn.pt \
  --learning-rate .0001 --epochs 30
```

Inspect the new run's `report.json`, per-image predictions, and false negatives
before considering deployment. Outputs go to a new timestamped
`CATDOOR_TRAINING/scratch-cnn-runs/` directory. Validation selects the checkpoint
and threshold; use photos from separate sessions for an independent assessment.
See the [SCNN guide](../scratch_cnn/README.md) for options, comparison commands,
and [deployment steps](../obstruction_model/README.md#deploy-a-retrained-candidate).
Training does not deploy or restart the controller.

## Train the alternative MobileNet head

From the Mac:

```sh
cd ~/Documents/PI3/door/training
~/Documents/code/CATDOOR_TRAINING/.venv/bin/python improve_margin.py
```

Results go to a new timestamped directory under
`~/Documents/code/CATDOOR_TRAINING/training-runs/`. Override locations with
`--data-root`, `--baseline`, and `--output`. An existing output directory is rejected
so a previous run cannot be overwritten accidentally. The baseline defaults to
the repository's deployed `obstruction_model/model.pt`; training never overwrites it.

Check a generated run:

```sh
~/Documents/code/CATDOOR_TRAINING/.venv/bin/python check_margin_robustness.py \
  ~/Documents/code/CATDOOR_TRAINING/training-runs/RUN_DIRECTORY
```

`requirements.txt` lists dependencies; `requirements-lock.txt` records the original
Mac environment. Rebuild the environment using `python3 -m venv` and
`python -m pip install -r requirements.txt` if necessary.

## Model selection

EXIF orientation → RGB → 384×384 letterbox → ImageNet normalization → frozen
MobileNetV3-Small → 2×2 average pooling → linear two-class head. Only the head is
trained. The search compares 24 combinations of initialization seed, learning rate,
weight decay, and label smoothing, examining each full 600-epoch curve.

Candidates first minimize missed obstructions, false alarms, and training errors,
then maximize the validation logit gap divided by the head's weight-difference norm.
Uniform logit scaling cannot improve this metric. The checkpoint stores its threshold
and preprocessing settings; inference requires no network access.

Validation is used repeatedly for model and threshold selection, not independent
testing. The historical model report records 53 original validation images, with highest
clear score 0.582405 and lowest obstructed score 0.934820, threshold 0.817265.
One darkened obstruction was missed in the brightness/contrast/JPEG check.
Scores are uncalibrated and do not establish depth recognition or reliable future
performance. Historical metrics and dataset filenames are in `../obstruction_model/model-report.json`.
That report is not a current SCNN report and its recorded threshold may differ
from the deployed MobileNet checkpoint; inference uses the checkpoint threshold.

`classifier.py train` retains the original simple RGB/average-pooling baseline;
it does not reproduce the selected model. `test_classifier.py` covers preprocessing,
frozen features, and checkpoint loading. Training and validation exact duplicates
are rejected. Superseded tuning scripts and generated experiments have been removed.


Training automatically uses Apple MPS when available. Both `classifier.py train`
and `improve_margin.py` accept `--device mps` or `--device cpu`. Feature extraction
and head optimization use the selected device; saved models also load on the Pi.
`FT_MOBILENET` refers to this calibrated MobileNet with a trained linear head.


## Compare new samples with production settings fixed

```sh
~/Documents/code/CATDOOR_TRAINING/.venv/bin/python retrain_fixed.py --device mps
```

This reads the MobileNet checkpoint and its matching report, reproduces its head
from the original training photos, then initializes and trains another head using
the current training photos. Seed, full-batch update count, optimizer settings,
label smoothing, numerical class weights, frozen features, preprocessing, and
production threshold remain fixed. Class weights are deliberately not recalculated
for the new class ratio. A failed reproduction check stops the comparison.

Results at the production cutoff and at 0.5 are saved under a new Mac
`CATDOOR_TRAINING/FT_MOBILENET/*-fixed-production/` directory. Validation does not
select weights or tune thresholds in this workflow; the existing validation set
has nevertheless been used by previous experiments. This command never deploys.

## Fine-tune the existing MobileNet head

`finetune.py --initial-checkpoint /path/to/model.pt --output /path/to/new/run
--device mps` continues from the saved linear head, leaving the backbone frozen.
It uses all current training images, a smaller learning rate, and the previous
weighted, smoothed loss. The starting checkpoint competes with subsequent updates.
Cutoff selection preserves observed obstruction recall in training and validation;
these are tuning results, not independent test accuracy. It never deploys a model.
