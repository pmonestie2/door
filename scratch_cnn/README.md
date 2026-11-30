# Small CNN trained from scratch

SCNN is the door's default obstruction classifier. It uses no pretrained weights
or frozen layers; all 229,121 parameters are trained. Architecture, preprocessing,
and checkpoint loading are shared with the runtime through
`obstruction_model/scnn.py`; `model.py` re-exports those definitions for training.
Training runs separately on the Mac and never starts or operates the door.

## Architecture

RGB image → aspect-preserving 384×384 padded resize → ImageNet channel normalization:

| Layer | Output per image |
| --- | --- |
| 3×3 convolution, 16 filters → batch normalization → ReLU → 2×2 max pool | 16×192×192 |
| 3×3 convolution, 32 filters → batch normalization → ReLU → 2×2 max pool | 32×96×96 |
| 3×3 convolution, 64 filters → batch normalization → ReLU → 2×2 max pool | 64×48×48 |
| 3×3 convolution, 128 filters → batch normalization → ReLU → 2×2 max pool | 128×24×24 |
| Adaptive average pooling | 128×4×4 |
| Flatten → dense 64 → ReLU → dropout 0.10 | 64 |
| Dense 1 | Obstruction logit |
| Sigmoid, for reporting/inference | Obstruction score |

This is a textbook-style convolutional binary classifier, not an exact copy of
one particular tutorial. Adaptive pooling keeps the dense layer small while
retaining coarse spatial information. This uses the same RGB preprocessing as the deployed MobileNet: 384px, padding
(124, 116, 104), and ImageNet mean/standard deviation. No shadow removal.
Earlier version-1 checkpoints retain their original architecture and preprocessing.

## Data and training

Data stays on the Mac:

```
~/Documents/code/CATDOOR_TRAINING/
  samples/{obstructed,unobstructed}/
  validation/{obstructed,unobstructed}/
```

Positive = obstructed. The directory ordering is checked explicitly and mapped
to target 1 for binary cross-entropy. The positive loss weight is the ratio of
clear to obstructed training images, preventing the numerous clear images from
dominating solely through their count. Redundant clear photos are not discarded.

The loop shuffles training images, applies modest brightness/contrast/color
augmentation, computes the selected loss (weighted BCE by default), backpropagates through the
entire network, and updates every layer with Adam. No random crops or flips remove
obstructions or change the tunnel's orientation. Evaluation disables augmentation
and dropout; batch normalization uses its saved running statistics. Exact image duplicates across training/validation are rejected.

```sh
cd ~/Documents/PI3/door/scratch_cnn
~/Documents/code/CATDOOR_TRAINING/.venv/bin/python train.py
```

Defaults: Apple GPU (MPS) when available, otherwise CPU; 40 epochs maximum, batch size 8, learning rate 0.001, seed 42.
By default, each epoch's validation scores determine a threshold that detects all
validation obstructions with the fewest false alarms. Checkpoint selection first avoids training obstruction misses at that cutoff,
then minimizes validation false alarms, then training false alarms. Remaining ties
use the gap between the weakest validation obstruction and strongest clear image,
normalized by logit standard deviation. This lets fine-tuning retain improvements
on newly corrected training photos when validation error counts are tied. Early stopping
follows 8 epochs without an improvement in that selection criterion.

`best.pt` includes the selected threshold. `--selection loss` restores lowest
unweighted validation-loss selection with a fixed `--threshold` (default 0.5).
Validation selects both checkpoint and threshold; its recall is not an independent
test result or a guarantee for new photos.

Use `--device cpu` or `--device mps` to select explicitly. Checkpoints store CPU
tensors and inference always loads on CPU, including on the Pi.
Other options: `--data-root`, `--output`, `--epochs`, `--batch-size`,
`--learning-rate`, `--size`, `--patience`, and `--seed`.

## Results and inference

Each run creates `CATDOOR_TRAINING/scratch-cnn-runs/TIMESTAMP/` containing:

- `best.pt`: model weights, preprocessing settings, epoch, and threshold.
- `config.json`: training settings, counts, and the exact input filenames.
- `history.json`: per-epoch losses, misses, false alarms, and obstruction recall.
- `report.json`: selected checkpoint's training/validation results.
- `training-predictions.json`, `validation-predictions.json`: per-image scores.

An existing output directory is rejected. Training never overwrites the deployed
checkpoint. The door service can load a compatible candidate through its SCNN
adapter after explicit deployment to `obstruction_model/scnn.pt`; it cannot load
SCNN weights through the MobileNet adapter.

```sh
~/Documents/code/CATDOOR_TRAINING/.venv/bin/python predict.py \
  ~/Documents/code/CATDOOR_TRAINING/scratch-cnn-runs/TIMESTAMP/best.pt \
  /path/to/photo.jpg
```

Add the new labeled captures to the data folders and run the same training command
again. Save captures from separate sessions for later testing; nearly identical
frames across splits can make performance look better than it is.

## Controlled comparisons

`--pool-size 8` retains an 8×8 spatial grid instead of 4×4. `--lighting gray`
uses grayscale replicated across RGB channels. `--lighting local_gray` also
subtracts a Gaussian-blurred brightness estimate (radius = input size / 24),
then stretches contrast with a 1% cutoff. This reduces broad lighting variation;
it does not reconstruct information hidden by shadows. Default remains RGB, 4×4.
These settings are stored in checkpoints and restored for prediction.

Training also saves `best_loss.pt` (lowest unweighted validation loss) and
`best_recall.pt` (fewest misses, then false alarms, then loss at the fixed threshold).
These provide comparisons against the selected `best.pt`.

`--positive-weight-multiplier 2` doubles the class-balanced obstruction penalty;
`4` quadruples it. Default is `1` (clear count / obstructed count). The multiplier
and effective positive weight are recorded in `config.json`.

Loss options (`--loss`):

- `bce`: class-weighted binary cross-entropy.
- `focal`: weighted BCE multiplied by squared classification error probability,
  reducing the contribution of easy examples from both classes.
- `asymmetric_focal`: the same reduction for clear examples only; obstructions
  retain their full weighted BCE penalty.
- `bce_smooth`: targets 0.05/0.95 with weights from the actual class, discouraging
  overconfident fits to training examples.
- `bce_rank`: weighted BCE plus 0.25 times a smooth pairwise ranking penalty,
  encouraging obstruction logits to exceed clear logits by one. The ranking term
  uses training examples within each batch; single-class batches use BCE alone.

`--lr-schedule cosine` gradually reduces the learning rate to one tenth of its
initial value. The default schedule is constant. For a matched loss comparison:

```sh
~/Documents/code/CATDOOR_TRAINING/.venv/bin/python train.py \
  --loss bce_smooth --epochs 60 --patience 60 --batch-size 32 \
  --learning-rate 0.0003 --lr-schedule cosine --seed 7
```

Keep architecture, data, augmentation, seeds, and optimizer settings identical
across loss comparisons. Repeat promising configurations with different seeds.

## Continue from a trained checkpoint

Add `--initial-checkpoint /path/to/best.pt` to fine-tune saved weights instead of
starting from random weights. Architecture and preprocessing must match. Use a
smaller learning rate, for example `--learning-rate .0001 --epochs 30`. The optimizer
is fresh; the starting checkpoint remains eligible during model selection.
Training still uses all files in `samples/`; validation stays separate.


Compare validation behavior across candidates:

```sh
~/Documents/code/CATDOOR_TRAINING/.venv/bin/python compare.py \
  ../obstruction_model/scnn.pt \
  ~/Documents/code/CATDOOR_TRAINING/scratch-cnn-runs/TIMESTAMP/best.pt
```

`compare.py` reports results at 0.5 and at a threshold recalibrated for full
validation recall. These are comparison cutoffs, not necessarily the cutoff stored
in either checkpoint. Use `predict.py` for a photo's decision at the saved cutoff.
See [deployment and rollback](../obstruction_model/README.md#deploy-a-retrained-candidate)
for the separate step that changes the running door.
