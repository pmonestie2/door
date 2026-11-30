# Obstruction models

Both models use the same proxy for automatic closing and website inference.
Select **FT_MOBILENET** or **SCNN** in the website's **Obstruction detection** section.
SCNN is the production default when no selection has been saved.

| Model | Checkpoint | Threshold | Architecture |
|---|---|---:|---|
| FT_MOBILENET | `model.pt` | 0.90 | Frozen MobileNetV3-Small, 2×2 average pooling, trained linear head |
| SCNN | `scnn.pt` | 0.5224791543041942 | Four convolution/BN/ReLU/pooling blocks, fine-tuned from the previous SCNN |

FT_MOBILENET retains the deployed `20261006-192708-cleaned293` weights.
SCNN comes from `20261102-175556-finetune-two-obstructions`, epoch 10, fine-tuned on
102 obstructed and 184 clear training images.
Both checkpoints include their preprocessing settings and thresholds. Inputs are
RGB, letterboxed to 384×384 and normalized with ImageNet channel statistics.
SCNN detects 30/30 validation obstructions with 0/65 false alarms; training has
102/102 detected and 0/184 false alarms. The unchanged MobileNet previously scored
22/22 detected and 3/48 false alarms on an older validation set. These are tuning
results, not independent test performance. Scores are not calibrated probabilities.

## Classify a saved photo

Run from the repository directory on the Pi:

```sh
cd ~/door
~/door-venv/bin/python -m obstruction_model /path/to/photo.jpg --model SCNN
~/door-venv/bin/python -m obstruction_model /path/to/photo.jpg --model FT_MOBILENET
```

Omit `--model` to use the website's saved selection. An explicit command-line
option does not change the controller's model or operate the door.
The older `obstruction_model/inference.py` command still runs FT_MOBILENET only.

## Selection and loading

`proxy.py` exposes `ObstructionModel.predict`, `warm_up`, `select`, and `status`.
It lazily loads the active classifier on CPU with two torch threads. The checker
starts background warm-up at startup. Switching serializes with predictions,
warms the replacement, then atomically saves `selected-model.txt` and activates it.
A failed load, warm-up, or save keeps the previous model active. The saved choice
survives service restarts; the selection file is local configuration and is ignored
by Git. Every inference result and log entry identifies the model used.

HTTP API:

```sh
curl http://picat:8080/camera/model
curl -X POST http://picat:8080/camera/model \
  -H 'Content-Type: application/json' -d '{"model":"SCNN"}'
```

`inference.py` implements MobileNet inference. `scnn.py` owns the shared scratch
CNN architecture, preprocessing, and classifier; the training code imports these
same definitions. No training runs inside the door service. Training outputs remain
on the Mac until explicitly deployed. The older `model-report.json` describes an
historical MobileNet checkpoint, not the active selection.


## Deploy a retrained candidate

Retrain the default model using the [SCNN guide](../scratch_cnn/README.md) or the
[retraining overview](../training/README.md). Review its errors and saved threshold
before deployment. Training/validation results do not establish that the door is
safe around a cat. The controller's 15-minute automatic timeout can bypass even
a detected obstruction; see the [operating rationale](../readme.md#automatic-operation).

For SCNN, deploy the candidate run's `best.pt` as `obstruction_model/scnn.pt`.
For FT_MOBILENET, deploy the candidate's `model.pt` as `obstruction_model/model.pt`.
Keep the candidate's report and configuration with its training run on the Mac.
Back up the current target checkpoint to a timestamped file outside Git before
replacing it; never overwrite the only rollback copy.

1. Copy the candidate to a temporary filename beside the target on the Pi.
2. Load that staged file with `obstruction_model.scnn.Classifier` (SCNN) or
   `obstruction_model.inference.Classifier` (MobileNet) and classify saved clear
   and obstructed photos. Check architecture, preprocessing, and threshold.
3. Replace the target checkpoint with the verified staged file. The running
   classifier is cached; replacing a file alone does not reload it. Selecting an
   already active model also leaves that cached classifier unchanged.
4. With the doorway clear, run `sudo systemctl restart catdoor`. Startup lowers
   the door without an obstruction check. Select the intended model in the
   website if needed, then use Take photo and Run inference to check live results.

To roll back, restore the saved checkpoint to the same target path and restart
with the doorway clear. None of the retraining commands performs these deployment
or motor actions automatically.
