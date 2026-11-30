"""Training losses and validation calibration for obstruction recall."""
import torch
from torch import nn
from torch.nn import functional as F


class ObstructionLoss(nn.Module):
    def __init__(self, positive_weight, kind='bce'):
        """Configure class weighting and optional hard-example or ranking penalties.

        Raises:
            ValueError: If the loss name or positive weight is invalid.
        """
        super().__init__()
        if kind not in ('bce', 'focal', 'asymmetric_focal', 'bce_rank', 'bce_smooth') or positive_weight <= 0:
            raise ValueError('Invalid obstruction loss settings')
        self.kind = kind
        self.register_buffer('positive_weight', torch.tensor(float(positive_weight)))

    def forward(self, logits, targets):
        """Returns:
            Tensor: Mean weighted binary loss, optionally including a ranking penalty.
        """
        if self.kind == 'bce_smooth':
            # Smooth targets to .05/.95; retain weights from the actual class.
            weights = torch.where(targets.bool(), self.positive_weight, 1.)
            return (weights * F.binary_cross_entropy_with_logits(
                logits, targets * .9 + .05, reduction='none')).mean()
        loss = F.binary_cross_entropy_with_logits(
            logits, targets, pos_weight=self.positive_weight, reduction='none')
        if self.kind in ('focal', 'asymmetric_focal'):
            probability = logits.sigmoid()
            positive_factor = (1 - probability).square() if self.kind == 'focal' else torch.ones_like(probability)
            loss = loss * torch.where(targets.bool(), positive_factor, probability.square())
        result = loss.mean()
        if self.kind == 'bce_rank':
            positive = logits[targets.bool()]
            negative = logits[~targets.bool()]
            if positive.numel() and negative.numel():
                # Each positive should exceed each negative by one logit.
                result = result + .25 * F.softplus(negative[None, :] - positive[:, None] + 1).mean()
        return result


def full_recall_metrics(logits, targets):
    """Returns:
        dict: Full-recall cutoff, false alarms, and a scale-normalized class gap.

    Raises:
        ValueError: If either class is absent or logits are not finite.
    """
    logits = logits.detach().cpu().double()
    targets = targets.detach().cpu().bool()
    if not targets.any() or targets.all() or not torch.isfinite(logits).all():
        raise ValueError('Calibration requires both classes and finite logits')
    scores = logits.sigmoid()
    low = scores[targets].min()
    clear = scores[~targets]
    below = clear[clear < low]
    # Stay within the score interval that attains full recall with fewest alarms.
    threshold = (float(low) + float(below.max())) / 2 if below.numel() else float(low) * .99
    scale = max(float(logits.std(unbiased=False)), 1e-12)
    gap = float(logits[targets].min() - logits[~targets].max())
    return dict(threshold=threshold, false_alarms=int((clear >= threshold).sum()),
                min_obstructed=float(low), max_clear=float(clear.max()),
                normalized_gap=gap / scale)
