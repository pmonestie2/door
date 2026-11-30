"""Check loss gradients and recall-preserving threshold calibration."""
import unittest
import torch
from objectives import ObstructionLoss, full_recall_metrics


class ObjectiveTests(unittest.TestCase):
    def test_losses_push_classes_apart(self):
        """Every objective lowers clear scores and raises obstructed scores."""
        for kind in ('bce', 'focal', 'asymmetric_focal', 'bce_rank', 'bce_smooth'):
            for labels in ([0., 1.], [0., 0.], [1., 1.]):
                logits = torch.tensor([-.2, .2], requires_grad=True)
                targets = torch.tensor(labels)
                loss = ObstructionLoss(4., kind)(logits, targets)
                loss.backward()
                self.assertTrue(torch.isfinite(loss))
                self.assertTrue(torch.all(logits.grad[targets == 0] > 0))
                self.assertTrue(torch.all(logits.grad[targets == 1] < 0))

    def test_asymmetric_preserves_positive_penalty(self):
        """Easy clear examples lose influence without reducing positive penalties."""
        positive = torch.tensor([1.])
        negative = torch.tensor([0.])
        logit = torch.tensor([-4.])
        bce, asymmetric = ObstructionLoss(4.), ObstructionLoss(4., 'asymmetric_focal')
        self.assertEqual(bce(logit, positive), asymmetric(logit, positive))
        self.assertLess(asymmetric(logit, negative), bce(logit, negative) / 100)

    def test_smoothing_discourages_overconfidence(self):
        """Extreme correct predictions are pulled back toward smoothed targets."""
        logits = torch.tensor([-10., 10.], requires_grad=True)
        ObstructionLoss(4., 'bce_smooth')(logits, torch.tensor([0., 1.])).backward()
        self.assertLess(logits.grad[0], 0)
        self.assertGreater(logits.grad[1], 0)

    def test_calibration_minimizes_alarms_at_full_recall(self):
        """Overlaps and tied scores retain every positive with minimum alarms."""
        targets = torch.tensor([1., 1., 0., 0., 0.])
        for values in ([2., 3., -2., 0., 1.], [0., 2., -2., 0., 1.], [0.] * 5):
            logits = torch.tensor(values)
            result = full_recall_metrics(logits, targets)
            predictions = logits.double().sigmoid() >= result['threshold']
            self.assertTrue(predictions[targets.bool()].all())
            expected = int((logits[~targets.bool()] >= logits[targets.bool()].min()).sum())
            self.assertEqual(result['false_alarms'], expected)


if __name__ == '__main__':
    unittest.main()
