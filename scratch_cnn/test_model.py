"""Check full-network learning, image sizing, and saved-model inference."""
from pathlib import Path
import tempfile
import unittest

import torch
from PIL import Image
from torch import nn

from model import CLASSES, Classifier, Preprocess, ScratchCNN


class ModelTests(unittest.TestCase):
    def setUp(self):
        """Keep the small CPU checks repeatable."""
        torch.manual_seed(7)
        torch.set_num_threads(2)

    def test_training_updates_every_convolution(self):
        """Loss gradients reach all convolutional layers, not only the dense head."""
        model = ScratchCNN()
        layers = [layer for layer in model.features if isinstance(layer, nn.Conv2d)]
        before = [layer.weight.detach().clone() for layer in layers]
        optimizer = torch.optim.Adam(model.parameters(), lr=.001)
        loss = nn.BCEWithLogitsLoss()(model(torch.randn(2, 3, 64, 64)), torch.tensor([0., 1.]))
        loss.backward()
        self.assertTrue(all(parameter.requires_grad for parameter in model.parameters()))
        self.assertTrue(all(layer.weight.grad.abs().sum() > 0 for layer in layers))
        optimizer.step()
        self.assertTrue(all(not torch.equal(old, layer.weight) for old, layer in zip(before, layers)))

    def test_sizes_and_padding(self):
        """Both supported working sizes preserve a non-square image with padding."""
        model = ScratchCNN().eval()
        for size in (256, 384):
            tensor = Preprocess(size)(Image.new('RGB', (200, 100), 'white'))
            self.assertEqual(tuple(tensor.shape), (3, size, size))
            self.assertLess(tensor[:, 0, 0].abs().max(), .02)
            with torch.no_grad():
                self.assertEqual(tuple(model(tensor.unsqueeze(0)).shape), (1,))

    def test_checkpoint_round_trip(self):
        """A saved candidate reproduces the same score and positive-class meaning."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            photo = root / 'photo.png'
            Image.new('RGB', (80, 60), 'gray').save(photo)
            model = ScratchCNN().eval()
            with torch.no_grad():
                model.classifier[-1].weight.zero_()
                model.classifier[-1].bias.fill_(2)
            checkpoint = root / 'model.pt'
            torch.save(dict(architecture='scratch_cnn_v2', preprocessing='letterbox_imagenet_v2',
                            classes=CLASSES, input_size=64, threshold=.5,
                            state_dict=model.state_dict()), checkpoint)
            result = Classifier(checkpoint).predict(photo)
            self.assertEqual(result['label'], 'obstructed')
            self.assertAlmostEqual(result['obstructed_score'], torch.tensor(2.).sigmoid().item())

    def test_variant_checkpoint_preserves_prediction(self):
        """Saved pooling and lighting settings reproduce the trained model's score."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            photo = root / 'photo.png'
            image = Image.new('RGB', (80, 60), 'gray')
            image.paste((180, 45, 70), (0, 0, 20, 30))
            image.save(photo)
            for lighting in ('rgb', 'gray', 'local_gray'):
                model = ScratchCNN(pool_size=8).eval()
                with torch.inference_mode():
                    expected = model(Preprocess(128, lighting=lighting)(image).unsqueeze(0)).sigmoid().item()
                checkpoint = root / 'model.pt'
                torch.save(dict(architecture='scratch_cnn_v2', preprocessing='letterbox_imagenet_v2',
                                classes=CLASSES, input_size=128, threshold=.5, pool_size=8,
                                lighting=lighting, state_dict=model.state_dict()), checkpoint)
                actual = Classifier(checkpoint).predict(photo)['obstructed_score']
                self.assertAlmostEqual(actual, expected, places=6)


if __name__ == '__main__':
    unittest.main()
