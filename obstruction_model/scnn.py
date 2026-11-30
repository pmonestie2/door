"""A small convolutional classifier trained entirely from random initialization."""
import torch
from PIL import Image, ImageOps, ImageFilter, ImageChops
from torch import nn
from torchvision import transforms

CLASSES = ['obstructed', 'unobstructed']


class ScratchCNN(nn.Module):
    def __init__(self, version=2, pool_size=4):
        """Build four convolution blocks; version 1 loads earlier experiment weights."""
        super().__init__()
        layers = []
        for inputs, outputs in ((3, 16), (16, 32), (32, 64), (64, 128)):
            layers.append(nn.Conv2d(inputs, outputs, 3, padding=1))
            if version == 2:
                layers.append(nn.BatchNorm2d(outputs))
            layers.extend([nn.ReLU(), nn.MaxPool2d(2)])
        layers.append(nn.AdaptiveAvgPool2d((pool_size, pool_size)))
        self.features = nn.Sequential(*layers)
        self.classifier = nn.Sequential(
            nn.Flatten(), nn.Linear(128 * pool_size * pool_size, 64), nn.ReLU(),
            nn.Dropout(0.1 if version == 2 else 0.25), nn.Linear(64, 1),
        )

    def forward(self, images):
        """Returns:
            Tensor: One obstruction logit per image; sigmoid converts it to a score.
        """
        return self.classifier(self.features(images)).squeeze(1)


class Preprocess:
    def __init__(self, size=384, training=False, normalization="imagenet", lighting="rgb"):
        """Keep the whole frame and optionally vary lighting during training."""
        if lighting not in ("rgb", "gray", "local_gray"):
            raise ValueError("Unknown lighting preprocessing")
        self.lighting = lighting
        self.size = size
        self.padding = (124, 116, 104) if normalization == "imagenet" else (128, 128, 128)
        mean, std = ([.485, .456, .406], [.229, .224, .225]) if normalization == "imagenet" else ([.5] * 3, [.5] * 3)
        self.augment = transforms.ColorJitter(brightness=.2, contrast=.2, saturation=.1) if training else None
        self.tensor = transforms.Compose([
            transforms.ToTensor(), transforms.Normalize(mean, std),
        ])

    def __call__(self, image):
        """Returns:
            Tensor: An oriented RGB image padded to a square and normalized by channel.
        """
        image = ImageOps.exif_transpose(image).convert('RGB')
        image = ImageOps.pad(image, (self.size, self.size),
                             method=Image.Resampling.BILINEAR, color=self.padding)
        if self.lighting != "rgb":
            gray = ImageOps.grayscale(image)
            if self.lighting == "local_gray":
                # Remove broad brightness variation; retain local edges and texture.
                gray = ImageChops.subtract(gray, gray.filter(ImageFilter.GaussianBlur(self.size / 24)), offset=128)
                gray = ImageOps.autocontrast(gray, cutoff=1)
            image = gray.convert('RGB')
        if self.augment is not None:
            image = self.augment(image)
        return self.tensor(image)


class Classifier:
    def __init__(self, checkpoint):
        """Load only a scratch-CNN checkpoint onto the CPU.

        Raises:
            ValueError: If the checkpoint uses another architecture or preprocessing.
        """
        saved = torch.load(checkpoint, map_location='cpu', weights_only=True)
        if (saved['architecture'] not in ('scratch_cnn_v1', 'scratch_cnn_v2') or saved['classes'] != CLASSES
                or saved['preprocessing'] not in ('rgb_letterbox_half_v1', 'letterbox_imagenet_v2')):
            raise ValueError('Not a supported scratch-CNN checkpoint')
        self.model = ScratchCNN(version=1 if saved['architecture'] == 'scratch_cnn_v1' else 2,
                                pool_size=saved.get('pool_size', 4))
        self.model.load_state_dict(saved['state_dict'])
        self.model.eval()
        normalization = 'half' if saved['preprocessing'] == 'rgb_letterbox_half_v1' else 'imagenet'
        self.transform = Preprocess(saved['input_size'], normalization=normalization,
                                    lighting=saved.get('lighting', 'rgb'))
        self.threshold = saved['threshold']

    @torch.inference_mode()
    def predict(self, path):
        """Returns:
            dict: Label, uncalibrated obstruction score, and saved decision threshold.
        """
        with Image.open(path) as image:
            tensor = self.transform(image).unsqueeze(0)
        score = self.model(tensor).sigmoid().item()
        return dict(label='obstructed' if score >= self.threshold else 'unobstructed',
                    obstructed_score=score, threshold=self.threshold)
