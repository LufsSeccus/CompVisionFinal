"""CNN v1: 4 conv + 2 fully connected layers (VGG pattern), see docs/DEVLOG.md."""
import torch
from torch import nn

CLASSES = ["1", "2", "3", "4", "A", "B", "C"]
# Input contract: (N, 1, 28, 28) float in [0, 1], white ink on black, prepared with
# tools/handwriting/imaging.to_mnist(). Normalisation happens inside the model so the
# exported ONNX file needs nothing else.
MEAN, STD = 0.13, 0.30


def conv_block(c_in, c_out):
    # No conv bias: the BatchNorm right after it subtracts the mean anyway.
    return [nn.Conv2d(c_in, c_out, 3, padding=1, bias=False), nn.BatchNorm2d(c_out), nn.ReLU(inplace=True)]


class CnnV1(nn.Module):
    def __init__(self, n_classes=len(CLASSES)):
        super().__init__()
        self.features = nn.Sequential(          # feature extraction
            *conv_block(1, 32),                 # 1: edges                 28x28x32
            *conv_block(32, 32),                # 2: strokes, corners
            nn.MaxPool2d(2),                    #                          14x14x32
            *conv_block(32, 64),                # 3: arcs, crossings       14x14x64
            *conv_block(64, 64),                # 4: character parts
            nn.MaxPool2d(2),                    #                          7x7x64
        )
        self.classifier = nn.Sequential(        # classification
            nn.Flatten(),                       # 3136
            nn.Linear(7 * 7 * 64, 128),         # 5: combinations of parts
            nn.ReLU(inplace=True),
            nn.Dropout(0.5),
            nn.Linear(128, n_classes),          # 6: one score per class (softmax applied outside)
        )

    def forward(self, x):
        return self.classifier(self.features((x - MEAN) / STD))
