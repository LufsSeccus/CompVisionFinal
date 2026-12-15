"""Random distortions applied to every training batch (new values every epoch).

Imitates real labels: tilted, shifted, different sizes, thick or thin pen, blur, noise,
faded ink.
"""
import torch
import torch.nn.functional as F


def _rand(n, lo, hi):
    return torch.rand(n) * (hi - lo) + lo


def _blur(x, sigma):
    """Gaussian blur with a different sigma per image (5x5 kernels, grouped conv)."""
    n = x.shape[0]
    r = torch.arange(-2, 3, dtype=x.dtype)
    k = torch.exp(-(r[None, :] ** 2) / (2 * sigma[:, None].clamp(min=1e-3) ** 2))
    k = k / k.sum(1, keepdim=True)
    k2 = (k[:, :, None] * k[:, None, :]).unsqueeze(1)          # (n, 1, 5, 5)
    return F.conv2d(x.transpose(0, 1), k2, padding=2, groups=n).transpose(0, 1)


def augment(x, max_angle=25.0):
    n = x.shape[0]
    # geometry: rotation, shear, scale, shift (affine_grid maps output -> input)
    a = torch.deg2rad(_rand(n, -max_angle, max_angle))
    shear = _rand(n, -0.2, 0.2)
    scale = _rand(n, 0.8, 1.1)
    cos, sin = torch.cos(a), torch.sin(a)
    theta = torch.zeros(n, 2, 3)
    theta[:, 0, 0] = cos / scale
    theta[:, 0, 1] = (cos * shear - sin) / scale
    theta[:, 1, 0] = sin / scale
    theta[:, 1, 1] = (sin * shear + cos) / scale
    theta[:, :, 2] = _rand(2 * n, -0.15, 0.15).view(n, 2)       # about ±2 px
    grid = F.affine_grid(theta, x.shape, align_corners=False)
    x = F.grid_sample(x, grid, align_corners=False)

    # pen width: thicker (dilate) or thinner (soft erosion keeps the stroke core)
    u = torch.rand(n)
    already_thick = x.mean((1, 2, 3)) > 0.12      # thickening those turns them into blobs
    thick, thin = (u < 0.15) & ~already_thick, (u >= 0.15) & (u < 0.30)
    if thick.any():
        x[thick] = F.max_pool2d(x[thick], 3, 1, 1)
    if thin.any():
        x[thin] = 0.5 * (x[thin] - F.max_pool2d(-x[thin], 3, 1, 1))

    # blur half of the images
    sigma = torch.where(torch.rand(n) < 0.5, _rand(n, 0.3, 1.2), torch.zeros(n))
    if (sigma > 0).any():
        m = sigma > 0
        x[m] = _blur(x[m], sigma[m])

    # faded ink and sensor noise
    x = x * _rand(n, 0.6, 1.0).view(n, 1, 1, 1)
    noisy = (torch.rand(n) < 0.5).float().view(n, 1, 1, 1)
    x = x + noisy * torch.randn_like(x) * _rand(n, 0.0, 0.08).view(n, 1, 1, 1)
    return x.clamp_(0, 1)


