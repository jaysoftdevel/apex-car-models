"""Small, repeatable PBR maps for the Gritline's original factory materials."""

from math import tau

import numpy as np


def grain(size, seed, passes):
    field = np.random.default_rng(seed).standard_normal((size, size))
    for _ in range(passes):
        for axis in (0, 1):
            field = (.25*np.roll(field, -1, axis) + .5*field + .25*np.roll(field, 1, axis))
    return np.clip(field / field.std(), -3., 3.)


def relief(height):
    dx = .5*(np.roll(height, 1, axis=1)-np.roll(height, -1, axis=1))
    dy = .5*(np.roll(height, 1, axis=0)-np.roll(height, -1, axis=0))
    normals = np.stack((dx, dy, np.ones_like(dx)), axis=2)
    normals /= np.linalg.norm(normals, axis=2, keepdims=True)
    return np.rint(255.*(.5*normals+.5)).astype(np.uint8)


def rgb(values):
    return np.rint(np.clip(values, 0., 1.)*255.).astype(np.uint8)


def apply(mats, folder, texture):
    size = 128
    u, v = np.meshgrid((np.arange(size)+.5)/size, (np.arange(size)+.5)/size)
    cloudy = grain(size, 16, 16)
    fine = grain(size, 8201, 2)
    # Keep the worn lacquer neutral. The game supplies the active paint color.
    tone = .896 + .019*cloudy + .004*fine
    texture(mats['paint'], folder, 'Gritline paint wear', rgb(np.repeat(tone[..., None], 3, axis=2)))

    warp = np.cos(tau*16.*u)
    weft = np.cos(tau*16.*v)
    weave = warp*weft
    cloth = .625 + .033*weave + .011*grain(size, 417, 3) + .011*cloudy
    texture(mats['cloth'], folder, 'Gritline cabin cloth', rgb(cloth[..., None]*np.array([.78, .74, .61])))
    texture(mats['cloth'], folder, 'Gritline woven fiber relief', relief(.162*weave + .018*fine), normal_strength=.55)

    molded = .122*np.tanh(grain(size, 5255, 3)) + .028*grain(size, 715, 7)
    for key in ('trim', 'dash', 'steering'):
        texture(mats[key], folder, 'Gritline moulded polymer relief', relief(molded), normal_strength=.46)
    mats['trim']['relay_planar_uv'] = True

    # Faint flow lines follow the wheel UVs. The main tread stays geometric.
    rubber = .091*np.tanh(grain(size, 4957, 2)) + .035*np.cos(tau*8.*v+.17*np.cos(tau*3.*u))
    texture(mats['tire'], folder, 'Gritline tire rubber relief', relief(rubber), normal_strength=.46)

    flutes = .108*np.cos(tau*12.*u) + .038*np.cos(tau*16.*v)
    texture(mats['tail'], folder, 'Gritline lamp prism relief', relief(flutes), normal_strength=.43)
    texture(mats['reverse'], folder, 'Gritline lamp prism relief', relief(flutes), normal_strength=.36)
