"""Generate cloudnoise.bin: 64^3 tileable RGBA8 volume.
R = Perlin-Worley (shape), G/B/A = Worley fbm octaves (detail). Little-endian bytes in RGBA order."""
import numpy as np, sys
N = 64
def fft_lowfreq(cells, seed):
    r = np.random.default_rng(seed).standard_normal((N, N, N))
    F = np.fft.fftn(r); k = np.fft.fftfreq(N) * N
    kx, ky, kz = np.meshgrid(k, k, k, indexing='ij'); kk = np.sqrt(kx**2 + ky**2 + kz**2)
    a = np.real(np.fft.ifftn(F * np.exp(-(kk / cells)**2) * (kk > 0.5)))
    a = (a - a.mean()) / a.std()
    return np.clip(a * 0.25 + 0.5, 0, 1)
def worley(cells, seed):
    rng = np.random.default_rng(seed)
    jit = rng.random((cells, cells, cells, 3))
    g = (np.arange(N) + 0.5) / N * cells
    X, Y, Z = np.meshgrid(g, g, g, indexing='ij')
    ci = np.floor(X).astype(int), np.floor(Y).astype(int), np.floor(Z).astype(int)
    best = np.full((N, N, N), 9.0)
    for ox in (-1, 0, 1):
        for oy in (-1, 0, 1):
            for oz in (-1, 0, 1):
                nx, ny, nz = ci[0] + ox, ci[1] + oy, ci[2] + oz
                j = jit[nx % cells, ny % cells, nz % cells]
                px, py, pz = nx + j[..., 0], ny + j[..., 1], nz + j[..., 2]
                d = np.sqrt((X - px)**2 + (Y - py)**2 + (Z - pz)**2)
                best = np.minimum(best, d)
    return np.clip(1.0 - best / 0.9, 0, 1)         # 1 at feature points
def make():
    P = fft_lowfreq(3.0, 1)
    w1 = worley(4, 11)
    R = w1 + P * (1 - w1)                          # Perlin-Worley
    G = worley(6, 12); B = worley(12, 13); A = worley(24, 14)
    out = np.stack([R, G, B, A], axis=-1)
    return (np.clip(out, 0, 1) * 255 + 0.5).astype(np.uint8)
if __name__ == '__main__':
    t = make()
    # layout: index = ((z*N + y)*N + x)*4 + c   (x fastest) -> matches D3D volume texture rows
    t.transpose(2, 1, 0, 3).tofile(sys.argv[1] if len(sys.argv) > 1 else 'cloudnoise.bin')
    print('ok', t.shape, t.mean(axis=(0, 1, 2)).round(1))
