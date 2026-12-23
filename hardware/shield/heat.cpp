// Solver for heat.py: steady flow (current or heat) through a two-layer grid of conductances, by conjugate gradients.
// gx[c] links cell c to c + 1, gy[c] to c + nx, gz links the layers. d[c] is the sum of all links at c. Returns the passes used, -1 if it gave up.
#include <vector>
extern "C" int solve(int nx, int ny, const double *gx, const double *gy, const double *gz, const double *d, const double *b, double *x, double tol, int most) {
    const int m = nx * ny, n = 2 * m;
    std::vector<double> r(b, b + n), p(n), q(n);
    double rz = 0, bb = 0;
    for (int c = 0; c < n; c++) { x[c] = 0; p[c] = r[c] / d[c]; rz += r[c] * p[c]; bb += r[c] * r[c]; }
    for (int pass = 1; pass <= most; pass++) {
        double pq = 0, rr = 0, next = 0;
        for (int l = 0; l < 2; l++) for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++) {
            const int f = j * nx + i, c = l * m + f;
            double v = d[c] * p[c] - gz[f] * p[l ? f : c + m];
            if (i + 1 < nx) v -= gx[c] * p[c + 1];
            if (i) v -= gx[c - 1] * p[c - 1];
            if (j + 1 < ny) v -= gy[c] * p[c + nx];
            if (j) v -= gy[c - nx] * p[c - nx];
            q[c] = v; pq += p[c] * v;
        }
        const double a = rz / pq;
        for (int c = 0; c < n; c++) { x[c] += a * p[c]; r[c] -= a * q[c]; rr += r[c] * r[c]; next += r[c] * r[c] / d[c]; }
        if (rr < tol * tol * bb) return pass;
        for (int c = 0; c < n; c++) p[c] = r[c] / d[c] + next / rz * p[c];
        rz = next;
    }
    return -1;
}
