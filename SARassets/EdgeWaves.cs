using System;
using System.Numerics;

// First-order edge-wave (fringe) directivity of a perfectly conducting wedge.
//
// Faithful port of LowObservables.jl, kept structurally identical to the source so the
// two can be diffed against each other line by line:
//
//   src/fringe.jl                -> Fringe()   2-D f(1)/g(1)  (Ufimtsev fun_fg.m, pp.447-448)
//   src/elementary_edge_waves.jl -> Eew()      3-D F(1)/G(1)  (Ufimtsev FG.m, pp.443-445)
//   src/elementary_edge_waves.jl -> Sigma12()  sigma12.m      (Eqs. 7.76/7.77, p.441)
//
// Deliberately free of UnityEngine: the math compiles and runs outside Unity, which is
// what makes it testable (the Julia package gets the same property for free).
//
// Conventions
// -----------
//   alpha     exterior wedge angle, alpha > pi for a convex edge (3*pi/2 -> cube, 2*pi -> rim)
//   phi       observation azimuth, 0 <= phi <= alpha, measured from the lit face
//   phi0      incidence azimuth, 0 < phi0 < pi  (Ufimtsev single/double side regimes)
//   gamma0    Keller-cone half angle, gamma0 = acos(-ki.t)  in [0, pi]
//   vartheta  observation polar angle from the edge, vartheta = acos(s.t)  in [0, pi]
//
//   The Keller cone is vartheta = pi - gamma0.  A monostatic look (s = -ki) has
//   vartheta = gamma0, so it sits ON the cone only when the edge is perpendicular to
//   the line of sight (gamma0 = pi/2).  Every other aspect must use the off-cone form.
public static class EdgeWaves
{
    public static double Clamp(double v) => v < -1 ? -1 : (v > 1 ? 1 : v);

    // eps(x) = 1 for 0 < x < pi, else 0: illuminated-face indicator (Eq. 7.153).
    public static double Eps(double x) => x > 0 && x < Math.PI ? 1 : 0;

    public static double Cot(double x) => Math.Cos(x) / Math.Sin(x);
    public static Complex Cot(Complex z) => Complex.Cos(z) / Complex.Sin(z);

    // Complex-safe finiteness test: the old code only checked the real part, so a NaN
    // imaginary component (very common off-cone in Float32-era code paths) slipped through.
    public static bool IsFinite(Complex z) =>
        !double.IsNaN(z.Real) && !double.IsInfinity(z.Real) &&
        !double.IsNaN(z.Imaginary) && !double.IsInfinity(z.Imaginary);

    // ─────────────────────────────────────────────────────────────────────────────
    // 2-D fringe directivity f(1) / g(1)  —  src/fringe.jl (_fringe_directivity)
    //
    // Both are finite at the geometric-optics boundaries (reflection psi2 = pi and
    // shadow psi1 = pi): the PO pole is cancelled analytically by the dedicated
    // branches.  eps = 1e-5 is the angular window used by fun_fg.m.
    // ─────────────────────────────────────────────────────────────────────────────
    public static (double f1, double g1) Fringe(double phi, double phi0, double alpha)
    {
        const double eps = 1e-5;
        double psi1 = phi - phi0;
        double psi2 = phi + phi0;
        double n = alpha / Math.PI;
        double a1 = (Math.PI - psi2) / (2 * n);
        double a2 = (Math.PI - psi1) / (2 * n);
        double a3 = (Math.PI + psi2) / (2 * n);
        double a4 = (Math.PI + psi1) / (2 * n);
        double f1, g1;

        if (phi0 >= eps && phi0 <= alpha - Math.PI - eps)          // single-side illumination
        {
            if (psi1 <= Math.PI + eps && psi1 >= Math.PI - eps)    // shadow boundary psi1 ~ pi
            {
                f1 = (1 / (2 * n)) * (Cot(a3) - Cot(a4)) - 0.5 * Cot((Math.PI - psi2) / 2);
                g1 = -(1 / (2 * n)) * (Cot(a3) + Cot(a4)) + 0.5 * Cot((Math.PI - psi2) / 2);
            }
            else if (psi2 <= Math.PI + eps && psi2 >= Math.PI - eps) // reflection boundary psi2 ~ pi
            {
                f1 = (1 / (2 * n)) * (-Cot(a2) + Cot(a3) - Cot(a4)) + 0.5 * Cot((Math.PI - psi1) / 2);
                g1 = -(1 / (2 * n)) * (Cot(a2) + Cot(a3) + Cot(a4)) + 0.5 * Cot((Math.PI - psi1) / 2);
            }
            else                                                   // general single-side
            {
                double f = (1 / (2 * n)) * (Cot(a1) - Cot(a2) + Cot(a3) - Cot(a4));
                double g = -(1 / (2 * n)) * (Cot(a1) + Cot(a2) + Cot(a3) + Cot(a4));
                double f0 = 0.5 * (Cot((Math.PI - psi2) / 2) - Cot((Math.PI - psi1) / 2));
                double g0 = -0.5 * (Cot((Math.PI - psi2) / 2) + Cot((Math.PI - psi1) / 2));
                f1 = f - f0;
                g1 = g - g0;
            }
        }
        else if (phi0 >= alpha - Math.PI + eps && phi0 <= Math.PI - eps) // double-side illumination
        {
            if (psi2 <= Math.PI + eps && psi2 >= Math.PI - eps)     // reflection, upper face
            {
                f1 = (1 / (2 * n)) * (-Cot(a2) + Cot(a3) - Cot(a4))
                     - 0.5 * Cot((Math.PI - 2 * alpha + psi2) / 2);
                g1 = -(1 / (2 * n)) * (Cot(a2) + Cot(a3) + Cot(a4))
                     + 0.5 * Cot((Math.PI - 2 * alpha + psi2) / 2);
            }
            else if (2 * alpha - psi2 <= Math.PI + eps && 2 * alpha - psi2 >= Math.PI - eps) // lower face
            {
                f1 = (1 / (2 * n)) * (Cot(a1) - Cot(a2) - Cot(a4)) - 0.5 * Cot((Math.PI - psi2) / 2);
                g1 = -(1 / (2 * n)) * (Cot(a1) + Cot(a2) + Cot(a4)) + 0.5 * Cot((Math.PI - psi2) / 2);
            }
            else                                                   // general double-side
            {
                double f = (1 / (2 * n)) * (Cot(a1) - Cot(a2) + Cot(a3) - Cot(a4));
                double g = -(1 / (2 * n)) * (Cot(a1) + Cot(a2) + Cot(a3) + Cot(a4));
                double f0 = 0.5 * (Cot((Math.PI - psi2) / 2) + Cot((Math.PI - 2 * alpha + psi2) / 2));
                double g0 = -0.5 * (Cot((Math.PI - psi2) / 2) + Cot((Math.PI - 2 * alpha + psi2) / 2));
                f1 = f - f0;
                g1 = g - g0;
            }
        }
        else if (phi0 == alpha && phi == Math.PI / 2)              // grazing on the upper face
        {
            f1 = (1 / (2 * n)) * (-Cot(a2) + Cot(a3) - Cot(a4));
            g1 = -(1 / (2 * n)) * (Cot(a2) + Cot(a3) + Cot(a4));
        }
        else
        {
            // Out of range (near the alpha - pi regime boundary): not a valid diffraction
            // geometry.  The Julia package returns zeros here as well.
            f1 = 0;
            g1 = 0;
        }
        return (f1, g1);
    }

    // ─────────────────────────────────────────────────────────────────────────────
    // 3-D electromagnetic EEW directivity F(1) / G(1)  —  src/elementary_edge_waves.jl
    //
    // Spherical (vartheta, phi) components about the edge axis, valid for every
    // observation direction.  On the Keller cone the pair reduces to (f1, g1) through
    // Eqs. (7.148)/(7.151); G_theta is the purely electromagnetic polarisation-coupling
    // term of Eq. (7.153) with no acoustic analogue.
    // ─────────────────────────────────────────────────────────────────────────────
    public static (Complex F_theta, Complex F_phi, Complex G_theta, Complex G_phi)
        Eew(double phi, double phi0, double gamma0, double vartheta, double alpha)
    {
        double sinG = Math.Sin(gamma0);
        double cosG = Math.Cos(gamma0);

        // ── On the Keller cone: vartheta = pi - gamma0  (Eqs. 7.148-7.153) ─────────
        // (Monostatic looks only land here when gamma0 = pi/2.)
        if (Math.Abs(vartheta - (Math.PI - gamma0)) < 1e-10)
        {
            var fg = Fringe(phi, phi0, alpha);
            return (new Complex(-fg.f1 / sinG, 0),
                    Complex.Zero,
                    new Complex((Eps(phi0) - Eps(alpha - phi0)) * (cosG / sinG), 0),
                    new Complex(fg.g1 / sinG, 0));
        }

        // ── Off-cone general case  (Eqs. 7.75-7.141) ─────────────────────────────
        double s2 = sinG * sinG;
        double cosT = Math.Cos(vartheta);
        double sinT = Math.Sin(vartheta);
        double phi2 = alpha - phi0;

        // Eq.(7.75): polar angle of the observation point projected on each face.
        double beta1 = Math.Acos(Clamp(sinG * sinT * Math.Cos(phi) - cosG * cosT));
        double beta2 = Math.Acos(Clamp(sinG * sinT * Math.Cos(alpha - phi) - cosG * cosT));

        // Effective azimuths on the diffraction cone (real near the cone, complex beyond).
        Complex sigma1 = Sigma12(beta1, gamma0);
        Complex sigma2 = Sigma12(beta2, gamma0);

        // Face building blocks, Eqs.(7.85)-(7.88); face 2 is the phi -> alpha - phi mirror.
        Complex U1 = UTotal(sigma1, phi0, alpha, s2) - UPo(beta1, phi0, gamma0, s2);
        Complex V1 = VTotal(sigma1, phi0, alpha, s2) - VPo(beta1, phi0, gamma0, s2);
        Complex U2 = UTotal(sigma2, phi2, alpha, s2) - UPo(beta2, phi2, gamma0, s2);
        Complex V2 = VTotal(sigma2, phi2, alpha, s2) - VPo(beta2, phi2, gamma0, s2);

        // Removable pole at sigma = phi0, Eqs.(7.106)/(7.108)/(7.109).
        if (Complex.Abs(sigma1 - phi0) < 1e-10)
        {
            U1 = Math.PI * Cot(Math.PI * phi0 / alpha) / (2 * alpha * s2) - Cot(phi0) / (2 * s2);
            V1 = U1 / Math.Sin(phi0);
        }
        if (Complex.Abs(sigma2 - phi2) < 1e-10)
        {
            U2 = Math.PI * Cot(Math.PI * phi2 / alpha) / (2 * alpha * s2) - Cot(phi2) / (2 * s2);
            V2 = U2 / Math.Sin(phi2);
        }

        // Spherical components, Eqs.(7.139)-(7.141).
        Complex F_theta = (U1 + U2) * sinT;
        Complex G_theta =
            sinT * cosG * (Eps(phi0) - Eps(phi2)) / s2
            + (sinG * cosT * Math.Cos(phi) - cosG * sinT * Complex.Cos(sigma1)) * V1
            - (sinG * cosT * Math.Cos(alpha - phi) - cosG * sinT * Complex.Cos(sigma2)) * V2;
        Complex G_phi = -(V1 * Math.Sin(phi) + V2 * Math.Sin(alpha - phi)) * sinG;

        return (F_theta, Complex.Zero, G_theta, G_phi);
    }

    // Eq.(7.85): total (wedge) tangential block of face 1, before the PO subtraction.
    static Complex UTotal(Complex sigma, double p0, double alpha, double s2)
    {
        double k = Math.PI / (2 * alpha * s2);
        return k * (Cot(Math.PI * (sigma + p0) / (2 * alpha))
                  - Cot(Math.PI * (sigma - p0) / (2 * alpha)));
    }

    // Eq.(7.86): PO part of the same block (vanishes on the shadowed face).
    static Complex UPo(double beta, double p0, double gamma0, double s2)
    {
        if (Eps(p0) == 0) return Complex.Zero;
        double den = Math.Cos(beta) - Math.Cos(gamma0) * Math.Cos(gamma0) + s2 * Math.Cos(p0);
        return new Complex(-Math.Sin(p0) / den, 0);
    }

    // Eq.(7.87)
    static Complex VTotal(Complex sigma, double p0, double alpha, double s2)
    {
        double k = Math.PI / (2 * alpha * s2);
        Complex sum = Cot(Math.PI * (sigma + p0) / (2 * alpha))
                    + Cot(Math.PI * (sigma - p0) / (2 * alpha));
        return k * sum / Complex.Sin(sigma);
    }

    // Eq.(7.88)
    static Complex VPo(double beta, double p0, double gamma0, double s2)
    {
        if (Eps(p0) == 0) return Complex.Zero;
        double den = Math.Cos(beta) - Math.Cos(gamma0) * Math.Cos(gamma0) + s2 * Math.Cos(p0);
        return new Complex(1.0 / den, 0);
    }

    // ─────────────────────────────────────────────────────────────────────────────
    // Effective azimuth on the diffraction cone — sigma12.m / Eq.(7.76),(7.77).
    //
    // Real on the near-cone branch (beta <= betaK), complex on the wide-angle branch.
    // The published formula is discontinuous on the fold beta = betaK (e.g. beta2 = 2*gamma0
    // reached at phi = alpha/2); that is an artefact of the book's algorithm and is
    // reproduced verbatim rather than smoothed.
    // ─────────────────────────────────────────────────────────────────────────────
    public static Complex Sigma12(double beta, double gamma0)
    {
        double cg = Math.Cos(gamma0);
        double sg = Math.Sin(gamma0);
        double s2 = sg * sg;
        double cb = Math.Cos(beta);
        double betaK = gamma0 <= Math.PI / 2 ? 2 * gamma0 : 2 * (Math.PI - gamma0);

        if (beta <= betaK)
            return new Complex(Math.PI - Math.Acos(Clamp((cb - cg * cg) / s2)), 0);

        Complex root = Complex.Sqrt(new Complex(cb * cb - s2 * s2, 0));
        return Complex.ImaginaryOne * Complex.Log(new Complex(cg * cg - cb, 0) + root)
             - 2 * Complex.ImaginaryOne * Math.Log(sg);
    }
}
