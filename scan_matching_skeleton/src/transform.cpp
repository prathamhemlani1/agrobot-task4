// transform.cpp
#include "scan_matching_skeleton/transform.h"
#include <cmath>
#include <complex>
#include <Eigen/Dense>

using namespace std;

void transformPoints(const vector<Point>& points, Transform& t,
                     vector<Point>& transformed_points)
{
    transformed_points.clear();
    for (const auto& pt : points) {
        transformed_points.push_back(t.apply(pt));
    }
}

// ---------------------------------------------------------------------------
// Cubic root helper for depressed cubic: ax^3 + bx^2 + cx + d = 0
// Returns one complex root (used internally by greatest_real_root)
// ---------------------------------------------------------------------------
static complex<float> get_cubic_root(float a, float b, float c, float d)
{
    float p = c/a - b*b/(3*a*a);
    float q = 2*b*b*b/(27*a*a*a) + d/a - b*c/(3*a*a);

    complex<float> xi(-0.5f, sqrt(3.0f)/2.0f);
    complex<float> inside = sqrt(complex<float>(q*q/4.0f + p*p*p/27.0f));

    complex<float> root(0, 0);
    for (float k = 0; k < 3; ++k) {
        root = -b/(3*a)
             + pow(xi, k)       * pow(-q/2.0f + inside, 1.0f/3.0f)
             + pow(xi, 2.0f*k)  * pow(-q/2.0f - inside, 1.0f/3.0f);
        if (abs(root.imag()) < 1e-6f) return root;
    }
    return root;
}

// ---------------------------------------------------------------------------
// Largest real root of: ax^4 + bx^3 + cx^2 + dx + e = 0
// FIX: return was inside the for-loop body — now correctly tracks max
// ---------------------------------------------------------------------------
static float greatest_real_root(float a, float b, float c, float d, float e)
{
    float p = (8*a*c - 3*b*b) / (8*a*a);
    float q = (b*b*b - 4*a*b*c + 8*a*a*d) / (8*a*a*a);
    float r = (-3*b*b*b*b + 256*a*a*a*e - 64*a*a*b*d + 16*a*b*b*c) / (256*a*a*a*a);

    complex<float> m = get_cubic_root(8, 8*p, 2*p*p - 8*r, -q*q);

    complex<float> roots[4] = {
        -b/(4*a) + ( sqrt(2.0f*m) + sqrt(-(2*p + 2.0f*m + sqrt(2.0f)*q/sqrt(m)))) / 2.0f,
        -b/(4*a) + ( sqrt(2.0f*m) - sqrt(-(2*p + 2.0f*m + sqrt(2.0f)*q/sqrt(m)))) / 2.0f,
        -b/(4*a) + (-sqrt(2.0f*m) + sqrt(-(2*p + 2.0f*m - sqrt(2.0f)*q/sqrt(m)))) / 2.0f,
        -b/(4*a) + (-sqrt(2.0f*m) - sqrt(-(2*p + 2.0f*m - sqrt(2.0f)*q/sqrt(m)))) / 2.0f,
    };

    float max_real = -numeric_limits<float>::max();
    bool found = false;
    for (const auto& root : roots) {
        if (abs(root.imag()) < 1e-6f) {   // treat as real if imag is negligible
            max_real = max(max_real, root.real());
            found = true;
        }
    }
    return found ? max_real : 0.0f;   // fallback: 0 if no real roots
}

// ---------------------------------------------------------------------------
// GPC-based transform update (Censi 2008)
// Solves: (M - lambda*W) x = g  subject to x[2:4]^T x[2:4] = 1
//
// x = [tx, ty, cos(theta), sin(theta)]^T
// W = diag(0, 0, 1, 1)  (constraint only on rotation part)
//
// Partition: A=M[0:2,0:2], B=M[0:2,2:4], D=M[2:4,2:4]
// Schur complement: S = D - B^T A^{-1} B
// Reduced system:   (S - lambda*I) r = g'   where g' = g2 - B^T A^{-1} g1
// Lambda from quartic derived from constraint ||r||^2 = 1
// ---------------------------------------------------------------------------
void updateTransform(vector<Correspondence>& corresponds, Transform& curr_trans)
{
    const int number_iter = 1;

    for (int iter = 0; iter < number_iter; ++iter) {

        // ---- Accumulate M (4x4) and g (4x1) ----
        Eigen::Matrix4f M = Eigen::Matrix4f::Zero();
        Eigen::Vector4f g = Eigen::Vector4f::Zero();

        for (auto& corr : corresponds) {
            // p: the transformed (query) point
            float px = corr.p->getX();
            float py = corr.p->getY();

            // pi: projection onto correspondence segment
            Eigen::Vector2f pi = corr.getPiVec();

            // n: unit normal to the segment
            Eigen::Vector2f n = corr.getNormalNorm();

            // M_i: 2x4 Jacobian  d(R*p + t)/d(x)
            Eigen::MatrixXf M_i(2, 4);
            M_i << 1, 0,  px, -py,
                   0, 1,  py,  px;

            Eigen::Matrix2f C_i = n * n.transpose();   // 2x2 outer product

            M += M_i.transpose() * C_i * M_i;
            g += M_i.transpose() * C_i * pi;
        }

        // ---- Partition M and g ----
        Eigen::Matrix2f A = M.block<2,2>(0,0);
        Eigen::Matrix2f B = M.block<2,2>(0,2);
        Eigen::Matrix2f D = M.block<2,2>(2,2);
        Eigen::Vector2f g1 = g.head<2>();
        Eigen::Vector2f g2 = g.tail<2>();

        // ---- Schur complement ----
        Eigen::Matrix2f Ainv = A.inverse();
        Eigen::Matrix2f S    = D - B.transpose() * Ainv * B;
        Eigen::Vector2f gp   = g2 - B.transpose() * Ainv * g1;  // g'

        // ---- Build quartic coefficients for lambda ----
        // From: det(S - lambda*I)^2 = ||adj(S - lambda*I) * g'||^2
        // (the rotation constraint ||r||^2 = 1 rearranges to this)
        float s00 = S(0,0), s01 = S(0,1);
        float s10 = S(1,0), s11 = S(1,1);
        float gp0 = gp(0),  gp1 = gp(1);

        float tr    = s00 + s11;
        float det_S = s00*s11 - s01*s10;

        // ||g'||^2 (coefficient of lambda^2 on RHS)
        float gp_sq = gp0*gp0 + gp1*gp1;

        // Linear coefficient on RHS
        float rhs_l1 = -2.0f*(s11*gp0*gp0 - (s01+s10)*gp0*gp1 + s00*gp1*gp1);

        // Constant on RHS
        float rhs_l0 = gp0*gp0*s11*s11 + s01*s01*gp1*gp1 - 2*s01*gp0*gp1*s11
                     + s10*s10*gp0*gp0 - 2*s10*gp0*gp1*s00 + gp1*gp1*s00*s00;

        // Quartic: (LHS - RHS) in lambda = 0
        float a4 =  1.0f;
        float a3 = -2.0f * tr;
        float a2 =  tr*tr + 2.0f*det_S - gp_sq;
        float a1 = -2.0f*tr*det_S - rhs_l1;
        float a0 =  det_S*det_S - rhs_l0;

        float lambda = greatest_real_root(a4, a3, a2, a1, a0);

        // ---- Solve for rotation vector r and translation t ----
        Eigen::Matrix2f S_lI = S - lambda * Eigen::Matrix2f::Identity();
        Eigen::Vector2f r    = S_lI.inverse() * gp;
        Eigen::Vector2f t    = Ainv * (g1 - B * r);

        float theta = atan2(r(1), r(0));
        curr_trans  = Transform(t(0), t(1), theta);
    }
}