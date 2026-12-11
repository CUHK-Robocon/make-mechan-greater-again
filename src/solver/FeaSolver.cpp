#include "solver/FeaSolver.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>

namespace bto {

namespace {

// Evaluates Q4 shape function derivatives dN/dx, dN/dy for a square of side h at (xi, eta)
void q4Derivatives(double xi, double eta, double h,
                   double N[4], double dNdx[4], double dNdy[4]) {
    const double inv2h = 0.5 / h; // (1/4) * (2/h) = 1/(2h)
    N[0] = 0.25 * (1.0 - xi) * (1.0 - eta);
    N[1] = 0.25 * (1.0 + xi) * (1.0 - eta);
    N[2] = 0.25 * (1.0 + xi) * (1.0 + eta);
    N[3] = 0.25 * (1.0 - xi) * (1.0 + eta);

    dNdx[0] = -(1.0 - eta) * inv2h;
    dNdx[1] =  (1.0 - eta) * inv2h;
    dNdx[2] =  (1.0 + eta) * inv2h;
    dNdx[3] = -(1.0 + eta) * inv2h;

    dNdy[0] = -(1.0 - xi) * inv2h;
    dNdy[1] = -(1.0 + xi) * inv2h;
    dNdy[2] =  (1.0 + xi) * inv2h;
    dNdy[3] =  (1.0 - xi) * inv2h;
}

double vonMises2D(const Eigen::Vector3d& s) {
    double v = s[0] * s[0] - s[0] * s[1] + s[1] * s[1] + 3.0 * s[2] * s[2];
    return std::sqrt(std::max(0.0, v));
}

} // namespace

Eigen::Matrix<double, 8, 8> FeaSolver::computeMembraneKe0(double h, double t, double nu) {
    Eigen::Matrix3d D;
    double c = t / (1.0 - nu * nu); // E = 1.0 unit stiffness
    D << 1.0, nu,  0.0,
         nu,  1.0, 0.0,
         0.0, 0.0, 0.5 * (1.0 - nu);
    D *= c;

    const double gp[2] = {-1.0 / std::sqrt(3.0), 1.0 / std::sqrt(3.0)};
    const double detJ = 0.25 * h * h;

    Eigen::Matrix<double, 8, 8> Ke = Eigen::Matrix<double, 8, 8>::Zero();
    for (int i = 0; i < 2; ++i) {
        for (int j = 0; j < 2; ++j) {
            double N[4], dNdx[4], dNdy[4];
            q4Derivatives(gp[i], gp[j], h, N, dNdx, dNdy);
            Eigen::Matrix<double, 3, 8> B = Eigen::Matrix<double, 3, 8>::Zero();
            for (int a = 0; a < 4; ++a) {
                B(0, 2 * a + 0) = dNdx[a];
                B(1, 2 * a + 1) = dNdy[a];
                B(2, 2 * a + 0) = dNdy[a];
                B(2, 2 * a + 1) = dNdx[a];
            }
            Ke += (B.transpose() * D * B) * detJ;
        }
    }
    return Ke;
}

Eigen::Matrix<double, 12, 12> FeaSolver::computeBendingKe0(double h, double t, double nu) {
    // Mindlin-Reissner Q4 plate element with selective reduced integration:
    // Bending (2x2 Gauss) + Transverse shear (1x1 Gauss) to prevent shear locking.
    Eigen::Matrix3d Db;
    double cb = (t * t * t) / (12.0 * (1.0 - nu * nu)); // E = 1.0 unit stiffness
    Db << 1.0, nu,  0.0,
          nu,  1.0, 0.0,
          0.0, 0.0, 0.5 * (1.0 - nu);
    Db *= cb;

    const double kappa = 5.0 / 6.0;
    const double G0 = 1.0 / (2.0 * (1.0 + nu));
    const double dsVal = kappa * G0 * t;
    Eigen::Matrix2d Ds = Eigen::Matrix2d::Identity() * dsVal;

    const double gp[2] = {-1.0 / std::sqrt(3.0), 1.0 / std::sqrt(3.0)};
    const double detJ = 0.25 * h * h;

    Eigen::Matrix<double, 12, 12> Ke = Eigen::Matrix<double, 12, 12>::Zero();

    // 2x2 Gauss for bending
    for (int i = 0; i < 2; ++i) {
        for (int j = 0; j < 2; ++j) {
            double N[4], dNdx[4], dNdy[4];
            q4Derivatives(gp[i], gp[j], h, N, dNdx, dNdy);
            Eigen::Matrix<double, 3, 12> Bb = Eigen::Matrix<double, 3, 12>::Zero();
            for (int a = 0; a < 4; ++a) {
                Bb(0, 3 * a + 1) = dNdx[a];
                Bb(1, 3 * a + 2) = dNdy[a];
                Bb(2, 3 * a + 1) = dNdy[a];
                Bb(2, 3 * a + 2) = dNdx[a];
            }
            Ke += (Bb.transpose() * Db * Bb) * detJ;
        }
    }

    // 1x1 reduced Gauss at (0,0) with weight 4.0 for transverse shear
    {
        double N[4], dNdx[4], dNdy[4];
        q4Derivatives(0.0, 0.0, h, N, dNdx, dNdy);
        Eigen::Matrix<double, 2, 12> Bs = Eigen::Matrix<double, 2, 12>::Zero();
        for (int a = 0; a < 4; ++a) {
            Bs(0, 3 * a + 0) = dNdx[a];
            Bs(0, 3 * a + 1) = -N[a];
            Bs(1, 3 * a + 0) = dNdy[a];
            Bs(1, 3 * a + 2) = -N[a];
        }
        Ke += (Bs.transpose() * Ds * Bs) * (4.0 * detJ);
    }

    return Ke;
}

Eigen::Matrix<double, 3, 8> FeaSolver::computeMembraneBCenter(double h) {
    double N[4], dNdx[4], dNdy[4];
    q4Derivatives(0.0, 0.0, h, N, dNdx, dNdy);
    Eigen::Matrix<double, 3, 8> B = Eigen::Matrix<double, 3, 8>::Zero();
    for (int a = 0; a < 4; ++a) {
        B(0, 2 * a + 0) = dNdx[a];
        B(1, 2 * a + 1) = dNdy[a];
        B(2, 2 * a + 0) = dNdy[a];
        B(2, 2 * a + 1) = dNdx[a];
    }
    return B;
}

Eigen::Matrix<double, 3, 12> FeaSolver::computeBendingBCenter(double h) {
    double N[4], dNdx[4], dNdy[4];
    q4Derivatives(0.0, 0.0, h, N, dNdx, dNdy);
    Eigen::Matrix<double, 3, 12> Bb = Eigen::Matrix<double, 3, 12>::Zero();
    for (int a = 0; a < 4; ++a) {
        Bb(0, 3 * a + 1) = dNdx[a];
        Bb(1, 3 * a + 2) = dNdy[a];
        Bb(2, 3 * a + 1) = dNdy[a];
        Bb(2, 3 * a + 2) = dNdx[a];
    }
    return Bb;
}

bool FeaSolver::DofSystem::buildPattern(const Mesh2D& mesh,
                                        const std::vector<uint8_t>& fixedMask,
                                        const Eigen::MatrixXd& keUnit,
                                        std::string& err) {
    ke0 = keUnit;
    totalDofs = static_cast<int>(mesh.nodes.size()) * dofsPerNode;
    dofToFree.assign(static_cast<size_t>(totalDofs), -1);

    freeDofs = 0;
    for (int d = 0; d < totalDofs; ++d) {
        if (!fixedMask[static_cast<size_t>(d)]) {
            dofToFree[static_cast<size_t>(d)] = freeDofs++;
        }
    }
    if (freeDofs <= 0) {
        err = "All degrees of freedom are constrained; check supports.";
        return false;
    }

    const int edofs = 4 * dofsPerNode;
    std::vector<Eigen::Triplet<double>> triplets;
    triplets.reserve(mesh.elems.size() * static_cast<size_t>(edofs * (edofs + 1) / 2));

    // Build upper-triangular + full pattern for SimplicialLDLT (Eigen defaults to Lower, store full symmetric)
    for (const auto& e : mesh.elems) {
        int fd[12];
        for (int a = 0; a < 4; ++a) {
            for (int k = 0; k < dofsPerNode; ++k) {
                fd[a * dofsPerNode + k] = dofToFree[static_cast<size_t>(e.nodes[a] * dofsPerNode + k)];
            }
        }
        for (int r = 0; r < edofs; ++r) {
            if (fd[r] < 0) continue;
            for (int c = 0; c < edofs; ++c) {
                if (fd[c] < 0) continue;
                triplets.emplace_back(fd[r], fd[c], 1.0);
            }
        }
    }

    K.resize(freeDofs, freeDofs);
    K.setFromTriplets(triplets.begin(), triplets.end());
    K.makeCompressed();

    // Precompute fast CSC value-index scatter map so assembleAndFactor needs zero allocations!
    elemScatterOffsets.clear();
    scatterValIdx.clear();
    scatterKeVal.clear();
    elemScatterOffsets.reserve(mesh.elems.size() + 1);
    scatterValIdx.reserve(mesh.elems.size() * static_cast<size_t>(edofs * edofs));
    scatterKeVal.reserve(mesh.elems.size() * static_cast<size_t>(edofs * edofs));

    const int* outerPtr = K.outerIndexPtr();
    const int* innerPtr = K.innerIndexPtr();

    for (const auto& e : mesh.elems) {
        elemScatterOffsets.push_back(static_cast<int>(scatterValIdx.size()));
        int fd[12];
        for (int a = 0; a < 4; ++a) {
            for (int k = 0; k < dofsPerNode; ++k) {
                fd[a * dofsPerNode + k] = dofToFree[static_cast<size_t>(e.nodes[a] * dofsPerNode + k)];
            }
        }
        for (int c = 0; c < edofs; ++c) {
            int col = fd[c];
            if (col < 0) continue;
            int colStart = outerPtr[col];
            int colEnd = outerPtr[col + 1];
            for (int r = 0; r < edofs; ++r) {
                int row = fd[r];
                if (row < 0) continue;
                // Binary search row in compressed column 'col'
                const int* it = std::lower_bound(innerPtr + colStart, innerPtr + colEnd, row);
                int idx = static_cast<int>(it - innerPtr);
                scatterValIdx.push_back(idx);
                scatterKeVal.push_back(ke0(r, c));
            }
        }
    }
    elemScatterOffsets.push_back(static_cast<int>(scatterValIdx.size()));

    // Symbolic Cholesky analysis ONCE for the entire topology optimization!
    ldlt.analyzePattern(K);
    if (ldlt.info() != Eigen::Success) {
        err = "Eigen SimplicialLDLT symbolic pattern analysis failed.";
        return false;
    }
    return true;
}

bool FeaSolver::DofSystem::assembleAndFactor(const std::vector<double>& elemScale, std::string& err) {
    double* vals = K.valuePtr();
    std::fill(vals, vals + K.nonZeros(), 0.0);

    const size_t nElem = elemScale.size();
    for (size_t e = 0; e < nElem; ++e) {
        const double sc = elemScale[e];
        const int start = elemScatterOffsets[e];
        const int end = elemScatterOffsets[e + 1];
        for (int k = start; k < end; ++k) {
            vals[scatterValIdx[static_cast<size_t>(k)]] += sc * scatterKeVal[static_cast<size_t>(k)];
        }
    }

    ldlt.factorize(K);
    if (ldlt.info() != Eigen::Success) {
        double minD = 1e30, maxD = -1e30;
        for (int i = 0; i < freeDofs; ++i) {
            double d = K.coeff(i, i);
            minD = std::min(minD, d);
            maxD = std::max(maxD, d);
        }
        err = "Stiffness matrix factorization failed (info=" + std::to_string(static_cast<int>(ldlt.info())) +
              ", freeDofs=" + std::to_string(freeDofs) +
              ", nElem=" + std::to_string(nElem) +
              ", diag=[" + std::to_string(minD) + ", " + std::to_string(maxD) + "]).";
        return false;
    }
    return true;
}

bool FeaSolver::prepare(const Mesh2D& mesh,
                        const BoardOptSetup& setup,
                        std::string& errorOut) {
    mesh_ = &mesh;
    E0_ = std::max(1.0, setup.config.material.youngsModulusMPa);
    nu_ = std::clamp(setup.config.material.poissonRatio, 0.01, 0.48);
    t_ = mesh.thicknessMm;

    if (setup.supports.empty()) {
        errorOut = "Please add at least one Support before running optimization.";
        return false;
    }
    if (setup.loads.empty()) {
        errorOut = "Please add at least one Load before running optimization.";
        return false;
    }

    // Group loads by loadCaseIndex
    std::set<int> lcSet;
    hasMembrane_ = false;
    hasBending_ = false;
    for (const auto& ld : setup.loads) {
        lcSet.insert(ld.loadCaseIndex);
        if (std::abs(ld.fxN) > 1e-9 || std::abs(ld.fyN) > 1e-9) hasMembrane_ = true;
        if (std::abs(ld.fzN) > 1e-9) hasBending_ = true;
    }
    if (!hasMembrane_ && !hasBending_) {
        errorOut = "All applied loads have zero magnitude (Fx=Fy=Fz=0).";
        return false;
    }

    std::map<int, int> lcToIdx;
    int idx = 0;
    for (int lc : lcSet) lcToIdx[lc] = idx++;
    numLoadCases_ = idx;

    // Precompute stress-strain matrices
    DplaneStress_ << 1.0, nu_, 0.0,
                     nu_, 1.0, 0.0,
                     0.0, 0.0, 0.5 * (1.0 - nu_);
    DplaneStress_ *= (E0_ / (1.0 - nu_ * nu_));
    BmCenter_ = computeMembraneBCenter(mesh.cellSizeMm);
    BbCenter_ = computeBendingBCenter(mesh.cellSizeMm);

    const size_t nNodes = mesh.nodes.size();

    // Build Membrane system if needed
    memSys_.reset();
    if (hasMembrane_) {
        memSys_ = std::make_unique<DofSystem>();
        memSys_->dofsPerNode = 2;
        std::vector<uint8_t> fixedMem(nNodes * 2, 0);
        int fixedNodeCount = 0;
        for (const auto& sup : setup.supports) {
            auto nodes = mesh.findNodesNearCircle(sup.center2d, sup.radiusMm);
            for (int nid : nodes) {
                if (sup.fixUx) fixedMem[static_cast<size_t>(2 * nid + 0)] = 1;
                if (sup.fixUy) fixedMem[static_cast<size_t>(2 * nid + 1)] = 1;
                fixedNodeCount++;
            }
        }
        if (fixedNodeCount == 0) {
            errorOut = "Supports do not overlap any active nodes on the board.";
            return false;
        }

        Eigen::MatrixXd ke0 = computeMembraneKe0(mesh.cellSizeMm, t_, nu_) * E0_;
        if (!memSys_->buildPattern(mesh, fixedMem, ke0, errorOut)) return false;

        memSys_->rhsFree.assign(static_cast<size_t>(numLoadCases_), Eigen::VectorXd::Zero(memSys_->freeDofs));
        memSys_->solFull.assign(static_cast<size_t>(numLoadCases_), Eigen::VectorXd::Zero(memSys_->totalDofs));

        for (const auto& ld : setup.loads) {
            if (std::abs(ld.fxN) < 1e-12 && std::abs(ld.fyN) < 1e-12) continue;
            int lcIdx = lcToIdx[ld.loadCaseIndex];
            auto nodes = mesh.findNodesNearCircle(ld.center2d, ld.radiusMm);
            if (nodes.empty()) continue;
            double invN = 1.0 / static_cast<double>(nodes.size());
            for (int nid : nodes) {
                int fxDof = memSys_->dofToFree[static_cast<size_t>(2 * nid + 0)];
                int fyDof = memSys_->dofToFree[static_cast<size_t>(2 * nid + 1)];
                if (fxDof >= 0) memSys_->rhsFree[static_cast<size_t>(lcIdx)][fxDof] += ld.fxN * invN;
                if (fyDof >= 0) memSys_->rhsFree[static_cast<size_t>(lcIdx)][fyDof] += ld.fyN * invN;
            }
        }
    }

    // Build Mindlin Plate Bending system if any Fz != 0
    bendSys_.reset();
    if (hasBending_) {
        bendSys_ = std::make_unique<DofSystem>();
        bendSys_->dofsPerNode = 3;
        std::vector<uint8_t> fixedBend(nNodes * 3, 0);
        int fixedNodeCount = 0;
        for (const auto& sup : setup.supports) {
            auto nodes = mesh.findNodesNearCircle(sup.center2d, sup.radiusMm);
            for (int nid : nodes) {
                if (sup.fixUz) {
                    fixedBend[static_cast<size_t>(3 * nid + 0)] = 1; // w
                    fixedBend[static_cast<size_t>(3 * nid + 1)] = 1; // beta_x
                    fixedBend[static_cast<size_t>(3 * nid + 2)] = 1; // beta_y
                    fixedNodeCount++;
                }
            }
        }
        if (fixedNodeCount == 0) {
            errorOut = "Out-of-plane load (Fz) requires at least one support with Z fixed.";
            return false;
        }

        Eigen::MatrixXd ke0 = computeBendingKe0(mesh.cellSizeMm, t_, nu_) * E0_;
        if (!bendSys_->buildPattern(mesh, fixedBend, ke0, errorOut)) return false;

        bendSys_->rhsFree.assign(static_cast<size_t>(numLoadCases_), Eigen::VectorXd::Zero(bendSys_->freeDofs));
        bendSys_->solFull.assign(static_cast<size_t>(numLoadCases_), Eigen::VectorXd::Zero(bendSys_->totalDofs));

        for (const auto& ld : setup.loads) {
            if (std::abs(ld.fzN) < 1e-12) continue;
            int lcIdx = lcToIdx[ld.loadCaseIndex];
            auto nodes = mesh.findNodesNearCircle(ld.center2d, ld.radiusMm);
            if (nodes.empty()) continue;
            double invN = 1.0 / static_cast<double>(nodes.size());
            for (int nid : nodes) {
                int fzDof = bendSys_->dofToFree[static_cast<size_t>(3 * nid + 0)];
                if (fzDof >= 0) bendSys_->rhsFree[static_cast<size_t>(lcIdx)][fzDof] += ld.fzN * invN;
            }
        }
    }

    return true;
}

bool FeaSolver::solve(const std::vector<double>& elemStiffnessScale,
                      bool computeStressAndDisp,
                      FeaSolveOutput& out,
                      std::string& errorOut) {
    return solve(elemStiffnessScale, elemStiffnessScale, computeStressAndDisp, out, errorOut);
}

bool FeaSolver::solve(const std::vector<double>& memStiffnessScale,
                      const std::vector<double>& bendStiffnessScale,
                      bool computeStressAndDisp,
                      FeaSolveOutput& out,
                      std::string& errorOut) {
    if (!mesh_) {
        errorOut = "FeaSolver::prepare() must be called before solve().";
        return false;
    }

    const size_t nElem = mesh_->elems.size();
    out.totalCompliance = 0.0;
    out.maxDispMm = 0.0;
    out.maxVonMisesMPa = 0.0;
    out.elemEnergy.assign(nElem, 0.0);
    out.elemEnergyMem.assign(nElem, 0.0);
    out.elemEnergyBend.assign(nElem, 0.0);
    if (computeStressAndDisp) {
        out.elemVonMises.assign(nElem, 0.0f);
        out.elemDispMag.assign(nElem, 0.0f);
    }

    if (hasMembrane_ && memSys_) {
        if (!memSys_->assembleAndFactor(memStiffnessScale, errorOut)) return false;
        for (int lc = 0; lc < numLoadCases_; ++lc) {
            Eigen::VectorXd uFree = memSys_->ldlt.solve(memSys_->rhsFree[static_cast<size_t>(lc)]);
            if (memSys_->ldlt.info() != Eigen::Success) {
                errorOut = "Membrane linear solve failed.";
                return false;
            }
            auto& uFull = memSys_->solFull[static_cast<size_t>(lc)];
            uFull.setZero();
            for (int d = 0; d < memSys_->totalDofs; ++d) {
                int fd = memSys_->dofToFree[static_cast<size_t>(d)];
                if (fd >= 0) uFull[d] = uFree[fd];
            }
            out.totalCompliance += memSys_->rhsFree[static_cast<size_t>(lc)].dot(uFree);
        }
    }

    if (hasBending_ && bendSys_) {
        if (!bendSys_->assembleAndFactor(bendStiffnessScale, errorOut)) return false;
        for (int lc = 0; lc < numLoadCases_; ++lc) {
            Eigen::VectorXd uFree = bendSys_->ldlt.solve(bendSys_->rhsFree[static_cast<size_t>(lc)]);
            if (bendSys_->ldlt.info() != Eigen::Success) {
                errorOut = "Plate bending linear solve failed.";
                return false;
            }
            auto& uFull = bendSys_->solFull[static_cast<size_t>(lc)];
            uFull.setZero();
            for (int d = 0; d < bendSys_->totalDofs; ++d) {
                int fd = bendSys_->dofToFree[static_cast<size_t>(d)];
                if (fd >= 0) uFull[d] = uFree[fd];
            }
            out.totalCompliance += bendSys_->rhsFree[static_cast<size_t>(lc)].dot(uFree);
        }
    }

    // Compute element compliance energies (for sensitivities) and optional stress/displacement
    for (int lc = 0; lc < numLoadCases_; ++lc) {
        const Eigen::VectorXd* uMem = (hasMembrane_ && memSys_) ? &memSys_->solFull[static_cast<size_t>(lc)] : nullptr;
        const Eigen::VectorXd* uBend = (hasBending_ && bendSys_) ? &bendSys_->solFull[static_cast<size_t>(lc)] : nullptr;

        for (size_t e = 0; e < nElem; ++e) {
            const auto& el = mesh_->elems[e];
            Eigen::Matrix<double, 8, 1> ueMem = Eigen::Matrix<double, 8, 1>::Zero();
            Eigen::Matrix<double, 12, 1> ueBend = Eigen::Matrix<double, 12, 1>::Zero();

            double memE = 0.0;
            double bendE = 0.0;
            if (uMem) {
                for (int a = 0; a < 4; ++a) {
                    ueMem[2 * a + 0] = (*uMem)[2 * el.nodes[a] + 0];
                    ueMem[2 * a + 1] = (*uMem)[2 * el.nodes[a] + 1];
                }
                memE = ueMem.dot(memSys_->ke0 * ueMem);
            }
            if (uBend) {
                for (int a = 0; a < 4; ++a) {
                    ueBend[3 * a + 0] = (*uBend)[3 * el.nodes[a] + 0];
                    ueBend[3 * a + 1] = (*uBend)[3 * el.nodes[a] + 1];
                    ueBend[3 * a + 2] = (*uBend)[3 * el.nodes[a] + 2];
                }
                bendE = ueBend.dot(bendSys_->ke0 * ueBend);
            }
            out.elemEnergyMem[e] += memE;
            out.elemEnergyBend[e] += bendE;
            out.elemEnergy[e] += (memE + bendE);

            if (computeStressAndDisp) {
                double avgUx = 0.0, avgUy = 0.0, avgUz = 0.0;
                for (int a = 0; a < 4; ++a) {
                    if (uMem) {
                        avgUx += ueMem[2 * a + 0] * 0.25;
                        avgUy += ueMem[2 * a + 1] * 0.25;
                    }
                    if (uBend) {
                        avgUz += ueBend[3 * a + 0] * 0.25;
                    }
                }
                double dMag = std::sqrt(avgUx * avgUx + avgUy * avgUy + avgUz * avgUz);
                if (memStiffnessScale[e] > 0.02 || bendStiffnessScale[e] > 0.001) {
                    out.maxDispMm = std::max(out.maxDispMm, dMag);
                    out.elemDispMag[e] = std::max(out.elemDispMag[e], static_cast<float>(dMag));

                    Eigen::Vector3d sMem = Eigen::Vector3d::Zero();
                    Eigen::Vector3d sBend = Eigen::Vector3d::Zero();
                    if (uMem) {
                        sMem = DplaneStress_ * (BmCenter_ * ueMem);
                    }
                    if (uBend) {
                        double tRatio = std::cbrt(std::clamp(bendStiffnessScale[e], 1e-6, 1.0));
                        sBend = (0.5 * t_ * tRatio) * (DplaneStress_ * (BbCenter_ * ueBend));
                    }
                    double vmPos = vonMises2D(sMem + sBend);
                    double vmNeg = vonMises2D(sMem - sBend);
                    double vm = std::max(vmPos, vmNeg);
                    out.maxVonMisesMPa = std::max(out.maxVonMisesMPa, vm);
                    out.elemVonMises[e] = std::max(out.elemVonMises[e], static_cast<float>(vm));
                }
            }
        }
    }

    return true;
}

} // namespace bto
