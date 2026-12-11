#pragma once

#include "solver/Mesh2D.hpp"
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>
#include <memory>
#include <string>
#include <vector>

namespace bto {

struct FeaSolveOutput {
    double totalCompliance = 0.0;
    double maxDispMm = 0.0;
    double maxVonMisesMPa = 0.0;
    std::vector<double> elemEnergy;     // elemEnergyMem + elemEnergyBend
    std::vector<double> elemEnergyMem;  // membrane strain energy per element
    std::vector<double> elemEnergyBend; // bending strain energy per element
    std::vector<float> elemVonMises;    // max over load cases per active element (MPa)
    std::vector<float> elemDispMag;     // max over load cases per active element (mm)
};

// High-speed reusable sparse Cholesky FEA solver supporting:
// - 2D Plane Stress (Q4 membrane, 2 DOFs/node)
// - Optional Mindlin-Reissner Plate Bending (Q4 selective-reduced-integration, 3 DOFs/node)
// - Multiple load cases with single Cholesky factorization per iteration
class FeaSolver {
public:
    bool prepare(const Mesh2D& mesh,
                 const BoardOptSetup& setup,
                 std::string& errorOut);

    // Solves for the given per-element stiffness scale (E_e / E0 in [1e-9, 1.0])
    bool solve(const std::vector<double>& elemStiffnessScale,
               bool computeStressAndDisp,
               FeaSolveOutput& out,
               std::string& errorOut);

    // Dual-scale overload for 2.5D Pocketing: membrane scales linearly with t_eff/t,
    // while plate bending rigidity scales cubically with (t_eff/t)^3.
    bool solve(const std::vector<double>& memStiffnessScale,
               const std::vector<double>& bendStiffnessScale,
               bool computeStressAndDisp,
               FeaSolveOutput& out,
               std::string& errorOut);

    bool usesBending() const { return hasBending_; }
    int numLoadCases() const { return numLoadCases_; }

private:
    struct DofSystem {
        int dofsPerNode = 2;
        int totalDofs = 0;
        int freeDofs = 0;
        std::vector<int> dofToFree; // -1 if constrained
        Eigen::MatrixXd ke0;        // unit-E element stiffness matrix (8x8 or 12x12)
        Eigen::SparseMatrix<double> K;
        Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> ldlt;

        // Pre-mapped scatter table: for each active element e, flat list of (valuePtr index, ke0 entry)
        std::vector<int> elemScatterOffsets;
        std::vector<int> scatterValIdx;
        std::vector<double> scatterKeVal;

        // Load vectors in free-DOF space (one per load case)
        std::vector<Eigen::VectorXd> rhsFree;
        // Full-DOF displacement buffer reused across load cases
        std::vector<Eigen::VectorXd> solFull;

        bool buildPattern(const Mesh2D& mesh,
                          const std::vector<uint8_t>& fixedMask,
                          const Eigen::MatrixXd& keUnit,
                          std::string& err);
        bool assembleAndFactor(const std::vector<double>& elemScale, std::string& err);
    };

    static Eigen::Matrix<double, 8, 8> computeMembraneKe0(double h, double t, double nu);
    static Eigen::Matrix<double, 12, 12> computeBendingKe0(double h, double t, double nu);
    static Eigen::Matrix<double, 3, 8> computeMembraneBCenter(double h);
    static Eigen::Matrix<double, 3, 12> computeBendingBCenter(double h);

    const Mesh2D* mesh_ = nullptr;
    double E0_ = 68900.0;
    double nu_ = 0.33;
    double t_ = 3.0;
    bool hasMembrane_ = true;
    bool hasBending_ = false;
    int numLoadCases_ = 0;

    std::unique_ptr<DofSystem> memSys_;
    std::unique_ptr<DofSystem> bendSys_;

    Eigen::Matrix<double, 3, 8> BmCenter_;
    Eigen::Matrix<double, 3, 12> BbCenter_;
    Eigen::Matrix3d DplaneStress_;
};

} // namespace bto
