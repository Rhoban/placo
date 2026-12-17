#include <Eigen/Dense>
#include "placo/kinematics/kinetic_energy_regularization_task.h"
#include "placo/kinematics/kinematics_solver.h"

namespace placo::kinematics
{
void KineticEnergyRegularizationTask::fill()
{
  // Computing the mass matrix
  Eigen::MatrixXd M = solver->robot.mass_matrix();

  // Any R such that R^T R = M gives the same cost |R delta_q|^2 = delta_q^T M delta_q. It is obtained here from the
  // pivoted Cholesky decomposition M = P^T L D L^T P, which is cheaper than the square root M^1/2 and supports singular
  // mass matrices (for instance with moving links that have no inertia)
  Eigen::LDLT<Eigen::MatrixXd> ldlt(M);
  Eigen::VectorXd D = ldlt.vectorD();

  // Slightly negative values are rounding errors, else the inertias of the model are not physically consistent
  if (D.minCoeff() < -1e-9 * D.maxCoeff())
  {
    throw std::runtime_error("KineticEnergyRegularizationTask: the mass matrix is not positive semi-definite, check "
                             "the inertias of the model");
  }

  // R^T = P^T L D^1/2
  Eigen::MatrixXd R_T = Eigen::MatrixXd(ldlt.matrixL()) * D.cwiseMax(0.).cwiseSqrt().asDiagonal();
  R_T = ldlt.transpositionsP().transpose() * R_T;

  // We need dt so that this task has an energy unit
  if (solver->dt == 0.)
  {
    throw std::runtime_error("RegularizationTask::update: you should set solver.dt");
  }

  // We want to minimize (1/2) * qd^T * M * qd
  // Equality equation is R / (dt * sqrt(2)) * delta_q = 0
  A = R_T.transpose() / (sqrt(2) * solver->dt);
  b = Eigen::VectorXd(solver->N);
  b.setZero();
}

std::string KineticEnergyRegularizationTask::type_name()
{
  return "kinetic_energy_regularization";
}

std::string KineticEnergyRegularizationTask::error_unit()
{
  return "joule";
}
}  // namespace placo::kinematics