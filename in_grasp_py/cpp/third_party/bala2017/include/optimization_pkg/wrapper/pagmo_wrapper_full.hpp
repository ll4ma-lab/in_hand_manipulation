// This wraps snopt optimization from pagmo.
#include <optimization_pkg/pagmo_opt/problems/trajectory_optimization_full.hpp>

class snoptWrapper
{
public:
  void init_problem(opt_problems::optProblem);// initialize problem and population
  void solve_opt(int); // Perform optimization and store best x, f.
private:
  pagmo::algorithm *algo_;
  pagmo::problem *prob_;
  std::vector<double> x_best_;
  
};

